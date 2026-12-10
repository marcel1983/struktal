//! Linear static analysis of 3D frames (P02/P04 scope).

use std::collections::HashMap;

use std::time::Instant;
use struktal_core::{Combination, FrameLoadKind, LoadCase, LoadDirection, Snapshot};
use struktal_elements::frame3d::{self, LinearSegment, LocalSpanLoads, Mat12, SectionProps, Vec3};
use struktal_elements::release::Condensation;

use struktal_math::nullspace::{self, NullSpaceOptions, NullVector};
use struktal_math::{Backend, MatrixClass, SolverError, TripletBuilder, relative_residual};

use crate::areas::{self, AreaData};
use crate::constraints::DofMap;
use crate::dynamics;
use crate::results::*;
use crate::status::{CaseStatus, Completion, PhysicalStatus};

#[derive(Debug, Clone)]
pub struct Options {
    /// Equally spaced output stations per frame (>= 2, includes both ends).
    pub stations: usize,
    /// Memory budget for the factor in bytes.
    pub memory_budget: usize,
    pub backend: Backend,
}

impl Default for Options {
    fn default() -> Self {
        Self { stations: 3, memory_budget: 1 << 30, backend: Backend::default() }
    }
}

/// Results of one displacement field.
pub(crate) struct Response {
    pub joints: Vec<JointResult>,
    pub frames: Vec<FrameResult>,
    pub areas: Vec<AreaResult>,
    reaction_res: [f64; 6],
    gross: [f64; 2],
    reaction_work: f64,
}

pub(crate) struct FrameData {
    pub(crate) length: f64,
    axes: [Vec3; 3],
    k_local: Mat12,
    /// End-release condensation; `None` for a fully connected member.
    cond: Option<Condensation>,
    /// Stiffness acting on joint DOFs (local axes): condensed or `k_local`.
    k_node: Mat12,
    /// No stiffness and no mass; its loads still reach the joints (decision 0035).
    pub(crate) load_only: bool,
    /// From global joint DOFs to local element-end DOFs, offsets included.
    t: Mat12,
    pub(crate) dofs: [usize; 12],
    /// Position of element end I (joint plus offset).
    xi: Vec3,
    props: SectionProps,
}

pub fn engine_version() -> String {
    env!("CARGO_PKG_VERSION").to_string()
}

fn git_commit() -> String {
    option_env!("STRUKTAL_GIT_SHA").unwrap_or("unknown").to_string()
}

fn global_dir(dir: LoadDirection, axes: &[Vec3; 3]) -> Vec3 {
    match dir {
        LoadDirection::Local1 => axes[0],
        LoadDirection::Local2 => axes[1],
        LoadDirection::Local3 => axes[2],
        LoadDirection::GlobalX => [1.0, 0.0, 0.0],
        LoadDirection::GlobalY => [0.0, 1.0, 0.0],
        LoadDirection::GlobalZ => [0.0, 0.0, 1.0],
        LoadDirection::Gravity => [0.0, 0.0, -1.0],
        // Not a direction: `ρ ω² r` grows with the radius, so the centrifugal
        // body force has its own path in the assembly (decision 0034) and
        // never reaches this function.
        LoadDirection::Centrifugal => [0.0; 3],
    }
}

fn to_local(v: Vec3, axes: &[Vec3; 3]) -> Vec3 {
    [0, 1, 2].map(|k| axes[k][0] * v[0] + axes[k][1] * v[1] + axes[k][2] * v[2])
}

fn to_global(v: Vec3, axes: &[Vec3; 3]) -> Vec3 {
    [0, 1, 2].map(|k| axes[0][k] * v[0] + axes[1][k] * v[1] + axes[2][k] * v[2])
}

/// Linear load along global direction `d`, in local components and distances.
fn segment(fd: &FrameData, d: Vec3, rel_start: f64, rel_end: f64, start: f64, end: f64) -> LinearSegment {
    LinearSegment {
        a: rel_start * fd.length,
        b: rel_end * fd.length,
        start: to_local(d.map(|c| c * start), &fd.axes),
        end: to_local(d.map(|c| c * end), &fd.axes),
    }
}

pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dof_name(s: &Snapshot, global_dof: usize) -> String {
    format!("joint {} {}", s.model.joints[global_dof / 6].name, COMPONENTS[global_dof % 6])
}

/// Per-case loading: global nodal vector (joint loads + consistent element
/// loads), span loads per frame in local axes, and the applied resultant.
struct CaseLoads {
    f_full: Vec<f64>,
    joint_loads: Vec<f64>,
    span: Vec<LocalSpanLoads>,
    resultant: [f64; 6],
    /// Imposed displacements by global DOF (decision 0012).
    imposed: Vec<f64>,
    /// Consistent nodal loads of each area, in global axes.
    area_nodal: Vec<[f64; 24]>,
}

/// Load vector of the free system: applied loads, minus the elastic forces of
/// the support movements (−K u_p), plus the forces of the grounded spring ends
/// that move (k u_g).
fn effective_loads(
    s: &Snapshot,
    frames: &[FrameData],
    area_data: &[AreaData],
    cl: &CaseLoads,
    held: &[[bool; 6]],
) -> Vec<f64> {
    let mut f = cl.f_full.clone();
    if cl.imposed.iter().all(|&v| v == 0.0) {
        return f;
    }
    let is_held = |g: usize| held[g / 6][g % 6];
    for fd in frames {
        let up = fd.dofs.map(|d| if is_held(d) { cl.imposed[d] } else { 0.0 });
        if up.iter().all(|&v| v == 0.0) {
            continue;
        }
        let ku = frame3d::mat_vec(&fd.k_node, &frame3d::mat_vec(&fd.t, &up));
        let fg = frame3d::mat_t_vec(&fd.t, &ku);
        for (k, &d) in fd.dofs.iter().enumerate() {
            f[d] -= fg[k];
        }
    }
    for a in area_data {
        let up: [f64; 24] = a.dofs.map(|d| if is_held(d) { cl.imposed[d] } else { 0.0 });
        if up.iter().all(|&v| v == 0.0) {
            continue;
        }
        for (row, &d) in a.k_global.iter().zip(&a.dofs) {
            f[d] -= row.iter().zip(&up).map(|(k, v)| k * v).sum::<f64>();
        }
    }
    for (g, v) in f.iter_mut().enumerate() {
        if !is_held(g) {
            *v += s.model.joints[g / 6].springs[g % 6] * cl.imposed[g];
        }
    }
    f
}

fn add_resultant(res: &mut [f64; 6], at: Vec3, force: Vec3) {
    let m = cross(at, force);
    for k in 0..3 {
        res[k] += force[k];
        res[3 + k] += m[k];
    }
}

/// `auto`: joint forces of automatic patterns for a unit scale, by pattern.
fn build_case_loads(
    s: &Snapshot,
    frames: &[FrameData],
    area_data: &[AreaData],
    loads: &[(usize, f64)],
    auto: &HashMap<usize, Vec<f64>>,
) -> CaseLoads {
    let m = &s.model;
    let ndof = 6 * m.joints.len();
    let mut joint_loads = vec![0.0; ndof];
    let mut span = vec![LocalSpanLoads::default(); frames.len()];
    let mut resultant = [0.0; 6];
    let scale_of: HashMap<usize, f64> = {
        let mut h = HashMap::new();
        for &(p, sc) in loads {
            *h.entry(p).or_insert(0.0) += sc;
        }
        h
    };
    let pscale = |name: &str| s.pattern_index.get(name).and_then(|p| scale_of.get(p)).copied().unwrap_or(0.0);

    // The joints of an axisymmetric area carry generalized forces: their
    // radial DOF moves a whole circle, so their loads and reactions are not
    // vector forces and stay out of the global resultants, which the
    // equilibrium check compares (decision 0034).
    let axisym = areas::axisym_joints(area_data);

    for jl in &m.joint_loads {
        let sc = pscale(&jl.pattern);
        if sc == 0.0 {
            continue;
        }
        let j = s.joint_index[&jl.joint];
        for d in 0..6 {
            joint_loads[6 * j + d] += sc * jl.values[d];
        }
        if axisym.contains(&j) {
            continue;
        }
        let at = s.joint_xyz(j);
        add_resultant(&mut resultant, at, [0, 1, 2].map(|k| sc * jl.values[k]));
        for k in 0..3 {
            resultant[3 + k] += sc * jl.values[3 + k];
        }
    }
    for (p, forces) in auto {
        let sc = scale_of.get(p).copied().unwrap_or(0.0);
        if sc == 0.0 {
            continue;
        }
        for (j, c) in forces.chunks(6).enumerate() {
            for d in 0..6 {
                joint_loads[6 * j + d] += sc * c[d];
            }
            if !axisym.contains(&j) {
                add_resultant(&mut resultant, s.joint_xyz(j), [0, 1, 2].map(|k| sc * c[k]));
                // Eccentric moments (decision 0037).
                for k in 0..3 {
                    resultant[3 + k] += sc * c[3 + k];
                }
            }
        }
    }
    let mut imposed = vec![0.0; ndof];
    for jd in &m.joint_displacements {
        let sc = pscale(&jd.pattern);
        let j = s.joint_index[&jd.joint];
        for d in 0..6 {
            imposed[6 * j + d] += sc * jd.values[d];
        }
    }
    let add_uniform = |span: &mut [LocalSpanLoads], resultant: &mut [f64; 6], f: usize, w_global: Vec3| {
        let fd = &frames[f];
        let wl = to_local(w_global, &fd.axes);
        for (q, w) in span[f].uniform.iter_mut().zip(wl) {
            *q += w;
        }
        let mid = [0, 1, 2].map(|k| fd.xi[k] + 0.5 * fd.length * fd.axes[0][k]);
        add_resultant(resultant, mid, w_global.map(|c| c * fd.length));
    };
    for p in &m.load_patterns {
        let sc = pscale(&p.name) * p.self_weight_multiplier;
        if sc == 0.0 {
            continue;
        }
        for (f, &(_, _, sec, mat)) in s.frame_refs.iter().enumerate() {
            let w = m.materials[mat].unit_weight * m.sections[sec].area * sc;
            add_uniform(&mut span, &mut resultant, f, [0.0, 0.0, -w]);
        }
    }
    for fl in &m.frame_loads {
        let sc = pscale(&fl.pattern);
        if sc == 0.0 {
            continue;
        }
        let f = s.frame_index[&fl.frame];
        match fl.load {
            FrameLoadKind::Uniform { direction, value } => {
                let g = global_dir(direction, &frames[f].axes).map(|c| c * value * sc);
                add_uniform(&mut span, &mut resultant, f, g);
            }
            FrameLoadKind::Point { direction, rel, value } => {
                let fd = &frames[f];
                let g = global_dir(direction, &fd.axes).map(|c| c * value * sc);
                let a = rel * fd.length;
                span[f].points.push((a, to_local(g, &fd.axes)));
                let at = [0, 1, 2].map(|k| fd.xi[k] + a * fd.axes[0][k]);
                add_resultant(&mut resultant, at, g);
            }
            FrameLoadKind::Trapezoidal { direction, rel_start, rel_end, value_start, value_end } => {
                let fd = &frames[f];
                let d = global_dir(direction, &fd.axes);
                let seg = segment(fd, d, rel_start, rel_end, value_start * sc, value_end * sc);
                for (x, w) in seg.gauss(seg.a, seg.b) {
                    let at = [0, 1, 2].map(|k| fd.xi[k] + x * fd.axes[0][k]);
                    add_resultant(&mut resultant, at, to_global(w, &fd.axes));
                }
                span[f].segments.push(seg);
            }
            FrameLoadKind::PointMoment { direction, rel, value } => {
                let fd = &frames[f];
                let g = global_dir(direction, &fd.axes).map(|c| c * value * sc);
                span[f].moments.push((rel * fd.length, to_local(g, &fd.axes)));
                for k in 0..3 {
                    resultant[3 + k] += g[k];
                }
            }
            FrameLoadKind::TrapezoidalMoment { direction, rel_start, rel_end, value_start, value_end } => {
                let fd = &frames[f];
                let d = global_dir(direction, &fd.axes);
                let seg = segment(fd, d, rel_start, rel_end, value_start * sc, value_end * sc);
                for (_, w) in seg.gauss(seg.a, seg.b) {
                    let g = to_global(w, &fd.axes);
                    for k in 0..3 {
                        resultant[3 + k] += g[k];
                    }
                }
                span[f].moment_segments.push(seg);
            }
        }
    }
    let mut f_full = joint_loads.clone();
    for (f, fd) in frames.iter().enumerate() {
        let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &span[f]);
        let fnode = fd.cond.as_ref().map_or(feq, |c| c.condense_loads(&feq));
        let fg = frame3d::mat_t_vec(&fd.t, &fnode);
        for (k, &d) in fd.dofs.iter().enumerate() {
            f_full[d] += fg[k];
        }
    }
    // Areas: self-weight and uniform loads, as consistent nodal forces.
    let mut intensity: Vec<Vec3> = vec![[0.0; 3]; area_data.len()];
    for p in &m.load_patterns {
        let sc = pscale(&p.name) * p.self_weight_multiplier;
        if sc != 0.0 {
            for (w, a) in intensity.iter_mut().zip(area_data) {
                w[2] -= a.weight * sc;
            }
        }
    }
    // The centrifugal body force is ρ ω² r, which grows with the radius and so
    // is not a uniform intensity: it is collected apart and integrated with
    // the radius of each node (decision 0034).
    let mut centrifugal: Vec<(usize, f64, f64, f64)> = Vec::new();
    for l in &m.area_loads {
        let sc = pscale(&l.pattern);
        if sc != 0.0 {
            let k = m.areas.iter().position(|a| a.name == l.area).expect("validated area");
            if l.direction == LoadDirection::Centrifugal {
                // Validation refuses it without a density; a missing one
                // would load nothing rather than panic.
                let density = m
                    .areas
                    .iter()
                    .find(|a| a.name == l.area)
                    .and_then(|a| m.area_sections.iter().find(|s| s.name == a.section))
                    .and_then(|s| m.materials.iter().find(|x| x.name == s.material))
                    .map_or(0.0, |x| x.mass_density);
                centrifugal.push((k, l.value, sc, density));
                continue;
            }
            let g = global_dir(l.direction, &area_data[k].axes);
            for c in 0..3 {
                intensity[k][c] += g[c] * l.value * sc;
            }
        }
    }
    let mut area_nodal = vec![[0.0; 24]; area_data.len()];
    for (k, (a, &w)) in area_data.iter().zip(&intensity).enumerate() {
        let f = a.uniform_load(w);
        for (i, &d) in a.dofs.iter().enumerate() {
            f_full[d] += f[i];
            area_nodal[k][i] += f[i];
        }
        // Σ xᵢ ∫Nᵢ dA = ∫x dA, so the nodal forces carry the exact moment too.
        // An axisymmetric area keeps out of the resultant with its joints
        // (decision 0034): its meridional forces are generalized ones.
        if a.axisym.is_none() {
            for (n, corner) in a.corners.iter().enumerate() {
                add_resultant(&mut resultant, *corner, [f[6 * n], f[6 * n + 1], f[6 * n + 2]]);
            }
        }
    }
    for (k, omega, sc, density) in centrifugal {
        // The load stays proportional to the pattern scale, so the scale
        // multiplies the force and not the angular velocity.
        let f = area_data[k].centrifugal_load(omega, density).map(|v| v * sc);
        for (i, &d) in area_data[k].dofs.iter().enumerate() {
            f_full[d] += f[i];
            area_nodal[k][i] += f[i];
        }
        if area_data[k].axisym.is_none() {
            for (n, corner) in area_data[k].corners.iter().enumerate() {
                add_resultant(&mut resultant, *corner, [f[6 * n], f[6 * n + 1], f[6 * n + 2]]);
            }
        }
    }
    CaseLoads { f_full, joint_loads, span, resultant, imposed, area_nodal }
}

/// Null-space analysis after a failed SPD factorization (decision 0006).
fn mechanism_report(
    s: &Snapshot,
    k: &struktal_math::Csc,
    free_to_global: &[usize],
    opts: &Options,
) -> (String, Option<StabilityReport>) {
    let backend = opts.backend.capabilities().name;
    let ns_opts = NullSpaceOptions { budget_bytes: opts.memory_budget, ..Default::default() };
    let r = match nullspace::analyze(opts.backend, k, &ns_opts) {
        Ok(r) => r,
        Err(e) => {
            return (
                format!(
                    "mechanism: stiffness is singular or numerically singular (positive semidefinite by construction, \
                     non-positive pivots in {backend}); null-space analysis unavailable: {e}; nullity >= 1"
                ),
                None,
            );
        }
    };
    let count = match (r.exact(), r.nullity_upper_bound) {
        (Some(n), _) => format!("nullity = {n} (exact)"),
        (None, Some(u)) => format!("nullity >= {} and <= {u}", r.nullity_lower_bound.max(1)),
        (None, None) => format!(
            "nullity >= {} (upper bound not certified: spectral gap ratio {})",
            r.nullity_lower_bound.max(1),
            r.spectral_gap_ratio.map(|g| format!("{g:.1}")).unwrap_or_else(|| "n/a".into())
        ),
    };
    let rigid = rigid_body_basis(s, free_to_global, k);
    let modes: Vec<MechanismMode> =
        r.vectors.iter().take(MAX_REPORTED_MODES).map(|v| describe_mode(s, free_to_global, v, &rigid)).collect();
    let msg = format!(
        "mechanism: {count}; {} verified null vector(s), max scaled residual {:.1e} (tol {:.0e}); {} flagged pivot(s) in {backend}{}. \
         Modes (dominant DOFs): {}",
        r.nullity_lower_bound,
        r.max_residual,
        r.options.residual_tol,
        r.flagged.len(),
        if r.truncated { ", search truncated" } else { "" },
        modes
            .iter()
            .take(6)
            .map(|m| format!(
                "[{} | moves {}/{} joints]",
                m.dominant
                    .iter()
                    .take(3)
                    .map(|d| format!("{} {}", d.joint, d.component))
                    .collect::<Vec<_>>()
                    .join(", "),
                m.moving_joints,
                m.total_joints
            ))
            .collect::<Vec<_>>()
            .join(" ")
    );
    let report = StabilityReport {
        method: "PSD-regularized LDLT + verified null vectors (decision 0006)".into(),
        backend: backend.into(),
        pivot_eps: r.options.pivot_eps,
        residual_tol: r.options.residual_tol,
        gap_factor: r.options.gap_factor,
        spectral_gap_ratio: r.spectral_gap_ratio,
        flagged_dofs: r.flagged.iter().take(64).map(|&e| dof_name(s, free_to_global[e])).collect(),
        flagged_count: r.flagged.len(),
        truncated: r.truncated,
        min_unflagged_pivot: r.min_unflagged_pivot,
        found_by_iteration: r.found_by_iteration,
        iterations: r.iterations,
        iteration_converged: r.iteration_converged,
        fixed_min_eigenvalue: r.fixed_min_eigenvalue,
        solve_backward_error: r.solve_backward_error,
        solves: r.solves,
        nullity_lower_bound: r.nullity_lower_bound,
        nullity_upper_bound: r.nullity_upper_bound,
        nullity: r.exact(),
        max_residual: r.max_residual,
        modes,
    };
    (msg, Some(report))
}

const MAX_REPORTED_MODES: usize = 24;
/// A diagonal at or below this share of what the elements give before their end
/// releases is rounding: the releases left that DOF with no stiffness.
const RELEASE_NOISE_REL: f64 = 1e-10;

/// Equations whose stiffness is only rounding. Pivots are judged on the matrix
/// scaled by its own diagonal, where such a DOF looks sound (decision 0025), so
/// its diagonal is measured here against the stiffness before condensation.
fn rounding_only(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    areas: &[AreaData],
    k: &struktal_math::Csc,
) -> Vec<usize> {
    if frames.iter().all(|f| f.cond.is_none()) {
        return Vec::new();
    }
    let mut full = vec![0.0; 6 * s.model.joints.len()];
    for fd in frames {
        let kg = frame3d::to_global(&fd.k_local, &fd.t);
        for (a, &d) in fd.dofs.iter().enumerate() {
            full[d] += kg[a][a].abs();
        }
    }
    for a in areas {
        for (r, &d) in a.dofs.iter().enumerate() {
            full[d] += a.k_global[r][r].abs();
        }
    }
    for (j, joint) in s.model.joints.iter().enumerate() {
        for d in 0..6 {
            full[6 * j + d] += joint.springs[d];
        }
    }
    let mut reference = vec![0.0; map.n];
    for (g, &v) in full.iter().enumerate() {
        for &(e, c) in map.terms(g) {
            reference[e] += c * c * v;
        }
    }
    let diagonal = k.diagonal();
    (0..map.n).filter(|&e| reference[e] > 0.0 && diagonal[e] <= RELEASE_NOISE_REL * reference[e]).collect()
}

/// Orthonormal basis (scaled coordinates, free DOFs) of the six global
/// rigid-body motions about the centroid, used only to describe modes.
fn rigid_body_basis(s: &Snapshot, free_to_global: &[usize], k: &struktal_math::Csc) -> Vec<Vec<f64>> {
    let n = free_to_global.len();
    let sc: Vec<f64> = k.diagonal().iter().map(|&d| if d > 0.0 { 1.0 / d.sqrt() } else { 1.0 }).collect();
    let nj = s.model.joints.len().max(1) as f64;
    let mut c = [0.0; 3];
    for j in 0..s.model.joints.len() {
        let p = s.joint_xyz(j);
        for d in 0..3 {
            c[d] += p[d] / nj;
        }
    }
    let mut basis: Vec<Vec<f64>> = Vec::new();
    for mode in 0..6 {
        let mut y = vec![0.0; n];
        for (e, &g) in free_to_global.iter().enumerate() {
            let (j, comp) = (g / 6, g % 6);
            let p = s.joint_xyz(j);
            let r = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
            let val = if mode < 3 {
                if comp == mode { 1.0 } else { 0.0 }
            } else {
                let mut w = [0.0; 3];
                w[mode - 3] = 1.0;
                if comp < 3 { cross(w, r)[comp] } else { w[comp - 3] }
            };
            y[e] = val / sc[e];
        }
        for _ in 0..2 {
            for b in &basis {
                let d: f64 = y.iter().zip(b).map(|(p, q)| p * q).sum();
                y.iter_mut().zip(b).for_each(|(p, q)| *p -= d * q);
            }
        }
        let nr = y.iter().map(|v| v * v).sum::<f64>().sqrt();
        if nr > 1e-9 {
            y.iter_mut().for_each(|v| *v /= nr);
            basis.push(y);
        }
    }
    basis
}

fn describe_mode(s: &Snapshot, free_to_global: &[usize], v: &NullVector, rigid: &[Vec<f64>]) -> MechanismMode {
    let share = rigid
        .iter()
        .map(|b| b.iter().zip(&v.scaled).map(|(p, q)| p * q).sum::<f64>().powi(2))
        .sum::<f64>()
        .sqrt()
        .min(1.0);
    // Display normalization: largest translation = 1 (rotations if none).
    let max_t =
        free_to_global.iter().zip(&v.original).filter(|(g, _)| *g % 6 < 3).fold(0.0_f64, |m, (_, x)| m.max(x.abs()));
    let max_r =
        free_to_global.iter().zip(&v.original).filter(|(g, _)| *g % 6 >= 3).fold(0.0_f64, |m, (_, x)| m.max(x.abs()));
    let norm = if max_t > 1e-12 * max_r.max(1e-300) { max_t } else { max_r.max(f64::MIN_POSITIVE) };
    let mut idx: Vec<usize> = (0..v.scaled.len()).collect();
    idx.sort_by(|&a, &b| v.scaled[b].abs().total_cmp(&v.scaled[a].abs()).then(a.cmp(&b)));
    // Entries below 1e-8 of a unit scaled vector are numerical zeros.
    const NEGLIGIBLE: f64 = 1e-8;
    let mut moving = std::collections::BTreeSet::new();
    for (e, &g) in free_to_global.iter().enumerate() {
        if v.scaled[e].abs() > NEGLIGIBLE {
            moving.insert(g / 6);
        }
    }
    let dominant = idx
        .into_iter()
        .filter(|&e| v.scaled[e].abs() > NEGLIGIBLE)
        .take(8)
        .map(|e| {
            let g = free_to_global[e];
            ModeEntry {
                joint: s.model.joints[g / 6].name.clone(),
                component: COMPONENTS[g % 6].to_string(),
                value: v.original[e] / norm,
            }
        })
        .collect();
    MechanismMode {
        seed_dof: dof_name(s, free_to_global[v.seed]),
        residual: v.residual,
        rigid_body_share: share,
        moving_joints: moving.len(),
        total_joints: s.model.joints.len(),
        dominant,
    }
}

fn failed_case(name: &str, kind: &str, c: Completion, p: PhysicalStatus, messages: Vec<String>) -> CaseResult {
    CaseResult {
        name: name.to_string(),
        kind: kind.to_string(),
        status: CaseStatus::engine(c, p),
        messages,
        joints: vec![],
        frames: vec![],
        checks: None,
        areas: vec![],
        modal: None,
        envelope: None,
    }
}

fn base_manifest(s: &Snapshot, opts: &Options) -> Manifest {
    Manifest {
        results_schema_version: RESULTS_SCHEMA_VERSION,
        engine: "struktal".into(),
        engine_version: engine_version(),
        git_commit: git_commit(),
        model_schema_version: s.model.schema_version,
        model_sha256: s.hash.clone(),
        input_units: format!("{:?}, {:?}", s.original_units.force, s.original_units.length),
        result_units: "N, m, rad".into(),
        precision: "f64".into(),
        threads: 1,
        backend: format!("{} {}", opts.backend.capabilities().name, opts.backend.capabilities().version),
        equations: 0,
        solver: None,
        timings: Timings::default(),
        stability: None,
        analysis_mesh: vec![],
        messages: vec![],
    }
}

/// The analysis mesh could not be built: every case fails with the reason.
fn mesh_failure(s: &Snapshot, opts: &Options, msg: String) -> RunResult {
    let mut manifest = base_manifest(s, opts);
    manifest.messages.push(msg.clone());
    let cases = s
        .model
        .load_cases
        .iter()
        .map(|c| c.name())
        .chain(s.model.combinations.iter().map(|c| c.name()))
        .map(|name| {
            failed_case(name, "linear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg.clone()])
        })
        .collect();
    RunResult { manifest, cases }
}

pub fn run(s: &Snapshot, opts: &Options) -> RunResult {
    let original = s;
    let expanded = crate::mesh::expand(original);
    let (meshed, mesh) = match expanded {
        Ok(pair) => pair,
        Err(msg) => return mesh_failure(original, opts, msg),
    };
    let s = meshed.as_ref().unwrap_or(original);
    let m = &s.model;
    let nj = m.joints.len();
    let held = crate::constraints::held_joints(s);
    let mut manifest = base_manifest(s, opts);
    manifest.messages.extend(mesh.messages.iter().cloned());
    manifest.analysis_mesh = mesh
        .parents
        .iter()
        .filter(|p| p.pieces.len() > 1)
        .map(|p| MeshedFrame {
            frame: p.name.clone(),
            pieces: p.pieces.iter().map(|&k| m.frames[k].name.clone()).collect(),
            joints: p.pieces[1..].iter().map(|&k| m.frames[k].i.clone()).collect(),
        })
        .collect();

    // Equation numbering: independent DOFs in joint order.
    let map = DofMap::build(s);
    let n = map.n;
    let eq = &map.eq;
    manifest.equations = n;

    let frames: Result<Vec<FrameData>, String> = s
        .frame_refs
        .iter()
        .zip(&m.frames)
        .enumerate()
        .map(|(f, (&(i, j, sec, mat), fr))| {
            let (xi, xj) = s.frame_ends(f);
            let length = frame3d::length(xi, xj);
            let axes = frame3d::local_axes(xi, xj, fr.angle_deg);
            let mt = &m.materials[mat];
            let sc = &m.sections[sec];
            let props = SectionProps {
                e: mt.e,
                g: mt.g.unwrap_or(mt.e / (2.0 * (1.0 + mt.nu))),
                area: sc.area,
                i33: sc.i33,
                i22: sc.i22,
                j: sc.j,
                as2: sc.as2,
                as3: sc.as3,
            };
            let k_local = frame3d::local_stiffness(length, &props);
            let cond = match &fr.releases {
                Some(r) if r.i.iter().chain(&r.j).any(|&x| x) => {
                    let mut released = [false; 12];
                    let mut springs = [0.0; 12];
                    released[..6].copy_from_slice(&r.i);
                    released[6..].copy_from_slice(&r.j);
                    springs[..6].copy_from_slice(&r.i_springs);
                    springs[6..].copy_from_slice(&r.j_springs);
                    Some(
                        Condensation::new(&k_local, released, springs)
                            .map_err(|e| format!("frame {}: {e}", fr.name))?,
                    )
                }
                _ => None,
            };
            // A load-only frame adds no stiffness: only its loads reach the joints.
            let k_node = if fr.load_only { [[0.0; 12]; 12] } else { cond.as_ref().map_or(k_local, |c| c.k_c) };
            let t = frame3d::transformation(&axes);
            let t = fr.offsets.map_or(t, |o| frame3d::offset_transformation(&t, o.i, o.j));
            let mut dofs = [0usize; 12];
            for d in 0..6 {
                dofs[d] = 6 * i + d;
                dofs[6 + d] = 6 * j + d;
            }
            Ok(FrameData { length, axes, k_local, cond, k_node, t, dofs, xi, props, load_only: fr.load_only })
        })
        .collect::<Result<_, String>>();
    let frames: Vec<FrameData> = match frames {
        Ok(f) => f,
        Err(msg) => {
            manifest.messages.push(msg.clone());
            let cases = m
                .load_cases
                .iter()
                .map(|c| c.name())
                .chain(m.combinations.iter().map(|c| c.name()))
                .map(|name| {
                    failed_case(
                        name,
                        "linear_static",
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec![msg.clone()],
                    )
                })
                .collect();
            return RunResult { manifest, cases };
        }
    };

    let t_asm = Instant::now();
    let mut tb = match TripletBuilder::new(n) {
        Ok(t) => t,
        Err(e) => {
            manifest.messages.push(e.to_string());
            return RunResult { manifest, cases: vec![] };
        }
    };
    for fd in &frames {
        let kg = frame3d::to_global(&fd.k_node, &fd.t);
        if map.has_tied_dof(&fd.dofs) {
            let r = map.reduced_element(&fd.dofs, &kg);
            let size = r.eqs.len();
            for (a, &ea) in r.eqs.iter().enumerate() {
                for (b, &eb) in r.eqs.iter().enumerate() {
                    if let Err(e) = tb.add(ea, eb, r.k[a * size + b]) {
                        manifest.messages.push(e.to_string());
                        return RunResult { manifest, cases: vec![] };
                    }
                }
            }
            continue;
        }
        for (row, &da) in kg.iter().zip(&fd.dofs) {
            for &(ea, ca) in map.terms(da) {
                for (&kab, &db) in row.iter().zip(&fd.dofs) {
                    for &(eb, cb) in map.terms(db) {
                        if let Err(e) = tb.add(ea, eb, ca * cb * kab) {
                            manifest.messages.push(e.to_string());
                            return RunResult { manifest, cases: vec![] };
                        }
                    }
                }
            }
        }
    }
    let area_data = areas::build(s);
    for a in &area_data {
        // Through the same elimination as frames, including the noise filter
        // when the element's corners are tied.
        if map.has_tied_dof(&a.dofs) {
            let r = map.reduced_element(&a.dofs, &a.k_global);
            let size = r.eqs.len();
            for (i, &ea) in r.eqs.iter().enumerate() {
                for (q, &eb) in r.eqs.iter().enumerate() {
                    if let Err(e) = tb.add(ea, eb, r.k[i * size + q]) {
                        manifest.messages.push(e.to_string());
                        return RunResult { manifest, cases: vec![] };
                    }
                }
            }
            continue;
        }
        for (row, &da) in a.k_global.iter().zip(&a.dofs) {
            for &(ea, ca) in map.terms(da) {
                for (&kab, &db) in row.iter().zip(&a.dofs) {
                    for &(eb, cb) in map.terms(db) {
                        if let Err(e) = tb.add(ea, eb, ca * cb * kab) {
                            manifest.messages.push(e.to_string());
                            return RunResult { manifest, cases: vec![] };
                        }
                    }
                }
            }
        }
    }
    for (j, joint) in m.joints.iter().enumerate() {
        for (d, &kd) in joint.springs.iter().enumerate() {
            if kd == 0.0 {
                continue;
            }
            for &(ea, ca) in map.terms(6 * j + d) {
                for &(eb, cb) in map.terms(6 * j + d) {
                    if let Err(e) = tb.add(ea, eb, ca * cb * kd) {
                        manifest.messages.push(e.to_string());
                        return RunResult { manifest, cases: vec![] };
                    }
                }
            }
        }
    }
    let k = tb.to_csc();
    manifest.timings.assembly_s = t_asm.elapsed().as_secs_f64();

    let bare = rounding_only(s, &map, &frames, &area_data, &k);
    if !bare.is_empty() {
        let mut free_to_global = vec![0; n];
        for (g, &e) in eq.iter().enumerate() {
            if e != usize::MAX {
                free_to_global[e] = g;
            }
        }
        let names: Vec<String> = bare.iter().take(6).map(|&e| dof_name(s, free_to_global[e])).collect();
        let msg = format!(
            "mechanism: {} DOF(s) keep only rounding stiffness, at most {RELEASE_NOISE_REL:e} of what their \
             elements give before the end releases: {}{}",
            bare.len(),
            names.join(", "),
            if bare.len() > names.len() { ", ..." } else { "" }
        );
        manifest.messages.push(msg.clone());
        let cases = m
            .load_cases
            .iter()
            .map(|c| {
                failed_case(c.name(), "linear_static", Completion::Error, PhysicalStatus::Mechanism, vec![msg.clone()])
            })
            .chain(m.combinations.iter().map(|c| {
                failed_case(
                    c.name(),
                    "combination_linear_add",
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["depends on a case that did not complete".into()],
                )
            }))
            .collect();
        return RunResult { manifest, cases };
    }

    let factor = if n == 0 {
        None
    } else {
        let t_fact = Instant::now();
        let fres = struktal_math::factorize(opts.backend, &k, MatrixClass::Spd, opts.memory_budget);
        manifest.timings.factorization_s = t_fact.elapsed().as_secs_f64();
        match fres {
            Ok(f) => {
                manifest.solver = serde_json::to_value(f.diagnostics()).ok();
                Some(f)
            }
            Err(err) => {
                manifest.solver = serde_json::to_value(&err).ok();

                let free_to_global: Vec<usize> = {
                    let mut v = vec![0; n];
                    for (g, &e) in eq.iter().enumerate() {
                        if e != usize::MAX {
                            v[e] = g;
                        }
                    }
                    v
                };
                let (phys, msgs) = match &err {
                    // The assembled K is positive semidefinite by construction
                    // (sum of frame matrices with validated E, G, A, I, J > 0),
                    // so zero and negative pivots both mean (numerical)
                    // singularity, never negative stiffness. Pivot counts
                    // without a rank-revealing method are not a nullity.
                    SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => {
                        let (msg, report) = mechanism_report(s, &k, &free_to_global, opts);
                        manifest.stability = report;
                        (PhysicalStatus::Mechanism, vec![msg])
                    }
                    other => (PhysicalStatus::Indeterminate, vec![other.to_string()]),
                };
                let cases = m
                    .load_cases
                    .iter()
                    .map(|c| failed_case(c.name(), "linear_static", Completion::Error, phys, msgs.clone()))
                    .chain(m.combinations.iter().map(|c| {
                        failed_case(
                            c.name(),
                            "combination_linear_add",
                            Completion::Error,
                            PhysicalStatus::Indeterminate,
                            vec!["depends on a case that did not complete".into()],
                        )
                    }))
                    .collect();
                return RunResult { manifest, cases };
            }
        }
    };

    // Joints with a reaction: a restraint or a grounded spring.
    let restrained_joint: Vec<bool> =
        (0..nj).map(|j| held[j].iter().any(|&r| r) || m.joints[j].springs.iter().any(|&k| k > 0.0)).collect();
    let mut by_name: HashMap<String, CaseResult> = HashMap::new();
    let mut out = Vec::new();
    // Largest extent of the joints along a global axis, for the equilibrium scale.
    let model_size = (0..3)
        .map(|k| {
            let coords = (0..nj).map(|j| s.joint_xyz(j)[k]);
            coords.clone().fold(f64::MIN, f64::max) - coords.fold(f64::MAX, f64::min)
        })
        .fold(0.0, f64::max)
        .max(1.0);

    // What a displacement field gives: joint results with reactions, frame and
    // area results. Used by static cases and, mode by mode, by spectra.
    let respond = |cl: &CaseLoads, u: &[f64]| -> Response {
        // Internal nodal forces from element end forces.
        let mut internal = vec![0.0; 6 * nj];
        let mut piece_ends = Vec::with_capacity(frames.len());
        for (f, fd) in frames.iter().enumerate() {
            let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
            let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
            let ul = frame3d::mat_vec(&fd.t, &ue);
            // Forces on joints: condensed stiffness and loads.
            let fnode = fd.cond.as_ref().map_or(feq, |c| c.condense_loads(&feq));
            let ku = frame3d::mat_vec(&fd.k_node, &ul);
            let nodal: [f64; 12] = std::array::from_fn(|k| ku[k] - fnode[k]);
            let fg = frame3d::mat_t_vec(&fd.t, &nodal);
            // Forces on the element ends, from the element-end displacements.
            let fl = match &fd.cond {
                None => nodal,
                Some(c) => {
                    let w = c.end_displacements(&ul, &feq);
                    let kw = frame3d::mat_vec(&fd.k_local, &w);
                    std::array::from_fn(|k| kw[k] - feq[k])
                }
            };
            for (kk, &d) in fd.dofs.iter().enumerate() {
                internal[d] += fg[kk];
            }
            piece_ends.push(fl);
        }
        let mut area_results = Vec::with_capacity(area_data.len());
        for (k, a) in area_data.iter().enumerate() {
            let ue: [f64; 24] = a.dofs.map(|d| u[d]);
            for (row, &d) in a.k_global.iter().zip(&a.dofs) {
                internal[d] += row.iter().zip(&ue).map(|(q, v)| q * v).sum::<f64>();
            }
            for (&d, f) in a.dofs.iter().zip(&cl.area_nodal[k]) {
                internal[d] -= f;
            }
            area_results.push(a.result(&m.areas[k].name, &ue));
        }

        // Results per frame of the model: its end I and J pieces give the end
        // forces, and each station comes from the piece that holds it.
        let frame_results: Vec<FrameResult> = mesh
            .parents
            .iter()
            .map(|p| {
                let first: &[f64; 12] = &piece_ends[p.pieces[0]];
                let last: &[f64; 12] = &piece_ends[p.pieces[p.pieces.len() - 1]];
                let end_forces_local = std::array::from_fn(|k| if k < 6 { first[k] } else { last[k] });
                // A load-only frame has no internal actions of its own: only its
                // end forces, what it delivers to the joints, are reported.
                let ns = if frames[p.pieces[0]].load_only { 0 } else { opts.stations.max(2) };
                let stations = (0..ns)
                    .map(|i| {
                        let rel = i as f64 / (ns - 1) as f64;
                        let x = rel * p.length;
                        let (piece, local) = p.locate(x);
                        Station {
                            x,
                            rel,
                            actions: frame3d::station_actions(&piece_ends[piece], &cl.span[piece], local),
                        }
                    })
                    .collect();
                FrameResult { frame: p.name.clone(), length: p.length, end_forces_local, stations }
            })
            .collect();

        let mut reaction_res = [0.0; 6];
        // Work of the reactions on the imposed displacements.
        let mut reaction_work = 0.0;
        // Largest single reaction: the scale of the equilibrium check when the
        // reactions balance each other, as under support movements alone.
        let mut gross = [0.0_f64; 2];
        // A reaction of an axisymmetric joint is generalized as well, so it
        // stays out of the resultant and out of the scale of the check
        // (decision 0034); the per-joint vector still reports it.
        let axisym = areas::axisym_joints(&area_data);
        let joints: Vec<JointResult> = (0..nj)
            .map(|j| {
                let reaction = restrained_joint[j].then(|| {
                    let mut r = [0.0; 6];
                    for (d, rd) in r.iter_mut().enumerate() {
                        let g = 6 * j + d;
                        *rd = if held[j][d] {
                            internal[g] - cl.joint_loads[g]
                        } else {
                            m.joints[j].springs[d] * (cl.imposed[g] - u[g])
                        };
                        reaction_work += *rd * cl.imposed[g];
                    }
                    if !axisym.contains(&j) {
                        add_resultant(&mut reaction_res, s.joint_xyz(j), [r[0], r[1], r[2]]);
                        let arm = cross(s.joint_xyz(j), [r[0], r[1], r[2]]);
                        for k in 0..3 {
                            reaction_res[3 + k] += r[3 + k];
                            gross[0] = gross[0].max(r[k].abs());
                            gross[1] = gross[1].max(r[3 + k].abs()).max(arm[k].abs());
                        }
                    }
                    r
                });
                let mut disp = [0.0; 6];
                disp.copy_from_slice(&u[6 * j..6 * j + 6]);
                JointResult {
                    joint: m.joints[j].name.clone(),
                    displacement: disp,
                    reaction,
                    generated: j >= mesh.user_joints,
                }
            })
            .collect();
        Response { joints, frames: frame_results, areas: area_results, reaction_res, gross, reaction_work }
    };

    let dynamic = m.load_cases.iter().any(|c| !matches!(c, LoadCase::LinearStatic { .. }));
    let seismic = m.load_patterns.iter().any(|p| p.auto_seismic.is_some());
    let no_auto = HashMap::new();
    let lumped = (dynamic || seismic).then(|| {
        // Validation keeps automatic patterns out of the mass source.
        let forces = m.mass_source.as_ref().filter(|x| !x.patterns.is_empty()).map(|x| {
            let pats: Vec<(usize, f64)> = x.patterns.iter().map(|p| (s.pattern_index[&p.pattern], p.scale)).collect();
            build_case_loads(s, &frames, &area_data, &pats, &no_auto).f_full
        });
        dynamics::lumped_mass(s, &frames, &area_data, forces.as_deref())
    });
    let mass = dynamic.then(|| dynamics::assemble_mass(&map, lumped.as_ref().expect("computed when dynamic")));
    let auto: HashMap<usize, Result<(Vec<f64>, String), String>> = m
        .load_patterns
        .iter()
        .enumerate()
        .filter_map(|(p, lp)| {
            let a = lp.auto_seismic?;
            let lumped = lumped.as_ref().expect("computed with automatic patterns");
            Some((p, dynamics::auto_seismic_forces(s, lumped, &a)))
        })
        .collect();
    let auto_forces: HashMap<usize, Vec<f64>> =
        auto.iter().filter_map(|(&p, r)| r.as_ref().ok().map(|(f, _)| (p, f.clone()))).collect();
    let no_loads = build_case_loads(s, &frames, &area_data, &[], &no_auto);
    let mut modal_cache: HashMap<&str, dynamics::Solved> = HashMap::new();

    for case in &m.load_cases {
        let (name, loads) = match case {
            LoadCase::LinearStatic { name, loads } => (name, loads),
            LoadCase::Modal { name, modes } => {
                let cr = dynamics::modal_case(name, *modes as usize, s, &map, &k, factor.as_ref(), mass.as_ref());
                if let Ok(solved) = &cr.1 {
                    modal_cache.insert(name, solved.clone());
                }
                out.push(cr.0);
                continue;
            }
            LoadCase::ResponseSpectrum { name, modal_case, function, direction, scale, combination, damping } => {
                let f = m.response_spectra.iter().find(|f| f.name == *function).expect("validated function");
                let cr = match modal_cache.get(modal_case.as_str()) {
                    None => failed_case(
                        name,
                        "response_spectrum",
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec![format!("modal case '{modal_case}' has no result, or comes later in load_cases")],
                    ),
                    Some(solved) => {
                        let set = dynamics::SpectrumSet {
                            f,
                            axis: direction.index(),
                            scale: *scale,
                            combination: *combination,
                            damping: *damping,
                        };
                        let (per_mode, used, cover) =
                            dynamics::modal_responses(solved, &set, &map, |u| respond(&no_loads, u));
                        dynamics::combine_response(name, &per_mode, &used, cover, &set)
                    }
                };
                out.push(cr);
                continue;
            }
        };
        let pats: Vec<(usize, f64)> = loads.iter().map(|sp| (s.pattern_index[&sp.pattern], sp.scale)).collect();
        let mut messages = Vec::new();
        let mut refused = Vec::new();
        for (p, _) in pats.iter().filter(|(_, sc)| *sc != 0.0) {
            match auto.get(p) {
                Some(Ok((_, note))) => messages.push(format!("{}: {note}", m.load_patterns[*p].name)),
                Some(Err(why)) => refused.push(format!("{}: {why}", m.load_patterns[*p].name)),
                None => {}
            }
        }
        if !refused.is_empty() {
            out.push(failed_case(name, "linear_static", Completion::Error, PhysicalStatus::Indeterminate, refused));
            continue;
        }
        let cl = build_case_loads(s, &frames, &area_data, &pats, &auto_forces);
        let rhs = map.reduce(&effective_loads(s, &frames, &area_data, &cl, &held));
        let t_solve = Instant::now();
        let x = factor.as_ref().map(|f| f.solve(&rhs)).unwrap_or_default();
        manifest.timings.solve_s += t_solve.elapsed().as_secs_f64();
        let residual = if n == 0 { 0.0 } else { relative_residual(&k, &x, &rhs) };
        let mut u = map.expand(&x);
        for j in 0..nj {
            for d in 0..6 {
                if !held[j][d] {
                    continue;
                }
                u[6 * j + d] = cl.imposed[6 * j + d];
            }
        }
        let Response { joints, frames: frame_results, areas: area_results, reaction_res, gross, reaction_work } =
            respond(&cl, &u);

        let fmag = cl.resultant[..3].iter().chain(&reaction_res[..3]).fold(gross[0], |a, v| a.max(v.abs()));
        let mmag = cl.resultant[3..].iter().chain(&reaction_res[3..]).fold(gross[1], |a, v| a.max(v.abs()));
        // Forces and moments set each other's scale through the model size: under
        // moments alone, every force is rounding noise and must not be its own scale.
        let (fmag, mmag) = (fmag.max(mmag / model_size), mmag.max(fmag * model_size));
        let ferr = (0..3).map(|k| (cl.resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
        let merr = (3..6).map(|k| (cl.resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
        let checks = Checks {
            residual_relative: residual,
            applied_resultant: cl.resultant,
            reaction_resultant: reaction_res,
            equilibrium_force_error: if fmag > 0.0 { ferr / fmag } else { ferr },
            equilibrium_moment_error: if mmag > 0.0 { merr / mmag } else { merr },
            external_work: 0.5 * (u.iter().zip(&cl.f_full).map(|(a, b)| a * b).sum::<f64>() + reaction_work),
        };
        let unbalanced = !restrained_joint.iter().any(|&r| r) && n > 0;
        if unbalanced {
            messages.push("no restrained joints".into());
        }
        let cr = CaseResult {
            name: name.clone(),
            kind: "linear_static".into(),
            status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
            messages,
            joints,
            frames: frame_results,
            checks: Some(checks),
            areas: area_results,
            modal: None,
            envelope: None,
        };
        by_name.insert(name.clone(), cr.clone());
        out.push(cr);
    }

    // Combinations in dependency order (validated acyclic).
    let mut pending: Vec<&Combination> = m.combinations.iter().collect();
    while !pending.is_empty() {
        let before = pending.len();
        pending.retain(|c| {
            let cases = c.terms();
            if !cases.iter().all(|t| by_name.contains_key(&t.case)) {
                return true;
            }
            let terms = cases.iter().map(|t| (&by_name[&t.case], t.scale)).collect();
            let cr = match c {
                Combination::LinearAdd { name, .. } => combine(name, terms),
                Combination::Envelope { name, .. } => envelope(name, terms),
            };
            by_name.insert(c.name().to_string(), cr.clone());
            out.push(cr);
            false
        });
        if pending.len() == before {
            for c in pending.drain(..) {
                out.push(failed_case(
                    c.name(),
                    "combination_linear_add",
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["unresolved dependency".into()],
                ));
            }
        }
    }
    RunResult { manifest, cases: out }
}

fn combine(name: &str, terms: Vec<(&CaseResult, f64)>) -> CaseResult {
    if terms.iter().any(|(c, _)| c.status.completion() != Completion::Complete) {
        return failed_case(
            name,
            "combination_linear_add",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["a referenced case is not complete".into()],
        );
    }
    let Some((first, _)) = terms.first() else {
        return failed_case(
            name,
            "combination_linear_add",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["empty combination".into()],
        );
    };
    let mut joints = first.joints.clone();
    let mut frames = first.frames.clone();
    let mut areas = first.areas.clone();
    for a in &mut areas {
        a.center = [0.0; 8];
        a.corners.fill([0.0; 8]);
    }
    for j in &mut joints {
        j.displacement = [0.0; 6];
        j.reaction = j.reaction.map(|_| [0.0; 6]);
    }
    for f in &mut frames {
        f.end_forces_local = [0.0; 12];
        for st in &mut f.stations {
            st.actions = [0.0; 6];
        }
    }
    for (c, sc) in &terms {
        for (a, b) in joints.iter_mut().zip(&c.joints) {
            for d in 0..6 {
                a.displacement[d] += sc * b.displacement[d];
            }
            if let (Some(ra), Some(rb)) = (a.reaction.as_mut(), b.reaction) {
                for d in 0..6 {
                    ra[d] += sc * rb[d];
                }
            }
        }
        for (a, b) in frames.iter_mut().zip(&c.frames) {
            for d in 0..12 {
                a.end_forces_local[d] += sc * b.end_forces_local[d];
            }
            for (sa, sb) in a.stations.iter_mut().zip(&b.stations) {
                for d in 0..6 {
                    sa.actions[d] += sc * sb.actions[d];
                }
            }
        }
        for (a, b) in areas.iter_mut().zip(&c.areas) {
            for d in 0..8 {
                a.center[d] += sc * b.center[d];
                for corner in 0..a.corners.len() {
                    a.corners[corner][d] += sc * b.corners[corner][d];
                }
            }
        }
    }
    CaseResult {
        name: name.to_string(),
        kind: "combination_linear_add".into(),
        status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
        messages: vec![format!(
            "terms: {}",
            terms.iter().map(|(c, s)| format!("{s} x {}", c.name)).collect::<Vec<_>>().join(" + ")
        )],
        joints,
        frames,
        checks: None,
        areas,
        modal: None,
        envelope: None,
    }
}

/// Extremes of one vector per component across the terms, each scaled.
fn bounds<'a>(values: impl Iterator<Item = (&'a str, f64, [f64; 6])>) -> Bounds {
    let mut b = Bounds {
        max: [f64::NEG_INFINITY; 6],
        max_case: Default::default(),
        min: [f64::INFINITY; 6],
        min_case: Default::default(),
    };
    for (case, scale, v) in values {
        for (d, component) in v.into_iter().enumerate() {
            let x = scale * component;
            // Strict: in a tie the earlier term stays as the governing one.
            if x > b.max[d] {
                b.max[d] = x;
                b.max_case[d] = case.to_string();
            }
            if x < b.min[d] {
                b.min[d] = x;
                b.min_case[d] = case.to_string();
            }
        }
    }
    b
}

fn envelope(name: &str, terms: Vec<(&CaseResult, f64)>) -> CaseResult {
    const KIND: &str = "combination_envelope";
    if terms.iter().any(|(c, _)| c.status.completion() != Completion::Complete) {
        let why = vec!["a referenced case is not complete".to_string()];
        return failed_case(name, KIND, Completion::Error, PhysicalStatus::Indeterminate, why);
    }
    let Some((first, _)) = terms.first() else {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["empty combination".into()],
        );
    };
    let joints = first
        .joints
        .iter()
        .enumerate()
        .map(|(j, joint)| JointBounds {
            joint: joint.joint.clone(),
            displacement: bounds(terms.iter().map(|(c, s)| (c.name.as_str(), *s, c.joints[j].displacement))),
            reaction: joint.reaction.map(|_| {
                bounds(terms.iter().map(|(c, s)| (c.name.as_str(), *s, c.joints[j].reaction.unwrap_or([0.0; 6]))))
            }),
            generated: joint.generated,
        })
        .collect();
    let frames = first
        .frames
        .iter()
        .enumerate()
        .map(|(f, frame)| FrameBounds {
            frame: frame.frame.clone(),
            stations: frame
                .stations
                .iter()
                .enumerate()
                .map(|(k, st)| StationBounds {
                    x: st.x,
                    rel: st.rel,
                    actions: bounds(terms.iter().map(|(c, s)| (c.name.as_str(), *s, c.frames[f].stations[k].actions))),
                })
                .collect(),
        })
        .collect();
    CaseResult {
        name: name.to_string(),
        kind: KIND.into(),
        status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
        messages: std::iter::once(format!(
            "envelope of: {}",
            terms.iter().map(|(c, s)| format!("{s} x {}", c.name)).collect::<Vec<_>>().join(", ")
        ))
        .chain((!first.areas.is_empty()).then(|| "area forces are not enveloped yet".to_string()))
        .collect(),
        joints: vec![],
        frames: vec![],
        checks: None,
        areas: vec![],
        modal: None,
        envelope: Some(Envelope { joints, frames }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use struktal_core::{model_from_json, validate};

    /// A 2 x 1 plane strip, restrained so that the uniaxial stress state is
    /// exact: u = (p / E) x and v = -(nu p / E) y, with p = 1e6 Pa on the edge
    /// x = 2 as the consistent nodal forces of a uniform traction (decision
    /// 0033).
    fn strip() -> Snapshot {
        let text = serde_json::json!({
            "schema_version": 11,
            "title": "plane strip",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "area_sections": [{"name": "P", "material": "S", "thickness": 0.1, "behavior": "Plane"}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, false, false, false, false]},
                {"name": "B", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [false, true, false, false, false, false]},
                {"name": "C", "x": 2.0, "y": 1.0, "z": 0.0},
                {"name": "D", "x": 0.0, "y": 1.0, "z": 0.0, "restraint": [true, false, false, false, false, false]}
            ],
            "areas": [{"name": "Q", "section": "P", "joints": ["A", "B", "C", "D"]}],
            "area_loads": [],
            "load_patterns": [{"name": "T"}],
            "joint_loads": [
                {"pattern": "T", "joint": "B", "values": [50000.0, 0, 0, 0, 0, 0]},
                {"pattern": "T", "joint": "C", "values": [50000.0, 0, 0, 0, 0, 0]}
            ],
            "frame_loads": [],
            "load_cases": [{"type": "LinearStatic", "name": "T", "loads": [{"pattern": "T", "scale": 1.0}]}],
            "combinations": []
        })
        .to_string();
        validate(&model_from_json(&text).expect("parse")).expect("valid")
    }

    #[test]
    fn a_plane_area_is_solved_with_two_dof_per_node() {
        let s = strip();
        // Four joints x two in-plane DOF, minus the four the analysis holds.
        assert_eq!(DofMap::build(&s).n, 4, "the four out-of-plane DOF are not equations");

        let out = run(&s, &Options::default());
        let c = out.cases.first().expect("one case");
        assert_eq!(c.status.completion(), Completion::Complete, "{:?}", c.messages);

        let at = |name: &str| c.joints.iter().find(|j| j.joint == name).expect("joint");
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs() + 1e-18;
        let e = 5e-6; // p / E
        assert!(close(at("B").displacement[0], 2.0 * e), "{:?}", at("B").displacement);
        // u = (p / E) x has no y in it: the lateral contraction is in v alone.
        assert!(close(at("C").displacement[0], 2.0 * e), "{:?}", at("C").displacement);
        assert!(close(at("C").displacement[1], -0.3 * e), "{:?}", at("C").displacement);
        assert!(close(at("D").displacement[1], -0.3 * e), "{:?}", at("D").displacement);
        // The held components stay at zero: the element has nothing there.
        for j in &c.joints {
            assert_eq!(&j.displacement[2..], &[0.0; 4], "{}", j.joint);
        }

        // Section forces per unit length, as the shell reports them: F11 = p t,
        // F22 = F12 = 0, and no plate.
        let a = c.areas.first().expect("area result");
        assert!(close(a.center[0], 1e5), "{:?}", a.center);
        assert!(a.center[1].abs() <= 1e-6 && a.center[2].abs() <= 1e-6, "{:?}", a.center);
        assert_eq!(&a.center[3..], &[0.0; 5]);

        // The reactions balance the 1e5 N applied, and the solve is clean.
        let rx: f64 = c.joints.iter().filter_map(|j| j.reaction).map(|r| r[0]).sum();
        assert!((rx + 1e5).abs() <= 1e-3, "{rx}");
        let checks = c.checks.as_ref().expect("checks");
        assert!(checks.equilibrium_force_error < 1e-12, "{checks:?}");
        assert!(checks.residual_relative < 1e-12, "{checks:?}");
    }

    /// The single case of an axisymmetric model, with the analysis completed:
    /// the tests below read the case itself.
    fn ring_case(s: &Snapshot) -> CaseResult {
        let out = run(s, &Options::default());
        let case = out.cases.into_iter().next().expect("one case");
        assert_eq!(case.status.completion(), Completion::Complete, "{:?}", case.messages);
        case
    }

    /// An axisymmetric ring between r = 0.5 m and r = 1 m, one metre tall, in
    /// the plane x = 0: joint y is the radius of the revolution (decision
    /// 0034). Every joint is held in z, so `w = 0` and the field `u = C r`
    /// with `C = p (1 + nu)(1 - 2 nu) / E` gives `εr = εθ = C`, `εz = 0` and
    /// the state `σr = σθ = p`, `σz = 2 ν p`. It is bilinear in (r, z), so the
    /// element holds it exactly, and `p` is applied as the consistent nodal
    /// forces of the traction `σ · n` of the inner face (r = 0.5) and the
    /// outer one (r = 1): the top and bottom faces only carry axial traction,
    /// which the held z degrees of freedom take as reactions.
    fn ring(e: f64) -> Snapshot {
        let inner = -1e6 * std::f64::consts::FRAC_PI_2;
        let outer = 1e6 * std::f64::consts::PI;
        let text = serde_json::json!({
            "schema_version": 12,
            "title": "axisymmetric ring",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "area_sections": [{"name": "R", "material": "S", "thickness": 0.1, "behavior": "Axisymmetric"}],
            "joints": [
                {"name": "A0", "x": 0.0, "y": 0.5, "z": 0.0, "restraint": [false, false, true, false, false, false]},
                {"name": "A1", "x": 0.0, "y": 1.0, "z": 0.0, "restraint": [false, false, true, false, false, false]},
                {"name": "A2", "x": 0.0, "y": 1.0, "z": 1.0, "restraint": [false, false, true, false, false, false]},
                {"name": "A3", "x": 0.0, "y": 0.5, "z": 1.0, "restraint": [false, false, true, false, false, false]}
            ],
            "areas": [{"name": "Q", "section": "R", "joints": ["A0", "A1", "A2", "A3"]}],
            "area_loads": [],
            "load_patterns": [{"name": "T"}],
            "joint_loads": [
                {"pattern": "T", "joint": "A0", "values": [0.0, inner, 0.0, 0.0, 0.0, 0.0]},
                {"pattern": "T", "joint": "A3", "values": [0.0, inner, 0.0, 0.0, 0.0, 0.0]},
                {"pattern": "T", "joint": "A1", "values": [0.0, outer, 0.0, 0.0, 0.0, 0.0]},
                {"pattern": "T", "joint": "A2", "values": [0.0, outer, 0.0, 0.0, 0.0, 0.0]}
            ],
            "frame_loads": [],
            "load_cases": [{"type": "LinearStatic", "name": "T", "loads": [{"pattern": "T", "scale": 1.0}]}],
            "combinations": []
        })
        .to_string();
        validate(&model_from_json(&text).expect("parse")).expect("valid")
    }

    #[test]
    fn an_axisymmetric_ring_in_uniform_radial_stress_is_exact() {
        let p = 1e6;
        let nu = 0.3;
        let e = 2e11;
        let s = ring(e);
        // Four joints x two degrees of freedom, radial and axial, minus the
        // four the model holds in z.
        assert_eq!(DofMap::build(&s).n, 4, "every joint of the ring is held in z");

        let case = ring_case(&s);
        let at = |name: &str| case.joints.iter().find(|j| j.joint == name).expect("joint");
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1e-18);
        let strain = p * (1.0 + nu) * (1.0 - 2.0 * nu) / e;
        assert!(close(at("A0").displacement[1], 0.5 * strain), "{:?}", at("A0").displacement);
        assert!(close(at("A3").displacement[1], 0.5 * strain), "{:?}", at("A3").displacement);
        assert!(close(at("A1").displacement[1], strain), "{:?}", at("A1").displacement);
        assert!(close(at("A2").displacement[1], strain), "{:?}", at("A2").displacement);
        for j in &case.joints {
            assert_eq!(j.displacement[0], 0.0, "{}: the tangential dof is held", j.joint);
            assert_eq!(&j.displacement[2..], &[0.0; 4], "{}", j.joint);
        }

        // The state is uniform, so the centre of the section carries it.
        let a = case.areas.first().expect("area result");
        assert!(close(a.center[0], p), "{:?}", a.center);
        assert!(close(a.center[1], 2.0 * nu * p), "{:?}", a.center);
        assert!(a.center[2].abs() <= 1e-6 * p, "no shear in a radial state: {:?}", a.center);
        assert!(close(a.center[3], p), "{:?}", a.center);
        assert_eq!(&a.center[4..], &[0.0; 4], "an axisymmetric area has no plate");

        // The solve is exact to round-off, and the generalized radial forces
        // keep out of the resultants the check compares (decision 0034).
        let checks = case.checks.as_ref().expect("checks");
        assert!(checks.residual_relative < 1e-12, "{checks:?}");
        assert!(checks.equilibrium_force_error < 1e-12, "{checks:?}");
        assert!(checks.equilibrium_moment_error < 1e-12, "{checks:?}");
        assert_eq!(checks.applied_resultant, [0.0; 6], "{:?}", checks.applied_resultant);
        assert_eq!(checks.reaction_resultant, [0.0; 6], "{:?}", checks.reaction_resultant);

        // The held z degree of freedom is not generalized: ∮ Nᵢ σz dA over
        // each face, the base pulled down and the top pulled up, cancelling.
        let pi = std::f64::consts::PI;
        assert!(close(at("A0").reaction.expect("restrained")[2], -2e5 * pi), "{:?}", at("A0").reaction);
        assert!(close(at("A1").reaction.expect("restrained")[2], -2.5e5 * pi), "{:?}", at("A1").reaction);
        assert!(close(at("A2").reaction.expect("restrained")[2], 2.5e5 * pi), "{:?}", at("A2").reaction);
        assert!(close(at("A3").reaction.expect("restrained")[2], 2e5 * pi), "{:?}", at("A3").reaction);
        let axial: f64 = case.joints.iter().filter_map(|j| j.reaction).map(|r| r[2]).sum();
        assert!(axial.abs() <= 1e-6, "the two faces pull against each other: {axial}");

        // Half the modulus: twice the displacement, the same stresses.
        let s = ring(1e11);
        let case = ring_case(&s);
        let at = |name: &str| case.joints.iter().find(|j| j.joint == name).expect("joint");
        let soft = p * (1.0 + nu) * (1.0 - 2.0 * nu) / 1e11;
        assert!(close(soft, 2.0 * strain), "{soft} vs {}", 2.0 * strain);
        assert!(close(at("A0").displacement[1], 0.5 * soft), "{:?}", at("A0").displacement);
        assert!(close(at("A1").displacement[1], soft), "{:?}", at("A1").displacement);
        let a = case.areas.first().expect("area result");
        assert!(close(a.center[0], p), "{:?}", a.center);
        assert!(close(a.center[1], 2.0 * nu * p), "{:?}", a.center);
        assert!(close(a.center[3], p), "{:?}", a.center);
    }

    /// The same ring weighing γ = 1000 N/m³ over the section, which for an
    /// axisymmetric area is the whole revolution of 0.75 π m³ (decision 0034),
    /// with its base held in z and its top free.
    fn heavy_ring() -> Snapshot {
        let text = serde_json::json!({
            "schema_version": 12,
            "title": "axisymmetric ring under its weight",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3, "unit_weight": 1000.0}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "area_sections": [{"name": "R", "material": "S", "thickness": 0.1, "behavior": "Axisymmetric"}],
            "joints": [
                {"name": "A0", "x": 0.0, "y": 0.5, "z": 0.0, "restraint": [false, false, true, false, false, false]},
                {"name": "A1", "x": 0.0, "y": 1.0, "z": 0.0, "restraint": [false, false, true, false, false, false]},
                {"name": "A2", "x": 0.0, "y": 1.0, "z": 1.0},
                {"name": "A3", "x": 0.0, "y": 0.5, "z": 1.0}
            ],
            "areas": [{"name": "Q", "section": "R", "joints": ["A0", "A1", "A2", "A3"]}],
            "area_loads": [],
            "load_patterns": [{"name": "W", "self_weight_multiplier": 1.0}],
            "joint_loads": [],
            "frame_loads": [],
            "load_cases": [{"type": "LinearStatic", "name": "W", "loads": [{"pattern": "W", "scale": 1.0}]}],
            "combinations": []
        })
        .to_string();
        validate(&model_from_json(&text).expect("parse")).expect("valid")
    }

    #[test]
    fn the_weight_of_an_axisymmetric_ring_is_carried_by_its_base() {
        let s = heavy_ring();
        // Four joints x two degrees of freedom, minus the two z the model holds.
        assert_eq!(DofMap::build(&s).n, 6, "the base of the ring is held in z");

        let case = ring_case(&s);
        let at = |name: &str| case.joints.iter().find(|j| j.joint == name).expect("joint");
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs();

        // 1000 N/m³ x 0.75 π m³. An axial translation is a rigid mode, so the
        // axial internal forces add up to zero over the four joints and the
        // base carries all of the weight: 750 π = 2356.194490192345 N.
        let want = 750.0 * std::f64::consts::PI;
        let base: f64 = case.joints.iter().filter_map(|j| j.reaction).map(|r| r[2]).sum();
        assert!(close(base, want), "{base} vs {want}");
        // Only the joints the model holds in z take it: the top is free there.
        assert_eq!(at("A2").reaction.expect("reported")[2], 0.0, "the top is free in z");
        assert_eq!(at("A3").reaction.expect("reported")[2], 0.0, "the top is free in z");
        assert!(at("A2").displacement[2] < 0.0, "the weight pulls the top down: {:?}", at("A2").displacement);
        assert!(at("A3").displacement[2] < 0.0, "the weight pulls the top down: {:?}", at("A3").displacement);

        // The weight of an axisymmetric area is a generalized load too: it
        // stays out of the resultants the check compares (decision 0034).
        let checks = case.checks.as_ref().expect("checks");
        assert_eq!(checks.applied_resultant, [0.0; 6], "{:?}", checks.applied_resultant);
        assert_eq!(checks.reaction_resultant, [0.0; 6], "{:?}", checks.reaction_resultant);
        assert!(checks.equilibrium_force_error < 1e-12, "{checks:?}");
        assert!(checks.equilibrium_moment_error < 1e-12, "{checks:?}");
        assert!(checks.residual_relative < 1e-12, "{checks:?}");
    }

    /// The same ring spun at ω = 1 rad/s between r = 1 m and r = 2 m, with
    /// both degrees of freedom held on every joint: nothing moves, so the
    /// reactions are the whole centrifugal load, `ρ ω² ∫ Nᵢ 2π r² dA`
    /// (decision 0034).
    fn spun_ring() -> Snapshot {
        let text = serde_json::json!({
            "schema_version": 12,
            "title": "spun axisymmetric ring",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3, "unit_weight": 0.0, "mass_density": 1.0}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "area_sections": [{"name": "R", "material": "S", "thickness": 0.1, "behavior": "Axisymmetric"}],
            "joints": [
                {"name": "A0", "x": 0.0, "y": 1.0, "z": 0.0, "restraint": [false, true, true, false, false, false]},
                {"name": "A1", "x": 0.0, "y": 2.0, "z": 0.0, "restraint": [false, true, true, false, false, false]},
                {"name": "A2", "x": 0.0, "y": 2.0, "z": 1.0, "restraint": [false, true, true, false, false, false]},
                {"name": "A3", "x": 0.0, "y": 1.0, "z": 1.0, "restraint": [false, true, true, false, false, false]}
            ],
            "areas": [{"name": "Q", "section": "R", "joints": ["A0", "A1", "A2", "A3"]}],
            "area_loads": [{"pattern": "S", "area": "Q", "direction": "Centrifugal", "value": 1.0}],
            "load_patterns": [{"name": "S"}],
            "joint_loads": [],
            "frame_loads": [],
            "load_cases": [{"type": "LinearStatic", "name": "S", "loads": [{"pattern": "S", "scale": 1.0}]}],
            "combinations": []
        })
        .to_string();
        validate(&model_from_json(&text).expect("parse")).expect("valid")
    }

    #[test]
    fn the_centrifugal_load_is_the_radius_weighted_volume_integral() {
        let s = spun_ring();
        // Radial and axial held on every joint: no equation is left.
        assert_eq!(DofMap::build(&s).n, 0, "both degrees of freedom are held everywhere");

        let case = ring_case(&s);
        let at = |name: &str| case.joints.iter().find(|j| j.joint == name).expect("joint");
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
        let pi = std::f64::consts::PI;

        // f = ρ ω² ∫ Nᵢ 2π r² dA with ρ ω² = 1: (π/4)(14/3 - 1) on the nodes
        // at r = 1 and (π/4)(14/3 + 1) on those at r = 2, and the reaction is
        // the opposite of the load.
        for name in ["A0", "A3"] {
            assert!(close(at(name).reaction.expect("held")[1], -11.0 * pi / 12.0), "{name}: {:?}", at(name).reaction);
        }
        for name in ["A1", "A2"] {
            assert!(close(at(name).reaction.expect("held")[1], -17.0 * pi / 12.0), "{name}: {:?}", at(name).reaction);
        }
        let total: f64 = case.joints.iter().filter_map(|j| j.reaction).map(|r| r[1]).sum();
        assert!(close(total, -14.0 * pi / 3.0), "{total} vs {}", -14.0 * pi / 3.0);

        // Nothing else moves or reacts: the load is radial and u = 0.
        for j in &case.joints {
            let r = j.reaction.expect("held");
            assert_eq!(r[0], 0.0, "{}: tangential", j.joint);
            assert_eq!(r[2], 0.0, "{}: axial", j.joint);
            assert_eq!(&r[3..], &[0.0; 3], "{}", j.joint);
            assert_eq!(j.displacement, [0.0; 6], "{}", j.joint);
        }

        // There is no equation to solve, and the generalized load stays out of
        // the resultants the check compares (decision 0034).
        let checks = case.checks.as_ref().expect("checks");
        assert_eq!(checks.residual_relative, 0.0, "{checks:?}");
        assert_eq!(checks.applied_resultant, [0.0; 6], "{:?}", checks.applied_resultant);
        assert_eq!(checks.reaction_resultant, [0.0; 6], "{:?}", checks.reaction_resultant);
        assert!(checks.equilibrium_force_error < 1e-12, "{checks:?}");
        assert!(checks.equilibrium_moment_error < 1e-12, "{checks:?}");
    }
}
