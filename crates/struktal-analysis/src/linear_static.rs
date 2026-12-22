//! Linear static analysis of 3D frames (P02/P04 scope).

use std::collections::{BTreeSet, HashMap};

use std::time::Instant;
use struktal_core::{
    Cable, Combination, FrameLoadKind, GeometricNonlinearity, LinkLaw, LoadCase, LoadDirection, NonlinearControl,
    Snapshot, TimeHistoryMethod,
};
use struktal_elements::cable::{self, CableStiffness};
use struktal_elements::corotational::{self, CorotGeometry};
use struktal_elements::fibers::{self, FiberMaterial, FiberPoint, FiberState};
use struktal_elements::frame3d::{self, LinearSegment, LocalSpanLoads, Mat12, SectionProps, Vec3};
use struktal_elements::link::{self, LinkState};
use struktal_elements::plasticity::{self, PLASTIC_TOL, SteelYield};
use struktal_elements::release::Condensation;

use struktal_math::eigen;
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
    pub links: Vec<LinkResult>,
    pub cables: Vec<CableResult>,
    reaction_res: [f64; 6],
    gross: [f64; 2],
    reaction_work: f64,
}

pub(crate) struct FrameData {
    name: String,
    pub(crate) length: f64,
    axes: [Vec3; 3],
    /// Elastic local stiffness, without geometric terms.
    k_local: Mat12,
    /// Release flags and partial-fixity springs of the 12 local DOFs, if any,
    /// to rebuild the condensation when the stiffness changes (P-Delta).
    release: Option<([bool; 12], [f64; 12])>,
    /// From global joint DOFs to local element-end DOFs, offsets included.
    t: Mat12,
    pub(crate) dofs: [usize; 12],
    /// Position of element end I (joint plus offset).
    xi: Vec3,
    props: SectionProps,
    /// Fiber layout and material law, when the section is a fiber section.
    fiber: Option<FiberFrame>,
    tension_only: bool,
    compression_only: bool,
    /// No stiffness and no mass; its loads still reach the joints (decision 0042).
    pub(crate) load_only: bool,
    /// Concentrated plastic hinge yield surface, when the section carries one (decision 0045).
    plastic: Option<SteelYield>,
}

#[derive(Clone)]
struct FiberFrame {
    fibers: Vec<FiberPoint>,
    material: FiberMaterial,
    g: f64,
    j: f64,
}

/// Local stiffness and condensation of a frame for one stiffness state:
/// elastic for linear cases, elastic plus geometric for P-Delta.
#[derive(Clone)]
pub(crate) struct FrameStiffness {
    k_local: Mat12,
    /// End-release condensation; `None` for a fully connected member.
    cond: Option<Condensation>,
    /// Stiffness acting on joint DOFs (local axes): condensed or `k_local`.
    k_node: Mat12,
}

impl FrameStiffness {
    fn elastic(fd: &FrameData, name: &str) -> Result<Self, String> {
        Self::from_local(fd, fd.k_local, name)
    }

    fn from_local(fd: &FrameData, k_local: Mat12, name: &str) -> Result<Self, String> {
        // A load-only frame adds no stiffness: only its fixed-end loads reach the
        // joints (decision 0042). Validation refuses releases and offsets on it.
        if fd.load_only {
            return Ok(Self { k_local, cond: None, k_node: [[0.0; 12]; 12] });
        }
        let cond = match &fd.release {
            Some((released, springs)) => {
                Some(Condensation::new(&k_local, *released, *springs).map_err(|e| format!("frame {name}: {e}"))?)
            }
            None => None,
        };
        let k_node = cond.as_ref().map_or(k_local, |c| c.k_c);
        Ok(Self { k_local, cond, k_node })
    }

    fn with_geometric(fd: &FrameData, axial: f64, name: &str) -> Result<Self, String> {
        let kg = frame3d::geometric_stiffness(fd.length, axial);
        let mut k = fd.k_local;
        for i in 0..12 {
            for j in 0..12 {
                k[i][j] += kg[i][j];
            }
        }
        Self::from_local(fd, k, name)
    }

    /// An inactive tension/compression-only member: no stiffness and no
    /// internal force (decision 0031, ported from PyNiteFEA).
    fn inactive() -> Self {
        Self { k_local: [[0.0; 12]; 12], cond: None, k_node: [[0.0; 12]; 12] }
    }

    fn is_inactive(&self) -> bool {
        self.cond.is_none() && self.k_node.iter().flatten().all(|v| *v == 0.0)
    }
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
        // body force has its own path in the assembly (decision 0041) and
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
#[derive(Clone)]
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
    fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &CaseLoads,
    held: &[[bool; 6]],
) -> Vec<f64> {
    let mut f = cl.f_full.clone();
    if cl.imposed.iter().all(|&v| v == 0.0) {
        return f;
    }
    let is_held = |g: usize| held[g / 6][g % 6];
    for (fi, fd) in frames.iter().enumerate() {
        let up = fd.dofs.map(|d| if is_held(d) { cl.imposed[d] } else { 0.0 });
        if up.iter().all(|&v| v == 0.0) {
            continue;
        }
        let ku = frame3d::mat_vec(&fst[fi].k_node, &frame3d::mat_vec(&fd.t, &up));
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

/// Nodal loads of a case with the equivalent loads of its frames condensed
/// with the given stiffness state (elastic, or elastic plus geometric).
fn case_nodal_loads(frames: &[FrameData], fst: &[FrameStiffness], area_data: &[AreaData], cl: &CaseLoads) -> Vec<f64> {
    let mut f_full = cl.joint_loads.clone();
    for (f, fd) in frames.iter().enumerate() {
        let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
        let fnode = fst[f].cond.as_ref().map_or(feq, |c| c.condense_loads(&feq));
        let fg = frame3d::mat_t_vec(&fd.t, &fnode);
        for (k, &d) in fd.dofs.iter().enumerate() {
            f_full[d] += fg[k];
        }
    }
    for (k, a) in area_data.iter().enumerate() {
        for (kk, &d) in a.dofs.iter().enumerate() {
            f_full[d] += cl.area_nodal[k][kk];
        }
    }
    f_full
}

/// `auto`: joint forces of automatic patterns for a unit scale, by pattern.
fn build_case_loads(
    s: &Snapshot,
    frames: &[FrameData],
    fst: &[FrameStiffness],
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
    // equilibrium check compares (decision 0041).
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
    for tendon in &m.tendons {
        let sc = pscale(&tendon.pattern);
        if sc == 0.0 {
            continue;
        }
        let pts: Vec<[f64; 3]> = tendon.joints.iter().map(|name| s.joint_xyz(s.joint_index[name])).collect();
        for (k, name) in tendon.joints.iter().enumerate() {
            let mut force = [0.0; 3];
            if k > 0 {
                let a = pts[k];
                let b = pts[k - 1];
                let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                for c in 0..3 {
                    force[c] += tendon.force * d[c] / len;
                }
            }
            if k + 1 < tendon.joints.len() {
                let a = pts[k];
                let b = pts[k + 1];
                let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                for c in 0..3 {
                    force[c] += tendon.force * d[c] / len;
                }
            }
            let j = s.joint_index[name];
            for c in 0..3 {
                joint_loads[6 * j + c] += sc * force[c];
            }
            add_resultant(&mut resultant, pts[k], [sc * force[0], sc * force[1], sc * force[2]]);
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
                // Eccentric moments (decision 0044).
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
        for cable in &m.cables {
            let mat = m.materials.iter().find(|x| x.name == cable.material).expect("validated cable material");
            let i = s.joint_index[&cable.i];
            let j = s.joint_index[&cable.j];
            let xi = s.joint_xyz(i);
            let xj = s.joint_xyz(j);
            let len = ((xj[0] - xi[0]).powi(2) + (xj[1] - xi[1]).powi(2) + (xj[2] - xi[2]).powi(2)).sqrt();
            let total = mat.unit_weight * cable.area * len * sc;
            if total == 0.0 {
                continue;
            }
            let half = [0.0, 0.0, -0.5 * total];
            for (n, at) in [(i, xi), (j, xj)] {
                for c in 0..3 {
                    joint_loads[6 * n + c] += half[c];
                }
                add_resultant(&mut resultant, at, half);
            }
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
                    let g = to_global(w, &fd.axes);
                    add_resultant(&mut resultant, at, g);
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
    // the radius of each node (decision 0041).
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
        for i in 0..a.dofs.len() {
            area_nodal[k][i] += f[i];
        }
        // Σ xᵢ ∫Nᵢ dA = ∫x dA, so the nodal forces carry the exact moment too.
        // An axisymmetric area keeps out of the resultant with its joints
        // (decision 0041): its meridional forces are generalized ones.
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
        for i in 0..area_data[k].dofs.len() {
            area_nodal[k][i] += f[i];
        }
        if area_data[k].axisym.is_none() {
            for (n, corner) in area_data[k].corners.iter().enumerate() {
                add_resultant(&mut resultant, *corner, [f[6 * n], f[6 * n + 1], f[6 * n + 2]]);
            }
        }
    }
    let mut cl = CaseLoads { f_full: Vec::new(), joint_loads, span, resultant, imposed, area_nodal };
    cl.f_full = case_nodal_loads(frames, fst, area_data, &cl);
    cl
}

/// Net force and moment about the origin of the difference between the
/// internal nodal forces of the total stiffness (elastic plus geometric) and
/// the elastic stiffness, for the P-Delta equilibrium check. Elastic end
/// forces are in equilibrium with the applied loads; the difference is the
/// second-order contribution that moves the equilibrium resultant.
fn geometric_resultant(
    s: &Snapshot,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    fst: &[FrameStiffness],
    cl: &CaseLoads,
    u: &[f64],
    fiber_geometric: Option<&[Option<[f64; 12]>]>,
) -> [f64; 6] {
    let mut internal = vec![0.0; 6 * s.model.joints.len()];
    for (f, fd) in frames.iter().enumerate() {
        if let Some(geom_ends) = fiber_geometric.and_then(|v| v.get(f)).and_then(|x| x.as_ref()) {
            let dg = frame3d::mat_t_vec(&fd.t, geom_ends);
            for (k, &d) in fd.dofs.iter().enumerate() {
                internal[d] += dg[k];
            }
            continue;
        }
        if fst[f].is_inactive() {
            continue;
        }
        let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
        let ul = frame3d::mat_vec(&fd.t, &ue);
        let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
        let nodal = |fs: &FrameStiffness| -> [f64; 12] {
            let fnode = fs.cond.as_ref().map_or(feq, |c| c.condense_loads(&feq));
            let ku = frame3d::mat_vec(&fs.k_node, &ul);
            std::array::from_fn(|k| ku[k] - fnode[k])
        };
        let total = nodal(&fst[f]);
        let elastic = nodal(&linear_fst[f]);
        let diff: [f64; 12] = std::array::from_fn(|k| total[k] - elastic[k]);
        let dg = frame3d::mat_t_vec(&fd.t, &diff);
        for (k, &d) in fd.dofs.iter().enumerate() {
            internal[d] += dg[k];
        }
    }
    let mut res = [0.0; 6];
    for (j, _) in s.model.joints.iter().enumerate() {
        let force = [internal[6 * j], internal[6 * j + 1], internal[6 * j + 2]];
        add_resultant(&mut res, s.joint_xyz(j), force);
        for k in 0..3 {
            res[3 + k] += internal[6 * j + 3 + k];
        }
    }
    res
}

/// Relative L2 change between two free-displacement vectors.
fn relative_change_norm(previous: &[f64], next: &[f64]) -> f64 {
    let diff = previous.iter().zip(next).map(|(a, b)| (a - b) * (a - b)).sum::<f64>().sqrt();
    let norm = next.iter().map(|v| v * v).sum::<f64>().sqrt();
    if norm > 0.0 { diff / norm } else { diff }
}

/// Axial force of each frame (tension positive), averaged at its two ends,
/// from the end forces of the given stiffness state and displacement field.
fn axial_forces(frames: &[FrameData], fst: &[FrameStiffness], cl: &CaseLoads, u: &[f64]) -> Vec<f64> {
    frames
        .iter()
        .enumerate()
        .map(|(f, fd)| {
            let fs = &fst[f];
            if fs.is_inactive() {
                return 0.0;
            }
            let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
            let ul = frame3d::mat_vec(&fd.t, &ue);
            let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
            let w = match &fs.cond {
                None => ul,
                Some(c) => c.end_displacements(&ul, &feq),
            };
            let kw = frame3d::mat_vec(&fs.k_local, &w);
            let fl: [f64; 12] = std::array::from_fn(|k| kw[k] - feq[k]);
            0.5 * (fl[6] - fl[0])
        })
        .collect()
}

/// Link component definitions with resolved joint indices and global DOF pairs.
struct LinkRef {
    components: Vec<LinkComponentRef>,
}

struct LinkComponentRef {
    gi: usize,
    gj: usize,
    law: LinkLaw,
}

fn link_refs(s: &Snapshot) -> Vec<LinkRef> {
    s.model
        .links
        .iter()
        .map(|l| {
            let i = s.joint_index[&l.i];
            let j = s.joint_index[&l.j];
            LinkRef {
                components: l
                    .components
                    .iter()
                    .map(|c| {
                        let d = c.component.index();
                        LinkComponentRef { gi: 6 * i + d, gj: 6 * j + d, law: c.law }
                    })
                    .collect(),
            }
        })
        .collect()
}

fn cable_initial_tension(s: &Snapshot, cable: &Cable) -> f64 {
    if let Some(t) = cable.initial_tension {
        return t;
    }
    if let Some(sag) = cable.sag {
        let mat = s.model.materials.iter().find(|m| m.name == cable.material).expect("validated cable material");
        let i = s.joint_index[&cable.i];
        let j = s.joint_index[&cable.j];
        let xi = s.joint_xyz(i);
        let xj = s.joint_xyz(j);
        let lh = ((xj[0] - xi[0]).powi(2) + (xj[1] - xi[1]).powi(2)).sqrt();
        return cable::parabolic_tension(mat.unit_weight * cable.area, lh, sag);
    }
    0.0
}

fn cable_data(s: &Snapshot, cable: &Cable) -> CableStiffness {
    let mat = s.model.materials.iter().find(|m| m.name == cable.material).expect("validated cable material");
    let i = s.joint_index[&cable.i];
    let j = s.joint_index[&cable.j];
    cable::stiffness(s.joint_xyz(i), s.joint_xyz(j), mat.e, cable.area, cable_initial_tension(s, cable))
}

fn add_scalar_pair(tb: &mut TripletBuilder, map: &DofMap, ga: usize, gb: usize, v: f64) -> Result<(), String> {
    if v == 0.0 {
        return Ok(());
    }
    for &(ea, ca) in map.terms(ga) {
        for &(eb, cb) in map.terms(gb) {
            tb.add(ea, eb, ca * cb * v).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

fn add_matrix_block(
    tb: &mut TripletBuilder,
    map: &DofMap,
    base_a: usize,
    base_b: usize,
    m: &[[f64; 3]; 3],
    sign: f64,
) -> Result<(), String> {
    for (a, row) in m.iter().enumerate() {
        for (b, &v) in row.iter().enumerate() {
            add_scalar_pair(tb, map, base_a + a, base_b + b, sign * v)?;
        }
    }
    Ok(())
}

/// Internal force vector of the initial cable tensions at zero displacement.
fn cable_initial_internal(s: &Snapshot) -> Vec<f64> {
    let mut f = vec![0.0; 6 * s.model.joints.len()];
    for cable in &s.model.cables {
        let data = cable_data(s, cable);
        if data.tension0 == 0.0 {
            continue;
        }
        let i = s.joint_index[&cable.i];
        let j = s.joint_index[&cable.j];
        for d in 0..3 {
            let v = data.tension0 * data.e1[d];
            f[6 * i + d] -= v;
            f[6 * j + d] += v;
        }
    }
    f
}

/// Reduces the external load vector and subtracts the cable initial-tension
/// internal forces: the linear system is K u = f_ext - f0.
fn reduced_external_rhs(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &CaseLoads,
    held: &[[bool; 6]],
) -> Vec<f64> {
    let mut rhs = map.reduce(&effective_loads(s, frames, fst, area_data, cl, held));
    let f0 = map.reduce(&cable_initial_internal(s));
    for (a, b) in rhs.iter_mut().zip(f0) {
        *a -= b;
    }
    rhs
}

/// Assembles the reduced stiffness Cᵀ K C from the frames in the given
/// stiffness state, the areas, the joint springs, the links and the cables.
/// `link_tangents`, when given, holds one tangent per component of each link
/// in model order; otherwise the initial tangent of each component is used.
fn assemble_stiffness(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    fst: &[FrameStiffness],
    area_data: &[AreaData],
    link_tangents: Option<&[Vec<f64>]>,
) -> Result<struktal_math::Csc, String> {
    let mut tb = TripletBuilder::new(map.n).map_err(|e| e.to_string())?;
    for (fd, fs) in frames.iter().zip(fst) {
        let kg = frame3d::to_global(&fs.k_node, &fd.t);
        if map.has_tied_dof(&fd.dofs) {
            let r = map.reduced_element(&fd.dofs, &kg);
            let size = r.eqs.len();
            for (a, &ea) in r.eqs.iter().enumerate() {
                for (b, &eb) in r.eqs.iter().enumerate() {
                    tb.add(ea, eb, r.k[a * size + b]).map_err(|e| e.to_string())?;
                }
            }
            continue;
        }
        for (row, &da) in kg.iter().zip(&fd.dofs) {
            for &(ea, ca) in map.terms(da) {
                for (&kab, &db) in row.iter().zip(&fd.dofs) {
                    for &(eb, cb) in map.terms(db) {
                        tb.add(ea, eb, ca * cb * kab).map_err(|e| e.to_string())?;
                    }
                }
            }
        }
    }
    for a in area_data {
        // Through the same elimination as frames, including the noise filter
        // when the element's corners are tied.
        if map.has_tied_dof(&a.dofs) {
            let r = map.reduced_element(&a.dofs, &a.k_global);
            let size = r.eqs.len();
            for (i, &ea) in r.eqs.iter().enumerate() {
                for (q, &eb) in r.eqs.iter().enumerate() {
                    tb.add(ea, eb, r.k[i * size + q]).map_err(|e| e.to_string())?;
                }
            }
            continue;
        }
        for (row, &da) in a.k_global.iter().zip(&a.dofs) {
            for &(ea, ca) in map.terms(da) {
                for (&kab, &db) in row.iter().zip(&a.dofs) {
                    for &(eb, cb) in map.terms(db) {
                        tb.add(ea, eb, ca * cb * kab).map_err(|e| e.to_string())?;
                    }
                }
            }
        }
    }
    for (j, joint) in s.model.joints.iter().enumerate() {
        for (d, &kd) in joint.springs.iter().enumerate() {
            if kd == 0.0 {
                continue;
            }
            for &(ea, ca) in map.terms(6 * j + d) {
                for &(eb, cb) in map.terms(6 * j + d) {
                    tb.add(ea, eb, ca * cb * kd).map_err(|e| e.to_string())?;
                }
            }
        }
    }
    for (li, link) in link_refs(s).iter().enumerate() {
        for (ci, component) in link.components.iter().enumerate() {
            let k = link_tangents
                .and_then(|t| t.get(li))
                .and_then(|v| v.get(ci))
                .copied()
                .unwrap_or_else(|| link::initial_tangent(component.law));
            if k == 0.0 {
                continue;
            }
            add_scalar_pair(&mut tb, map, component.gi, component.gj, -k)?;
            add_scalar_pair(&mut tb, map, component.gi, component.gi, k)?;
            add_scalar_pair(&mut tb, map, component.gj, component.gj, k)?;
            add_scalar_pair(&mut tb, map, component.gj, component.gi, -k)?;
        }
    }
    for cable in &s.model.cables {
        let data = cable_data(s, cable);
        let i = s.joint_index[&cable.i];
        let j = s.joint_index[&cable.j];
        add_matrix_block(&mut tb, map, 6 * i, 6 * i, &data.block, 1.0)?;
        add_matrix_block(&mut tb, map, 6 * i, 6 * j, &data.block, -1.0)?;
        add_matrix_block(&mut tb, map, 6 * j, 6 * i, &data.block, -1.0)?;
        add_matrix_block(&mut tb, map, 6 * j, 6 * j, &data.block, 1.0)?;
    }
    Ok(tb.to_csc())
}

/// Reduced initial-stress matrix `G = -K_g(N_ref)` for linearized buckling.
/// `N_ref` are the frame axial forces (tension positive) of the reference
/// linear static solution; compression makes `G` positive on the bending
/// modes. Only frames have a geometric stiffness (as in P-Delta).
fn assemble_geometric(map: &DofMap, frames: &[FrameData], axial: &[f64]) -> Result<struktal_math::Csc, String> {
    let mut tb = TripletBuilder::new(map.n).map_err(|e| e.to_string())?;
    for (fd, &n) in frames.iter().zip(axial) {
        if fd.load_only || n == 0.0 {
            continue;
        }
        if fd.release.is_some() {
            return Err(format!("frame {}: buckling with end releases is not supported yet", fd.name));
        }
        let kg_local = frame3d::geometric_stiffness(fd.length, -n);
        let kg = frame3d::to_global(&kg_local, &fd.t);
        if map.has_tied_dof(&fd.dofs) {
            let r = map.reduced_element(&fd.dofs, &kg);
            let size = r.eqs.len();
            for (a, &ea) in r.eqs.iter().enumerate() {
                for (b, &eb) in r.eqs.iter().enumerate() {
                    let v = r.k[a * size + b];
                    if v != 0.0 {
                        tb.add(ea, eb, v).map_err(|e| e.to_string())?;
                    }
                }
            }
            continue;
        }
        for (row, &da) in kg.iter().zip(&fd.dofs) {
            for &(ea, ca) in map.terms(da) {
                for (&kab, &db) in row.iter().zip(&fd.dofs) {
                    let v = ca * kab;
                    if v == 0.0 {
                        continue;
                    }
                    for &(eb, cb) in map.terms(db) {
                        tb.add(ea, eb, v * cb).map_err(|e| e.to_string())?;
                    }
                }
            }
        }
    }
    Ok(tb.to_csc())
}

fn normalized_buckling_shape(full: &[f64]) -> Vec<[f64; 6]> {
    let (mut max_t, mut max_r) = (0.0_f64, 0.0_f64);
    for c in full.chunks(6) {
        for v in &c[..3] {
            max_t = max_t.max(v.abs());
        }
        for v in &c[3..6] {
            max_r = max_r.max(v.abs());
        }
    }
    let (use_translation, scale) = if max_t > 0.0 { (true, max_t) } else { (false, max_r) };
    if scale == 0.0 {
        return full.chunks(6).map(|_| [0.0; 6]).collect();
    }
    let range = if use_translation { 0..3 } else { 3..6 };
    let mut sign = 1.0_f64;
    'search: for c in full.chunks(6) {
        for d in range.clone() {
            if c[d].abs() == scale {
                if c[d] < 0.0 {
                    sign = -1.0;
                }
                break 'search;
            }
        }
    }
    let factor = sign / scale;
    full.chunks(6).map(|c| std::array::from_fn(|d| c[d] * factor)).collect()
}

/// Linearized buckling case (decision 0047, based on OOFEM `linearstability.C`):
/// solves the linear reference state, assembles `G = -K_g(N_ref)` and computes
/// the lowest positive critical load factors of `K φ = λ G φ`.
#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_buckling_case<F>(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    factor: Option<&struktal_math::Factor>,
    k: &struktal_math::Csc,
    cl: &CaseLoads,
    manifest: &mut Manifest,
    name: &str,
    modes: u32,
    tolerance: f64,
    mut messages: Vec<String>,
    respond: &F,
) -> CaseResult
where
    F: Fn(
        &[FrameStiffness],
        Option<&[Option<[f64; 12]>]>,
        Option<&[CorotFrameEnds]>,
        &CaseLoads,
        &[f64],
        Option<&[[f64; 6]]>,
    ) -> Response,
{
    const KIND: &str = "buckling";
    if modes == 0 {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["buckling: modes must be at least 1".into()],
        );
    }
    let Some(factor) = factor else {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["buckling: no free degrees of freedom".into()],
        );
    };
    let m = &s.model;
    let nj = m.joints.len();
    let rhs = map.reduce(&cl.f_full);
    if rhs.iter().any(|v| !v.is_finite()) {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["buckling: reference load vector contains non-finite values".into()],
        );
    }
    let t_solve = Instant::now();
    let x_ref = factor.solve(&rhs);
    manifest.timings.solve_s += t_solve.elapsed().as_secs_f64();
    if x_ref.iter().any(|v| !v.is_finite()) {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::NumericalNonConvergence,
            vec!["buckling: non-finite reference displacement".into()],
        );
    }
    let u_ref = map.expand(&x_ref);
    let Response { joints, frames: frame_results, areas: area_results, reaction_res, gross, reaction_work, .. } =
        respond(linear_fst, None, None, cl, &u_ref, None);
    let residual_relative = relative_residual(k, &x_ref, &rhs);
    let model_size = (0..3)
        .map(|axis| {
            let coords = (0..nj).map(|j| s.joint_xyz(j)[axis]);
            coords.clone().fold(f64::MIN, f64::max) - coords.fold(f64::MAX, f64::min)
        })
        .fold(0.0, f64::max)
        .max(1.0);
    let applied_resultant = cl.resultant;
    let fmag = applied_resultant[..3].iter().chain(&reaction_res[..3]).fold(gross[0], |a, v| a.max(v.abs()));
    let mmag = applied_resultant[3..].iter().chain(&reaction_res[3..]).fold(gross[1], |a, v| a.max(v.abs()));
    let (fmag, mmag) = (fmag.max(mmag / model_size), mmag.max(fmag * model_size));
    let ferr = (0..3).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
    let merr = (3..6).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
    let checks = Checks {
        residual_relative,
        applied_resultant,
        reaction_resultant: reaction_res,
        equilibrium_force_error: if fmag > 0.0 { ferr / fmag } else { ferr },
        equilibrium_moment_error: if mmag > 0.0 { merr / mmag } else { merr },
        external_work: 0.5 * (u_ref.iter().zip(&cl.f_full).map(|(a, b)| a * b).sum::<f64>() + reaction_work),
    };

    let axial = axial_forces(frames, linear_fst, cl, &u_ref);
    let t_asm = Instant::now();
    let g = match assemble_geometric(map, frames, &axial) {
        Ok(g) => g,
        Err(msg) => {
            return failed_case(name, KIND, Completion::Error, PhysicalStatus::Indeterminate, vec![msg]);
        }
    };
    manifest.timings.assembly_s += t_asm.elapsed().as_secs_f64();
    let r = match eigen::buckling_modes(factor, k, &g, modes as usize, tolerance, 400) {
        Ok(r) => r,
        Err(e) => {
            return failed_case(
                name,
                KIND,
                Completion::Error,
                PhysicalStatus::Indeterminate,
                vec![format!("buckling: {e}")],
            );
        }
    };
    if !r.converged {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::NumericalNonConvergence,
            vec![format!("buckling: no convergence in {} iteration(s) with tolerance {tolerance:e}", r.iterations)],
        );
    }
    if let Some((worst_i, worst)) = r
        .residuals
        .iter()
        .scan(0usize, |i, v| {
            let k = *i;
            *i += 1;
            Some((k, *v))
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        && worst > 1e-6
    {
        return failed_case(
            name,
            KIND,
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec![format!("buckling: mode {} residual {worst:e} above 1e-6", worst_i + 1)],
        );
    }
    if r.values.len() < modes as usize {
        messages.push(format!(
            "{} of {modes} mode(s): only that many positive critical load factors exist",
            r.values.len()
        ));
    }
    let mut out_modes = Vec::with_capacity(r.values.len());
    for (i, &lambda) in r.values.iter().enumerate() {
        let full = map.expand(&r.vectors[i]);
        out_modes.push(BucklingMode {
            load_factor: lambda,
            residual: r.residuals[i],
            shape: normalized_buckling_shape(&full),
        });
    }
    let names: Vec<String> = m.joints.iter().map(|j| j.name.clone()).collect();
    messages.push(format!(
        "buckling: {} positive critical load factor(s), {} iteration(s); shape normalized by largest translation (or rotation), per joint in this order: {}",
        out_modes.len(),
        r.iterations,
        names.len()
    ));
    CaseResult {
        name: name.to_string(),
        kind: KIND.into(),
        status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
        messages,
        joints,
        frames: frame_results,
        checks: Some(checks),
        areas: area_results,
        modal: None,
        envelope: None,
        nonlinear: None,
        pushover: None,
        buckling: Some(BucklingResult { modes: out_modes, iterations: r.iterations, converged: r.converged }),
        links: vec![],
        cables: vec![],
        history: None,
    }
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
    if frames.iter().all(|f| f.release.is_none()) {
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
    for link in &s.model.links {
        let i = s.joint_index[&link.i];
        let j = s.joint_index[&link.j];
        for component in &link.components {
            let d = component.component.index();
            let k = link::initial_tangent(component.law);
            full[6 * i + d] += k;
            full[6 * j + d] += k;
        }
    }
    for cable in &s.model.cables {
        let data = cable_data(s, cable);
        let i = s.joint_index[&cable.i];
        let j = s.joint_index[&cable.j];
        for d in 0..3 {
            full[6 * i + d] += data.block[d][d].abs();
            full[6 * j + d] += data.block[d][d].abs();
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
        nonlinear: None,
        pushover: None,
        buckling: None,
        links: vec![],
        cables: vec![],
        history: None,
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

/// Axial force of one frame (tension positive) from its end forces.
fn frame_axial_tension(f: usize, fd: &FrameData, fs: &FrameStiffness, cl: &CaseLoads, u: &[f64]) -> f64 {
    let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
    let ul = frame3d::mat_vec(&fd.t, &ue);
    let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
    let w = match &fs.cond {
        None => ul,
        Some(c) => c.end_displacements(&ul, &feq),
    };
    let kw = frame3d::mat_vec(&fs.k_local, &w);
    let fl: [f64; 12] = std::array::from_fn(|k| kw[k] - feq[k]);
    0.5 * (fl[6] - fl[0])
}

/// Active-set update for tension/compression-only frames, following
/// PyNiteFEA 3.3.0 `Analysis._check_TC_convergence` (MIT license, see
/// THIRD_PARTY_NOTICES.md): active members with the forbidden axial sign are
/// deactivated; inactive members are reactivated when their trial elastic
/// axial force from the local end displacements has the allowed sign.
fn update_tc_active(
    frames: &[FrameData],
    fst: &[FrameStiffness],
    cl: &CaseLoads,
    u: &[f64],
    active: &mut [bool],
    tol: f64,
) -> bool {
    let mut changed = false;
    for (f, fd) in frames.iter().enumerate() {
        if !(fd.tension_only || fd.compression_only) {
            continue;
        }
        if active[f] {
            let n = frame_axial_tension(f, fd, &fst[f], cl, u);
            let bad = (fd.tension_only && n < -tol) || (fd.compression_only && n > tol);
            if bad {
                active[f] = false;
                changed = true;
            }
        } else {
            let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
            let ul = frame3d::mat_vec(&fd.t, &ue);
            let n_trial = fd.props.e * fd.props.area / fd.length * (ul[6] - ul[0]);
            let wanted = (fd.tension_only && n_trial > tol) || (fd.compression_only && n_trial < -tol);
            if wanted {
                active[f] = true;
                changed = true;
            }
        }
    }
    changed
}

fn active_stiffness(frames: &[FrameData], linear_fst: &[FrameStiffness], active: &[bool]) -> Vec<FrameStiffness> {
    frames
        .iter()
        .enumerate()
        .map(|(f, fd)| {
            if (fd.tension_only || fd.compression_only) && !active[f] {
                FrameStiffness::inactive()
            } else {
                linear_fst[f].clone()
            }
        })
        .collect()
}

struct TcOutcome {
    u: Vec<f64>,
    fst_case: Vec<FrameStiffness>,
    k_case: struktal_math::Csc,
    rhs: Vec<f64>,
    residual_relative: f64,
    tc_iterations: u32,
    pdelta_iterations: u32,
    relative_change: f64,
}

#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_tc_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &mut CaseLoads,
    opts: &Options,
    name: &str,
    geometric: GeometricNonlinearity,
    max_iterations: u32,
    tolerance: f64,
    _manifest: &mut Manifest,
) -> Result<TcOutcome, CaseResult> {
    let m = &s.model;
    let held = crate::constraints::held_joints(s);
    let mut active = vec![true; frames.len()];
    let tc_tol = 1e-9 * cl.f_full.iter().fold(0.0_f64, |acc, v| acc.max(v.abs())).max(1.0);
    let expand_u = |x: &[f64], cl: &CaseLoads| -> Vec<f64> {
        let mut u = map.expand(x);
        for j in 0..m.joints.len() {
            for d in 0..6 {
                if held[j][d] {
                    u[6 * j + d] = cl.imposed[6 * j + d];
                }
            }
        }
        u
    };
    let mut last_x = vec![0.0; map.n];
    for outer in 1..=max_iterations {
        let (x, u, fst_case, k_case, rhs, pdelta_iters, inner_change) = match geometric {
            GeometricNonlinearity::None => {
                let fst = active_stiffness(frames, linear_fst, &active);
                cl.f_full = case_nodal_loads(frames, &fst, area_data, cl);
                let rhs = reduced_external_rhs(s, map, frames, &fst, area_data, cl, &held);
                let k = assemble_stiffness(s, map, frames, &fst, area_data, None).map_err(|msg| {
                    failed_case(name, "nonlinear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg])
                })?;
                let x = if map.n == 0 {
                    Vec::new()
                } else {
                    let factor = struktal_math::factorize(opts.backend, &k, MatrixClass::Spd, opts.memory_budget)
                        .map_err(|err| {
                            let (c, p) = match &err {
                                SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => {
                                    (Completion::Error, PhysicalStatus::Mechanism)
                                }
                                _ => (Completion::Error, PhysicalStatus::Indeterminate),
                            };
                            failed_case(
                                name,
                                "nonlinear_static",
                                c,
                                p,
                                vec![format!(
                                    "tension/compression-only: active structure is singular or unstable ({err})"
                                )],
                            )
                        })?;
                    factor.solve(&rhs)
                };
                let u = expand_u(&x, cl);
                (x, u, fst, k, rhs, 0, 0.0)
            }
            GeometricNonlinearity::Corotational => {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["corotational analysis with tension/compression-only frames is not supported yet".into()],
                ));
            }
            GeometricNonlinearity::PDelta => {
                let mut fst_cur = active_stiffness(frames, linear_fst, &active);
                cl.f_full = case_nodal_loads(frames, &fst_cur, area_data, cl);
                let mut k_cur = assemble_stiffness(s, map, frames, &fst_cur, area_data, None).map_err(|msg| {
                    failed_case(name, "nonlinear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg])
                })?;
                let mut rhs_cur = reduced_external_rhs(s, map, frames, &fst_cur, area_data, cl, &held);
                let mut x_cur = if map.n == 0 {
                    Vec::new()
                } else {
                    let factor = struktal_math::factorize(opts.backend, &k_cur, MatrixClass::Spd, opts.memory_budget)
                        .map_err(|err| {
                        let (c, p) = match &err {
                            SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => {
                                (Completion::Partial, PhysicalStatus::PhysicalLimit)
                            }
                            _ => (Completion::Error, PhysicalStatus::Indeterminate),
                        };
                        failed_case(
                            name,
                            "nonlinear_static",
                            c,
                            p,
                            vec![format!(
                                "tension/compression-only P-Delta: stiffness is not positive definite ({err})"
                            )],
                        )
                    })?;
                    factor.solve(&rhs_cur)
                };
                let mut u_cur = expand_u(&x_cur, cl);
                let mut pdelta_iters = 0u32;
                let mut inner_change = f64::INFINITY;
                let mut inner_ok = false;
                for it in 1..=max_iterations {
                    pdelta_iters = it;
                    let axial = axial_forces(frames, &fst_cur, cl, &u_cur);
                    let mut new_fst = Vec::with_capacity(frames.len());
                    for (f, fd) in frames.iter().enumerate() {
                        if (fd.tension_only || fd.compression_only) && !active[f] {
                            new_fst.push(FrameStiffness::inactive());
                            continue;
                        }
                        match FrameStiffness::with_geometric(fd, axial[f], &fd.name) {
                            Ok(fs) => new_fst.push(fs),
                            Err(msg) => {
                                return Err(failed_case(
                                    name,
                                    "nonlinear_static",
                                    Completion::Partial,
                                    PhysicalStatus::PhysicalLimit,
                                    vec![format!(
                                        "tension/compression-only P-Delta: stiffness lost positive definiteness at iteration {it}: {msg}"
                                    )],
                                ));
                            }
                        }
                    }
                    cl.f_full = case_nodal_loads(frames, &new_fst, area_data, cl);
                    let new_rhs = reduced_external_rhs(s, map, frames, &new_fst, area_data, cl, &held);
                    let new_k = assemble_stiffness(s, map, frames, &new_fst, area_data, None).map_err(|msg| {
                        failed_case(
                            name,
                            "nonlinear_static",
                            Completion::Error,
                            PhysicalStatus::Indeterminate,
                            vec![msg],
                        )
                    })?;
                    if map.n == 0 {
                        fst_cur = new_fst;
                        k_cur = new_k;
                        rhs_cur = new_rhs;
                        x_cur = Vec::new();
                        u_cur = expand_u(&x_cur, cl);
                        inner_change = 0.0;
                        inner_ok = true;
                        break;
                    }
                    let factor =
                        struktal_math::factorize(opts.backend, &new_k, MatrixClass::Spd, opts.memory_budget).map_err(
                            |err| {
                                let (c, p, msg) = match &err {
                                    SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => (
                                        Completion::Partial,
                                        PhysicalStatus::PhysicalLimit,
                                        format!(
                                            "tension/compression-only P-Delta: stiffness is no longer positive definite at iteration {it} ({err})"
                                        ),
                                    ),
                                    other => (
                                        Completion::Error,
                                        PhysicalStatus::Indeterminate,
                                        format!("tension/compression-only P-Delta: factorization failed at iteration {it}: {other}"),
                                    ),
                                };
                                failed_case(name, "nonlinear_static", c, p, vec![msg])
                            },
                        )?;
                    let new_x = factor.solve(&new_rhs);
                    if new_x.iter().any(|v| !v.is_finite()) {
                        return Err(failed_case(
                            name,
                            "nonlinear_static",
                            Completion::Error,
                            PhysicalStatus::NumericalNonConvergence,
                            vec![format!(
                                "tension/compression-only P-Delta: non-finite displacements at iteration {it}"
                            )],
                        ));
                    }
                    inner_change = relative_change_norm(&x_cur, &new_x);
                    x_cur = new_x;
                    u_cur = expand_u(&x_cur, cl);
                    fst_cur = new_fst;
                    k_cur = new_k;
                    rhs_cur = new_rhs;
                    if inner_change <= tolerance {
                        inner_ok = true;
                        break;
                    }
                }
                if !inner_ok {
                    return Err(failed_case(
                        name,
                        "nonlinear_static",
                        Completion::Error,
                        PhysicalStatus::NumericalNonConvergence,
                        vec![format!(
                            "tension/compression-only P-Delta did not converge in {max_iterations} iteration(s): last relative change {inner_change:e}, tolerance {tolerance:e}"
                        )],
                    ));
                }
                (x_cur, u_cur, fst_cur, k_cur, rhs_cur, pdelta_iters, inner_change)
            }
        };
        let changed = update_tc_active(frames, &fst_case, cl, &u, &mut active, tc_tol);
        let tc_change = relative_change_norm(&last_x, &x);
        last_x = x.clone();
        if !changed {
            let residual_relative = if map.n == 0 { 0.0 } else { relative_residual(&k_case, &x, &rhs) };
            return Ok(TcOutcome {
                u,
                fst_case,
                k_case,
                rhs,
                residual_relative,
                tc_iterations: outer,
                pdelta_iterations: pdelta_iters,
                relative_change: if geometric == GeometricNonlinearity::PDelta { inner_change } else { tc_change },
            });
        }
    }
    Err(failed_case(
        name,
        "nonlinear_static",
        Completion::Error,
        PhysicalStatus::NumericalNonConvergence,
        vec![format!("tension/compression-only analysis did not converge in {max_iterations} active-set iteration(s)")],
    ))
}

fn norm2(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

struct MaterialEval {
    f_int_red: Vec<f64>,
    k_t: struktal_math::Csc,
    trial_states: Vec<Option<Vec<FiberState>>>,
    trial_link_states: Vec<Vec<LinkState>>,
    link_forces: Vec<[f64; 6]>,
    /// Local end forces of fiber frames (with the geometric contribution added
    /// when `geometric` is P-Delta).
    fiber_ends: Vec<Option<[f64; 12]>>,
    /// Local geometric end-force contribution `K_g(N) u` of fiber frames under
    /// P-Delta, used for the equilibrium resultant check.
    fiber_geometric: Vec<Option<[f64; 12]>>,
    /// Frame stiffness state used to evaluate the response (including the
    /// geometric term for elastic frames under P-Delta).
    fst_iter: Vec<FrameStiffness>,
}

fn initial_fiber_states(frames: &[FrameData]) -> Vec<Option<Vec<FiberState>>> {
    frames
        .iter()
        .map(|fd| fd.fiber.as_ref().map(|ff| vec![FiberState::default(); fibers::fiber_state_len(ff.fibers.len())]))
        .collect()
}

fn commit_trial_states(committed: &mut [Option<Vec<FiberState>>], trial: &mut [Option<Vec<FiberState>>]) {
    for (slot, ts) in committed.iter_mut().zip(trial.iter_mut()) {
        if let Some(state) = ts.take() {
            *slot = Some(state);
        }
    }
}

/// Committed state of the material-nonlinearity path: fiber states plus one
/// link state per link component (decision 0050).
struct MaterialState {
    fibers: Vec<Option<Vec<FiberState>>>,
    links: Vec<Vec<LinkState>>,
}

fn initial_material_state(frames: &[FrameData], links: &[struktal_core::Link]) -> MaterialState {
    MaterialState {
        fibers: initial_fiber_states(frames),
        links: links.iter().map(|l| vec![LinkState::default(); l.components.len()]).collect(),
    }
}

fn commit_material_state(
    committed: &mut MaterialState,
    fiber_trial: &mut [Option<Vec<FiberState>>],
    link_trial: &mut [Vec<LinkState>],
) {
    commit_trial_states(&mut committed.fibers, fiber_trial);
    for (slot, trial) in committed.links.iter_mut().zip(link_trial.iter_mut()) {
        *slot = std::mem::take(trial);
    }
}

/// Evaluates internal forces, tangent stiffness and trial fiber states at a
/// free displacement vector for the material nonlinearity path (decision 0029).
/// With `geometric: PDelta` (decision 0048) both fiber and elastic frames add
/// the Hermite geometric stiffness from their current axial force; `None` is
/// the historical first-order path used by the controlled cases too.
#[allow(clippy::too_many_arguments)]
fn evaluate_material(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &CaseLoads,
    geometric: GeometricNonlinearity,
    committed: &MaterialState,
    x: &[f64],
    manifest: &mut Manifest,
) -> Result<MaterialEval, String> {
    let m = &s.model;
    let ndof = 6 * m.joints.len();
    let u_full = map.expand(x);
    let mut f_int_full = vec![0.0; ndof];
    let mut fst_iter = linear_fst.to_vec();
    let mut trial_states: Vec<Option<Vec<FiberState>>> = vec![None; frames.len()];
    let mut trial_link_states: Vec<Vec<LinkState>> = vec![vec![]; m.links.len()];
    let mut link_forces: Vec<[f64; 6]> = vec![[0.0; 6]; m.links.len()];
    let mut link_tangents: Vec<Vec<f64>> = vec![vec![]; m.links.len()];
    let mut fiber_ends: Vec<Option<[f64; 12]>> = vec![None; frames.len()];
    let mut fiber_geometric: Vec<Option<[f64; 12]>> = vec![None; frames.len()];
    let pdelta = geometric == GeometricNonlinearity::PDelta;
    for (f, fd) in frames.iter().enumerate() {
        let ue: [f64; 12] = fd.dofs.map(|d| u_full[d]);
        let ul = frame3d::mat_vec(&fd.t, &ue);
        if let Some(ff) = &fd.fiber {
            let resp = fibers::fiber_element_response(
                fd.length,
                ff.material,
                ff.g,
                ff.j,
                &ff.fibers,
                committed.fibers[f].as_ref().expect("fiber state"),
                &ul,
            );
            let mut ends = resp.end_forces;
            let mut tangent = resp.tangent;
            if pdelta {
                let axial = 0.5 * (ends[6] - ends[0]);
                let kg = frame3d::geometric_stiffness(fd.length, axial);
                let geom_end = frame3d::mat_vec(&kg, &ul);
                for q in 0..12 {
                    ends[q] += geom_end[q];
                    for r in 0..12 {
                        tangent[q][r] += kg[q][r];
                    }
                }
                fiber_geometric[f] = Some(geom_end);
            }
            let fg = frame3d::mat_t_vec(&fd.t, &ends);
            for (k, &d) in fd.dofs.iter().enumerate() {
                f_int_full[d] += fg[k];
            }
            fst_iter[f] = FrameStiffness { k_local: tangent, cond: None, k_node: tangent };
            trial_states[f] = Some(resp.trial_states);
            fiber_ends[f] = Some(ends);
        } else if pdelta {
            if fd.load_only {
                continue;
            }
            if linear_fst[f].cond.is_some() {
                return Err(format!(
                    "frame {}: P-Delta with fiber sections and end releases is not supported yet",
                    fd.name
                ));
            }
            let fl_linear = frame3d::mat_vec(&fd.k_local, &ul);
            let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
            let axial = 0.5 * ((fl_linear[6] - feq[6]) - (fl_linear[0] - feq[0]));
            let kg = frame3d::geometric_stiffness(fd.length, axial);
            let mut total_k = fd.k_local;
            for q in 0..12 {
                for r in 0..12 {
                    total_k[q][r] += kg[q][r];
                }
            }
            let total_end = frame3d::mat_vec(&total_k, &ul);
            let fg = frame3d::mat_t_vec(&fd.t, &total_end);
            for (k, &d) in fd.dofs.iter().enumerate() {
                f_int_full[d] += fg[k];
            }
            fst_iter[f] = FrameStiffness { k_local: total_k, cond: None, k_node: total_k };
        } else {
            let fs = &linear_fst[f];
            let fg = frame3d::mat_t_vec(&fd.t, &frame3d::mat_vec(&fs.k_node, &ul));
            for (k, &d) in fd.dofs.iter().enumerate() {
                f_int_full[d] += fg[k];
            }
        }
    }
    for a in area_data {
        let ue: [f64; 24] = a.dofs.map(|d| u_full[d]);
        for (row, &d) in a.k_global.iter().zip(&a.dofs) {
            f_int_full[d] += row.iter().zip(&ue).map(|(k, v)| k * v).sum::<f64>();
        }
    }
    for (li, link) in m.links.iter().enumerate() {
        let i = s.joint_index[&link.i];
        let j = s.joint_index[&link.j];
        let mut states = vec![LinkState::default(); link.components.len()];
        let mut tangents = vec![0.0; link.components.len()];
        for (ci, component) in link.components.iter().enumerate() {
            let d = component.component.index();
            let delta = u_full[6 * j + d] - u_full[6 * i + d];
            let out = link::response(component.law, delta, committed.links[li][ci]);
            f_int_full[6 * i + d] -= out.force;
            f_int_full[6 * j + d] += out.force;
            link_forces[li][d] = out.force;
            states[ci] = out.state;
            tangents[ci] = out.tangent;
        }
        trial_link_states[li] = states;
        link_tangents[li] = tangents;
    }
    for cable in &m.cables {
        let i = s.joint_index[&cable.i];
        let j = s.joint_index[&cable.j];
        let data = cable_data(s, cable);
        let ui = [u_full[6 * i], u_full[6 * i + 1], u_full[6 * i + 2]];
        let uj = [u_full[6 * j], u_full[6 * j + 1], u_full[6 * j + 2]];
        let (fj, _) = data.response(ui, uj);
        for d in 0..3 {
            f_int_full[6 * i + d] -= fj[d];
            f_int_full[6 * j + d] += fj[d];
        }
    }
    for (j, joint) in m.joints.iter().enumerate() {
        for (d, &kd) in joint.springs.iter().enumerate() {
            if kd != 0.0 {
                f_int_full[6 * j + d] += kd * u_full[6 * j + d];
            }
        }
    }
    let t_asm = Instant::now();
    let k_t = assemble_stiffness(s, map, frames, &fst_iter, area_data, Some(&link_tangents))?;
    manifest.timings.assembly_s += t_asm.elapsed().as_secs_f64();
    Ok(MaterialEval {
        f_int_red: map.reduce(&f_int_full),
        k_t,
        trial_states,
        trial_link_states,
        link_forces,
        fiber_ends,
        fiber_geometric,
        fst_iter,
    })
}

fn factor_timed(
    opts: &Options,
    k: &struktal_math::Csc,
    class: MatrixClass,
    manifest: &mut Manifest,
) -> Result<struktal_math::Factor, SolverError> {
    let t = Instant::now();
    let res = struktal_math::factorize(opts.backend, k, class, opts.memory_budget);
    manifest.timings.factorization_s += t.elapsed().as_secs_f64();
    res
}

fn solve_timed(factor: &struktal_math::Factor, rhs: &[f64], manifest: &mut Manifest) -> Vec<f64> {
    let t = Instant::now();
    let x = factor.solve(rhs);
    manifest.timings.solve_s += t.elapsed().as_secs_f64();
    x
}

fn build_bordered(k: &struktal_math::Csc, col: &[f64], row: &[f64], bottom: f64) -> Result<struktal_math::Csc, String> {
    let n = k.n;
    let mut tb = TripletBuilder::new(n + 1).map_err(|e| e.to_string())?;
    for c in 0..n {
        for (r, v) in k.column(c) {
            if v != 0.0 {
                tb.add(r, c, v).map_err(|e| e.to_string())?;
            }
        }
    }
    for i in 0..n {
        if col.get(i).is_some_and(|v| *v != 0.0) {
            tb.add(i, n, col[i]).map_err(|e| e.to_string())?;
        }
        if row.get(i).is_some_and(|v| *v != 0.0) {
            tb.add(n, i, row[i]).map_err(|e| e.to_string())?;
        }
    }
    if bottom != 0.0 {
        tb.add(n, n, bottom).map_err(|e| e.to_string())?;
    }
    Ok(tb.to_csc())
}

struct ControlOutcome {
    u: Vec<f64>,
    fiber_ends: Vec<Option<[f64; 12]>>,
    link_forces: Vec<[f64; 6]>,
    residual_relative: f64,
    iterations: u32,
    external_work: f64,
    load_factor: f64,
    controlled_displacement: Option<f64>,
    final_step_length: Option<f64>,
}

struct MaterialContext<'a> {
    s: &'a Snapshot,
    map: &'a DofMap,
    frames: &'a [FrameData],
    linear_fst: &'a [FrameStiffness],
    area_data: &'a [AreaData],
    cl: &'a CaseLoads,
    geometric: GeometricNonlinearity,
    opts: &'a Options,
    name: &'a str,
    max_iterations: u32,
    tolerance: f64,
}

enum ArcTrialFailure {
    Singular(SolverError),
    NoConvergence { iterations: u32, residual: f64 },
    Numerical(String),
}

struct ArcTrial {
    x: Vec<f64>,
    lambda: f64,
    trial_states: Vec<Option<Vec<FiberState>>>,
    trial_link_states: Vec<Vec<LinkState>>,
    link_forces: Vec<[f64; 6]>,
    fiber_ends: Vec<Option<[f64; 12]>>,
    iterations: u32,
    residual_relative: f64,
}

impl MaterialContext<'_> {
    fn evaluate(&self, committed: &MaterialState, x: &[f64], manifest: &mut Manifest) -> Result<MaterialEval, String> {
        evaluate_material(
            self.s,
            self.map,
            self.frames,
            self.linear_fst,
            self.area_data,
            self.cl,
            self.geometric,
            committed,
            x,
            manifest,
        )
    }

    fn solve_tangent(
        &self,
        k: &struktal_math::Csc,
        rhs: &[f64],
        manifest: &mut Manifest,
    ) -> Result<Vec<f64>, SolverError> {
        match factor_timed(self.opts, k, MatrixClass::Spd, manifest) {
            Ok(f) => Ok(solve_timed(&f, rhs, manifest)),
            Err(SolverError::NotPositiveDefinite { .. } | SolverError::Singular { .. }) => {
                let f = factor_timed(self.opts, k, MatrixClass::SymmetricIndefinite, manifest)?;
                Ok(solve_timed(&f, rhs, manifest))
            }
            Err(e) => Err(e),
        }
    }

    fn failed(&self, c: Completion, p: PhysicalStatus, msg: String) -> CaseResult {
        failed_case(self.name, "nonlinear_static", c, p, vec![msg])
    }

    #[allow(clippy::too_many_arguments)]
    fn arc_length_trial(
        &self,
        committed: &MaterialState,
        x0: &[f64],
        lambda0: f64,
        prev_inc: &Option<(Vec<f64>, f64)>,
        delta_l: f64,
        psi2: f64,
        f_ref: &[f64],
        f2: f64,
        manifest: &mut Manifest,
    ) -> Result<ArcTrial, ArcTrialFailure> {
        let n = self.map.n;
        let f_ref_norm = f2.sqrt();
        let eval0 = self.evaluate(committed, x0, manifest).map_err(ArcTrialFailure::Numerical)?;
        let (pred_dx, pred_dlam) = match self.solve_tangent(&eval0.k_t, f_ref, manifest) {
            Ok(du) => {
                if du.iter().any(|v| !v.is_finite()) {
                    return Err(ArcTrialFailure::Numerical(
                        "arc-length predictor produced a non-finite direction".into(),
                    ));
                }
                let p = (dot_vec(&du, &du) + psi2 * f2).sqrt();
                if p.is_finite() && p > 0.0 {
                    let sign = match prev_inc {
                        Some((prev_du, prev_dl)) => {
                            if dot_vec(prev_du, &du) + psi2 * f2 * prev_dl >= 0.0 {
                                1.0
                            } else {
                                -1.0
                            }
                        }
                        None => {
                            if dot_vec(&du, f_ref) >= 0.0 {
                                1.0
                            } else {
                                -1.0
                            }
                        }
                    };
                    let dlam = sign * delta_l / p;
                    let dx: Vec<f64> = du.iter().map(|v| dlam * v).collect();
                    (dx, dlam)
                } else {
                    match prev_inc {
                        Some((prev_du, prev_dl)) => {
                            let norm_prev = (dot_vec(prev_du, prev_du) + psi2 * f2 * prev_dl * prev_dl).sqrt();
                            if norm_prev > 0.0 {
                                let sc = delta_l / norm_prev;
                                (prev_du.iter().map(|v| sc * v).collect(), prev_dl * sc)
                            } else {
                                return Err(ArcTrialFailure::Numerical(
                                    "arc-length predictor has no usable direction".into(),
                                ));
                            }
                        }
                        None => {
                            return Err(ArcTrialFailure::Numerical(
                                "arc-length predictor is zero at the first step".into(),
                            ));
                        }
                    }
                }
            }
            Err(
                err @ (SolverError::NotPositiveDefinite { .. }
                | SolverError::Singular { .. }
                | SolverError::UnsupportedBackend { .. }),
            ) => {
                if let Some((prev_du, prev_dl)) = prev_inc {
                    let norm_prev = (dot_vec(prev_du, prev_du) + psi2 * f2 * prev_dl * prev_dl).sqrt();
                    if norm_prev > 0.0 {
                        let sc = delta_l / norm_prev;
                        (prev_du.iter().map(|v| sc * v).collect(), prev_dl * sc)
                    } else {
                        return Err(ArcTrialFailure::Singular(err));
                    }
                } else {
                    return Err(ArcTrialFailure::Singular(err));
                }
            }
            Err(other) => {
                return Err(ArcTrialFailure::Numerical(format!("arc-length tangent factorization failed: {other}")));
            }
        };
        let mut x = x0.to_vec();
        for (xi, d) in x.iter_mut().zip(&pred_dx) {
            *xi += d;
        }
        let mut lambda = lambda0 + pred_dlam;
        let mut iters = 0u32;
        loop {
            let eval = self.evaluate(committed, &x, manifest).map_err(ArcTrialFailure::Numerical)?;
            let r: Vec<f64> = (0..n).map(|i| lambda * f_ref[i] - eval.f_int_red[i]).collect();
            let scale = (lambda.abs() * f_ref_norm).max(norm2(&eval.f_int_red)).max(f64::MIN_POSITIVE);
            let rel = norm2(&r) / scale;
            let d: Vec<f64> = x.iter().zip(x0.iter()).map(|(a, b)| a - b).collect();
            let dl = lambda - lambda0;
            let d2 = dot_vec(&d, &d);
            let load_term = psi2 * f2 * dl * dl;
            let g = d2 + load_term - delta_l * delta_l;
            let g_scale = (delta_l * delta_l + d2 + load_term).max(f64::MIN_POSITIVE);
            let g_rel = g.abs() / g_scale;
            if iters >= 1 && rel <= self.tolerance && g_rel <= self.tolerance {
                return Ok(ArcTrial {
                    x,
                    lambda,
                    trial_states: eval.trial_states,
                    trial_link_states: eval.trial_link_states,
                    link_forces: eval.link_forces,
                    fiber_ends: eval.fiber_ends,
                    iterations: iters,
                    residual_relative: rel,
                });
            }
            if iters >= self.max_iterations {
                return Err(ArcTrialFailure::NoConvergence { iterations: iters, residual: rel });
            }
            if !rel.is_finite() || rel > 1e10 {
                return Err(ArcTrialFailure::NoConvergence { iterations: iters, residual: rel });
            }
            let row: Vec<f64> = d.iter().map(|v| 2.0 * v).collect();
            let col: Vec<f64> = f_ref.iter().map(|v| -v).collect();
            let bottom = 2.0 * psi2 * f2 * dl;
            let aug = build_bordered(&eval.k_t, &col, &row, bottom).map_err(ArcTrialFailure::Numerical)?;
            let mut rhs = vec![0.0; n + 1];
            rhs[..n].copy_from_slice(&r);
            rhs[n] = -g;
            let factor = match factor_timed(self.opts, &aug, MatrixClass::GeneralUnsymmetric, manifest) {
                Ok(f) => f,
                Err(
                    err @ (SolverError::NotPositiveDefinite { .. }
                    | SolverError::Singular { .. }
                    | SolverError::UnsupportedBackend { .. }),
                ) => {
                    return Err(ArcTrialFailure::Singular(err));
                }
                Err(other) => {
                    return Err(ArcTrialFailure::Numerical(format!(
                        "arc-length control factorization failed: {other}"
                    )));
                }
            };
            let sol = solve_timed(&factor, &rhs, manifest);
            iters += 1;
            if sol.iter().any(|v| !v.is_finite()) {
                return Err(ArcTrialFailure::Numerical("arc-length control produced a non-finite increment".into()));
            }
            for (xi, d) in x.iter_mut().zip(&sol[..n]) {
                *xi += d;
            }
            lambda += sol[n];
            if x.iter().any(|v| !v.is_finite()) || !lambda.is_finite() {
                return Err(ArcTrialFailure::Numerical("arc-length control produced non-finite state values".into()));
            }
        }
    }
}

/// Path-controlled nonlinear static analysis for material/fiber models
/// (decision 0046): direct displacement control and cylindrical arc-length
/// (OOFEM `nrsolver`/`calmls`), with an indefinite/unsymmetric backend for the
/// bordered Newton systems.
#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_controlled_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &CaseLoads,
    opts: &Options,
    name: &str,
    max_iterations: u32,
    tolerance: f64,
    steps: u32,
    control: &NonlinearControl,
    manifest: &mut Manifest,
) -> Result<ControlOutcome, CaseResult> {
    let ndof = 6 * s.model.joints.len();
    let f_ext_full = cl.f_full.clone();
    let f_ref_red = map.reduce(&f_ext_full);
    let f_ref_norm2 = dot_vec(&f_ref_red, &f_ref_red);
    let ctx = MaterialContext {
        s,
        map,
        frames,
        linear_fst,
        area_data,
        cl,
        geometric: GeometricNonlinearity::None,
        opts,
        name,
        max_iterations,
        tolerance,
    };
    if map.n == 0 {
        return Err(ctx.failed(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            format!("nonlinear static ({name}): path control needs at least one free degree of freedom"),
        ));
    }
    if f_ref_norm2 <= 0.0 || !f_ref_norm2.is_finite() {
        return Err(ctx.failed(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            format!("nonlinear static ({name}): path control needs a non-zero finite reference load vector"),
        ));
    }
    match control {
        NonlinearControl::Load => Err(ctx.failed(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "load control is handled by the load-stepping path".into(),
        )),
        NonlinearControl::Displacement { joint, component, target } => {
            let Some(&j) = s.joint_index.get(joint) else {
                return Err(ctx.failed(
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    format!("displacement control: unknown joint '{joint}'"),
                ));
            };
            let g = 6 * j + component.index();
            let eq_c = map.eq[g];
            if eq_c == usize::MAX {
                return Err(ctx.failed(
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    format!(
                        "displacement control: {} of joint '{joint}' is restrained or tied and cannot be controlled",
                        component.name()
                    ),
                ));
            }
            let f_ref_norm = f_ref_norm2.sqrt();
            let mut committed = initial_material_state(frames, &s.model.links);
            let mut x = vec![0.0; map.n];
            let mut lambda = 0.0_f64;
            let mut prev_u = vec![0.0; ndof];
            let mut prev_lambda = 0.0_f64;
            let mut external_work = 0.0_f64;
            let mut total_iters = 0u32;
            let mut final_res = 1.0_f64;
            let mut final_ends: Vec<Option<[f64; 12]>> = vec![None; frames.len()];
            let mut final_link_forces: Vec<[f64; 6]> = vec![[0.0; 6]; s.model.links.len()];
            let target_scale = target.abs().max(f64::MIN_POSITIVE);
            for step in 1..=steps {
                let target_k = target * f64::from(step) / f64::from(steps);
                let mut converged = false;
                let mut last_rel = f64::INFINITY;
                for _ in 0..max_iterations {
                    let eval = ctx
                        .evaluate(&committed, &x, manifest)
                        .map_err(|msg| ctx.failed(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
                    let r: Vec<f64> = (0..map.n).map(|i| lambda * f_ref_red[i] - eval.f_int_red[i]).collect();
                    let scale = (lambda.abs() * f_ref_norm).max(norm2(&eval.f_int_red)).max(f64::MIN_POSITIVE);
                    let rel = norm2(&r) / scale;
                    let g = target_k - x[eq_c];
                    let g_rel = g.abs() / target_scale;
                    last_rel = rel;
                    if rel <= tolerance && g_rel <= tolerance {
                        let mut eval = eval;
                        commit_material_state(&mut committed, &mut eval.trial_states, &mut eval.trial_link_states);
                        final_ends = eval.fiber_ends;
                        final_link_forces = eval.link_forces;
                        final_res = rel;
                        converged = true;
                        break;
                    }
                    let mut row = vec![0.0; map.n];
                    row[eq_c] = 1.0;
                    let col: Vec<f64> = f_ref_red.iter().map(|v| -v).collect();
                    let aug = build_bordered(&eval.k_t, &col, &row, 0.0)
                        .map_err(|msg| ctx.failed(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
                    let mut rhs = vec![0.0; map.n + 1];
                    rhs[..map.n].copy_from_slice(&r);
                    rhs[map.n] = g;
                    let factor = match factor_timed(opts, &aug, MatrixClass::GeneralUnsymmetric, manifest) {
                        Ok(f) => f,
                        Err(err) => {
                            let (c, p, msg) = match &err {
                                SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => (
                                    Completion::Partial,
                                    PhysicalStatus::PhysicalLimit,
                                    format!(
                                        "displacement control: control system is singular at step {step}/{steps} ({err}):                                          limit point or mechanism"
                                    ),
                                ),
                                other => (
                                    Completion::Error,
                                    PhysicalStatus::Indeterminate,
                                    format!(
                                        "displacement control: factorization failed at step {step}/{steps}: {other}"
                                    ),
                                ),
                            };
                            return Err(ctx.failed(c, p, msg));
                        }
                    };
                    let sol = solve_timed(&factor, &rhs, manifest);
                    total_iters += 1;
                    if sol.iter().any(|v| !v.is_finite()) {
                        return Err(ctx.failed(
                            Completion::Error,
                            PhysicalStatus::NumericalNonConvergence,
                            format!("displacement control: non-finite increment at step {step}/{steps}"),
                        ));
                    }
                    for (xi, d) in x.iter_mut().zip(&sol[..map.n]) {
                        *xi += d;
                    }
                    lambda += sol[map.n];
                    if !lambda.is_finite() {
                        return Err(ctx.failed(
                            Completion::Error,
                            PhysicalStatus::NumericalNonConvergence,
                            format!("displacement control: non-finite load factor at step {step}/{steps}"),
                        ));
                    }
                }
                if !converged {
                    return Err(ctx.failed(
                        Completion::Error,
                        PhysicalStatus::NumericalNonConvergence,
                        format!(
                            "displacement control: step {step}/{steps} did not converge in {max_iterations} iteration(s):                              relative residual {last_rel:e}, tolerance {tolerance:e}"
                        ),
                    ));
                }
                let u_full = map.expand(&x);
                let du: Vec<f64> = u_full.iter().zip(&prev_u).map(|(a, b)| a - b).collect();
                external_work += 0.5 * (prev_lambda + lambda) * dot_vec(&f_ext_full, &du);
                prev_u = u_full;
                prev_lambda = lambda;
            }
            let u = map.expand(&x);
            Ok(ControlOutcome {
                u,
                fiber_ends: final_ends,
                link_forces: final_link_forces,
                residual_relative: final_res,
                iterations: total_iters,
                external_work,
                load_factor: lambda,
                controlled_displacement: Some(x[eq_c]),
                final_step_length: None,
            })
        }
        NonlinearControl::ArcLength {
            psi,
            step_length,
            initial_step_length,
            min_step_length,
            required_iterations,
            max_restarts,
        } => {
            let psi2 = psi * psi;
            let f2 = f_ref_norm2;
            let mut committed = initial_material_state(frames, &s.model.links);
            let mut x = vec![0.0; map.n];
            let mut lambda = 0.0_f64;
            let mut prev_u = vec![0.0; ndof];
            let mut prev_lambda = 0.0_f64;
            let mut prev_inc: Option<(Vec<f64>, f64)> = None;
            let mut external_work = 0.0_f64;
            let mut total_iters = 0u32;
            let mut delta_l = initial_step_length.unwrap_or(*step_length);
            let mut final_ends: Vec<Option<[f64; 12]>> = vec![None; frames.len()];
            let mut final_link_forces: Vec<[f64; 6]> = vec![[0.0; 6]; s.model.links.len()];
            let mut final_res = 1.0_f64;
            for step in 1..=steps {
                let x0 = x.clone();
                let lambda0 = lambda;
                let mut restarts = 0u32;
                loop {
                    let trial = ctx
                        .arc_length_trial(&committed, &x0, lambda0, &prev_inc, delta_l, psi2, &f_ref_red, f2, manifest);
                    match trial {
                        Ok(t) => {
                            let ArcTrial {
                                x: x_new,
                                lambda: lambda_new,
                                mut trial_states,
                                mut trial_link_states,
                                link_forces,
                                fiber_ends,
                                iterations,
                                residual_relative,
                            } = t;
                            commit_material_state(&mut committed, &mut trial_states, &mut trial_link_states);
                            x = x_new;
                            lambda = lambda_new;
                            final_ends = fiber_ends;
                            final_link_forces = link_forces;
                            final_res = residual_relative;
                            total_iters += iterations;
                            let d_new: Vec<f64> = x.iter().zip(&x0).map(|(a, b)| a - b).collect();
                            prev_inc = Some((d_new, lambda - lambda0));
                            let u_full = map.expand(&x);
                            let du: Vec<f64> = u_full.iter().zip(&prev_u).map(|(a, b)| a - b).collect();
                            external_work += 0.5 * (prev_lambda + lambda) * dot_vec(&f_ext_full, &du);
                            prev_u = u_full;
                            prev_lambda = lambda;
                            let req = f64::from(*required_iterations);
                            let it = f64::from(iterations.max(1));
                            delta_l = if it > req { delta_l * req / it } else { delta_l * (req / it).sqrt().sqrt() };
                            if *min_step_length > 0.0 && delta_l < *min_step_length {
                                delta_l = *min_step_length;
                            }
                            if delta_l > *step_length {
                                delta_l = *step_length;
                            }
                            if !delta_l.is_finite() || delta_l <= 0.0 {
                                return Err(ctx.failed(
                                    Completion::Error,
                                    PhysicalStatus::Indeterminate,
                                    format!("arc-length control: invalid adjusted step length {delta_l:e}"),
                                ));
                            }
                            break;
                        }
                        Err(ArcTrialFailure::Singular(err)) => {
                            restarts += 1;
                            if restarts > *max_restarts {
                                return Err(ctx.failed(
                                    Completion::Partial,
                                    PhysicalStatus::PhysicalLimit,
                                    format!(
                                        "arc-length control: control matrix is singular at step {step}/{steps} ({err}):                                          limit point or bifurcation"
                                    ),
                                ));
                            }
                        }
                        Err(ArcTrialFailure::NoConvergence { iterations, residual }) => {
                            restarts += 1;
                            if restarts > *max_restarts {
                                return Err(ctx.failed(
                                    Completion::Error,
                                    PhysicalStatus::NumericalNonConvergence,
                                    format!(
                                        "arc-length control: step {step}/{steps} did not converge in {iterations}                                          iteration(s) after {max_restarts} restart(s): relative residual {residual:e},                                          tolerance {tolerance:e}"
                                    ),
                                ));
                            }
                        }
                        Err(ArcTrialFailure::Numerical(msg)) => {
                            return Err(ctx.failed(
                                Completion::Error,
                                PhysicalStatus::NumericalNonConvergence,
                                format!("arc-length control at step {step}/{steps}: {msg}"),
                            ));
                        }
                    }
                    delta_l *= 0.25;
                    if *min_step_length > 0.0 && delta_l < *min_step_length {
                        delta_l = *min_step_length;
                    }
                    if !delta_l.is_finite() || delta_l <= 0.0 {
                        return Err(ctx.failed(
                            Completion::Error,
                            PhysicalStatus::NumericalNonConvergence,
                            format!("arc-length control: step {step}/{steps} shrank to zero step length"),
                        ));
                    }
                }
            }
            let u = map.expand(&x);
            Ok(ControlOutcome {
                u,
                fiber_ends: final_ends,
                link_forces: final_link_forces,
                residual_relative: final_res,
                iterations: total_iters,
                external_work,
                load_factor: lambda,
                controlled_displacement: None,
                final_step_length: Some(delta_l),
            })
        }
    }
}

struct MaterialOutcome {
    u: Vec<f64>,
    fiber_ends: Vec<Option<[f64; 12]>>,
    link_forces: Vec<[f64; 6]>,
    fiber_geometric: Vec<Option<[f64; 12]>>,
    fst_case: Vec<FrameStiffness>,
    residual_relative: f64,
    iterations: u32,
    external_work: f64,
}

/// Newton-Raphson load stepping for material nonlinearity with fiber
/// sections (decision 0029). Frames without fibers, areas and springs stay
/// linear. With `geometric: PDelta` both fiber and elastic frames carry the
/// Hermite geometric stiffness from their current axial force (decision 0048).
/// A frame with fibers must not have releases; imposed displacements are
/// rejected by the caller before this runs.
#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_material_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    cl: &CaseLoads,
    opts: &Options,
    name: &str,
    geometric: GeometricNonlinearity,
    max_iterations: u32,
    tolerance: f64,
    steps: u32,
    manifest: &mut Manifest,
) -> Result<MaterialOutcome, CaseResult> {
    let m = &s.model;
    let ndof = 6 * m.joints.len();
    let ctx =
        MaterialContext { s, map, frames, linear_fst, area_data, cl, geometric, opts, name, max_iterations, tolerance };
    let mut committed = initial_material_state(frames, &s.model.links);
    let mut x = vec![0.0; map.n];
    let mut total_iters = 0u32;
    let mut prev_u = vec![0.0; ndof];
    let mut prev_lambda = 0.0;
    let mut external_work = 0.0;
    let f_ext_full = cl.f_full.clone();
    let f_ref_red = map.reduce(&f_ext_full);
    let mut final_eval: Option<MaterialEval> = None;
    let mut final_residual = 0.0_f64;

    for step in 1..=steps {
        let lambda = f64::from(step) / f64::from(steps);
        let mut converged = false;
        let mut last_rel = f64::INFINITY;
        for _ in 0..max_iterations {
            let mut eval = ctx.evaluate(&committed, &x, manifest).map_err(|msg| {
                failed_case(name, "nonlinear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg])
            })?;
            let r_red: Vec<f64> = f_ref_red.iter().zip(&eval.f_int_red).map(|(f, i)| lambda * f - i).collect();
            let scale = (lambda.abs() * norm2(&f_ref_red)).max(norm2(&eval.f_int_red)).max(f64::MIN_POSITIVE);
            let rel = norm2(&r_red) / scale;
            last_rel = rel;
            if rel <= tolerance {
                commit_material_state(&mut committed, &mut eval.trial_states, &mut eval.trial_link_states);
                final_eval = Some(eval);
                final_residual = rel;
                converged = true;
                break;
            }
            if map.n == 0 {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!("nonlinear static (material): residual {rel:e} with no free degrees of freedom")],
                ));
            }
            let factor_t = match factor_timed(opts, &eval.k_t, MatrixClass::Spd, manifest) {
                Ok(f) => f,
                Err(err) => {
                    let (c, p, msg) = match &err {
                        SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => (
                            Completion::Partial,
                            PhysicalStatus::PhysicalLimit,
                            format!(
                                "nonlinear static (material{}): tangent stiffness is singular or not positive definite \
                                 at load step {step}/{steps} ({err}): collapse or instability",
                                if geometric == GeometricNonlinearity::PDelta { ", P-Delta" } else { "" }
                            ),
                        ),
                        other => (
                            Completion::Error,
                            PhysicalStatus::Indeterminate,
                            format!(
                                "nonlinear static (material): factorization failed at load step {step}/{steps}: {other}"
                            ),
                        ),
                    };
                    return Err(failed_case(name, "nonlinear_static", c, p, vec![msg]));
                }
            };
            let dx = solve_timed(&factor_t, &r_red, manifest);
            total_iters += 1;
            if dx.iter().any(|v| !v.is_finite()) {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!("nonlinear static (material): non-finite increment at load step {step}/{steps}")],
                ));
            }
            for (xi, d) in x.iter_mut().zip(&dx) {
                *xi += d;
            }
        }
        if !converged {
            return Err(failed_case(
                name,
                "nonlinear_static",
                Completion::Error,
                PhysicalStatus::NumericalNonConvergence,
                vec![format!(
                    "nonlinear static (material): load step {step}/{steps} did not converge in {max_iterations} \
                     iteration(s): relative residual {last_rel:e}, tolerance {tolerance:e}"
                )],
            ));
        }
        let u_full = map.expand(&x);
        let dot = f_ext_full.iter().zip(u_full.iter().zip(&prev_u)).map(|(f, (a, b))| f * (a - b)).sum::<f64>();
        external_work += 0.5 * (prev_lambda + lambda) * dot;
        prev_u = u_full;
        prev_lambda = lambda;
    }
    let last = final_eval.expect("at least one converged load step");
    Ok(MaterialOutcome {
        u: map.expand(&x),
        fiber_ends: last.fiber_ends,
        link_forces: last.link_forces,
        fiber_geometric: last.fiber_geometric,
        fst_case: last.fst_iter,
        residual_relative: final_residual,
        iterations: total_iters,
        external_work,
    })
}

#[derive(Clone)]
struct CorotFrameEnds {
    /// Global nodal internal force of the element (12 DOFs).
    global: [f64; 12],
    /// Element end forces in the current co-rotated local axes.
    local: [f64; 12],
}

struct CorotEval {
    f_int_red: Vec<f64>,
    k_t: struktal_math::Csc,
    trial_states: Vec<Option<Vec<FiberState>>>,
    frame_ends: Vec<CorotFrameEnds>,
}

struct CorotOutcome {
    u: Vec<f64>,
    frame_ends: Vec<CorotFrameEnds>,
    residual_relative: f64,
    iterations: u32,
    steps: u32,
    external_work: f64,
}

fn corot_geometry(fd: &FrameData) -> CorotGeometry {
    let xj = [0, 1, 2].map(|k| fd.xi[k] + fd.length * fd.axes[0][k]);
    CorotGeometry::new(fd.xi, xj, fd.axes)
}

fn add_reduced_frame_matrix(
    map: &DofMap,
    dofs: &[usize; 12],
    k: &Mat12,
    tb: &mut TripletBuilder,
) -> Result<(), String> {
    if map.has_tied_dof(dofs) {
        let r = map.reduced_element(dofs, k);
        let size = r.eqs.len();
        for (a, &ea) in r.eqs.iter().enumerate() {
            for (b, &eb) in r.eqs.iter().enumerate() {
                let v = r.k[a * size + b];
                if v != 0.0 {
                    tb.add(ea, eb, v).map_err(|e| e.to_string())?;
                }
            }
        }
        return Ok(());
    }
    for (row, &da) in k.iter().zip(dofs) {
        for &(ea, ca) in map.terms(da) {
            for (&kab, &db) in row.iter().zip(dofs) {
                if kab == 0.0 {
                    continue;
                }
                let v = ca * kab;
                for &(eb, cb) in map.terms(db) {
                    tb.add(ea, eb, v * cb).map_err(|e| e.to_string())?;
                }
            }
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn evaluate_corotational(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    committed: &[Option<Vec<FiberState>>],
    x: &[f64],
    manifest: &mut Manifest,
) -> Result<CorotEval, String> {
    let m = &s.model;
    let ndof = 6 * m.joints.len();
    let u_full = map.expand(x);
    let mut f_int_full = vec![0.0; ndof];
    let mut trial_states: Vec<Option<Vec<FiberState>>> = vec![None; frames.len()];
    let mut frame_ends: Vec<CorotFrameEnds> = Vec::with_capacity(frames.len());
    let mut tb = TripletBuilder::new(map.n).map_err(|e| e.to_string())?;
    let t_asm = Instant::now();
    for (f, fd) in frames.iter().enumerate() {
        if fd.load_only || fd.release.is_some() || fd.tension_only || fd.compression_only {
            return Err(format!(
                "frame {}: corotational analysis does not support load-only, released or tension/compression-only frames",
                fd.name
            ));
        }
        let geom = corot_geometry(fd);
        let ue: [f64; 12] = fd.dofs.map(|d| u_full[d]);
        let q0 = corotational::local_deformation(&geom, &ue);
        let (local_force, local_tangent) = if let Some(ff) = &fd.fiber {
            let resp = fibers::fiber_element_response(
                fd.length,
                ff.material,
                ff.g,
                ff.j,
                &ff.fibers,
                committed[f].as_ref().expect("fiber state"),
                &q0,
            );
            trial_states[f] = Some(resp.trial_states);
            (resp.end_forces, resp.tangent)
        } else {
            (frame3d::mat_vec(&fd.k_local, &q0), fd.k_local)
        };
        let response = corotational::response(&geom, &ue, &local_force, &local_tangent);
        for (k, &d) in fd.dofs.iter().enumerate() {
            f_int_full[d] += response.force[k];
        }
        add_reduced_frame_matrix(map, &fd.dofs, &response.tangent, &mut tb)?;
        frame_ends.push(CorotFrameEnds { global: response.force, local: local_force });
    }
    for (j, joint) in m.joints.iter().enumerate() {
        for (d, &kd) in joint.springs.iter().enumerate() {
            if kd == 0.0 {
                continue;
            }
            let g = 6 * j + d;
            f_int_full[g] += kd * u_full[g];
            for &(ea, ca) in map.terms(g) {
                for &(eb, cb) in map.terms(g) {
                    tb.add(ea, eb, ca * cb * kd).map_err(|e| e.to_string())?;
                }
            }
        }
    }
    let k_t = tb.to_csc();
    manifest.timings.assembly_s += t_asm.elapsed().as_secs_f64();
    Ok(CorotEval { f_int_red: map.reduce(&f_int_full), k_t, trial_states, frame_ends })
}

/// Co-rotational large-displacement static analysis (decision 0048): Newton
/// load stepping with a consistent co-rotational tangent, fiber material
/// commitment per converged step and adaptive load-step cutback when a full
/// Newton attempt does not converge. No stiffness is added or hidden.
#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_corotational_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    cl: &CaseLoads,
    opts: &Options,
    name: &str,
    max_iterations: u32,
    tolerance: f64,
    steps: u32,
    manifest: &mut Manifest,
) -> Result<CorotOutcome, CaseResult> {
    let m = &s.model;
    let ndof = 6 * m.joints.len();
    if !m.areas.is_empty() {
        return Err(failed_case(
            name,
            "nonlinear_static",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["corotational analysis with area elements is not supported yet".into()],
        ));
    }
    if frames.iter().any(|fd| fd.tension_only || fd.compression_only) {
        return Err(failed_case(
            name,
            "nonlinear_static",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["corotational analysis with tension/compression-only frames is not supported yet".into()],
        ));
    }
    if frames.iter().any(|fd| fd.load_only || fd.release.is_some()) {
        return Err(failed_case(
            name,
            "nonlinear_static",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["corotational analysis with load-only or released frames is not supported yet".into()],
        ));
    }
    if cl.imposed.iter().any(|&v| v != 0.0) {
        return Err(failed_case(
            name,
            "nonlinear_static",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["corotational analysis with imposed joint displacements is not supported yet".into()],
        ));
    }
    if cl.span.iter().any(|sp| {
        sp.uniform.iter().any(|v| *v != 0.0)
            || !sp.points.is_empty()
            || !sp.segments.is_empty()
            || !sp.moments.is_empty()
            || !sp.moment_segments.is_empty()
    }) {
        return Err(failed_case(
            name,
            "nonlinear_static",
            Completion::Error,
            PhysicalStatus::Indeterminate,
            vec!["corotational analysis with frame span loads is not supported yet: use joint loads".into()],
        ));
    }
    let mut committed = initial_fiber_states(frames);
    let mut x = vec![0.0; map.n];
    let mut total_iters = 0u32;
    let mut prev_u = vec![0.0; ndof];
    let mut prev_lambda = 0.0_f64;
    let mut external_work = 0.0_f64;
    let f_ext_full = cl.f_full.clone();
    let f_ref_red = map.reduce(&f_ext_full);
    let base_increment = 1.0 / f64::from(steps.max(1));
    let mut increment = base_increment;
    let mut lambda_done = 0.0_f64;
    let mut accepted_steps = 0u32;
    let mut cutbacks = 0u32;
    const MAX_CUTBACKS: u32 = 30;
    let mut final_frames: Vec<CorotFrameEnds> = Vec::new();
    let mut final_residual = 0.0_f64;
    let mut final_rel_error = 0.0_f64;

    while lambda_done < 1.0 - 1e-15 {
        let lambda_try = (lambda_done + increment).min(1.0);
        let relative_at = |ev: &CorotEval, lambda: f64| -> f64 {
            let r_red: Vec<f64> = f_ref_red.iter().zip(&ev.f_int_red).map(|(f, i)| lambda * f - i).collect();
            let scale = (lambda.abs() * norm2(&f_ref_red)).max(norm2(&ev.f_int_red)).max(f64::MIN_POSITIVE);
            norm2(&r_red) / scale
        };
        let mut x_attempt = x.clone();
        let mut eval = evaluate_corotational(s, map, frames, &committed, &x_attempt, manifest).map_err(|msg| {
            failed_case(name, "nonlinear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg])
        })?;
        let mut attempt_ok = false;
        let mut last_rel = f64::INFINITY;
        let mut final_eval_frames: Vec<CorotFrameEnds> = Vec::new();
        for it in 0..max_iterations {
            let rel = relative_at(&eval, lambda_try);
            last_rel = rel;
            if rel <= tolerance {
                commit_trial_states(&mut committed, &mut eval.trial_states);
                final_eval_frames = eval.frame_ends;
                final_rel_error = rel;
                attempt_ok = true;
                break;
            }
            if map.n == 0 {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!("nonlinear static (corotational): residual {rel:e} with no free degrees of freedom")],
                ));
            }
            // Semismooth Newton can leave the neighbourhood of the equilibrium
            // when a load increment crosses many fiber yield boundaries. Abort
            // the attempt early and halve the load increment instead of
            // spending the whole iteration budget on a diverging path.
            let xnorm = norm2(&x_attempt);
            if (it >= 6 && rel > 0.5) || rel > 10.0 || xnorm > 1e8 || !xnorm.is_finite() {
                break;
            }
            let r_red: Vec<f64> = f_ref_red.iter().zip(&eval.f_int_red).map(|(f, i)| lambda_try * f - i).collect();
            let dx = match factor_timed(opts, &eval.k_t, MatrixClass::Spd, manifest) {
                Ok(factor) => solve_timed(&factor, &r_red, manifest),
                Err(err @ (SolverError::NotPositiveDefinite { .. } | SolverError::Singular { .. })) => {
                    match factor_timed(opts, &eval.k_t, MatrixClass::SymmetricIndefinite, manifest) {
                        Ok(factor) => solve_timed(&factor, &r_red, manifest),
                        Err(inner) => {
                            let (c, p, msg) = match &inner {
                                SolverError::Singular { .. } => (
                                    Completion::Partial,
                                    PhysicalStatus::PhysicalLimit,
                                    format!(
                                        "nonlinear static (corotational): tangent stiffness is singular at load step \
                                         {lambda_try:.6} ({inner}): limit point or collapse"
                                    ),
                                ),
                                SolverError::NotPositiveDefinite { .. } => (
                                    Completion::Partial,
                                    PhysicalStatus::PhysicalLimit,
                                    format!(
                                        "nonlinear static (corotational): tangent stiffness is not positive definite \
                                         at load factor {lambda_try:.6} ({inner}): unstable equilibrium or collapse"
                                    ),
                                ),
                                other => (
                                    Completion::Error,
                                    PhysicalStatus::Indeterminate,
                                    format!(
                                        "nonlinear static (corotational): factorization failed at load factor \
                                         {lambda_try:.6}: {other} (first error: {err})"
                                    ),
                                ),
                            };
                            return Err(failed_case(name, "nonlinear_static", c, p, vec![msg]));
                        }
                    }
                }
                Err(other) => {
                    return Err(failed_case(
                        name,
                        "nonlinear_static",
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec![format!(
                            "nonlinear static (corotational): factorization failed at load factor {lambda_try:.6}: {other}"
                        )],
                    ));
                }
            };
            total_iters += 1;
            if dx.iter().any(|v| !v.is_finite()) {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!(
                        "nonlinear static (corotational): non-finite increment at load factor {lambda_try:.6}"
                    )],
                ));
            }
            for (xi, d) in x_attempt.iter_mut().zip(&dx) {
                *xi += d;
            }
            eval = evaluate_corotational(s, map, frames, &committed, &x_attempt, manifest).map_err(|msg| {
                failed_case(name, "nonlinear_static", Completion::Error, PhysicalStatus::Indeterminate, vec![msg])
            })?;
        }
        if attempt_ok {
            x = x_attempt;
            lambda_done = lambda_try;
            accepted_steps += 1;
            final_frames = final_eval_frames;
            final_residual = final_rel_error;
            let u_full = map.expand(&x);
            let dot = f_ext_full.iter().zip(u_full.iter().zip(&prev_u)).map(|(f, (a, b))| f * (a - b)).sum::<f64>();
            external_work += 0.5 * (prev_lambda + lambda_done) * dot;
            prev_u = u_full;
            prev_lambda = lambda_done;
            if lambda_done >= 1.0 - 1e-15 {
                break;
            }
            increment = (increment * 2.0).min(base_increment);
        } else {
            cutbacks += 1;
            if cutbacks > MAX_CUTBACKS {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!(
                        "nonlinear static (corotational): could not converge at load factor {lambda_try:.6} after \
                         {MAX_CUTBACKS} load-step cutback(s): relative residual {last_rel:e}, tolerance {tolerance:e}"
                    )],
                ));
            }
            increment *= 0.5;
            if !increment.is_finite() || increment < 1e-12 {
                return Err(failed_case(
                    name,
                    "nonlinear_static",
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    vec![format!(
                        "nonlinear static (corotational): load increment shrank to zero at load factor {lambda_try:.6}: \
                         relative residual {last_rel:e}"
                    )],
                ));
            }
        }
    }
    Ok(CorotOutcome {
        u: map.expand(&x),
        frame_ends: final_frames,
        residual_relative: final_residual,
        iterations: total_iters,
        steps: accepted_steps,
        external_work,
    })
}

#[derive(Default)]
struct PushoverTimings {
    assembly_s: f64,
    factorization_s: f64,
    solve_s: f64,
}

struct PushoverStop {
    status: &'static str,
    message: String,
    stiffness_ratio: Option<f64>,
}

enum PushoverFailure {
    Collapse(PushoverStop),
    Numerical(String),
}

struct PushoverOutcome {
    u: Vec<f64>,
    f_ends: Vec<[f64; 12]>,
    load_factor: f64,
    push_steps: f64,
    status: String,
    active_hinges: usize,
    stiffness_ratio: Option<f64>,
    hinge_events: Vec<HingeEvent>,
    external_work: f64,
    message: String,
    warnings: Vec<String>,
    timings: PushoverTimings,
}

struct PushoverProblem<'a> {
    s: &'a Snapshot,
    map: &'a DofMap,
    frames: &'a [FrameData],
    area_data: &'a [AreaData],
    opts: &'a Options,
    /// Reduced global nodal force vector of one unit of the push pattern.
    push_red: &'a [f64],
    /// Local equivalent nodal loads of the full push pattern per frame.
    feq_push: &'a [[f64; 12]],
}

fn active_hinge_set(frames: &[FrameData], f_ends: &[[f64; 12]]) -> BTreeSet<(usize, u8)> {
    let mut out = BTreeSet::new();
    for (f, fd) in frames.iter().enumerate() {
        let Some(y) = fd.plastic else { continue };
        for end in 0..2u8 {
            if y.is_plastic_end(&f_ends[f], end as usize) {
                out.insert((f, end));
            }
        }
    }
    out
}

/// Active hinge gradient columns for one frame end pair, in end order (I then J).
fn active_hinge_columns(y: &SteelYield, f_end: &[f64; 12], reverse_i: bool, reverse_j: bool) -> Vec<(u8, [f64; 12])> {
    let mut out = Vec::with_capacity(2);
    if !reverse_i && y.is_plastic_end(f_end, 0) {
        let [fx, my, mz] = plasticity::end_forces(f_end, 0);
        out.push((0, plasticity::gradient_column(y.gradient6(fx, my, mz), 0)));
    }
    if !reverse_j && y.is_plastic_end(f_end, 1) {
        let [fx, my, mz] = plasticity::end_forces(f_end, 1);
        out.push((1, plasticity::gradient_column(y.gradient6(fx, my, mz), 1)));
    }
    out
}

fn dot_vec(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// One adaptive pushover increment, ported from PyNiteFEA 3.3.0
/// `Analysis._pushover_step` (MIT license, decision 0045). Returns the
/// accepted fraction of the attempted increment. The tentative force and
/// displacement updates are committed only when no hinge unloads and no
/// force point overshoots the yield surface.
#[allow(clippy::too_many_arguments)]
fn pushover_step(
    p: &PushoverProblem,
    f_ends: &mut [[f64; 12]],
    u_state: &mut [f64],
    reverse_i: &mut [bool],
    reverse_j: &mut [bool],
    attempt_scale: f64,
    max_iterations: u32,
    mechanism_tol: f64,
    k0: &mut Option<f64>,
    last_ratio: &mut Option<f64>,
    timings: &mut PushoverTimings,
) -> Result<f64, PushoverFailure> {
    // Every hinge starts each step free to continue plastic flow; hinges that
    // unload during a trial stay flagged elastic until the step is accepted.
    reverse_i.fill(false);
    reverse_j.fill(false);
    let mut step_ratio = 1.0_f64;
    let mut iter_count = 0u32;
    let mut last_reasons: Vec<String> = Vec::new();

    loop {
        iter_count += 1;
        if iter_count > max_iterations {
            let reasons = if last_reasons.is_empty() {
                "non-convergent step validation checks".to_string()
            } else {
                last_reasons.join("; ")
            };
            return Err(PushoverFailure::Numerical(format!(
                "pushover step did not converge after {max_iterations} retries ({reasons})"
            )));
        }

        // Hinge gradients and tangent stiffness (elastic + plastic reduction).
        let mut active_cols: Vec<Vec<(u8, [f64; 12])>> = Vec::with_capacity(p.frames.len());
        let mut tangent_fst: Vec<FrameStiffness> = Vec::with_capacity(p.frames.len());
        for (f, fd) in p.frames.iter().enumerate() {
            let active = match fd.plastic {
                Some(y) => active_hinge_columns(&y, &f_ends[f], reverse_i[f], reverse_j[f]),
                None => Vec::new(),
            };
            let cols: Vec<[f64; 12]> = active.iter().map(|(_, g)| *g).collect();
            let ke = &fd.k_local;
            let km = plasticity::plastic_reduction(ke, &cols);
            let mut kt = *ke;
            for i in 0..12 {
                for j in 0..12 {
                    kt[i][j] += km[i][j];
                }
            }
            tangent_fst.push(FrameStiffness { k_local: kt, cond: None, k_node: kt });
            active_cols.push(active);
        }

        let t_asm = Instant::now();
        let k_tan = assemble_stiffness(p.s, p.map, p.frames, &tangent_fst, p.area_data, None)
            .map_err(PushoverFailure::Numerical)?;
        timings.assembly_s += t_asm.elapsed().as_secs_f64();

        let scale = step_ratio * attempt_scale;
        let delta_p: Vec<f64> = p.push_red.iter().map(|v| scale * v).collect();
        let dx = if p.map.n == 0 {
            Vec::new()
        } else {
            let t_fact = Instant::now();
            let factor = match struktal_math::factorize(p.opts.backend, &k_tan, MatrixClass::Spd, p.opts.memory_budget)
            {
                Ok(f) => f,
                Err(err) => {
                    return match &err {
                        SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => {
                            Err(PushoverFailure::Collapse(PushoverStop {
                                status: "mechanism",
                                message: format!(
                                    "plastic hinges formed a collapse mechanism: the tangent stiffness became singular ({err})"
                                ),
                                stiffness_ratio: None,
                            }))
                        }
                        other => Err(PushoverFailure::Numerical(format!("pushover factorization failed: {other}"))),
                    };
                }
            };
            timings.factorization_s += t_fact.elapsed().as_secs_f64();
            let t_solve = Instant::now();
            let x = factor.solve(&delta_p);
            timings.solve_s += t_solve.elapsed().as_secs_f64();
            if x.iter().any(|v| !v.is_finite()) {
                return Err(PushoverFailure::Numerical("non-finite pushover displacement increment".into()));
            }
            x
        };

        // Stiffness along the pushover pattern (PyNiteFEA
        // `Analysis._check_pushover_stiffness`, McGuire Eq. 12.26).
        let load_norm = dot_vec(&delta_p, &delta_p);
        if load_norm > 0.0 {
            let work = dot_vec(&delta_p, &dx);
            if work <= 0.0 {
                let ratio = k0.map(|v| (load_norm / work) / v);
                return Err(PushoverFailure::Collapse(PushoverStop {
                    status: "limit_point",
                    message: "the structure reached a stability limit point (its tangent stiffness along the \
                              pushover load pattern is no longer positive)"
                        .into(),
                    stiffness_ratio: ratio.or(*last_ratio),
                }));
            }
            let k_along = load_norm / work;
            match *k0 {
                None => *k0 = Some(k_along),
                Some(k0_value) => {
                    let ratio = k_along / k0_value;
                    *last_ratio = Some(ratio);
                    if ratio < mechanism_tol {
                        return Err(PushoverFailure::Collapse(PushoverStop {
                            status: "mechanism",
                            message: format!(
                                "plastic hinges formed a collapse mechanism (its tangent stiffness along the \
                                 pushover load pattern dropped to {ratio:.2e} of its initial value)"
                            ),
                            stiffness_ratio: Some(ratio),
                        }));
                    }
                }
            }
        }

        let du_trial = p.map.expand(&dx);

        // Trial local force increments and the plastic flow magnitudes of hinges.
        let mut df_trial = vec![[0.0; 12]; p.frames.len()];
        let mut reversal_locations: Vec<String> = Vec::new();
        for (f, fd) in p.frames.iter().enumerate() {
            let ue: [f64; 12] = fd.dofs.map(|d| du_trial[d]);
            let ul = frame3d::mat_vec(&fd.t, &ue);
            let mut df = frame3d::mat_vec(&tangent_fst[f].k_node, &ul);
            for (k, slot) in df.iter_mut().enumerate() {
                *slot -= scale * p.feq_push[f][k];
            }
            df_trial[f] = df;
            if !active_cols[f].is_empty() {
                let cols: Vec<[f64; 12]> = active_cols[f].iter().map(|(_, g)| *g).collect();
                let lambdas = plasticity::plastic_deformation(&fd.k_local, &cols, &ul);
                for (idx, &(end, _)) in active_cols[f].iter().enumerate() {
                    if lambdas[idx] < 0.0 {
                        if end == 0 {
                            reverse_i[f] = true;
                        } else {
                            reverse_j[f] = true;
                        }
                        reversal_locations.push(format!("{} {}-end", fd.name, if end == 0 { "i" } else { "j" }));
                    }
                }
            }
        }
        if !reversal_locations.is_empty() {
            last_reasons = vec![format!("plastic hinge unloading at {}", reversal_locations.join(", "))];
            continue;
        }

        // Yield surface overshoot: shrink the step so the hinge forms at its end.
        let mut tau_min = 1.01_f64;
        for (f, fd) in p.frames.iter().enumerate() {
            let Some(y) = fd.plastic else { continue };
            for end in 0..2 {
                let f0 = plasticity::end_forces(&f_ends[f], end);
                let df_end = plasticity::end_forces(&df_trial[f], end);
                let old_phi = y.phi(f0[0], f0[1], f0[2]);
                let new_phi = y.phi(f0[0] + df_end[0], f0[1] + df_end[1], f0[2] + df_end[2]);
                if old_phi < 1.0 - PLASTIC_TOL && new_phi > 1.0 {
                    let tau = plasticity::yield_fraction(&y, f0, df_end);
                    if tau < tau_min {
                        tau_min = tau;
                    }
                }
            }
        }
        if tau_min <= 1.0 && (tau_min * 1000.0).round() / 1000.0 < 1.0 {
            step_ratio *= tau_min;
            last_reasons = vec!["yield surface overshoot".into()];
            if step_ratio < 1e-12 {
                return Err(PushoverFailure::Numerical(format!(
                    "pushover step shrank to a zero increment (yield fraction {tau_min:e})"
                )));
            }
            continue;
        }

        // Trial accepted: commit.
        for f in 0..p.frames.len() {
            for k in 0..12 {
                f_ends[f][k] += df_trial[f][k];
            }
        }
        for (i, v) in u_state.iter_mut().enumerate() {
            *v += du_trial[i];
        }
        return Ok(step_ratio);
    }
}

#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_pushover_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    opts: &Options,
    name: &str,
    preload_pats: &[(usize, f64)],
    push_pats: &[(usize, f64)],
    steps: u32,
    max_iterations: u32,
    mechanism_tol: f64,
    auto_forces: &HashMap<usize, Vec<f64>>,
) -> Result<PushoverOutcome, CaseResult> {
    let mut timings = PushoverTimings::default();

    let cl_pre = build_case_loads(s, frames, linear_fst, area_data, preload_pats, auto_forces);
    let cl_push = build_case_loads(s, frames, linear_fst, area_data, push_pats, auto_forces);
    let feq_from = |cl: &CaseLoads| -> Vec<[f64; 12]> {
        frames
            .iter()
            .enumerate()
            .map(|(f, fd)| frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]))
            .collect()
    };
    let feq_pre = feq_from(&cl_pre);
    let feq_push = feq_from(&cl_push);
    let push_red = map.reduce(&cl_push.f_full);

    // Preload in full, first order.
    let mut pre_rhs = map.reduce(&cl_pre.f_full);
    for v in &mut pre_rhs {
        if !v.is_finite() {
            return Err(failed_case(
                name,
                "pushover",
                Completion::Error,
                PhysicalStatus::Indeterminate,
                vec!["pushover preload contains non-finite values".into()],
            ));
        }
    }
    let t_asm = Instant::now();
    let k_pre = match assemble_stiffness(s, map, frames, linear_fst, area_data, None) {
        Ok(k) => k,
        Err(msg) => {
            return Err(failed_case(name, "pushover", Completion::Error, PhysicalStatus::Indeterminate, vec![msg]));
        }
    };
    timings.assembly_s += t_asm.elapsed().as_secs_f64();
    let x0 = if map.n == 0 {
        Vec::new()
    } else {
        let t_fact = Instant::now();
        let factor = match struktal_math::factorize(opts.backend, &k_pre, MatrixClass::Spd, opts.memory_budget) {
            Ok(f) => f,
            Err(err) => {
                return Err(failed_case(
                    name,
                    "pushover",
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec![format!("pushover preload factorization failed: {err}")],
                ));
            }
        };
        timings.factorization_s += t_fact.elapsed().as_secs_f64();
        let t_solve = Instant::now();
        let x = factor.solve(&pre_rhs);
        timings.solve_s += t_solve.elapsed().as_secs_f64();
        x
    };
    let mut u_state = map.expand(&x0);
    let mut f_ends = vec![[0.0; 12]; frames.len()];
    for (f, fd) in frames.iter().enumerate() {
        let ue: [f64; 12] = fd.dofs.map(|d| u_state[d]);
        let ul = frame3d::mat_vec(&fd.t, &ue);
        let ku = frame3d::mat_vec(&fd.k_local, &ul);
        for k in 0..12 {
            f_ends[f][k] = ku[k] - feq_pre[f][k];
        }
    }

    let p = PushoverProblem { s, map, frames, area_data, opts, push_red: &push_red, feq_push: &feq_push };

    let mut hinges = active_hinge_set(frames, &f_ends);
    let mut hinge_events: Vec<HingeEvent> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    if !hinges.is_empty() {
        warnings.push(format!(
            "the preload yields {} member end(s) before any pushover load is applied; they are treated as plastic hinges from the start",
            hinges.len()
        ));
    }

    let base = steps as f64;
    let mut step_num = 1u32;
    let mut lambda = 0.0_f64;
    let mut k0: Option<f64> = None;
    let mut last_ratio: Option<f64> = None;
    let mut reverse_i = vec![false; frames.len()];
    let mut reverse_j = vec![false; frames.len()];
    let mut external_work = 0.5 * dot_vec(&u_state, &cl_pre.f_full);
    let mut status = "completed".to_string();
    let mut message = "Full pushover load applied.".to_string();
    let mut collapse_ratio: Option<f64> = None;

    'outer: while (lambda * 1e8).round() / 1e8 < 1.0 {
        let mut cumulative = 0.0_f64;
        loop {
            let remaining = 1.0 - cumulative;
            let attempt_scale = remaining / base;
            let u_before = u_state.clone();
            let step_res = pushover_step(
                &p,
                &mut f_ends,
                &mut u_state,
                &mut reverse_i,
                &mut reverse_j,
                attempt_scale,
                max_iterations,
                mechanism_tol,
                &mut k0,
                &mut last_ratio,
                &mut timings,
            );
            match step_res {
                Ok(accepted_ratio) => {
                    cumulative += remaining * accepted_ratio;
                    let lambda_old = lambda;
                    let lambda_new = ((step_num - 1) as f64 + cumulative) / base;
                    lambda = lambda_new;
                    let du: Vec<f64> = u_state.iter().zip(&u_before).map(|(a, b)| a - b).collect();
                    let work_inc =
                        dot_vec(&cl_pre.f_full, &du) + 0.5 * (lambda_old + lambda_new) * dot_vec(&cl_push.f_full, &du);
                    external_work += work_inc;
                    let new_hinges = active_hinge_set(frames, &f_ends);
                    for (f, end) in new_hinges.difference(&hinges) {
                        hinge_events.push(HingeEvent {
                            frame: frames[*f].name.clone(),
                            end: if *end == 0 { "i".into() } else { "j".into() },
                            event: "formed".into(),
                            load_factor: lambda_new,
                        });
                    }
                    for (f, end) in hinges.difference(&new_hinges) {
                        hinge_events.push(HingeEvent {
                            frame: frames[*f].name.clone(),
                            end: if *end == 0 { "i".into() } else { "j".into() },
                            event: "unloaded".into(),
                            load_factor: lambda_new,
                        });
                    }
                    hinges = new_hinges;
                    if (cumulative * 1e4).round() / 1e4 == 1.0 {
                        break;
                    }
                }
                Err(PushoverFailure::Collapse(stop)) => {
                    status = stop.status.to_string();
                    collapse_ratio = stop.stiffness_ratio;
                    message = format!("Stopped pushover at load factor {:.4} because {}.", lambda, stop.message);
                    break 'outer;
                }
                Err(PushoverFailure::Numerical(why)) => {
                    return Err(failed_case(
                        name,
                        "pushover",
                        Completion::Error,
                        PhysicalStatus::NumericalNonConvergence,
                        vec![why],
                    ));
                }
            }
        }
        step_num += 1;
        if step_num > steps.saturating_add(1) {
            // Guard against a rounding-stalled inner loop; the exact full load
            // is normally reached at step_num == steps + 1.
            break;
        }
    }
    if status == "completed" {
        lambda = 1.0;
    }
    let load_factor = lambda.clamp(0.0, 1.0);
    let active_hinges = hinges.len();
    Ok(PushoverOutcome {
        u: u_state,
        f_ends,
        load_factor,
        push_steps: load_factor * base,
        status,
        active_hinges,
        stiffness_ratio: collapse_ratio,
        hinge_events,
        external_work,
        message,
        warnings,
        timings,
    })
}

/// Linear combination of reduced sparse matrices: sum(scale * matrix).
fn combine_csc(n: usize, terms: &[(f64, &struktal_math::Csc)]) -> Result<struktal_math::Csc, String> {
    let mut tb = TripletBuilder::new(n).map_err(|e| e.to_string())?;
    for &(scale, matrix) in terms {
        if scale == 0.0 {
            continue;
        }
        for c in 0..matrix.n {
            for (r, v) in matrix.column(c) {
                if v != 0.0 {
                    tb.add(r, c, scale * v).map_err(|e| e.to_string())?;
                }
            }
        }
    }
    Ok(tb.to_csc())
}

fn dot_reduced(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn find_time_function<'a>(s: &'a Snapshot, name: &str) -> &'a struktal_core::TimeFunction {
    s.model.time_functions.iter().find(|f| f.name == name).expect("validated time function")
}

/// Factor a symmetric matrix for Newton iterations, falling back to the
/// indefinite backend when the tangent is no longer positive definite.
fn factor_time_step(
    opts: &Options,
    matrix: &struktal_math::Csc,
    manifest: &mut Manifest,
) -> Result<struktal_math::Factor, SolverError> {
    match factor_timed(opts, matrix, MatrixClass::Spd, manifest) {
        Ok(f) => Ok(f),
        Err(SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. }) => {
            factor_timed(opts, matrix, MatrixClass::SymmetricIndefinite, manifest)
        }
        Err(e) => Err(e),
    }
}

/// Initial acceleration from `M a = f`: diagonal lumped masses are divided per
/// massed DOF (massless DOFs start at zero acceleration); a coupled mass
/// matrix is factorized when possible.
fn initial_acceleration(
    mass: &struktal_math::Csc,
    rhs: &[f64],
    opts: &Options,
    manifest: &mut Manifest,
) -> Result<Vec<f64>, String> {
    let n = rhs.len();
    if n == 0 {
        return Ok(Vec::new());
    }
    let diag = mass.diagonal();
    let mut max_diag = 0.0_f64;
    let mut max_off = 0.0_f64;
    for (c, &dc) in diag.iter().enumerate() {
        max_diag = max_diag.max(dc.abs());
        for (r, v) in mass.column(c) {
            if r != c {
                max_off = max_off.max(v.abs());
            }
        }
    }
    if max_off <= 1e-14 * max_diag.max(f64::MIN_POSITIVE) {
        return Ok((0..n).map(|i| if diag[i] > 0.0 { rhs[i] / diag[i] } else { 0.0 }).collect());
    }
    let factor = factor_time_step(opts, mass, manifest)
        .map_err(|e| format!("time history: initial acceleration mass matrix factorization failed: {e}"))?;
    Ok(solve_timed(&factor, rhs, manifest))
}

struct TimeHistoryOutcome {
    u: Vec<f64>,
    fst_case: Vec<FrameStiffness>,
    fiber_ends: Option<Vec<Option<[f64; 12]>>>,
    link_forces: Option<Vec<[f64; 6]>>,
    cl_final: CaseLoads,
    history: TimeHistoryResult,
    messages: Vec<String>,
}

/// Time-history analysis (decision 0051): linear direct Newmark/HHT, modal
/// linear history with uniform modal damping, nonlinear direct Newton history
/// on the material path, uniform base acceleration, prescribed support motions
/// and piecewise-linear time functions.
#[allow(clippy::too_many_arguments, clippy::result_large_err)]
fn run_time_history_case(
    s: &Snapshot,
    map: &DofMap,
    frames: &[FrameData],
    linear_fst: &[FrameStiffness],
    area_data: &[AreaData],
    opts: &Options,
    manifest: &mut Manifest,
    name: &str,
    case: &LoadCase,
    k0: &struktal_math::Csc,
    factor: Option<&struktal_math::Factor>,
    mass_matrix: Option<&dynamics::MassMatrix>,
    lumped_values: &[f64],
    held: &[[bool; 6]],
    auto_forces: &HashMap<usize, Vec<f64>>,
) -> Result<TimeHistoryOutcome, CaseResult> {
    const KIND: &str = "time_history";
    let LoadCase::TimeHistory {
        dt,
        steps,
        method,
        integrator,
        damping,
        modal_damping,
        modes,
        loads,
        load_function,
        ground_acceleration,
        support_motions,
        max_iterations,
        tolerance,
        ..
    } = case
    else {
        unreachable!("time history branch");
    };
    let m = &s.model;
    let nj = m.joints.len();
    let ndof = 6 * nj;
    let n = map.n;
    let fail = |c: Completion, p: PhysicalStatus, msg: String| failed_case(name, KIND, c, p, vec![msg]);
    let Some(mass_matrix) = mass_matrix else {
        return Err(fail(Completion::Error, PhysicalStatus::Indeterminate, "time history: no mass matrix".into()));
    };
    if let Some(why) = &mass_matrix.problem {
        return Err(fail(Completion::Error, PhysicalStatus::Indeterminate, format!("time history: {why}")));
    }
    if n == 0 {
        return Err(fail(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "time history: no free degrees of freedom".into(),
        ));
    }
    if lumped_values.iter().all(|&v| v == 0.0) {
        return Err(fail(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "time history: the model has no mass".into(),
        ));
    }
    let has_material_nl = m.materials.iter().any(|x| x.nonlinear.is_some());
    let has_link_nl = m.links.iter().any(|l| l.components.iter().any(|c| !matches!(c.law, LinkLaw::Elastic { .. })));
    let nonlinear = has_material_nl || has_link_nl;
    if nonlinear && *method == TimeHistoryMethod::Modal {
        return Err(fail(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "modal time history requires a linear model".into(),
        ));
    }
    if nonlinear && !support_motions.is_empty() {
        return Err(fail(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "prescribed support motions are not supported with nonlinear materials or links yet".into(),
        ));
    }
    if nonlinear && frames.iter().any(|fd| fd.fiber.is_some() && fd.release.is_some()) {
        return Err(fail(
            Completion::Error,
            PhysicalStatus::Indeterminate,
            "time history (material): fiber sections with end releases are not supported yet".into(),
        ));
    }
    let (gamma, beta, alpha) = integrator.coefficients();
    let c0 = 1.0 / (beta * dt * dt);
    let c1 = 1.0 / (beta * dt);
    let c2 = 0.5 / beta - 1.0;
    let gamma_over_beta_dt = gamma / (beta * dt);
    let pats: Vec<(usize, f64)> = loads.iter().map(|sp| (s.pattern_index[&sp.pattern], sp.scale)).collect();
    let cl_base = build_case_loads(s, frames, linear_fst, area_data, &pats, auto_forces);
    let f_ref_red = map.reduce(&cl_base.f_full);
    let f0_red = map.reduce(&cable_initial_internal(s));
    let load_tf = load_function.as_ref().map(|name| find_time_function(s, name));
    let support_defs: Vec<(&struktal_core::TimeFunction, usize, usize)> = support_motions
        .iter()
        .map(|sm| (find_time_function(s, &sm.function), s.joint_index[&sm.joint], sm.component.index()))
        .collect();
    let ground = ground_acceleration.as_ref().map(|g| {
        let axis = g.axis.index();
        let rigid = mass_matrix.m.mul_vec(&mass_matrix.rigid[axis]);
        (find_time_function(s, &g.function), rigid)
    });
    let imposed_at = |t: f64| -> Vec<f64> {
        let mut v = vec![0.0; ndof];
        for &(tf, j, d) in &support_defs {
            v[6 * j + d] = tf.value(t);
        }
        v
    };
    let imposed_vel_at = |t: f64| -> Vec<f64> {
        let mut v = vec![0.0; ndof];
        for &(tf, j, d) in &support_defs {
            v[6 * j + d] = tf.slope(t);
        }
        v
    };
    let support_coupling = |imposed: &[f64]| -> Vec<f64> {
        let mut cl0 = cl_base.clone();
        cl0.f_full = vec![0.0; ndof];
        cl0.imposed = imposed.to_vec();
        let mut f = effective_loads(s, frames, linear_fst, area_data, &cl0, held);
        let add_coupling = |row: usize, col: usize, value: f64, f: &mut Vec<f64>| {
            if value != 0.0 && imposed[col] != 0.0 && map.terms(col).is_empty() {
                // The reduced right-hand side carries -K_fp p, not K_fp p.
                f[row] -= value * imposed[col];
            }
        };
        for l in link_refs(s) {
            for comp in l.components {
                let k = link::initial_tangent(comp.law);
                add_coupling(comp.gi, comp.gi, k, &mut f);
                add_coupling(comp.gj, comp.gj, k, &mut f);
                add_coupling(comp.gi, comp.gj, -k, &mut f);
                add_coupling(comp.gj, comp.gi, -k, &mut f);
            }
        }
        for cable in &m.cables {
            let data = cable_data(s, cable);
            let i = s.joint_index[&cable.i];
            let j = s.joint_index[&cable.j];
            for a in 0..3 {
                for b in 0..3 {
                    let v = data.block[a][b];
                    if v == 0.0 {
                        continue;
                    }
                    let ri = 6 * i + a;
                    let rj = 6 * j + a;
                    let ci = 6 * i + b;
                    let cj = 6 * j + b;
                    add_coupling(ri, ci, v, &mut f);
                    add_coupling(ri, cj, -v, &mut f);
                    add_coupling(rj, cj, v, &mut f);
                    add_coupling(rj, ci, -v, &mut f);
                }
            }
        }
        map.reduce(&f)
    };
    let external_at = |t: f64| -> Vec<f64> {
        let scale = load_tf.map_or(1.0, |tf| tf.value(t));
        let mut f: Vec<f64> = f_ref_red.iter().map(|x| scale * x).collect();
        if !nonlinear {
            for (a, b) in f.iter_mut().zip(&f0_red) {
                *a -= *b;
            }
        }
        if let Some((tf, rigid)) = &ground {
            let ag = tf.value(t);
            for (a, b) in f.iter_mut().zip(rigid) {
                *a -= b * ag;
            }
        }
        if !support_defs.is_empty() {
            let p = imposed_at(t);
            let sp = support_coupling(&p);
            for (a, b) in f.iter_mut().zip(&sp) {
                *a += *b;
            }
            if !nonlinear && damping.stiffness != 0.0 {
                let pv = imposed_vel_at(t);
                let sv = support_coupling(&pv);
                for (a, b) in f.iter_mut().zip(&sv) {
                    *a += damping.stiffness * *b;
                }
            }
        }
        f
    };
    let expand_full = |red: &[f64], t: f64| -> Vec<f64> {
        let mut full = map.expand(red);
        for &(tf, j, d) in &support_defs {
            full[6 * j + d] = tf.value(t);
        }
        full
    };
    let mut u_hist: Vec<Vec<f64>> = Vec::with_capacity(*steps as usize + 1);
    let mut v_hist: Vec<Vec<f64>> = Vec::with_capacity(*steps as usize + 1);
    let mut a_hist: Vec<Vec<f64>> = Vec::with_capacity(*steps as usize + 1);
    let record = |t: f64,
                  red_x: &[f64],
                  red_v: &[f64],
                  red_a: &[f64],
                  uh: &mut Vec<Vec<f64>>,
                  vh: &mut Vec<Vec<f64>>,
                  ah: &mut Vec<Vec<f64>>| {
        let uf = expand_full(red_x, t);
        let mut vf = map.expand(red_v);
        let mut af = map.expand(red_a);
        for &(tf, j, d) in &support_defs {
            let g = 6 * j + d;
            vf[g] = tf.slope(t);
            af[g] = 0.0;
        }
        uh.push(uf);
        vh.push(vf);
        ah.push(af);
    };
    let mut messages = Vec::new();
    if let Some(note) = &mass_matrix.note {
        messages.push(note.clone());
    }
    let mut total_iterations = 0u32;
    let mut final_residual = 0.0_f64;
    let mut modal_count = 0usize;
    let x_red_final: Vec<f64>;
    let mut fiber_ends: Option<Vec<Option<[f64; 12]>>> = None;
    let mut link_forces: Option<Vec<[f64; 6]>> = None;
    let mut fst_case = linear_fst.to_vec();
    if *method == TimeHistoryMethod::Modal {
        let Some(factor) = factor else {
            return Err(fail(
                Completion::Error,
                PhysicalStatus::Indeterminate,
                "modal time history: no stiffness factor".into(),
            ));
        };
        let r = match eigen::subspace_iteration(factor, k0, &mass_matrix.m, *modes as usize, 1e-11, 400) {
            Ok(r) => r,
            Err(e) => {
                return Err(fail(Completion::Error, PhysicalStatus::Indeterminate, format!("modal time history: {e}")));
            }
        };
        let mut problems = Vec::new();
        if !r.converged {
            problems.push(format!("no convergence in {} iterations", r.iterations));
        }
        if let Some(worst) = r.residuals.iter().cloned().reduce(f64::max)
            && worst > 1e-6
        {
            problems.push(format!("residual {worst:e} above 1e-6"));
        }
        if let (Some(probe), Some(&top)) = (r.missed_mode_probe, r.values.last())
            && probe < top * (1.0 - 1e-6)
        {
            problems.push(format!("a mode was missed: found lambda = {probe:e} below the highest, {top:e}"));
        }
        if !problems.is_empty() {
            return Err(fail(
                Completion::Error,
                PhysicalStatus::Indeterminate,
                format!("modal time history: {}", problems.join("; ")),
            ));
        }
        modal_count = r.values.len();
        if modal_count == 0 {
            return Err(fail(Completion::Error, PhysicalStatus::Indeterminate, "modal time history: no modes".into()));
        }
        if modal_count < *modes as usize {
            messages.push(format!("{modal_count} of {modes} modes: that many degrees of freedom have mass"));
        }
        let omegas: Vec<f64> = r.values.iter().map(|&v| v.max(0.0).sqrt()).collect();
        let project = |f: &[f64]| -> Vec<f64> { r.vectors.iter().map(|phi| dot_reduced(phi, f)).collect() };
        let f0 = external_at(0.0);
        let mut q = vec![0.0; modal_count];
        let mut qv = vec![0.0; modal_count];
        let mut qa = project(&f0);
        let mut p_prev = qa.clone();
        let reconstruct = |q: &[f64], qv: &[f64], qa: &[f64]| -> (Vec<f64>, Vec<f64>, Vec<f64>) {
            let mut x = vec![0.0; n];
            let mut v = vec![0.0; n];
            let mut a = vec![0.0; n];
            for i in 0..modal_count {
                for d in 0..n {
                    x[d] += r.vectors[i][d] * q[i];
                    v[d] += r.vectors[i][d] * qv[i];
                    a[d] += r.vectors[i][d] * qa[i];
                }
            }
            (x, v, a)
        };
        let (x0, v0, a0) = reconstruct(&q, &qv, &qa);
        record(0.0, &x0, &v0, &a0, &mut u_hist, &mut v_hist, &mut a_hist);
        let mut last_x = x0;
        for step in 1..=*steps {
            let t = f64::from(step) * dt;
            let f_new = external_at(t);
            let p_new = project(&f_new);
            for i in 0..modal_count {
                let k = omegas[i] * omegas[i];
                let c = 2.0 * modal_damping * omegas[i];
                let a_const = -c0 * q[i] - c1 * qv[i] - c2 * qa[i];
                let v_base = qv[i] + dt * (1.0 - gamma) * qa[i] + gamma * dt * a_const;
                let rhs = (1.0 + alpha) * p_new[i] - alpha * p_prev[i] - a_const - (1.0 + alpha) * c * v_base
                    + alpha * c * qv[i]
                    + alpha * k * q[i];
                let denom = c0 + (1.0 + alpha) * c * gamma_over_beta_dt + (1.0 + alpha) * k;
                let q_new = rhs / denom;
                let a_new = c0 * q_new + a_const;
                let v_new = v_base + gamma_over_beta_dt * q_new;
                q[i] = q_new;
                qv[i] = v_new;
                qa[i] = a_new;
            }
            p_prev = p_new;
            let (x, v, a) = reconstruct(&q, &qv, &qa);
            last_x = x.clone();
            record(t, &x, &v, &a, &mut u_hist, &mut v_hist, &mut a_hist);
        }
        x_red_final = last_x;
    } else if nonlinear {
        let mut committed = initial_material_state(frames, &m.links);
        let mut eval0 = evaluate_material(
            s,
            map,
            frames,
            linear_fst,
            area_data,
            &cl_base,
            GeometricNonlinearity::None,
            &committed,
            &vec![0.0; n],
            manifest,
        )
        .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        let mut f_prev = external_at(0.0);
        let mut f_int_prev = eval0.f_int_red.clone();
        let mut x = vec![0.0; n];
        let mut v = vec![0.0; n];
        let net = (0..n).map(|i| f_prev[i] - f_int_prev[i]).collect::<Vec<_>>();
        let a0 = initial_acceleration(&mass_matrix.m, &net, opts, manifest)
            .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        let mut a = a0;
        commit_material_state(&mut committed, &mut eval0.trial_states, &mut eval0.trial_link_states);
        f_int_prev = eval0.f_int_red;
        fiber_ends = Some(eval0.fiber_ends);
        link_forces = Some(eval0.link_forces);
        fst_case = eval0.fst_iter;
        record(0.0, &x, &v, &a, &mut u_hist, &mut v_hist, &mut a_hist);
        let damping_matrix = combine_csc(n, &[(damping.mass, &mass_matrix.m), (damping.stiffness, k0)])
            .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        for step in 1..=*steps {
            let t = f64::from(step) * dt;
            let f_new = external_at(t);
            let a_const: Vec<f64> = (0..n).map(|i| -c0 * x[i] - c1 * v[i] - c2 * a[i]).collect();
            let v_base: Vec<f64> = (0..n).map(|i| v[i] + dt * (1.0 - gamma) * a[i] + gamma * dt * a_const[i]).collect();
            let mut x_trial: Vec<f64> = (0..n).map(|i| x[i] + dt * v[i] + 0.5 * dt * dt * a[i]).collect();
            let mut converged = false;
            let mut last_rel = f64::INFINITY;
            for _ in 0..*max_iterations {
                total_iterations += 1;
                let mut eval = evaluate_material(
                    s,
                    map,
                    frames,
                    linear_fst,
                    area_data,
                    &cl_base,
                    GeometricNonlinearity::None,
                    &committed,
                    &x_trial,
                    manifest,
                )
                .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
                let a_new: Vec<f64> = (0..n).map(|i| c0 * x_trial[i] + a_const[i]).collect();
                let v_new: Vec<f64> = (0..n).map(|i| v_base[i] + gamma_over_beta_dt * x_trial[i]).collect();
                let m_a = mass_matrix.m.mul_vec(&a_new);
                let c_v = damping_matrix.mul_vec(&v_new);
                let c_v_n = damping_matrix.mul_vec(&v);
                let mut residual = vec![0.0; n];
                for i in 0..n {
                    residual[i] = m_a[i] + (1.0 + alpha) * c_v[i] - alpha * c_v_n[i]
                        + (1.0 + alpha) * eval.f_int_red[i]
                        - alpha * f_int_prev[i]
                        - ((1.0 + alpha) * f_new[i] - alpha * f_prev[i]);
                }
                let scale = norm2(&f_new)
                    .max(norm2(&f_int_prev))
                    .max(norm2(&eval.f_int_red))
                    .max(norm2(&m_a))
                    .max(norm2(&c_v))
                    .max(f64::MIN_POSITIVE);
                let rel = norm2(&residual) / scale;
                last_rel = rel;
                if rel <= *tolerance {
                    commit_material_state(&mut committed, &mut eval.trial_states, &mut eval.trial_link_states);
                    x = x_trial;
                    v = v_new;
                    a = a_new;
                    f_int_prev = eval.f_int_red;
                    fiber_ends = Some(eval.fiber_ends);
                    link_forces = Some(eval.link_forces);
                    fst_case = eval.fst_iter;
                    final_residual = rel;
                    converged = true;
                    break;
                }
                let jac = combine_csc(
                    n,
                    &[
                        (c0, &mass_matrix.m),
                        ((1.0 + alpha) * gamma_over_beta_dt, &damping_matrix),
                        (1.0 + alpha, &eval.k_t),
                    ],
                )
                .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
                let factor_t = match factor_time_step(opts, &jac, manifest) {
                    Ok(f) => f,
                    Err(err) => {
                        return Err(fail(
                            Completion::Error,
                            PhysicalStatus::NumericalNonConvergence,
                            format!(
                                "time history (nonlinear): tangent factorization failed at step {step}/{steps}: {err}"
                            ),
                        ));
                    }
                };
                let dx = solve_timed(&factor_t, &residual, manifest);
                if dx.iter().any(|v| !v.is_finite()) {
                    return Err(fail(
                        Completion::Error,
                        PhysicalStatus::NumericalNonConvergence,
                        format!("time history (nonlinear): non-finite Newton increment at step {step}/{steps}"),
                    ));
                }
                for (xi, d) in x_trial.iter_mut().zip(&dx) {
                    *xi -= d;
                }
            }
            if !converged {
                return Err(fail(
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    format!(
                        "time history (nonlinear): step {step}/{steps} did not converge in {max_iterations} \
                         iteration(s): relative residual {last_rel:e}, tolerance {tolerance:e}"
                    ),
                ));
            }
            f_prev = f_new;
            record(t, &x, &v, &a, &mut u_hist, &mut v_hist, &mut a_hist);
        }
        x_red_final = x;
    } else {
        let damping_matrix = combine_csc(n, &[(damping.mass, &mass_matrix.m), (damping.stiffness, k0)])
            .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        let a_mat = combine_csc(
            n,
            &[(c0, &mass_matrix.m), ((1.0 + alpha) * gamma_over_beta_dt, &damping_matrix), (1.0 + alpha, k0)],
        )
        .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        let step_factor = match factor_timed(opts, &a_mat, MatrixClass::Spd, manifest) {
            Ok(f) => f,
            Err(err) => {
                return Err(fail(
                    Completion::Error,
                    if matches!(err, SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. }) {
                        PhysicalStatus::Mechanism
                    } else {
                        PhysicalStatus::Indeterminate
                    },
                    format!("time history: effective matrix factorization failed: {err}"),
                ));
            }
        };
        let mut f_prev = external_at(0.0);
        let mut x = vec![0.0; n];
        let mut v = vec![0.0; n];
        let mut a = initial_acceleration(&mass_matrix.m, &f_prev, opts, manifest)
            .map_err(|msg| fail(Completion::Error, PhysicalStatus::Indeterminate, msg))?;
        record(0.0, &x, &v, &a, &mut u_hist, &mut v_hist, &mut a_hist);
        for step in 1..=*steps {
            let t = f64::from(step) * dt;
            let f_new = external_at(t);
            let a_const: Vec<f64> = (0..n).map(|i| -c0 * x[i] - c1 * v[i] - c2 * a[i]).collect();
            let v_base: Vec<f64> = (0..n).map(|i| v[i] + dt * (1.0 - gamma) * a[i] + gamma * dt * a_const[i]).collect();
            let m_ac = mass_matrix.m.mul_vec(&a_const);
            let c_vb = damping_matrix.mul_vec(&v_base);
            let c_vn = damping_matrix.mul_vec(&v);
            let k_xn = k0.mul_vec(&x);
            let mut rhs = vec![0.0; n];
            for i in 0..n {
                rhs[i] = (1.0 + alpha) * f_new[i] - alpha * f_prev[i] - m_ac[i] - (1.0 + alpha) * c_vb[i]
                    + alpha * c_vn[i]
                    + alpha * k_xn[i];
            }
            let x_new = solve_timed(&step_factor, &rhs, manifest);
            if x_new.iter().any(|v| !v.is_finite()) {
                return Err(fail(
                    Completion::Error,
                    PhysicalStatus::NumericalNonConvergence,
                    format!("time history: non-finite response at step {step}/{steps}"),
                ));
            }
            let a_new: Vec<f64> = (0..n).map(|i| c0 * x_new[i] + a_const[i]).collect();
            let v_new: Vec<f64> = (0..n).map(|i| v_base[i] + gamma_over_beta_dt * x_new[i]).collect();
            x = x_new;
            v = v_new;
            a = a_new;
            f_prev = f_new;
            record(t, &x, &v, &a, &mut u_hist, &mut v_hist, &mut a_hist);
        }
        x_red_final = x;
    }
    let t_final = f64::from(*steps) * dt;
    let u_final = expand_full(&x_red_final, t_final);
    let scale_final = load_tf.map_or(1.0, |tf| tf.value(t_final));
    let scaled_pats: Vec<(usize, f64)> = pats.iter().map(|&(p, sc)| (p, sc * scale_final)).collect();
    let mut cl_final = build_case_loads(s, frames, linear_fst, area_data, &scaled_pats, auto_forces);
    cl_final.imposed = imposed_at(t_final);
    let method_name = match method {
        TimeHistoryMethod::Direct => "direct",
        TimeHistoryMethod::Modal => "modal",
    };
    let mut detail = format!("time history ({method_name}, {}): {steps} step(s) of {dt} s", integrator.kind_name());
    if *method == TimeHistoryMethod::Modal {
        detail.push_str(&format!(", {modal_count} mode(s), modal damping {modal_damping}"));
    } else if nonlinear {
        detail.push_str(&format!(
            ", {} Newton iteration(s), final relative residual {final_residual:e}",
            total_iterations
        ));
    } else {
        detail
            .push_str(&format!(", Rayleigh damping (mass {:.6e}, stiffness {:.6e})", damping.mass, damping.stiffness));
    }
    messages.push(detail);
    let history_joints = (0..nj)
        .map(|j| HistoryJoint {
            joint: m.joints[j].name.clone(),
            displacement: u_hist.iter().map(|u| std::array::from_fn(|d| u[6 * j + d])).collect(),
            velocity: v_hist.iter().map(|u| std::array::from_fn(|d| u[6 * j + d])).collect(),
            acceleration: a_hist.iter().map(|u| std::array::from_fn(|d| u[6 * j + d])).collect(),
        })
        .collect();
    Ok(TimeHistoryOutcome {
        u: u_final,
        fst_case,
        fiber_ends,
        link_forces,
        cl_final,
        history: TimeHistoryResult {
            dt: *dt,
            steps: *steps,
            method: method_name.into(),
            integrator: integrator.kind_name().into(),
            joints: history_joints,
        },
        messages,
    })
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
            let fiber = sc.fibers.as_ref().map(|fibers| FiberFrame {
                fibers: fibers.iter().map(|f| FiberPoint { area: f.area, y: f.y, z: f.z }).collect(),
                material: match mt.nonlinear {
                    Some(law) => FiberMaterial::new(mt.e, mt.nu, law),
                    None => FiberMaterial::elastic(mt.e),
                },
                g: props.g,
                j: sc.j,
            });
            let release = match &fr.releases {
                Some(r) if r.i.iter().chain(&r.j).any(|&x| x) => {
                    let mut released = [false; 12];
                    let mut springs = [0.0; 12];
                    released[..6].copy_from_slice(&r.i);
                    released[6..].copy_from_slice(&r.j);
                    springs[..6].copy_from_slice(&r.i_springs);
                    springs[6..].copy_from_slice(&r.j_springs);
                    Some((released, springs))
                }
                _ => None,
            };
            let t = frame3d::transformation(&axes);
            let t = fr.offsets.map_or(t, |o| frame3d::offset_transformation(&t, o.i, o.j));
            let mut dofs = [0usize; 12];
            for d in 0..6 {
                dofs[d] = 6 * i + d;
                dofs[6 + d] = 6 * j + d;
            }
            let plastic = sc.plastic.as_ref().map(|p| SteelYield::new(p.yield_stress, props.area, p.z22, p.z33));
            Ok(FrameData {
                name: fr.name.clone(),
                length,
                axes,
                k_local,
                release,
                t,
                dofs,
                xi,
                props,
                fiber,
                tension_only: fr.tension_only,
                compression_only: fr.compression_only,
                load_only: fr.load_only,
                plastic,
            })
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
    let linear_fst: Result<Vec<FrameStiffness>, String> =
        frames.iter().map(|fd| FrameStiffness::elastic(fd, &fd.name)).collect();
    let linear_fst: Vec<FrameStiffness> = match linear_fst {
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
    let area_data = areas::build(s);
    let has_nl_links = m.links.iter().any(|l| l.components.iter().any(|c| !matches!(c.law, LinkLaw::Elastic { .. })));

    let t_asm = Instant::now();
    let k = match assemble_stiffness(s, &map, &frames, &linear_fst, &area_data, None) {
        Ok(k) => k,
        Err(msg) => {
            manifest.messages.push(msg);
            return RunResult { manifest, cases: vec![] };
        }
    };
    manifest.timings.assembly_s = t_asm.elapsed().as_secs_f64();

    let bare = if has_nl_links { Vec::new() } else { rounding_only(s, &map, &frames, &area_data, &k) };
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

    let factor = if n == 0 || has_nl_links {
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
    let respond = |fst: &[FrameStiffness],
                   fiber_ends: Option<&[Option<[f64; 12]>]>,
                   corot: Option<&[CorotFrameEnds]>,
                   cl: &CaseLoads,
                   u: &[f64],
                   link_forces: Option<&[[f64; 6]]>|
     -> Response {
        // Internal nodal forces from element end forces.
        let mut internal = vec![0.0; 6 * nj];
        let mut piece_ends = Vec::with_capacity(frames.len());
        for (f, fd) in frames.iter().enumerate() {
            if let Some(ends) = corot.and_then(|v| v.get(f)) {
                for (kk, &d) in fd.dofs.iter().enumerate() {
                    internal[d] += ends.global[kk];
                }
                piece_ends.push(ends.local);
                continue;
            }
            let fs = &fst[f];
            let ue: [f64; 12] = fd.dofs.map(|d| u[d]);
            let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl.span[f]);
            let ul = frame3d::mat_vec(&fd.t, &ue);
            let fnode = fs.cond.as_ref().map_or(feq, |c| c.condense_loads(&feq));
            let (nodal, fl) = if let Some(ends) = fiber_ends.and_then(|v| v[f]) {
                // Fiber frame: the element end force comes from the fiber
                // stresses, not from a tangent times the displacement.
                let nodal: [f64; 12] = std::array::from_fn(|k| ends[k] - fnode[k]);
                (nodal, nodal)
            } else {
                let ku = frame3d::mat_vec(&fs.k_node, &ul);
                let nodal: [f64; 12] = std::array::from_fn(|k| ku[k] - fnode[k]);
                let fl = match &fs.cond {
                    None => nodal,
                    Some(c) => {
                        let w = c.end_displacements(&ul, &feq);
                        let kw = frame3d::mat_vec(&fs.k_local, &w);
                        std::array::from_fn(|k| kw[k] - feq[k])
                    }
                };
                (nodal, fl)
            };
            let fg = frame3d::mat_t_vec(&fd.t, &nodal);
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
        let mut link_results = Vec::with_capacity(m.links.len());
        for (li, link) in m.links.iter().enumerate() {
            let i = s.joint_index[&link.i];
            let j = s.joint_index[&link.j];
            let mut relative = [0.0; 6];
            for d in 0..6 {
                relative[d] = u[6 * j + d] - u[6 * i + d];
            }
            let mut force = [0.0; 6];
            for (ci, component) in link.components.iter().enumerate() {
                let d = component.component.index();
                let f = if let Some(forces) = link_forces.and_then(|v| v.get(li)) {
                    forces[d]
                } else {
                    let _ = ci;
                    link::response(component.law, relative[d], LinkState::default()).force
                };
                force[d] = f;
                internal[6 * i + d] -= f;
                internal[6 * j + d] += f;
            }
            link_results.push(LinkResult { link: link.name.clone(), relative, force });
        }
        let mut cable_results = Vec::with_capacity(m.cables.len());
        for cable in &m.cables {
            let i = s.joint_index[&cable.i];
            let j = s.joint_index[&cable.j];
            let data = cable_data(s, cable);
            let ui = [u[6 * i], u[6 * i + 1], u[6 * i + 2]];
            let uj = [u[6 * j], u[6 * j + 1], u[6 * j + 2]];
            let (fj, tension) = data.response(ui, uj);
            for d in 0..3 {
                internal[6 * i + d] -= fj[d];
                internal[6 * j + d] += fj[d];
            }
            cable_results.push(CableResult { cable: cable.name.clone(), force: tension });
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
        // (decision 0041); the per-joint vector still reports it.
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
        Response {
            joints,
            frames: frame_results,
            areas: area_results,
            links: link_results,
            cables: cable_results,
            reaction_res,
            gross,
            reaction_work,
        }
    };

    let dynamic = m.load_cases.iter().any(|c| {
        !matches!(c, LoadCase::LinearStatic { .. } | LoadCase::NonlinearStatic { .. } | LoadCase::Pushover { .. })
    });
    let seismic = m.load_patterns.iter().any(|p| p.auto_seismic.is_some());
    let no_auto = HashMap::new();
    let lumped = (dynamic || seismic).then(|| {
        // Validation keeps automatic patterns out of the mass source.
        let forces = m.mass_source.as_ref().filter(|x| !x.patterns.is_empty()).map(|x| {
            let pats: Vec<(usize, f64)> = x.patterns.iter().map(|p| (s.pattern_index[&p.pattern], p.scale)).collect();
            build_case_loads(s, &frames, &linear_fst, &area_data, &pats, &no_auto).f_full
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
    let no_loads = build_case_loads(s, &frames, &linear_fst, &area_data, &[], &no_auto);
    let mut modal_cache: HashMap<&str, dynamics::Solved> = HashMap::new();

    let has_fibers = frames.iter().any(|fd| fd.fiber.is_some());
    let has_tc = frames.iter().any(|fd| fd.tension_only || fd.compression_only);
    for case in &m.load_cases {
        if let LoadCase::Pushover { name, preload, push, steps, max_iterations, mechanism_tol } = case {
            let pats_pre: Vec<(usize, f64)> =
                preload.iter().map(|sp| (s.pattern_index[&sp.pattern], sp.scale)).collect();
            let pats_push: Vec<(usize, f64)> = push.iter().map(|sp| (s.pattern_index[&sp.pattern], sp.scale)).collect();
            let mut messages = Vec::new();
            let mut refused = Vec::new();
            for (p, _) in pats_pre.iter().chain(pats_push.iter()).filter(|(_, sc)| *sc != 0.0) {
                match auto.get(p) {
                    Some(Ok((_, note))) => messages.push(format!("{}: {note}", m.load_patterns[*p].name)),
                    Some(Err(why)) => refused.push(format!("{}: {why}", m.load_patterns[*p].name)),
                    None => {}
                }
            }
            if !refused.is_empty() {
                out.push(failed_case(name, "pushover", Completion::Error, PhysicalStatus::Indeterminate, refused));
                continue;
            }
            let outcome = match run_pushover_case(
                s,
                &map,
                &frames,
                &linear_fst,
                &area_data,
                opts,
                name,
                &pats_pre,
                &pats_push,
                *steps,
                *max_iterations,
                *mechanism_tol,
                &auto_forces,
            ) {
                Ok(o) => o,
                Err(cr) => {
                    out.push(cr);
                    continue;
                }
            };
            manifest.timings.assembly_s += outcome.timings.assembly_s;
            manifest.timings.factorization_s += outcome.timings.factorization_s;
            manifest.timings.solve_s += outcome.timings.solve_s;

            let combined: Vec<(usize, f64)> = pats_pre
                .iter()
                .copied()
                .chain(pats_push.iter().map(|(p, sc)| (*p, sc * outcome.load_factor)))
                .collect();
            let cl_total = build_case_loads(s, &frames, &linear_fst, &area_data, &combined, &auto_forces);
            let ends_for_response: Vec<Option<[f64; 12]>> = frames
                .iter()
                .enumerate()
                .map(|(f, fd)| {
                    let feq = frame3d::equivalent_nodal_loads(fd.length, &fd.props, &cl_total.span[f]);
                    Some(std::array::from_fn(|k| outcome.f_ends[f][k] + feq[k]))
                })
                .collect();
            let Response {
                joints,
                frames: frame_results,
                areas: area_results,
                links: link_results,
                cables: cable_results,
                reaction_res,
                gross,
                reaction_work: _,
            } = respond(&linear_fst, Some(&ends_for_response), None, &cl_total, &outcome.u, None);

            // Total equilibrium residual on the free/constrained independent DOFs:
            // the element end forces and joint springs balance the joint loads.
            let mut internal_full = vec![0.0; 6 * nj];
            for (f, fd) in frames.iter().enumerate() {
                let fg = frame3d::mat_t_vec(&fd.t, &outcome.f_ends[f]);
                for (k, &d) in fd.dofs.iter().enumerate() {
                    internal_full[d] += fg[k];
                }
            }
            for (j, joint) in m.joints.iter().enumerate() {
                for (d, &kd) in joint.springs.iter().enumerate() {
                    if kd != 0.0 {
                        internal_full[6 * j + d] += kd * outcome.u[6 * j + d];
                    }
                }
            }
            let residual_full: Vec<f64> = cl_total.joint_loads.iter().zip(&internal_full).map(|(p, i)| p - i).collect();
            let r_red = map.reduce(&residual_full);
            let scale = norm2(&map.reduce(&cl_total.joint_loads))
                .max(norm2(&map.reduce(&internal_full)))
                .max(f64::MIN_POSITIVE);
            let residual_relative = norm2(&r_red) / scale;
            let applied_resultant = cl_total.resultant;
            let fmag = applied_resultant[..3].iter().chain(&reaction_res[..3]).fold(gross[0], |a, v| a.max(v.abs()));
            let mmag = applied_resultant[3..].iter().chain(&reaction_res[3..]).fold(gross[1], |a, v| a.max(v.abs()));
            let (fmag, mmag) = (fmag.max(mmag / model_size), mmag.max(fmag * model_size));
            let ferr = (0..3).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
            let merr = (3..6).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
            let checks = Checks {
                residual_relative,
                applied_resultant,
                reaction_resultant: reaction_res,
                equilibrium_force_error: if fmag > 0.0 { ferr / fmag } else { ferr },
                equilibrium_moment_error: if mmag > 0.0 { merr / mmag } else { merr },
                external_work: outcome.external_work,
            };
            let unbalanced = !restrained_joint.iter().any(|&r| r) && n > 0;
            if unbalanced {
                messages.push("no restrained joints".into());
            }
            messages.extend(outcome.warnings.iter().cloned());
            messages.push(format!(
                "pushover ({}): {} base step(s), load factor {:.6}, {} active hinge(s); {}",
                outcome.status, steps, outcome.load_factor, outcome.active_hinges, outcome.message
            ));
            let cr = CaseResult {
                name: name.clone(),
                kind: "pushover".into(),
                status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
                messages,
                joints,
                frames: frame_results,
                checks: Some(checks),
                areas: area_results,
                modal: None,
                envelope: None,
                nonlinear: None,
                pushover: Some(PushoverResult {
                    status: outcome.status.clone(),
                    load_factor: outcome.load_factor,
                    push_steps: outcome.push_steps,
                    requested_steps: *steps,
                    active_hinges: outcome.active_hinges,
                    stiffness_ratio: outcome.stiffness_ratio,
                    hinge_events: outcome.hinge_events.clone(),
                    message: outcome.message.clone(),
                }),
                buckling: None,
                links: link_results,
                cables: cable_results,
                history: None,
            };
            by_name.insert(name.clone(), cr.clone());
            out.push(cr);
            continue;
        }
        if let LoadCase::TimeHistory { name, loads, .. } = case {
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
                out.push(failed_case(name, "time_history", Completion::Error, PhysicalStatus::Indeterminate, refused));
                continue;
            }
            let lumped_values: &[f64] = lumped.as_ref().map_or(&[], |l| l.values.as_slice());
            match run_time_history_case(
                s,
                &map,
                &frames,
                &linear_fst,
                &area_data,
                opts,
                &mut manifest,
                name,
                case,
                &k,
                factor.as_ref(),
                mass.as_ref(),
                lumped_values,
                &held,
                &auto_forces,
            ) {
                Ok(outcome) => {
                    let TimeHistoryOutcome {
                        u,
                        fst_case,
                        fiber_ends,
                        link_forces,
                        cl_final,
                        history,
                        messages: out_messages,
                        ..
                    } = outcome;
                    messages.extend(out_messages);
                    let Response {
                        joints,
                        frames: frame_results,
                        areas: area_results,
                        links: link_results,
                        cables: cable_results,
                        ..
                    } = respond(&fst_case, fiber_ends.as_deref(), None, &cl_final, &u, link_forces.as_deref());
                    let cr = CaseResult {
                        name: name.clone(),
                        kind: "time_history".into(),
                        status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
                        messages,
                        joints,
                        frames: frame_results,
                        checks: None,
                        areas: area_results,
                        modal: None,
                        envelope: None,
                        nonlinear: None,
                        pushover: None,
                        buckling: None,
                        links: link_results,
                        cables: cable_results,
                        history: Some(history),
                    };
                    by_name.insert(name.clone(), cr.clone());
                    out.push(cr);
                }
                Err(cr) => out.push(cr),
            }
            continue;
        }
        let (name, loads, nonlinear_opts) = match case {
            LoadCase::LinearStatic { name, loads } => (name, loads, None),
            LoadCase::NonlinearStatic { name, loads, geometric, max_iterations, tolerance, steps, control } => {
                (name, loads, Some((*geometric, *max_iterations, *tolerance, *steps, control)))
            }
            LoadCase::Buckling { name, loads, modes, tolerance } => {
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
                    out.push(failed_case(name, "buckling", Completion::Error, PhysicalStatus::Indeterminate, refused));
                    continue;
                }
                let cl = build_case_loads(s, &frames, &linear_fst, &area_data, &pats, &auto_forces);
                let cr = run_buckling_case(
                    s,
                    &map,
                    &frames,
                    &linear_fst,
                    factor.as_ref(),
                    &k,
                    &cl,
                    &mut manifest,
                    name,
                    *modes,
                    *tolerance,
                    messages,
                    &respond,
                );
                out.push(cr);
                continue;
            }
            LoadCase::Modal { name, modes } => {
                let cr = dynamics::modal_case(name, *modes as usize, s, &map, &k, factor.as_ref(), mass.as_ref());
                if let Ok(solved) = &cr.1 {
                    modal_cache.insert(name, solved.clone());
                }
                out.push(cr.0);
                continue;
            }
            LoadCase::Pushover { .. } | LoadCase::TimeHistory { .. } => unreachable!("handled above"),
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
                        let (per_mode, used, cover) = dynamics::modal_responses(solved, &set, &map, |u| {
                            respond(&linear_fst, None, None, &no_loads, u, None)
                        });
                        dynamics::combine_response(name, &per_mode, &used, cover, &set)
                    }
                };
                out.push(cr);
                continue;
            }
        };
        let kind = if nonlinear_opts.is_some() { "nonlinear_static" } else { "linear_static" };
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
            out.push(failed_case(name, kind, Completion::Error, PhysicalStatus::Indeterminate, refused));
            continue;
        }
        let mut cl = build_case_loads(s, &frames, &linear_fst, &area_data, &pats, &auto_forces);
        let mut nonlinear_result: Option<NonlinearResult> = None;
        let mut fiber_ends_for_response: Option<Vec<Option<[f64; 12]>>> = None;
        let mut link_forces_for_response: Option<Vec<[f64; 6]>> = None;
        let mut fiber_geometric_for_checks: Option<Vec<Option<[f64; 12]>>> = None;
        let mut corot_for_response: Option<Vec<CorotFrameEnds>> = None;
        let mut fst_case = linear_fst.clone();
        let residual: f64;
        let mut u: Vec<f64> = Vec::new();
        let mut work_override: Option<f64> = None;
        let controlled = nonlinear_opts.is_some_and(|(_, _, _, _, c)| !matches!(c, NonlinearControl::Load));
        let geometric_opt = nonlinear_opts.map(|(g, _, _, _, _)| g);
        let corotational_path = geometric_opt == Some(GeometricNonlinearity::Corotational);
        let material_path = match geometric_opt {
            Some(GeometricNonlinearity::None) => has_fibers || controlled || has_nl_links,
            Some(GeometricNonlinearity::PDelta) => has_fibers,
            _ => false,
        };
        let mut used_tc = false;

        if material_path {
            let (geometric, max_iterations, tolerance, steps, control) = nonlinear_opts.expect("nonlinear options");
            if has_tc {
                let label = match control {
                    NonlinearControl::Load => "fiber material nonlinearity",
                    NonlinearControl::Displacement { .. } => "displacement control",
                    NonlinearControl::ArcLength { .. } => "arc-length control",
                };
                out.push(failed_case(
                    name,
                    kind,
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec![format!("tension/compression-only frames with {label} are not supported yet")],
                ));
                continue;
            }
            if frames.iter().any(|fd| fd.fiber.is_some() && fd.release.is_some()) {
                out.push(failed_case(
                    name,
                    kind,
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["nonlinear static (material): fiber sections with end releases are not supported yet".into()],
                ));
                continue;
            }
            if cl.imposed.iter().any(|&v| v != 0.0) {
                out.push(failed_case(
                    name,
                    kind,
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["nonlinear static (material): imposed joint displacements are not supported yet".into()],
                ));
                continue;
            }
            if geometric == GeometricNonlinearity::PDelta {
                if !m.areas.is_empty() {
                    out.push(failed_case(
                        name,
                        kind,
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec![
                            "P-Delta with area elements is not supported yet: geometric stiffness is implemented for frames only"
                                .into(),
                        ],
                    ));
                    continue;
                }
                if frames.iter().any(|fd| fd.release.is_some()) {
                    out.push(failed_case(
                        name,
                        kind,
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec!["P-Delta with fiber sections and end releases is not supported yet".into()],
                    ));
                    continue;
                }
                if !matches!(control, NonlinearControl::Load) {
                    out.push(failed_case(
                        name,
                        kind,
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec!["path control requires geometric None".into()],
                    ));
                    continue;
                }
            }
            if matches!(control, NonlinearControl::Load) {
                let outcome = match run_material_case(
                    s,
                    &map,
                    &frames,
                    &linear_fst,
                    &area_data,
                    &cl,
                    opts,
                    name,
                    geometric,
                    max_iterations,
                    tolerance,
                    steps,
                    &mut manifest,
                ) {
                    Ok(o) => o,
                    Err(cr) => {
                        out.push(cr);
                        continue;
                    }
                };
                u = outcome.u;
                residual = outcome.residual_relative;
                let pdelta_label = if geometric == GeometricNonlinearity::PDelta { ", P-Delta" } else { "" };
                nonlinear_result = Some(NonlinearResult {
                    geometric: if geometric == GeometricNonlinearity::PDelta { "p_delta" } else { "none" }.into(),
                    iterations: outcome.iterations,
                    relative_change: residual,
                    converged: true,
                    steps,
                    control: "load".into(),
                    load_factor: 1.0,
                    controlled_displacement: None,
                    final_step_length: None,
                });
                messages.push(format!(
                    "nonlinear static (material{pdelta_label}): {steps} load step(s), {} Newton iteration(s), final relative residual {:e}",
                    outcome.iterations, residual
                ));
                work_override = Some(outcome.external_work);
                fiber_ends_for_response = Some(outcome.fiber_ends);
                link_forces_for_response = Some(outcome.link_forces);
                fiber_geometric_for_checks = Some(outcome.fiber_geometric);
                fst_case = outcome.fst_case;
            } else {
                let outcome = match run_controlled_case(
                    s,
                    &map,
                    &frames,
                    &linear_fst,
                    &area_data,
                    &cl,
                    opts,
                    name,
                    max_iterations,
                    tolerance,
                    steps,
                    control,
                    &mut manifest,
                ) {
                    Ok(o) => o,
                    Err(cr) => {
                        out.push(cr);
                        continue;
                    }
                };
                let control_name = match control {
                    NonlinearControl::Displacement { .. } => "displacement",
                    NonlinearControl::ArcLength { .. } => "arc_length",
                    NonlinearControl::Load => "load",
                };
                // Reactions and checks are for the final applied load factor:
                // rebuild the case loads scaled by the controlled factor.
                let scaled: Vec<(usize, f64)> = pats.iter().map(|(p, sc)| (*p, *sc * outcome.load_factor)).collect();
                cl = build_case_loads(s, &frames, &linear_fst, &area_data, &scaled, &auto_forces);
                u = outcome.u;
                residual = outcome.residual_relative;
                nonlinear_result = Some(NonlinearResult {
                    geometric: "none".into(),
                    iterations: outcome.iterations,
                    relative_change: residual,
                    converged: true,
                    steps,
                    control: control_name.into(),
                    load_factor: outcome.load_factor,
                    controlled_displacement: outcome.controlled_displacement,
                    final_step_length: outcome.final_step_length,
                });
                messages.push(format!(
                    "nonlinear static ({control_name}): {steps} increment(s), {} Newton iteration(s), final relative \
                     residual {:e}, load factor {:.8}",
                    outcome.iterations, residual, outcome.load_factor
                ));
                work_override = Some(outcome.external_work);
                fiber_ends_for_response = Some(outcome.fiber_ends);
                link_forces_for_response = Some(outcome.link_forces);
            }
        } else if corotational_path {
            let (_, max_iterations, tolerance, steps, control) = nonlinear_opts.expect("nonlinear options");
            if !matches!(control, NonlinearControl::Load) {
                out.push(failed_case(
                    name,
                    kind,
                    Completion::Error,
                    PhysicalStatus::Indeterminate,
                    vec!["path control requires geometric None".into()],
                ));
                continue;
            }
            let outcome = match run_corotational_case(
                s,
                &map,
                &frames,
                &cl,
                opts,
                name,
                max_iterations,
                tolerance,
                steps,
                &mut manifest,
            ) {
                Ok(o) => o,
                Err(cr) => {
                    out.push(cr);
                    continue;
                }
            };
            u = outcome.u;
            residual = outcome.residual_relative;
            nonlinear_result = Some(NonlinearResult {
                geometric: "corotational".into(),
                iterations: outcome.iterations,
                relative_change: residual,
                converged: true,
                steps: outcome.steps,
                control: "load".into(),
                load_factor: 1.0,
                controlled_displacement: None,
                final_step_length: None,
            });
            messages.push(format!(
                "nonlinear static (corotational): {} accepted load step(s) of {steps} requested, {} Newton iteration(s), \
                 final relative residual {:e}",
                outcome.steps, outcome.iterations, residual
            ));
            work_override = Some(outcome.external_work);
            corot_for_response = Some(outcome.frame_ends);
        } else {
            let rhs0 = reduced_external_rhs(s, &map, &frames, &linear_fst, &area_data, &cl, &held);
            let t_solve = Instant::now();
            let x0 = factor.as_ref().map(|f| f.solve(&rhs0)).unwrap_or_default();
            manifest.timings.solve_s += t_solve.elapsed().as_secs_f64();
            let mut k_case = k.clone();
            let mut rhs = rhs0;
            let mut x = x0;

            let mut residual_override: Option<f64> = None;
            if let Some((geometric, max_iterations, tolerance, _steps, control)) = nonlinear_opts {
                if !matches!(control, NonlinearControl::Load) {
                    out.push(failed_case(
                        name,
                        kind,
                        Completion::Error,
                        PhysicalStatus::Indeterminate,
                        vec!["path control requires geometric None".into()],
                    ));
                    continue;
                }
                if has_tc {
                    let outcome = match run_tc_case(
                        s,
                        &map,
                        &frames,
                        &linear_fst,
                        &area_data,
                        &mut cl,
                        opts,
                        name,
                        geometric,
                        max_iterations,
                        tolerance,
                        &mut manifest,
                    ) {
                        Ok(o) => o,
                        Err(cr) => {
                            out.push(cr);
                            continue;
                        }
                    };
                    u = outcome.u;
                    fst_case = outcome.fst_case;
                    k_case = outcome.k_case;
                    rhs = outcome.rhs;
                    residual_override = Some(outcome.residual_relative);
                    used_tc = true;
                    nonlinear_result = Some(NonlinearResult {
                        geometric: if geometric == GeometricNonlinearity::PDelta { "p_delta" } else { "none" }.into(),
                        iterations: outcome.tc_iterations,
                        relative_change: outcome.relative_change,
                        converged: true,
                        steps: 1,
                        control: "load".into(),
                        load_factor: 1.0,
                        controlled_displacement: None,
                        final_step_length: None,
                    });
                    messages.push(format!(
                        "nonlinear static (tension/compression-only{}): {} active-set iteration(s){}",
                        if geometric == GeometricNonlinearity::PDelta { ", P-Delta" } else { "" },
                        outcome.tc_iterations,
                        if geometric == GeometricNonlinearity::PDelta {
                            format!(", {} P-Delta iteration(s)", outcome.pdelta_iterations)
                        } else {
                            String::new()
                        }
                    ));
                } else {
                    match geometric {
                        GeometricNonlinearity::None => {
                            nonlinear_result = Some(NonlinearResult {
                                geometric: "none".into(),
                                iterations: 1,
                                relative_change: 0.0,
                                converged: true,
                                steps: 1,
                                control: "load".into(),
                                load_factor: 1.0,
                                controlled_displacement: None,
                                final_step_length: None,
                            });
                        }
                        GeometricNonlinearity::Corotational => {
                            out.push(failed_case(
                                name,
                                kind,
                                Completion::Error,
                                PhysicalStatus::Indeterminate,
                                vec!["corotational analysis requires the co-rotational path".into()],
                            ));
                            continue;
                        }
                        GeometricNonlinearity::PDelta => {
                            if has_fibers {
                                out.push(failed_case(
                                    name,
                                    kind,
                                    Completion::Error,
                                    PhysicalStatus::Indeterminate,
                                    vec!["P-Delta with fiber sections is not supported yet".into()],
                                ));
                                continue;
                            }
                            if !m.areas.is_empty() {
                                out.push(failed_case(
                                name,
                                "nonlinear_static",
                                Completion::Error,
                                PhysicalStatus::Indeterminate,
                                vec![
                                    "P-Delta with area elements is not supported yet: geometric stiffness is implemented for frames only"
                                        .into(),
                                ],
                            ));
                                continue;
                            }
                            u = map.expand(&x);
                            for j in 0..nj {
                                for d in 0..6 {
                                    if held[j][d] {
                                        u[6 * j + d] = cl.imposed[6 * j + d];
                                    }
                                }
                            }
                            let mut iters = 0u32;
                            let mut last_change = f64::INFINITY;
                            let mut ok = false;
                            let mut failure: Option<CaseResult> = None;
                            let mut case_fst = linear_fst.clone();
                            let mut case_k = k.clone();
                            let mut case_rhs = rhs.clone();
                            let mut case_x = x;
                            for it in 1..=max_iterations {
                                iters = it;
                                let axial = axial_forces(&frames, &case_fst, &cl, &u);
                                let new_fst: Result<Vec<FrameStiffness>, String> = frames
                                    .iter()
                                    .zip(&axial)
                                    .map(|(fd, &n)| FrameStiffness::with_geometric(fd, n, &fd.name))
                                    .collect();
                                let new_fst = match new_fst {
                                    Ok(v) => v,
                                    Err(msg) => {
                                        failure = Some(failed_case(
                                            name,
                                            "nonlinear_static",
                                            Completion::Partial,
                                            PhysicalStatus::PhysicalLimit,
                                            vec![format!(
                                                "P-Delta: stiffness lost positive definiteness at iteration {it}: {msg}; \
                                             the load reaches the buckling limit or the structure becomes unstable"
                                            )],
                                        ));
                                        break;
                                    }
                                };
                                cl.f_full = case_nodal_loads(&frames, &new_fst, &area_data, &cl);
                                let new_rhs = reduced_external_rhs(s, &map, &frames, &new_fst, &area_data, &cl, &held);
                                let t_asm = Instant::now();
                                let new_k = match assemble_stiffness(s, &map, &frames, &new_fst, &area_data, None) {
                                    Ok(k) => k,
                                    Err(msg) => {
                                        failure = Some(failed_case(
                                            name,
                                            "nonlinear_static",
                                            Completion::Error,
                                            PhysicalStatus::Indeterminate,
                                            vec![msg],
                                        ));
                                        break;
                                    }
                                };
                                manifest.timings.assembly_s += t_asm.elapsed().as_secs_f64();
                                if n == 0 {
                                    case_fst = new_fst;
                                    case_k = new_k;
                                    case_rhs = new_rhs;
                                    last_change = 0.0;
                                    ok = true;
                                    break;
                                }
                                let t_fact = Instant::now();
                                let fres = struktal_math::factorize(
                                    opts.backend,
                                    &new_k,
                                    MatrixClass::Spd,
                                    opts.memory_budget,
                                );
                                manifest.timings.factorization_s += t_fact.elapsed().as_secs_f64();
                                let new_factor = match fres {
                                    Ok(f) => f,
                                    Err(err) => {
                                        let (c, p, msg) = match &err {
                                            SolverError::Singular { .. } | SolverError::NotPositiveDefinite { .. } => (
                                                Completion::Partial,
                                                PhysicalStatus::PhysicalLimit,
                                                format!(
                                                    "P-Delta: stiffness is no longer positive definite at iteration {it} \
                                                 ({err}); the load reaches the buckling limit or the structure becomes unstable"
                                                ),
                                            ),
                                            other => (
                                                Completion::Error,
                                                PhysicalStatus::Indeterminate,
                                                format!("P-Delta: factorization failed at iteration {it}: {other}"),
                                            ),
                                        };
                                        failure = Some(failed_case(name, "nonlinear_static", c, p, vec![msg]));
                                        break;
                                    }
                                };
                                let t_solve = Instant::now();
                                let new_x = new_factor.solve(&new_rhs);
                                manifest.timings.solve_s += t_solve.elapsed().as_secs_f64();
                                if new_x.iter().any(|v| !v.is_finite()) {
                                    failure = Some(failed_case(
                                        name,
                                        "nonlinear_static",
                                        Completion::Error,
                                        PhysicalStatus::NumericalNonConvergence,
                                        vec![format!("P-Delta: non-finite displacements at iteration {it}")],
                                    ));
                                    break;
                                }
                                let change = relative_change_norm(&case_x, &new_x);
                                case_x = new_x;
                                case_fst = new_fst;
                                case_k = new_k;
                                case_rhs = new_rhs;
                                u = map.expand(&case_x);
                                for j in 0..nj {
                                    for d in 0..6 {
                                        if held[j][d] {
                                            u[6 * j + d] = cl.imposed[6 * j + d];
                                        }
                                    }
                                }
                                last_change = change;
                                if change <= tolerance {
                                    ok = true;
                                    break;
                                }
                            }
                            if let Some(cr) = failure {
                                out.push(cr);
                                continue;
                            }
                            if !ok {
                                out.push(failed_case(
                                name,
                                "nonlinear_static",
                                Completion::Error,
                                PhysicalStatus::NumericalNonConvergence,
                                vec![format!(
                                    "P-Delta did not converge in {iters} iteration(s): last relative displacement change \
                                     {last_change:e}, tolerance {tolerance:e}"
                                )],
                            ));
                                continue;
                            }
                            fst_case = case_fst;
                            k_case = case_k;
                            rhs = case_rhs;
                            x = case_x;
                            nonlinear_result = Some(NonlinearResult {
                                geometric: "p_delta".into(),
                                iterations: iters,
                                relative_change: last_change,
                                converged: true,
                                steps: 1,
                                control: "load".into(),
                                load_factor: 1.0,
                                controlled_displacement: None,
                                final_step_length: None,
                            });
                        }
                    }
                }
            }
            residual =
                residual_override.unwrap_or_else(|| if n == 0 { 0.0 } else { relative_residual(&k_case, &x, &rhs) });
            if !used_tc {
                let mut u_common = map.expand(&x);
                for j in 0..nj {
                    for d in 0..6 {
                        if held[j][d] {
                            u_common[6 * j + d] = cl.imposed[6 * j + d];
                        }
                    }
                }
                u = u_common;
            }
        }

        let Response {
            joints,
            frames: frame_results,
            areas: area_results,
            links: link_results,
            cables: cable_results,
            reaction_res,
            gross,
            reaction_work,
        } = respond(
            &fst_case,
            fiber_ends_for_response.as_deref(),
            corot_for_response.as_deref(),
            &cl,
            &u,
            link_forces_for_response.as_deref(),
        );

        let applied_resultant = if nonlinear_opts.is_some_and(|(g, _, _, _, _)| g == GeometricNonlinearity::PDelta) {
            let geom =
                geometric_resultant(s, &frames, &linear_fst, &fst_case, &cl, &u, fiber_geometric_for_checks.as_deref());
            std::array::from_fn(|k| cl.resultant[k] - geom[k])
        } else {
            cl.resultant
        };
        if let Some(nr) = &nonlinear_result
            && fiber_ends_for_response.is_none()
            && corot_for_response.is_none()
            && !used_tc
        {
            messages.push(format!(
                "nonlinear static ({}): {} iteration(s), last relative displacement change {:e}",
                nr.geometric, nr.iterations, nr.relative_change
            ));
        }
        let fmag = applied_resultant[..3].iter().chain(&reaction_res[..3]).fold(gross[0], |a, v| a.max(v.abs()));
        let mmag = applied_resultant[3..].iter().chain(&reaction_res[3..]).fold(gross[1], |a, v| a.max(v.abs()));
        // Forces and moments set each other's scale through the model size: under
        // moments alone, every force is rounding noise and must not be its own scale.
        let (fmag, mmag) = (fmag.max(mmag / model_size), mmag.max(fmag * model_size));
        let ferr = (0..3).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
        let merr = (3..6).map(|k| (applied_resultant[k] + reaction_res[k]).abs()).fold(0.0, f64::max);
        let checks = Checks {
            residual_relative: residual,
            applied_resultant,
            reaction_resultant: reaction_res,
            equilibrium_force_error: if fmag > 0.0 { ferr / fmag } else { ferr },
            equilibrium_moment_error: if mmag > 0.0 { merr / mmag } else { merr },
            external_work: work_override
                .unwrap_or_else(|| 0.5 * (u.iter().zip(&cl.f_full).map(|(a, b)| a * b).sum::<f64>() + reaction_work)),
        };
        let unbalanced = !restrained_joint.iter().any(|&r| r) && n > 0;
        if unbalanced {
            messages.push("no restrained joints".into());
        }
        let cr = CaseResult {
            name: name.clone(),
            kind: kind.into(),
            status: CaseStatus::engine(Completion::Complete, PhysicalStatus::ResponseComputed),
            messages,
            joints,
            frames: frame_results,
            checks: Some(checks),
            areas: area_results,
            modal: None,
            envelope: None,
            nonlinear: nonlinear_result,
            pushover: None,
            buckling: None,
            links: link_results,
            cables: cable_results,
            history: None,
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
    let mut links = first.links.clone();
    let mut cables = first.cables.clone();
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
        for (a, b) in links.iter_mut().zip(&c.links) {
            for d in 0..6 {
                a.relative[d] += sc * b.relative[d];
                a.force[d] += sc * b.force[d];
            }
        }
        for (a, b) in cables.iter_mut().zip(&c.cables) {
            a.force += sc * b.force;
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
        nonlinear: None,
        pushover: None,
        buckling: None,
        links,
        cables,
        history: None,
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
        .chain(
            (!first.links.is_empty() || !first.cables.is_empty())
                .then(|| "link and cable results are not enveloped yet".to_string()),
        )
        .collect(),
        joints: vec![],
        frames: vec![],
        checks: None,
        areas: vec![],
        modal: None,
        envelope: Some(Envelope { joints, frames }),
        nonlinear: None,
        pushover: None,
        buckling: None,
        links: vec![],
        cables: vec![],
        history: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use struktal_core::validate;

    fn snapshot(model: serde_json::Value) -> Snapshot {
        validate(&struktal_core::model_from_json(&model.to_string()).expect("parse")).expect("valid")
    }

    fn column_model(cases: serde_json::Value) -> serde_json::Value {
        serde_json::json!({
            "schema_version": 9,
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": 5.0}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 16}}],
            "load_patterns": [{"name": "L"}],
            "joint_loads": [{"pattern": "L", "joint": "T", "values": [1000.0, 0.0, -5e5, 0.0, 0.0, 0.0]}],
            "load_cases": cases
        })
    }

    fn run_model(model: serde_json::Value) -> RunResult {
        let s = snapshot(model);
        run(&s, &Options { stations: 3, ..Default::default() })
    }

    #[test]
    fn nonlinear_without_geometric_equals_linear() {
        let lin = run_model(column_model(serde_json::json!([
            {"type": "LinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}]}
        ])));
        let nonlin = run_model(column_model(serde_json::json!([
            {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "None"}
        ])));
        let (a, b) = (&lin.cases[0], &nonlin.cases[0]);
        assert_eq!(a.status.completion(), Completion::Complete);
        assert_eq!(b.status.completion(), Completion::Complete);
        assert_eq!(b.kind, "nonlinear_static");
        assert_eq!(a.joints[1].displacement, b.joints[1].displacement);
        assert_eq!(a.joints[0].reaction, b.joints[0].reaction);
        assert_eq!(b.nonlinear.as_ref().expect("nonlinear info").iterations, 1);
    }

    #[test]
    fn pdelta_nonconvergence_is_reported() {
        let r = run_model(column_model(serde_json::json!([
            {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}],
             "geometric": "PDelta", "max_iterations": 1, "tolerance": 1e-12}
        ])));
        let c = &r.cases[0];
        assert_eq!(c.status.completion(), Completion::Error);
        assert_eq!(c.status.physical_status(), PhysicalStatus::NumericalNonConvergence);
        assert!(c.messages.iter().any(|m| m.contains("did not converge")), "{:?}", c.messages);
    }

    #[test]
    fn pdelta_with_areas_is_refused() {
        let mut model = column_model(serde_json::json!([
            {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"}
        ]));
        let m = model.as_object_mut().expect("object");
        m.insert(
            "materials".into(),
            serde_json::json!([
                {"name": "S", "e": 2e11, "nu": 0.3},
                {"name": "C", "e": 2e10, "nu": 0.2}
            ]),
        );
        m.insert(
            "joints".into(),
            serde_json::json!([
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": 5.0},
                {"name": "P", "x": 1.0, "y": 0.0, "z": 5.0, "restraint": [true, true, true, true, true, true]}
            ]),
        );
        m.insert(
            "area_sections".into(),
            serde_json::json!([
                {"name": "SH", "material": "C", "thickness": 0.1}
            ]),
        );
        m.insert(
            "areas".into(),
            serde_json::json!([
                {"name": "W", "joints": ["A", "P", "T"], "section": "SH"}
            ]),
        );
        let r = run_model(model);
        let c = &r.cases[0];
        assert_eq!(c.status.completion(), Completion::Error);
        assert!(c.messages.iter().any(|m| m.contains("area elements")), "{:?}", c.messages);
    }

    fn fiber_column(cases: serde_json::Value, nonlinear: Option<serde_json::Value>) -> serde_json::Value {
        let mut material = serde_json::json!({"name": "S", "e": 2e11, "nu": 0.3});
        if let Some(law) = nonlinear {
            material["nonlinear"] = law;
        }
        serde_json::json!({
            "schema_version": 10,
            "materials": [material],
            "sections": [{
                "name": "B", "material": "S", "j": 1e-6,
                "fibers": [
                    {"area": 0.0025, "y": -0.02, "z": -0.02},
                    {"area": 0.0025, "y": 0.02, "z": -0.02},
                    {"area": 0.0025, "y": -0.02, "z": 0.02},
                    {"area": 0.0025, "y": 0.02, "z": 0.02}
                ]
            }],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": 5.0}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B"}],
            "load_patterns": [{"name": "L"}],
            "joint_loads": [{"pattern": "L", "joint": "T", "values": [1000.0, 0.0, -1e5, 0.0, 0.0, 0.0]}],
            "load_cases": cases
        })
    }

    #[test]
    fn elastic_fiber_case_matches_linear_static() {
        let lin = run_model(fiber_column(
            serde_json::json!([
                {"type": "LinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}]}
            ]),
            None,
        ));
        let nonlin = run_model(fiber_column(
            serde_json::json!([
                {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}],
                 "geometric": "None", "steps": 3, "max_iterations": 50, "tolerance": 1e-12}
            ]),
            None,
        ));
        let (a, b) = (&lin.cases[0], &nonlin.cases[0]);
        assert_eq!(a.status.completion(), Completion::Complete);
        assert_eq!(b.status.completion(), Completion::Complete, "{:?}", b.messages);
        for d in 0..6 {
            assert!((a.joints[1].displacement[d] - b.joints[1].displacement[d]).abs() < 1e-12);
        }
        let n = b.nonlinear.as_ref().expect("nonlinear info");
        assert_eq!(n.steps, 3);
        assert!(n.converged);
    }

    #[test]
    fn material_nonlinearity_rejects_unsupported_combinations() {
        let law = serde_json::json!({"kind": "ElasticPerfectlyPlastic", "yield_stress": 250e6});
        // P-Delta with fiber sections runs; a load beyond the column Euler
        // limit reports the physical loss of positive definiteness.
        let pdelta = run_model(fiber_column(
            serde_json::json!([
                {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"}
            ]),
            Some(law.clone()),
        ));
        assert_eq!(pdelta.cases[0].status.completion(), Completion::Partial);
        assert_eq!(pdelta.cases[0].status.physical_status(), PhysicalStatus::PhysicalLimit);
        assert!(
            pdelta.cases[0].messages.iter().any(|m| m.contains("not positive definite")),
            "{:?}",
            pdelta.cases[0].messages
        );

        // A fiber frame with end releases is refused in the material path.
        let mut rel = fiber_column(
            serde_json::json!([
                {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "None"}
            ]),
            Some(law.clone()),
        );
        rel["frames"][0]["releases"] = serde_json::json!({"j": [false, false, false, true, false, false]});
        let r = run_model(rel);
        assert_eq!(r.cases[0].status.completion(), Completion::Error);
        assert!(r.cases[0].messages.iter().any(|m| m.contains("end releases")), "{:?}", r.cases[0].messages);
    }

    fn tc_parallel_model(geometric: &str) -> serde_json::Value {
        serde_json::json!({
            "schema_version": 11,
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 2.0, "y": 0.0, "z": 0.0}
            ],
            "frames": [
                {"name": "E", "i": "A", "j": "B", "section": "B"},
                {"name": "T", "i": "A", "j": "B", "section": "B", "tension_only": true},
                {"name": "C", "i": "A", "j": "B", "section": "B", "compression_only": true}
            ],
            "load_patterns": [{"name": "TENS"}, {"name": "COMP"}],
            "joint_loads": [
                {"pattern": "TENS", "joint": "B", "values": [1e5, 0.0, 0.0, 0.0, 0.0, 0.0]},
                {"pattern": "COMP", "joint": "B", "values": [-1e5, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "load_cases": [
                {"type": "NonlinearStatic", "name": "T", "loads": [{"pattern": "TENS", "scale": 1.0}], "geometric": geometric},
                {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "COMP", "scale": 1.0}], "geometric": geometric}
            ]
        })
    }

    #[test]
    fn tension_compression_only_bars_switch_and_match_in_pdelta() {
        for geometric in ["None", "PDelta"] {
            let r = run_model(tc_parallel_model(geometric));
            for (case, sign) in [("T", 1.0), ("C", -1.0)] {
                let c = r.cases.iter().find(|c| c.name == case).expect("case");
                assert_eq!(c.status.completion(), Completion::Complete, "{geometric} {case}: {:?}", c.messages);
                assert!((c.joints[1].displacement[0] - sign * 5e-5).abs() < 1e-12);
                assert!((c.joints[0].reaction.expect("reaction")[0] + sign * 1e5).abs() < 1e-6);
                let p = |name: &str| {
                    c.frames
                        .iter()
                        .find(|f| f.frame == name)
                        .expect("frame")
                        .stations
                        .iter()
                        .find(|s| (s.rel - 0.5).abs() < 1e-12)
                        .expect("station")
                        .actions[0]
                };
                assert!((p("E") - sign * 5e4).abs() < 1e-6);
                assert!((p(if case == "T" { "T" } else { "C" }) - sign * 5e4).abs() < 1e-6);
                assert!(p(if case == "T" { "C" } else { "T" }).abs() < 1e-6);
            }
        }
    }

    fn control_bar_model(law: serde_json::Value, control: serde_json::Value, steps: u32) -> serde_json::Value {
        let a = 1e-3;
        serde_json::json!({
            "schema_version": 16,
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3, "unit_weight": 0.0, "nonlinear": law}],
            "sections": [{
                "name": "B", "material": "S", "j": 1e-6,
                "fibers": [
                    {"area": a / 4.0, "y": -0.02, "z": -0.02},
                    {"area": a / 4.0, "y": 0.02, "z": -0.02},
                    {"area": a / 4.0, "y": -0.02, "z": 0.02},
                    {"area": a / 4.0, "y": 0.02, "z": 0.02}
                ]
            }],
            "joints": [
                {"name": "1", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "2", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "2", "values": [500e3, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "load_cases": [{
                "type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "P", "scale": 1.0}],
                "geometric": "None", "steps": steps, "max_iterations": 50, "tolerance": 1e-11,
                "control": control
            }]
        })
    }

    fn run_control(model: serde_json::Value, backend: Backend) -> RunResult {
        let s = snapshot(model);
        run(&s, &Options { stations: 3, backend, ..Default::default() })
    }

    #[test]
    fn displacement_control_reaches_the_perfectly_plastic_plateau_on_both_backends() {
        let law = serde_json::json!({"kind": "ElasticPerfectlyPlastic", "yield_stress": 250e6});
        let control = serde_json::json!({"type": "Displacement", "joint": "2", "component": "UX", "target": 0.02});
        for backend in Backend::all() {
            let r = run_control(control_bar_model(law.clone(), control.clone(), 8), backend);
            let c = r.cases.first().expect("one case");
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert_eq!(nr.control, "displacement");
            assert!((nr.load_factor - 0.5).abs() < 1e-12, "{backend:?}: {}", nr.load_factor);
            assert_eq!(nr.controlled_displacement, Some(0.02));
            let tip = c.joints.iter().find(|j| j.joint == "2").expect("2");
            let base = c.joints.iter().find(|j| j.joint == "1").expect("1");
            assert!((tip.displacement[0] - 0.02).abs() < 1e-14, "{backend:?}");
            assert!((base.reaction.expect("r")[0] + 250e3).abs() < 1e-8, "{backend:?}");
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-12 && checks.equilibrium_force_error < 1e-12,
                "{backend:?}: {checks:?}"
            );
            // Closed form: 0.5 Fy uy + Fy (u - uy).
            assert!((checks.external_work - 4687.5).abs() < 1e-9, "{backend:?}: {}", checks.external_work);
        }
    }

    #[test]
    fn arc_length_follows_a_softening_bar_past_the_limit_point_on_both_backends() {
        let law = serde_json::json!({"kind": "Bilinear", "yield_stress": 250e6, "hardening": -0.05});
        let control = serde_json::json!({
            "type": "ArcLength", "psi": 1e-8, "step_length": 0.02, "initial_step_length": 0.02,
            "min_step_length": 0.0, "required_iterations": 3, "max_restarts": 4
        });
        let (e, a, l, fy, b): (f64, f64, f64, f64, f64) = (2e11, 1e-3, 2.0, 250e6, -0.05);
        let uy = fy / e * l;
        let fy_total = fy * a;
        let kpost = b * e * a / l;
        let p: f64 = 500e3;
        let psi: f64 = 1e-8;
        let dl: f64 = 0.02;
        let c1 = kpost / p;
        let c0 = (fy_total - kpost * uy) / p;
        let p2 = (psi * p).powi(2);
        let qa = 1.0 + p2 * c1 * c1;
        let qb = 2.0 * p2 * c0 * c1;
        let qc = p2 * c0 * c0 - dl * dl;
        let u_ref = [
            (-qb + (qb * qb - 4.0 * qa * qc).sqrt()) / (2.0 * qa),
            (-qb - (qb * qb - 4.0 * qa * qc).sqrt()) / (2.0 * qa),
        ]
        .into_iter()
        .find(|&u| u > uy)
        .expect("post-peak root");
        let f_ref = fy_total + kpost * (u_ref - uy);
        let lam_ref = f_ref / p;
        for backend in Backend::all() {
            let r = run_control(control_bar_model(law.clone(), control.clone(), 1), backend);
            let c = r.cases.first().expect("one case");
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert_eq!(nr.control, "arc_length");
            assert!(
                (nr.load_factor - lam_ref).abs() <= 1e-11 * lam_ref,
                "{backend:?}: {} vs {lam_ref}",
                nr.load_factor
            );
            let tip = c.joints.iter().find(|j| j.joint == "2").expect("2");
            let base = c.joints.iter().find(|j| j.joint == "1").expect("1");
            assert!((tip.displacement[0] - u_ref).abs() <= 1e-11 * u_ref, "{backend:?}");
            assert!((base.reaction.expect("r")[0] + f_ref).abs() <= 1e-6 * f_ref, "{backend:?}");
            let checks = c.checks.as_ref().expect("checks");
            assert!(checks.residual_relative < 1e-12 && checks.equilibrium_force_error < 1e-12, "{backend:?}");
        }
    }

    #[test]
    fn arc_length_continues_on_the_perfectly_plastic_plateau_with_a_singular_tangent() {
        let law = serde_json::json!({"kind": "ElasticPerfectlyPlastic", "yield_stress": 250e6});
        let control = serde_json::json!({
            "type": "ArcLength", "psi": 0.0, "step_length": 0.01, "initial_step_length": 0.01,
            "min_step_length": 0.0, "required_iterations": 3, "max_restarts": 4
        });
        for backend in Backend::all() {
            let r = run_control(control_bar_model(law.clone(), control.clone(), 2), backend);
            let c = r.cases.first().expect("one case");
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert!((nr.load_factor - 0.5).abs() < 1e-12, "{backend:?}: {}", nr.load_factor);
            let tip = c.joints.iter().find(|j| j.joint == "2").expect("2");
            assert!((tip.displacement[0] - 0.02).abs() < 1e-14, "{backend:?}: {:?}", tip.displacement);
        }
    }

    #[test]
    fn load_control_on_a_softening_bar_stops_at_the_physical_limit() {
        let law = serde_json::json!({"kind": "Bilinear", "yield_stress": 250e6, "hardening": -0.05});
        let r = run_model(control_bar_model(law, serde_json::json!({"type": "Load"}), 1));
        let c = r.cases.first().expect("one case");
        assert_eq!(c.status.completion(), Completion::Partial);
        assert_eq!(c.status.physical_status(), PhysicalStatus::PhysicalLimit);
        assert!(c.messages.iter().any(|m| m.contains("not positive definite")), "{:?}", c.messages);
    }

    fn law_bar_model(
        e: f64,
        nu: f64,
        law: serde_json::Value,
        target: f64,
        reference: f64,
        steps: u32,
    ) -> serde_json::Value {
        let mut m = control_bar_model(
            law,
            serde_json::json!({"type": "Displacement", "joint": "2", "component": "UX", "target": target}),
            steps,
        );
        m["schema_version"] = serde_json::json!(19);
        m["materials"][0]["e"] = serde_json::json!(e);
        m["materials"][0]["nu"] = serde_json::json!(nu);
        m["joint_loads"][0]["values"][0] = serde_json::json!(reference);
        m
    }

    #[test]
    fn concrete_bar_tension_and_compression_match_the_closed_form_on_both_backends() {
        let law = serde_json::json!({
            "kind": "Concrete", "compressive_strength": 30e6, "peak_strain": 0.002,
            "residual_strength": 5e6, "ultimate_strain": 0.01, "unloading_slope_ratio": 0.1,
            "tensile_strength": 3e6, "tension_softening_modulus": 30e9
        });
        let (e, a, l) = (30e9, 1e-3, 2.0);
        // Compression at eps = -0.006: sigma = -17.5 MPa, N = -17.5 kN.
        let compression_force = -17.5e6 * a;
        // Tension at eps = +0.00015: sigma = 1.5 MPa, N = 1.5 kN.
        let tension_force = 1.5e6 * a;
        for backend in Backend::all() {
            for (target_index, force, expected_reaction) in
                [(-0.006 * l, compression_force, -compression_force), (0.00015 * l, tension_force, -tension_force)]
            {
                let model = law_bar_model(e, 0.2, law.clone(), target_index, force, 4);
                let r = run_control(model, backend);
                let c = r.cases.first().expect("one case");
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
                let nr = c.nonlinear.as_ref().expect("nonlinear result");
                assert_eq!(nr.control, "displacement");
                assert!((nr.load_factor - 1.0).abs() < 1e-10, "{backend:?}: {}", nr.load_factor);
                assert!((nr.controlled_displacement.expect("u") - target_index).abs() < 1e-14);
                let tip = c.joints.iter().find(|j| j.joint == "2").expect("2");
                let base = c.joints.iter().find(|j| j.joint == "1").expect("1");
                assert!((tip.displacement[0] - target_index).abs() < 1e-14, "{backend:?}");
                assert!(
                    (base.reaction.expect("r")[0] - expected_reaction).abs() < 1e-6,
                    "{backend:?}: {} vs {expected_reaction}",
                    base.reaction.expect("r")[0]
                );
                let checks = c.checks.as_ref().expect("checks");
                assert!(
                    checks.residual_relative < 1e-10 && checks.equilibrium_force_error < 1e-9,
                    "{backend:?}: {checks:?}"
                );
            }
        }
        // Subdividing the monotonic path does not change the committed result.
        let one = run_control(law_bar_model(e, 0.2, law.clone(), -0.006 * l, compression_force, 1), Backend::Faer);
        let many = run_control(law_bar_model(e, 0.2, law, -0.006 * l, compression_force, 12), Backend::Faer);
        let r1 = one.cases[0].joints.iter().find(|j| j.joint == "1").expect("1").reaction.expect("r");
        let r2 = many.cases[0].joints.iter().find(|j| j.joint == "1").expect("1").reaction.expect("r");
        assert!((r1[0] - r2[0]).abs() < 1e-6, "{r1:?} vs {r2:?}");
    }

    #[test]
    fn mazars_bar_tension_and_compression_match_the_damage_formula_on_both_backends() {
        let law = serde_json::json!({
            "kind": "Mazars", "threshold_strain": 1e-4,
            "tensile_parameter": 0.8, "tensile_rate": 2000.0,
            "compressive_parameter": 0.8, "compressive_rate": 1000.0, "beta": 1.06
        });
        let (e, nu, a, l) = (30e9, 0.2, 1e-3, 2.0);
        let eps_t: f64 = 4e-4;
        let damage_t = 1.0 - 0.2 * 1e-4 / eps_t - 0.8 * (-2000.0 * (eps_t - 1e-4)).exp();
        let force_t = (1.0 - damage_t) * e * eps_t * a;
        let eps_c: f64 = -0.001;
        let kappa_c = std::f64::consts::SQRT_2 * nu * (-eps_c);
        let damage_c = 1.0 - 0.2 * 1e-4 / kappa_c - 0.8 * (-1000.0 * (kappa_c - 1e-4)).exp();
        let force_c = (1.0 - damage_c) * e * eps_c * a;
        for backend in Backend::all() {
            for (target, force) in [(eps_t * l, force_t), (eps_c * l, force_c)] {
                let model = law_bar_model(e, nu, law.clone(), target, force, 4);
                let r = run_control(model, backend);
                let c = r.cases.first().expect("one case");
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
                let nr = c.nonlinear.as_ref().expect("nonlinear result");
                assert!((nr.load_factor - 1.0).abs() < 1e-9, "{backend:?}: {}", nr.load_factor);
                let base = c.joints.iter().find(|j| j.joint == "1").expect("1");
                assert!(
                    (base.reaction.expect("r")[0] + force).abs() < 1e-4 * force.abs().max(1.0),
                    "{backend:?}: {} vs {}",
                    base.reaction.expect("r")[0],
                    -force
                );
                let checks = c.checks.as_ref().expect("checks");
                assert!(checks.residual_relative < 1e-9, "{backend:?}: {checks:?}");
            }
        }
    }

    #[test]
    fn buckling_euler_column_matches_the_closed_form_on_both_backends() {
        let e: f64 = 200e9;
        let (l, a, i33, i22, pref) = (5.0_f64, 0.01_f64, 1e-4_f64, 4e-4_f64, 1e6_f64);
        let model = serde_json::json!({
            "schema_version": 17,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [{"name": "B", "material": "S", "area": a, "i33": i33, "i22": i22, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": l}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "T", "values": [0.0, 0.0, -pref, 0.0, 0.0, 0.0]}],
            "load_cases": [{
                "type": "Buckling", "name": "BUCK", "loads": [{"pattern": "P", "scale": 1.0}],
                "modes": 2, "tolerance": 1e-10
            }]
        });
        let pi2 = std::f64::consts::PI.powi(2);
        let weak = pi2 * e * i33 / (4.0 * l * l) / pref;
        let strong = pi2 * e * i22 / (4.0 * l * l) / pref;
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            let c = r.cases.first().expect("one case");
            assert_eq!(c.kind, "buckling");
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let b = c.buckling.as_ref().expect("buckling result");
            assert_eq!(b.modes.len(), 2);
            assert!((b.modes[0].load_factor / weak - 1.0).abs() < 1e-7, "{backend:?}: {}", b.modes[0].load_factor);
            assert!((b.modes[1].load_factor / strong - 1.0).abs() < 1e-7, "{backend:?}: {}", b.modes[1].load_factor);
            assert!(b.modes.iter().all(|m| m.residual < 1e-6), "{backend:?}");
            assert_eq!(b.modes[0].shape.len(), 33);
            let tip = c.joints.iter().find(|j| j.joint == "T").expect("T");
            assert!((tip.displacement[2] + pref * l / (e * a)).abs() < 1e-12, "{backend:?}: {:?}", tip.displacement);
            let base = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("reaction");
            assert!((base[2] - pref).abs() < 1e-6, "{backend:?}: {base:?}");
            let k = c.checks.as_ref().expect("checks");
            assert!(k.residual_relative < 1e-10 && k.equilibrium_force_error < 1e-10, "{backend:?}: {k:?}");
        }
    }

    #[test]
    fn buckling_under_tension_reports_no_positive_factor() {
        let mut model = serde_json::json!({
            "schema_version": 17,
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": 5.0}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B"}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "T", "values": [0.0, 0.0, 1e6, 0.0, 0.0, 0.0]}],
            "load_cases": [{
                "type": "Buckling", "name": "BUCK", "loads": [{"pattern": "P", "scale": 1.0}], "modes": 1
            }]
        });
        let r = run_model(model.clone());
        assert_eq!(r.cases[0].status.completion(), Completion::Error);
        assert_eq!(r.cases[0].status.physical_status(), PhysicalStatus::Indeterminate);
        assert!(r.cases[0].messages.iter().any(|m| m.contains("no positive buckling")), "{:?}", r.cases[0].messages);
        model["joint_loads"][0]["values"][2] = 0.0.into();
        let r = run_model(model);
        assert_eq!(r.cases[0].status.completion(), Completion::Error);
        assert!(r.cases[0].messages.iter().any(|m| m.contains("no positive buckling")), "{:?}", r.cases[0].messages);
    }

    fn pushover_cantilever(steps: u32) -> serde_json::Value {
        serde_json::json!({
            "schema_version": 15,
            "title": "pushover cantilever",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 200e9, "nu": 0.3}],
            "sections": [{
                "name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4,
                "plastic": {"yield_stress": 250e6, "z22": 2e-4, "z33": 2e-4}
            }],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": 4.0}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B"}],
            "load_patterns": [{"name": "P"}, {"name": "H"}],
            "joint_loads": [
                {"pattern": "P", "joint": "T", "values": [0.0, 0.0, -7.5e5, 0.0, 0.0, 0.0]},
                {"pattern": "H", "joint": "T", "values": [2.0e4, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "load_cases": [{
                "type": "Pushover", "name": "PO",
                "preload": [{"pattern": "P", "scale": 1.0}],
                "push": [{"pattern": "H", "scale": 1.0}],
                "steps": steps, "max_iterations": 30, "mechanism_tol": 1e-3
            }]
        })
    }

    #[test]
    fn pushover_cantilever_matches_the_pm_surface_and_collapses_at_the_base_hinge() {
        let r = run_model(pushover_cantilever(20));
        let c = r.cases.first().expect("one case");
        assert_eq!(c.status.completion(), Completion::Complete, "{:?}", c.messages);
        assert_eq!(c.kind, "pushover");
        let po = c.pushover.as_ref().expect("pushover result");
        assert_eq!(po.status, "mechanism");
        assert_eq!(po.active_hinges, 1);
        assert_eq!(po.hinge_events.len(), 1);
        assert_eq!(po.hinge_events[0].event, "formed");
        assert_eq!(po.hinge_events[0].frame, "COL");
        assert_eq!(po.hinge_events[0].end, "i");

        // Interaction surface Phi = p^2 + mz^2 + 3.5 p^2 mz^2 = 1 (my = 0).
        let p: f64 = 7.5e5 / (250e6 * 0.01);
        let mz = ((1.0 - p * p) / (1.0 + 3.5 * p * p)).sqrt();
        let m_cap = 250e6 * 2e-4 * mz;
        let h_cap = m_cap / 4.0;
        let lambda = h_cap / 2.0e4;
        let close = |a: f64, b: f64, rel: f64| assert!((a - b).abs() <= rel * b.abs().max(1.0), "{a} vs {b}");
        close(po.load_factor, lambda, 1e-8);
        close(po.hinge_events[0].load_factor, lambda, 1e-8);
        assert!(po.push_steps < 20.0 && po.push_steps > 10.0, "cut back adaptively: {}", po.push_steps);

        let e = 200e9;
        let ux = h_cap * 4.0_f64.powi(3) / (3.0 * e * 1e-4);
        let uz = -7.5e5 * 4.0 / (e * 0.01);
        let ry = h_cap * 4.0_f64.powi(2) / (2.0 * e * 1e-4);
        let t = c.joints.iter().find(|j| j.joint == "T").expect("T");
        close(t.displacement[0], ux, 1e-8);
        close(t.displacement[2], uz, 1e-8);
        close(t.displacement[4], ry, 1e-8);
        let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("reaction");
        close(a[0], -h_cap, 1e-8);
        close(a[2], 7.5e5, 1e-12);
        close(a[4], -h_cap * 4.0, 1e-8);
        let k = c.checks.as_ref().expect("checks");
        assert!(k.residual_relative < 1e-12, "{k:?}");
        assert!(k.equilibrium_force_error < 1e-12 && k.equilibrium_moment_error < 1e-12, "{k:?}");
    }

    #[test]
    fn pushover_without_plastic_sections_applies_the_full_push_load_elastically() {
        let mut model = pushover_cantilever(10);
        model["sections"][0].as_object_mut().expect("obj").remove("plastic");
        let r = run_model(model);
        let c = r.cases.first().expect("one case");
        assert_eq!(c.status.completion(), Completion::Complete, "{:?}", c.messages);
        let po = c.pushover.as_ref().expect("pushover result");
        assert_eq!(po.status, "completed");
        assert_eq!(po.load_factor, 1.0);
        assert_eq!(po.active_hinges, 0);
        assert_eq!(po.hinge_events.len(), 0);
        let t = c.joints.iter().find(|j| j.joint == "T").expect("T");
        let ux = 2.0e4 * 4.0_f64.powi(3) / (3.0 * 200e9 * 1e-4);
        let uz = -7.5e5 * 4.0 / (200e9 * 0.01);
        assert!((t.displacement[0] - ux).abs() <= 1e-10 * ux);
        assert!((t.displacement[2] - uz).abs() <= 1e-10 * uz.abs());
    }

    fn corotational_elastic_model(scale: f64) -> serde_json::Value {
        let e: f64 = 200e9;
        let (l, a, i, b): (f64, f64, f64, f64) = (5.0, 0.01, 1e-4, 1.0);
        let m = b * e * i / l;
        serde_json::json!({
            "schema_version": 18,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [{"name": "B", "material": "S", "area": a, "i33": i, "i22": 2e-4, "j": 2e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": l, "y": 0.0, "z": 0.0}
            ],
            "frames": [{"name": "BEAM", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 16}}],
            "load_patterns": [{"name": "M"}],
            "joint_loads": [{"pattern": "M", "joint": "T", "values": [0.0, 0.0, 0.0, 0.0, -scale * m, 0.0]}],
            "load_cases": [{"type": "NonlinearStatic", "name": "CORO", "loads": [{"pattern": "M", "scale": 1.0}],
                            "geometric": "Corotational", "steps": 8, "max_iterations": 80, "tolerance": 1e-8}]
        })
    }

    #[test]
    fn corotational_elastic_cantilever_matches_linear_and_large_rotation() {
        let small = run_model(corotational_elastic_model(1e-2));
        let lin = run_model({
            let mut m = corotational_elastic_model(1e-2);
            m["load_cases"] =
                serde_json::json!([{"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "M", "scale": 1.0}]}]);
            m
        });
        let (a, b) = (&lin.cases[0], &small.cases[0]);
        assert_eq!(a.status.completion(), Completion::Complete);
        assert_eq!(b.status.completion(), Completion::Complete, "{:?}", b.messages);
        for j in 0..2 {
            for d in 0..6 {
                let diff = (a.joints[j].displacement[d] - b.joints[j].displacement[d]).abs();
                assert!(diff <= 2e-4, "joint {j} dof {d}: {diff}");
            }
        }
        for backend in Backend::all() {
            let s = snapshot(corotational_elastic_model(1.0));
            let r = run(&s, &Options { stations: 3, backend, ..Default::default() });
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert_eq!(nr.geometric, "corotational");
            assert!(c.checks.as_ref().expect("checks").residual_relative < 1e-9, "{backend:?}");
            let tip = c.joints.iter().find(|j| j.joint == "T").expect("T");
            assert!((tip.displacement[4] + 1.0).abs() < 1e-8, "{backend:?}: {:?}", tip.displacement);
            let base = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("reaction");
            assert!((base[4] - 4e6).abs() < 1e-3, "{backend:?}: {base:?}");
        }
    }

    #[test]
    fn pdelta_fiber_column_matches_the_exact_beam_column_on_both_backends() {
        let e: f64 = 200e9;
        let (l, a, i, p, h): (f64, f64, f64, f64, f64) = (5.0, 0.01, 4e-6, 20_000.0, 100.0);
        let model = serde_json::json!({
            "schema_version": 18,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0,
                           "nonlinear": {"kind": "Bilinear", "yield_stress": 1e9, "hardening": 0.01}}],
            "sections": [{"name": "B", "material": "S", "j": 1e-6, "fibers": [
                {"area": 0.0025, "y": -0.02, "z": -0.02}, {"area": 0.0025, "y": 0.02, "z": -0.02},
                {"area": 0.0025, "y": -0.02, "z": 0.02}, {"area": 0.0025, "y": 0.02, "z": 0.02}
            ]}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "T", "x": 0.0, "y": 0.0, "z": l}
            ],
            "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
            "load_patterns": [{"name": "L"}],
            "joint_loads": [{"pattern": "L", "joint": "T", "values": [h, 0.0, -p, 0.0, 0.0, 0.0]}],
            "load_cases": [{"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}],
                            "geometric": "PDelta", "steps": 4, "max_iterations": 50, "tolerance": 1e-11}]
        });
        let k = (p / (e * i)).sqrt();
        let w = h / (p * k) * ((k * l).tan() - k * l);
        let rot = h / p * (1.0 / (k * l).cos() - 1.0);
        let m0 = h * (k * l).tan() / k;
        for backend in Backend::all() {
            let s = snapshot(model.clone());
            let r = run(&s, &Options { stations: 3, backend, ..Default::default() });
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert_eq!(nr.geometric, "p_delta");
            assert_eq!(nr.steps, 4);
            let tip = c.joints.iter().find(|j| j.joint == "T").expect("T");
            assert!((tip.displacement[0] - w).abs() <= 1e-9 * w.abs(), "{backend:?}: {}", tip.displacement[0]);
            assert!((tip.displacement[2] + p * l / (e * a)).abs() <= 1e-12, "{backend:?}");
            assert!((tip.displacement[4] - rot).abs() <= 1e-9 * rot.abs(), "{backend:?}: {}", tip.displacement[4]);
            let base = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("reaction");
            assert!((base[0] + h).abs() <= 1e-6, "{backend:?}: {base:?}");
            assert!((base[2] - p).abs() <= 1e-6, "{backend:?}: {base:?}");
            assert!((base[4] + m0).abs() <= 1e-6, "{backend:?}: {base:?}");
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-10 && checks.equilibrium_force_error < 1e-9,
                "{backend:?}: {checks:?}"
            );
        }
    }

    #[test]
    fn corotational_fiber_cantilever_matches_the_fiber_moment_curvature_on_both_backends() {
        let e: f64 = 200e9;
        let (l, fy, b, kappa): (f64, f64, f64, f64) = (5.0, 250e6, 0.01, 0.2);
        let (depth, width, ny, nz) = (0.3_f64, 0.2_f64, 20usize, 4usize);
        let (dy, dz) = (depth / ny as f64, width / nz as f64);
        let mut fibers = Vec::new();
        let mut moment = 0.0;
        let ey = fy / e;
        for iy in 0..ny {
            let y = -depth / 2.0 + (iy as f64 + 0.5) * dy;
            for iz in 0..nz {
                let z = -width / 2.0 + (iz as f64 + 0.5) * dz;
                fibers.push(serde_json::json!({"area": dy * dz, "y": y, "z": z}));
                let eps = -y * kappa;
                let stress = if eps.abs() <= ey { e * eps } else { (fy + b * e * (eps.abs() - ey)) * eps.signum() };
                moment += -y * stress * dy * dz;
            }
        }
        let n = 8usize;
        let mut joints = vec![
            serde_json::json!({"name": "J0", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]}),
        ];
        for k in 1..=n {
            joints.push(serde_json::json!({"name": format!("J{k}"), "x": l * k as f64 / n as f64, "y": 0.0, "z": 0.0,
                                           "restraint": [false, true, false, true, false, true]}));
        }
        let frames: Vec<serde_json::Value> = (0..n)
            .map(|k| serde_json::json!({"name": format!("B{k}"), "i": format!("J{k}"), "j": format!("J{}", k + 1), "section": "B"}))
            .collect();
        let model = serde_json::json!({
            "schema_version": 18,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0,
                           "nonlinear": {"kind": "Bilinear", "yield_stress": fy, "hardening": b}}],
            "sections": [{"name": "B", "material": "S", "j": 1e-4, "fibers": fibers}],
            "joints": joints,
            "frames": frames,
            "load_patterns": [{"name": "M"}],
            "joint_loads": [{"pattern": "M", "joint": format!("J{n}"), "values": [0.0, 0.0, 0.0, 0.0, -moment, 0.0]}],
            "load_cases": [{"type": "NonlinearStatic", "name": "CORO", "loads": [{"pattern": "M", "scale": 1.0}],
                            "geometric": "Corotational", "steps": 8, "max_iterations": 80, "tolerance": 1e-8}]
        });
        let theta = kappa * l;
        let ux = l * theta.sin() / theta - l;
        let uz = l * (1.0 - theta.cos()) / theta;
        for backend in Backend::all() {
            let s = snapshot(model.clone());
            let r = run(&s, &Options { stations: 3, backend, ..Default::default() });
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let nr = c.nonlinear.as_ref().expect("nonlinear result");
            assert_eq!(nr.geometric, "corotational");
            let tip = c.joints.iter().find(|j| j.joint == format!("J{n}")).expect("tip");
            assert!((tip.displacement[4] + theta).abs() < 1e-6, "{backend:?}: {:?}", tip.displacement);
            assert!(
                (tip.displacement[0] - ux).abs() <= 0.01 * ux.abs(),
                "{backend:?}: {} vs {ux}",
                tip.displacement[0]
            );
            assert!(
                (tip.displacement[2] - uz).abs() <= 0.01 * uz.abs(),
                "{backend:?}: {} vs {uz}",
                tip.displacement[2]
            );
            let base = c.joints.iter().find(|j| j.joint == "J0").expect("base").reaction.expect("reaction");
            assert!((base[4] - moment).abs() <= 1e-8 * moment.abs(), "{backend:?}: {} vs {moment}", base[4]);
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-9 && checks.equilibrium_force_error < 1e-9,
                "{backend:?}: {checks:?}"
            );
        }
    }

    #[test]
    fn linear_link_axial_and_rotational_springs_match_on_both_backends() {
        let model = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 200e9, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, false, true, true]}
            ],
            "links": [{"name": "L1", "i": "A", "j": "B", "components": [
                {"component": "UX", "law": {"kind": "Elastic", "stiffness": 2e5}},
                {"component": "RX", "law": {"kind": "Elastic", "stiffness": 1e5}}
            ]}],
            "load_patterns": [{"name": "L"}],
            "joint_loads": [{"pattern": "L", "joint": "B", "values": [1000.0, 0.0, 0.0, 400.0, 0.0, 0.0]}],
            "load_cases": [{"type": "LinearStatic", "name": "LC", "loads": [{"pattern": "L", "scale": 1.0}]}]
        });
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B");
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            assert!((b.displacement[0] - 0.005).abs() < 1e-12, "{backend:?}: {:?}", b.displacement);
            assert!((b.displacement[3] - 0.004).abs() < 1e-12, "{backend:?}: {:?}", b.displacement);
            assert!((a[0] + 1000.0).abs() < 1e-6 && (a[3] + 400.0).abs() < 1e-6, "{backend:?}: {a:?}");
            let link = c.links.iter().find(|l| l.link == "L1").expect("link result");
            assert!((link.relative[0] - 0.005).abs() < 1e-12);
            assert!((link.relative[3] - 0.004).abs() < 1e-12);
            assert!((link.force[0] - 1000.0).abs() < 1e-6);
            assert!((link.force[3] - 400.0).abs() < 1e-6);
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-12 && checks.equilibrium_force_error < 1e-10,
                "{backend:?}: {checks:?}"
            );
        }
    }

    #[test]
    fn gap_and_hook_links_open_and_close_against_parallel_axial_bar_on_both_backends() {
        let kf: f64 = 1e6;
        let model = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": kf, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 1.0, "i33": 1.0, "i22": 1.0, "j": 1.0}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
            "links": [
                {"name": "GAP", "i": "A", "j": "B", "components": [
                    {"component": "UX", "law": {"kind": "Gap", "stiffness": 2e6, "gap": 0.001}}
                ]},
                {"name": "HOOK", "i": "A", "j": "B", "components": [
                    {"component": "UX", "law": {"kind": "Hook", "stiffness": 3e6, "gap": 0.002}}
                ]}
            ],
            "load_patterns": [{"name": "TENS"}, {"name": "COMP"}],
            "joint_loads": [
                {"pattern": "TENS", "joint": "B", "values": [5000.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
                {"pattern": "COMP", "joint": "B", "values": [-8000.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "load_cases": [
                {"type": "NonlinearStatic", "name": "T", "loads": [{"pattern": "TENS", "scale": 1.0}],
                 "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11},
                {"type": "NonlinearStatic", "name": "C", "loads": [{"pattern": "COMP", "scale": 1.0}],
                 "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11}
            ]
        });
        let u_t = (5000.0 + 3e6 * 0.002) / (1e6 + 3e6);
        let face_t = 3e6 * (u_t - 0.002);
        let u_c = (-8000.0 - 2e6 * 0.001) / (1e6 + 2e6);
        let fgap_c = 2e6 * (u_c + 0.001);
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            for (case, u, gap, hook, reaction) in [("T", u_t, 0.0, face_t, -5000.0), ("C", u_c, fgap_c, 0.0, 8000.0)] {
                let c = r.cases.iter().find(|c| c.name == case).expect("case");
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?} {case}: {:?}", c.messages);
                let b = c.joints.iter().find(|j| j.joint == "B").expect("B");
                assert!((b.displacement[0] - u).abs() < 1e-11, "{backend:?} {case}: {} vs {u}", b.displacement[0]);
                let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
                assert!((a[0] - reaction).abs() < 1e-6, "{backend:?} {case}: {a:?}");
                let get = |name: &str| c.links.iter().find(|l| l.link == name).expect("link");
                assert!((get("GAP").force[0] - gap).abs() < 1e-6, "{backend:?} {case}: {:?}", get("GAP"));
                assert!((get("HOOK").force[0] - hook).abs() < 1e-6, "{backend:?} {case}: {:?}", get("HOOK"));
                assert!((get("GAP").relative[0] - u).abs() < 1e-11);
                let checks = c.checks.as_ref().expect("checks");
                assert!(
                    checks.residual_relative < 1e-10 && checks.equilibrium_force_error < 1e-9,
                    "{backend:?} {case}: {checks:?}"
                );
            }
        }
    }

    #[test]
    fn bilinear_link_and_parallel_bar_match_the_closed_form_on_both_backends() {
        let model = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 1e6, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 1.0, "i33": 1.0, "i22": 1.0, "j": 1.0}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
            "links": [{"name": "SLIP", "i": "A", "j": "B", "components": [
                {"component": "UX", "law": {"kind": "Bilinear", "stiffness": 2e6, "yield_force": 4000.0, "hardening": 0.1}}
            ]}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "B", "values": [10000.0, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "load_cases": [{"type": "NonlinearStatic", "name": "NL", "loads": [{"pattern": "P", "scale": 1.0}],
                            "geometric": "None", "steps": 4, "max_iterations": 50, "tolerance": 1e-11}]
        });
        let u = 0.002 + (10000.0 - 6000.0) / 1.2e6;
        let force = 4000.0 + 0.1 * 2e6 * (u - 0.002);
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B");
            assert!((b.displacement[0] - u).abs() < 1e-10, "{backend:?}: {} vs {u}", b.displacement[0]);
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            assert!((a[0] + 10000.0).abs() < 1e-5, "{backend:?}: {a:?}");
            let link = c.links.iter().find(|l| l.link == "SLIP").expect("link");
            assert!((link.force[0] - force).abs() < 1e-4, "{backend:?}: {:?}", link);
            assert!((link.relative[0] - u).abs() < 1e-10);
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-10 && checks.equilibrium_force_error < 1e-9,
                "{backend:?}: {checks:?}"
            );
        }
    }

    #[test]
    fn cable_sag_reactions_and_tendon_anchor_loads_match_on_both_backends() {
        let cable_model = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [
                {"name": "S", "e": 200e9, "nu": 0.3, "unit_weight": 0.0},
                {"name": "C", "e": 200e9, "nu": 0.3, "unit_weight": 1000.0}
            ],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 10.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
            "cables": [{"name": "C1", "i": "A", "j": "B", "material": "C", "area": 0.001, "sag": 0.25}],
            "load_patterns": [{"name": "SW", "self_weight_multiplier": 1.0}],
            "load_cases": [{"type": "LinearStatic", "name": "SW", "loads": [{"pattern": "SW", "scale": 1.0}]}]
        });
        let tendon_model = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 200e9, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 4.0, "y": 3.0, "z": 0.0, "restraint": [true, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "A", "j": "B", "section": "B"}],
            "tendons": [{"name": "T1", "pattern": "P", "joints": ["A", "B"], "force": 2500.0}],
            "load_patterns": [{"name": "P"}],
            "load_cases": [{"type": "LinearStatic", "name": "P", "loads": [{"pattern": "P", "scale": 1.0}]}]
        });
        let h = 1000.0 * 0.001 * 10.0 * 10.0 / (8.0 * 0.25); // w L²/(8 sag) = 50 N
        for backend in Backend::all() {
            let r = run_control(cable_model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B").reaction.expect("r");
            assert!((a[0] + h).abs() < 1e-8 && (b[0] - h).abs() < 1e-8, "{backend:?}: {a:?} {b:?}");
            assert!((a[2] - 5.0).abs() < 1e-8 && (b[2] - 5.0).abs() < 1e-8, "{backend:?}: {a:?} {b:?}");
            let cable = c.cables.iter().find(|x| x.cable == "C1").expect("cable");
            assert!((cable.force - h).abs() < 1e-9, "{backend:?}: {}", cable.force);
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-10 && checks.equilibrium_force_error < 1e-9,
                "{backend:?}: {checks:?}"
            );

            let r = run_control(tendon_model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B").reaction.expect("r");
            // Unit vector A->B is (0.8, 0.6, 0); the tendon pulls A toward B and B toward A.
            assert!((a[0] + 2000.0).abs() < 1e-8 && (a[1] + 1500.0).abs() < 1e-8, "{backend:?}: {a:?}");
            assert!((b[0] - 2000.0).abs() < 1e-8 && (b[1] - 1500.0).abs() < 1e-8, "{backend:?}: {b:?}");
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.equilibrium_force_error < 1e-9 && checks.equilibrium_moment_error < 1e-9,
                "{backend:?}: {checks:?}"
            );
        }
    }

    #[test]
    fn cable_pretension_axial_rhs_and_transverse_stiffness_match_on_both_backends() {
        // Axial: a pretensioned cable pulls at +X, so RHS is P - T0.
        let axial = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 200e9, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, true, true, true]}
            ],
            "cables": [{"name": "C", "i": "A", "j": "B", "material": "S", "area": 1e-4, "initial_tension": 5000.0}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "B", "values": [8000.0, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "load_cases": [{"type": "LinearStatic", "name": "P", "loads": [{"pattern": "P", "scale": 1.0}]}]
        });
        // Transverse: a taut cable has stiffness T0/L in the transverse directions.
        let transverse = serde_json::json!({
            "schema_version": 20,
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 200e9, "nu": 0.3}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 1e-4}],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [true, false, true, true, true, true]}
            ],
            "cables": [{"name": "C", "i": "A", "j": "B", "material": "S", "area": 1e-4, "initial_tension": 50000.0}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "B", "values": [0.0, 1000.0, 0.0, 0.0, 0.0, 0.0]}],
            "load_cases": [{"type": "LinearStatic", "name": "P", "loads": [{"pattern": "P", "scale": 1.0}]}]
        });
        let ka = 200e9 * 1e-4 / 2.0;
        let u_ax = (8000.0 - 5000.0) / ka;
        let u_tr = 1000.0 / (50000.0 / 2.0);
        for backend in Backend::all() {
            let r = run_control(axial.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B");
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            assert!((b.displacement[0] - u_ax).abs() < 1e-14, "{backend:?}: {:?}", b.displacement);
            assert!((a[0] + 8000.0).abs() < 1e-7, "{backend:?}: {a:?}");
            assert!((c.cables[0].force - 8000.0).abs() < 1e-6, "{backend:?}: {:?}", c.cables[0]);
            let checks = c.checks.as_ref().expect("checks");
            assert!(
                checks.residual_relative < 1e-11 && checks.equilibrium_force_error < 1e-9,
                "{backend:?}: {checks:?}"
            );

            let r = run_control(transverse.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let b = c.joints.iter().find(|j| j.joint == "B").expect("B");
            let a = c.joints.iter().find(|j| j.joint == "A").expect("A").reaction.expect("r");
            assert!((b.displacement[1] - u_tr).abs() < 1e-12, "{backend:?}: {:?}", b.displacement);
            assert!((a[0] + 50000.0).abs() < 1e-6 && (a[1] + 1000.0).abs() < 1e-6, "{backend:?}: {a:?}");
            assert!((c.cables[0].force - 50000.0).abs() < 1e-6, "{backend:?}: {:?}", c.cables[0]);
        }
    }
    fn th_case_json(
        name: &str,
        method: &str,
        loads: bool,
        dt: f64,
        steps: u32,
        extra: serde_json::Value,
    ) -> serde_json::Value {
        let mut case = serde_json::json!({
            "type": "TimeHistory",
            "name": name,
            "dt": dt,
            "steps": steps,
            "method": method,
            "loads": if loads { serde_json::json!([{"pattern": "P", "scale": 1.0}]) } else { serde_json::json!([]) },
            "load_function": if loads { serde_json::json!("STEP") } else { serde_json::json!(null) }
        });
        if let (Some(obj), Some(extra)) = (case.as_object_mut(), extra.as_object()) {
            for (k, v) in extra {
                obj.insert(k.clone(), v.clone());
            }
        }
        case
    }

    #[test]
    fn time_history_modal_and_direct_sdof_match_the_closed_form_on_both_backends() {
        let (m, w, f, k) = (1000.0, 2.0 * std::f64::consts::PI, 1000.0, 1000.0 * (2.0 * std::f64::consts::PI).powi(2));
        let zeta = 0.05;
        let a1 = 2.0 * zeta / w;
        let wd = w * (1.0 - zeta * zeta).sqrt();
        let cases = serde_json::json!([
            th_case_json("MODAL", "modal", true, 0.01, 50, serde_json::json!({"modes": 1, "modal_damping": 0.0})),
            th_case_json("DIRECT", "direct", true, 0.01, 50, serde_json::json!({})),
            th_case_json(
                "NEWMARK",
                "direct",
                true,
                0.01,
                50,
                serde_json::json!({
                    "damping": {"mass": 0.0, "stiffness": a1}
                })
            ),
            th_case_json(
                "HHT",
                "direct",
                true,
                0.01,
                50,
                serde_json::json!({
                    "integrator": {"kind": "Hht", "alpha": -0.02},
                    "damping": {"mass": 0.0, "stiffness": a1}
                })
            ),
        ]);
        let model = serde_json::json!({
            "schema_version": 21,
            "title": "SDOF time history unit test",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [{
                "name": "A", "x": 0.0, "y": 0.0, "z": 0.0,
                "restraint": [false, true, true, true, true, true],
                "springs": [k, 0.0, 0.0, 0.0, 0.0, 0.0],
                "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]
            }],
            "frames": [],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "A", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": cases
        });
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            assert_eq!(r.cases.len(), 4, "{backend:?}");
            for case in &r.cases {
                assert_eq!(
                    case.status.completion(),
                    Completion::Complete,
                    "{backend:?} {}: {:?}",
                    case.name,
                    case.messages
                );
                assert_eq!(case.kind, "time_history");
                let h = case.history.as_ref().expect("history");
                assert_eq!(h.joints.len(), 1);
                assert_eq!(h.joints[0].joint, "A");
                let a = &h.joints[0].acceleration;
                let u = &h.joints[0].displacement;
                let v = &h.joints[0].velocity;
                for step in [0usize, 12, 25, 37, 50] {
                    let t = step as f64 * 0.01;
                    let (ue, ve, ae) = if case.name == "MODAL" || case.name == "DIRECT" {
                        (f / k * (1.0 - (w * t).cos()), f / k * w * (w * t).sin(), f / m * (w * t).cos())
                    } else {
                        let e = (-zeta * w * t).exp();
                        let root = (1.0 - zeta * zeta).sqrt();
                        let ue = f / k * (1.0 - e * ((wd * t).cos() + zeta / root * (wd * t).sin()));
                        let ve = f / k * e * (w / root) * (wd * t).sin();
                        let ae = (f - k * ue - a1 * k * ve) / m;
                        (ue, ve, ae)
                    };
                    let scale = [f / k, f / k * w, f / m];
                    for (got, want, denom, label) in [
                        (u[step][0], ue, scale[0], "u"),
                        (v[step][0], ve, scale[1], "v"),
                        (a[step][0], ae, scale[2], "a"),
                    ] {
                        assert!(
                            (got - want).abs() <= 5e-3 * denom,
                            "{backend:?} {} step {step} {label}: got {got} want {want}",
                            case.name
                        );
                    }
                }
                assert_eq!(case.joints[0].displacement[0], u[50][0]);
                assert!(
                    case.history.as_ref().expect("h").method == if case.name == "MODAL" { "modal" } else { "direct" }
                );
            }
        }
    }

    #[test]
    fn time_history_two_dof_modal_and_direct_match_modal_superposition_on_both_backends() {
        let m = 1000.0;
        let w1 = 2.0 * std::f64::consts::PI;
        let w2 = 4.0 * std::f64::consts::PI;
        let kg = m * w1 * w1;
        let kl = 0.5 * m * (w2 * w2 - w1 * w1);
        let f = 1000.0;
        let model = serde_json::json!({
            "schema_version": 21,
            "title": "two DOF time history",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0,
                 "restraint": [false, true, true, true, true, true],
                 "springs": [kg, 0.0, 0.0, 0.0, 0.0, 0.0],
                 "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0,
                 "restraint": [false, true, true, true, true, true],
                 "springs": [kg, 0.0, 0.0, 0.0, 0.0, 0.0],
                 "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "frames": [],
            "links": [{"name": "L", "i": "A", "j": "B", "components": [
                {"component": "UX", "law": {"kind": "Elastic", "stiffness": kl}}
            ]}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "A", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": [
                th_case_json("MODAL2", "modal", true, 0.005, 100, serde_json::json!({"modes": 2, "modal_damping": 0.0})),
                th_case_json("DIRECT2", "direct", true, 0.005, 100, serde_json::json!({}))
            ]
        });
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            for c in &r.cases {
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?} {}: {:?}", c.name, c.messages);
                let h = c.history.as_ref().expect("history");
                let ja = h.joints.iter().find(|j| j.joint == "A").expect("A");
                let jb = h.joints.iter().find(|j| j.joint == "B").expect("B");
                for step in [25usize, 75] {
                    let t = step as f64 * 0.005;
                    let (c1, s1) = ((w1 * t).cos(), (w1 * t).sin());
                    let (c2, s2) = ((w2 * t).cos(), (w2 * t).sin());
                    let scale = f / (2.0 * m);
                    let ua = scale * ((1.0 - c1) / (w1 * w1) + (1.0 - c2) / (w2 * w2));
                    let ub = scale * ((1.0 - c1) / (w1 * w1) - (1.0 - c2) / (w2 * w2));
                    let va = scale * (s1 / w1 + s2 / w2);
                    let vb = scale * (s1 / w1 - s2 / w2);
                    let aa = scale * (c1 + c2);
                    let ab = scale * (c1 - c2);
                    assert!(
                        (ja.displacement[step][0] - ua).abs() <= 5e-3 * scale / (w1 * w1),
                        "{backend:?} {} uA",
                        c.name
                    );
                    assert!(
                        (jb.displacement[step][0] - ub).abs() <= 5e-3 * scale / (w1 * w1),
                        "{backend:?} {} uB",
                        c.name
                    );
                    assert!((ja.velocity[step][0] - va).abs() <= 5e-3 * scale / w1, "{backend:?} {} vA", c.name);
                    assert!((jb.velocity[step][0] - vb).abs() <= 5e-3 * scale / w1, "{backend:?} {} vB", c.name);
                    assert!((ja.acceleration[step][0] - aa).abs() <= 5e-3 * scale, "{backend:?} {} aA", c.name);
                    assert!((jb.acceleration[step][0] - ab).abs() <= 5e-3 * scale, "{backend:?} {} aB", c.name);
                }
            }
        }
    }

    #[test]
    fn time_history_base_acceleration_and_multi_support_match_the_closed_form_on_both_backends() {
        let (m, w, k): (f64, f64, f64) =
            (1000.0, 2.0 * std::f64::consts::PI, 1000.0 * (2.0 * std::f64::consts::PI).powi(2));
        let ag = 3.0;
        let base = serde_json::json!({
            "schema_version": 21,
            "title": "base acceleration",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0,
                        "restraint": [false, true, true, true, true, true],
                        "springs": [k, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "frames": [],
            "load_patterns": [],
            "time_functions": [{"name": "AG", "points": [[0.0, ag]]}],
            "load_cases": [
                {"type": "TimeHistory", "name": "BASE_DIRECT", "dt": 0.01, "steps": 50, "method": "direct",
                 "loads": [], "ground_acceleration": {"axis": "X", "function": "AG"}},
                {"type": "TimeHistory", "name": "BASE_MODAL", "dt": 0.01, "steps": 50, "method": "modal",
                 "modes": 1, "modal_damping": 0.0, "loads": [],
                 "ground_acceleration": {"axis": "X", "function": "AG"}}
            ]
        });
        for backend in Backend::all() {
            let r = run_control(base.clone(), backend);
            for c in &r.cases {
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?} {}: {:?}", c.name, c.messages);
                let h = c.history.as_ref().expect("history").joints[0].clone();
                for step in [10usize, 30, 50] {
                    let t = step as f64 * 0.01;
                    let ue = -ag / (w * w) * (1.0 - (w * t).cos());
                    let ve = -ag / w * (w * t).sin();
                    let ae = -ag * (w * t).cos();
                    assert!((h.displacement[step][0] - ue).abs() <= 5e-3 * ag / (w * w), "{backend:?} {} u", c.name);
                    assert!((h.velocity[step][0] - ve).abs() <= 5e-3 * ag / w, "{backend:?} {} v", c.name);
                    assert!((h.acceleration[step][0] - ae).abs() <= 5e-3 * ag, "{backend:?} {} a", c.name);
                }
            }
        }
        let (k1, k2, p0, mms): (f64, f64, f64, f64) = (2e5, 1e5, 0.01, 1000.0);
        let wms: f64 = ((k1 + k2) / mms).sqrt();
        let multi = serde_json::json!({
            "schema_version": 21,
            "title": "multi support",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0,
                 "restraint": [false, true, true, true, true, true],
                 "added_mass": [mms, 0.0, 0.0, 0.0, 0.0, 0.0]},
                {"name": "C", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]}
            ],
            "frames": [],
            "links": [
                {"name": "L1", "i": "A", "j": "B", "components": [
                    {"component": "UX", "law": {"kind": "Elastic", "stiffness": k1}}]},
                {"name": "L2", "i": "B", "j": "C", "components": [
                    {"component": "UX", "law": {"kind": "Elastic", "stiffness": k2}}]}
            ],
            "load_patterns": [],
            "time_functions": [
                {"name": "PA", "points": [[0.0, p0]]},
                {"name": "PC", "points": [[0.0, -p0]]}
            ],
            "load_cases": [{
                "type": "TimeHistory", "name": "MS", "dt": 0.001, "steps": 200, "method": "direct",
                "loads": [],
                "support_motions": [
                    {"joint": "A", "component": "UX", "function": "PA"},
                    {"joint": "C", "component": "UX", "function": "PC"}
                ]
            }]
        });
        for backend in Backend::all() {
            let r = run_control(multi.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let h = c.history.as_ref().expect("history");
            let jb = h.joints.iter().find(|j| j.joint == "B").expect("B");
            let ja = h.joints.iter().find(|j| j.joint == "A").expect("A");
            let jc = h.joints.iter().find(|j| j.joint == "C").expect("C");
            let amp = (k1 * p0 - k2 * p0) / (k1 + k2);
            for step in [0usize, 100, 200] {
                let t = step as f64 * 0.001;
                let ue = amp * (1.0 - (wms * t).cos());
                let ve = amp * wms * (wms * t).sin();
                let ae = amp * wms * wms * (wms * t).cos();
                assert!((jb.displacement[step][0] - ue).abs() <= 5e-3 * p0, "{backend:?} step {step} u");
                assert!((jb.velocity[step][0] - ve).abs() <= 5e-3 * p0 * wms, "{backend:?} step {step} v");
                assert!((jb.acceleration[step][0] - ae).abs() <= 5e-3 * p0 * wms * wms, "{backend:?} step {step} a");
            }
            for step in 0..=200 {
                assert_eq!(ja.displacement[step][0], p0, "{backend:?} prescribed A");
                assert_eq!(jc.displacement[step][0], -p0, "{backend:?} prescribed C");
                assert_eq!(ja.velocity[step][0], 0.0);
                assert_eq!(ja.acceleration[step][0], 0.0);
            }
            let final_b = c.joints.iter().find(|j| j.joint == "B").expect("B result");
            assert!((final_b.displacement[0] - jb.displacement[200][0]).abs() < 1e-15);
        }
    }

    #[test]
    fn time_history_nonlinear_fiber_bar_matches_the_piecewise_closed_form_on_both_backends() {
        let (l, a, e, fy, m): (f64, f64, f64, f64, f64) = (2.0, 0.001, 200e9, 250e6, 1000.0);
        let k = e * a / l;
        let fy_force = fy * a;
        let f = 1.5 * fy_force;
        let w: f64 = (k / m).sqrt();
        let uy = fy_force / k;
        let t1 = (1.0 - fy_force / f).acos() / w;
        let v1 = w * ((f / k).powi(2) - (f / k - uy).powi(2)).sqrt();
        let ap = (f - fy_force) / m;
        let model = serde_json::json!({
            "schema_version": 21,
            "title": "nonlinear fiber time history",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": e, "nu": 0.3, "unit_weight": 0.0,
                "nonlinear": {"kind": "Bilinear", "yield_stress": fy, "hardening": 0.0}}],
            "sections": [{"name": "B", "material": "S", "j": 1e-6, "fibers": [
                {"area": a / 4.0, "y": -0.02, "z": -0.02},
                {"area": a / 4.0, "y": 0.02, "z": -0.02},
                {"area": a / 4.0, "y": -0.02, "z": 0.02},
                {"area": a / 4.0, "y": 0.02, "z": 0.02}
            ]}],
            "joints": [
                {"name": "1", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "2", "x": l, "y": 0.0, "z": 0.0,
                 "restraint": [false, true, true, true, true, true],
                 "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "frames": [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "2", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": [{
                "type": "TimeHistory", "name": "NL", "dt": 0.0001, "steps": 60, "method": "direct",
                "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP",
                "max_iterations": 50, "tolerance": 1e-10
            }]
        });
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let h = c.history.as_ref().expect("history").joints.iter().find(|j| j.joint == "2").expect("2");
            for step in [0usize, 20, 30, 45, 60] {
                let t = step as f64 * 0.0001;
                let (ue, ve, ae) = if t <= t1 {
                    (f / k * (1.0 - (w * t).cos()), f / k * w * (w * t).sin(), f / m * (w * t).cos())
                } else {
                    let tau = t - t1;
                    (uy + v1 * tau + 0.5 * ap * tau * tau, v1 + ap * tau, ap)
                };
                assert!(
                    (h.displacement[step][0] - ue).abs() <= 5e-3 * f / k,
                    "{backend:?} step {step} u {}",
                    h.displacement[step][0]
                );
                assert!((h.velocity[step][0] - ve).abs() <= 5e-3 * f / k * w, "{backend:?} step {step} v");
                assert!((h.acceleration[step][0] - ae).abs() <= 5e-3 * f / m, "{backend:?} step {step} a");
            }
            assert!(c.messages.iter().any(|msg| msg.contains("Newton iteration")), "{:?}", c.messages);
            let reaction = c.joints.iter().find(|j| j.joint == "1").and_then(|j| j.reaction).expect("reaction");
            assert!((reaction[0] + fy_force).abs() < 1e-4 * fy_force, "{backend:?}: {reaction:?}");
        }
    }

    #[test]
    fn time_history_nonlinear_bilinear_link_matches_the_piecewise_closed_form_on_both_backends() {
        let (k, fy, m): (f64, f64, f64) = (1e6, 1000.0, 1000.0);
        let f = 1.5 * fy;
        let w: f64 = (k / m).sqrt();
        let uy = fy / k;
        let t1 = (1.0 - fy / f).acos() / w;
        let v1 = w * ((f / k).powi(2) - (f / k - uy).powi(2)).sqrt();
        let ap = (f - fy) / m;
        let model = serde_json::json!({
            "schema_version": 21,
            "title": "bilinear link time history",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [
                {"name": "A", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "B", "x": 1.0, "y": 0.0, "z": 0.0,
                 "restraint": [false, true, true, true, true, true],
                 "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}
            ],
            "frames": [],
            "links": [{"name": "L", "i": "A", "j": "B", "components": [
                {"component": "UX", "law": {"kind": "Bilinear", "stiffness": k, "yield_force": fy, "hardening": 0.0}}
            ]}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "B", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": [{
                "type": "TimeHistory", "name": "NL", "dt": 0.001, "steps": 60, "method": "direct",
                "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP",
                "max_iterations": 50, "tolerance": 1e-10
            }]
        });
        for backend in Backend::all() {
            let r = run_control(model.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let h = c.history.as_ref().expect("history").joints.iter().find(|j| j.joint == "B").expect("B");
            for step in [20usize, 45, 60] {
                let t = step as f64 * 0.001;
                let (ue, ve, ae) = if t <= t1 {
                    (f / k * (1.0 - (w * t).cos()), f / k * w * (w * t).sin(), f / m * (w * t).cos())
                } else {
                    let tau = t - t1;
                    (uy + v1 * tau + 0.5 * ap * tau * tau, v1 + ap * tau, ap)
                };
                assert!((h.displacement[step][0] - ue).abs() <= 5e-3 * f / k, "{backend:?} step {step} u");
                assert!((h.velocity[step][0] - ve).abs() <= 5e-3 * f / k * w, "{backend:?} step {step} v");
                assert!((h.acceleration[step][0] - ae).abs() <= 5e-3 * f / m, "{backend:?} step {step} a");
            }
        }
    }

    #[test]
    fn time_history_without_mass_reports_an_error_and_prescribed_supports_are_held() {
        let model = serde_json::json!({
            "schema_version": 21,
            "title": "no mass",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "S", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [{"name": "B", "material": "S", "area": 0.01, "i33": 1e-4, "i22": 1e-4, "j": 2e-4}],
            "joints": [
                {"name": "1", "x": 0.0, "y": 0.0, "z": 0.0, "restraint": [true, true, true, true, true, true]},
                {"name": "2", "x": 2.0, "y": 0.0, "z": 0.0, "restraint": [false, true, true, true, true, true]}
            ],
            "frames": [{"name": "BAR", "i": "1", "j": "2", "section": "B"}],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "2", "values": [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": [th_case_json("NOMASS", "direct", true, 0.01, 10, serde_json::json!({}))]
        });
        let r = run_control(model, Backend::Faer);
        let c = &r.cases[0];
        assert_eq!(c.status.completion(), Completion::Error);
        assert!(c.messages.iter().any(|m| m.contains("no mass")), "{:?}", c.messages);
    }

    #[test]
    fn time_history_piecewise_ramp_and_modal_damping_match_closed_forms_on_both_backends() {
        let (m, w, f, k): (f64, f64, f64, f64) =
            (1000.0, 2.0 * std::f64::consts::PI, 1000.0, 1000.0 * (2.0 * std::f64::consts::PI).powi(2));
        let ramp_t = 0.25;
        let ramp = serde_json::json!({
            "schema_version": 21,
            "title": "ramp time history",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0,
                        "restraint": [false, true, true, true, true, true],
                        "springs": [k, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "frames": [],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "A", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "RAMP", "points": [[0.0, 0.0], [ramp_t, 1.0]]}],
            "load_cases": [
                {"type": "TimeHistory", "name": "RAMP_MODAL", "dt": 0.01, "steps": 40, "method": "modal",
                 "modes": 1, "modal_damping": 0.0, "loads": [{"pattern": "P", "scale": 1.0}],
                 "load_function": "RAMP"},
                {"type": "TimeHistory", "name": "RAMP_DIRECT", "dt": 0.01, "steps": 40, "method": "direct",
                 "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "RAMP"}
            ]
        });
        let u_ramp = |t: f64| -> (f64, f64, f64) {
            if t <= ramp_t {
                let u = f / (k * ramp_t) * (t - (w * t).sin() / w);
                let v = f / (k * ramp_t) * (1.0 - (w * t).cos());
                let a = f / (m * w * ramp_t) * (w * t).sin();
                (u, v, a)
            } else {
                let ut = f / (k * ramp_t) * (ramp_t - (w * ramp_t).sin() / w);
                let vt = f / (k * ramp_t) * (1.0 - (w * ramp_t).cos());
                let tau = t - ramp_t;
                let u = f / k + (ut - f / k) * (w * tau).cos() + (vt / w) * (w * tau).sin();
                let v = -w * (ut - f / k) * (w * tau).sin() + vt * (w * tau).cos();
                let a = (f - k * u) / m;
                (u, v, a)
            }
        };
        for backend in Backend::all() {
            let r = run_control(ramp.clone(), backend);
            for c in &r.cases {
                assert_eq!(c.status.completion(), Completion::Complete, "{backend:?} {}: {:?}", c.name, c.messages);
                let h = &c.history.as_ref().expect("history").joints[0];
                for step in [10usize, 20, 30] {
                    let t = step as f64 * 0.01;
                    let (ue, ve, ae) = u_ramp(t);
                    assert!(
                        (h.displacement[step][0] - ue).abs() <= 5e-3 * f / k,
                        "{backend:?} {} step {step} u",
                        c.name
                    );
                    assert!(
                        (h.velocity[step][0] - ve).abs() <= 5e-3 * f / k * w,
                        "{backend:?} {} step {step} v",
                        c.name
                    );
                    assert!(
                        (h.acceleration[step][0] - ae).abs() <= 5e-3 * f / m,
                        "{backend:?} {} step {step} a",
                        c.name
                    );
                }
            }
        }

        let zeta: f64 = 0.05;
        let wd = w * (1.0 - zeta * zeta).sqrt();
        let modal_damped = serde_json::json!({
            "schema_version": 21,
            "title": "modal damping",
            "units": {"force": "N", "length": "m"},
            "materials": [{"name": "M", "e": 2e11, "nu": 0.3, "unit_weight": 0.0}],
            "sections": [],
            "joints": [{"name": "A", "x": 0.0, "y": 0.0, "z": 0.0,
                        "restraint": [false, true, true, true, true, true],
                        "springs": [k, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "added_mass": [m, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "frames": [],
            "load_patterns": [{"name": "P"}],
            "joint_loads": [{"pattern": "P", "joint": "A", "values": [f, 0.0, 0.0, 0.0, 0.0, 0.0]}],
            "time_functions": [{"name": "STEP", "points": [[0.0, 1.0]]}],
            "load_cases": [{"type": "TimeHistory", "name": "MODAL_DAMPED", "dt": 0.01, "steps": 50,
                            "method": "modal", "modes": 1, "modal_damping": zeta,
                            "loads": [{"pattern": "P", "scale": 1.0}], "load_function": "STEP"}]
        });
        for backend in Backend::all() {
            let r = run_control(modal_damped.clone(), backend);
            let c = &r.cases[0];
            assert_eq!(c.status.completion(), Completion::Complete, "{backend:?}: {:?}", c.messages);
            let h = &c.history.as_ref().expect("history").joints[0];
            for step in [10usize, 30] {
                let t = step as f64 * 0.01;
                let e = (-zeta * w * t).exp();
                let root = (1.0 - zeta * zeta).sqrt();
                let ue = f / k * (1.0 - e * ((wd * t).cos() + zeta / root * (wd * t).sin()));
                let ve = f / k * e * (w / root) * (wd * t).sin();
                let ae = (f - k * ue - 2.0 * zeta * w * m * ve) / m;
                assert!((h.displacement[step][0] - ue).abs() <= 5e-3 * f / k, "{backend:?} step {step} u");
                assert!((h.velocity[step][0] - ve).abs() <= 5e-3 * f / k * w, "{backend:?} step {step} v");
                assert!((h.acceleration[step][0] - ae).abs() <= 5e-3 * f / m, "{backend:?} step {step} a");
            }
        }
    }
}
#[cfg(test)]
mod area_tests {
    use super::*;
    use struktal_core::{model_from_json, validate};

    /// A 2 x 1 plane strip, restrained so that the uniaxial stress state is
    /// exact: u = (p / E) x and v = -(nu p / E) y, with p = 1e6 Pa on the edge
    /// x = 2 as the consistent nodal forces of a uniform traction (decision
    /// 0040).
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
    /// 0041). Every joint is held in z, so `w = 0` and the field `u = C r`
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
        // keep out of the resultants the check compares (decision 0041).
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
    /// axisymmetric area is the whole revolution of 0.75 π m³ (decision 0041),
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
        // stays out of the resultants the check compares (decision 0041).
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
    /// (decision 0041).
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
        // the resultants the check compares (decision 0041).
        let checks = case.checks.as_ref().expect("checks");
        assert_eq!(checks.residual_relative, 0.0, "{checks:?}");
        assert_eq!(checks.applied_resultant, [0.0; 6], "{:?}", checks.applied_resultant);
        assert_eq!(checks.reaction_resultant, [0.0; 6], "{:?}", checks.reaction_resultant);
        assert!(checks.equilibrium_force_error < 1e-12, "{checks:?}");
        assert!(checks.equilibrium_moment_error < 1e-12, "{checks:?}");
    }
}
