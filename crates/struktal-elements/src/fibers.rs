//! Fiber sections and uniaxial material laws for nonlinear frames
//! (decision 0029).
//!
//! The element is displacement-based Euler–Bernoulli: section strains
//! `[eps0, kappa2, kappa3]` come from the cubic Hermite shape functions of
//! the local DOFs, and the section force/tangent are sums over the fibers.
//! Material state is the committed plastic strain of every fiber at every
//! integration point; trials are evaluated from it and only committed when a
//! load step converges.
//!
//! `FiberMaterial::AsymmetricElastic` ports the OOFEM
//! `IsotropicAsymmetric1DMaterial` (`src/sm/Materials/1D/isoasymm1d.C`,
//! Copyright (C) 1993-2025 Borek Patzak, LGPL-2.1-or-later; see
//! THIRD_PARTY_NOTICES.md and LICENSES/LGPL-2.1.txt, decision 0032).
//! `FiberMaterial::Mazars` reduces the OOFEM `MazarsMaterial`
//! (`src/sm/Materials/ConcreteMaterials/mazarsmodel.C`, same copyright and
//! license) to uniaxial stress; `FiberMaterial::Concrete` is a compressive/
//! tensile concrete law with hysteresis, implemented independently (decision
//! 0049).

use struktal_core::UniaxialLaw;

use crate::frame3d::{Mat12, SectionProps};

/// A fiber of the section, in local axes: `y` along axis 2, `z` along axis 3.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FiberPoint {
    pub area: f64,
    pub y: f64,
    pub z: f64,
}

/// Committed state of one material point. Each law uses the fields it needs;
/// the others stay zero. Commit/revert replaces the whole state, so a failed
/// Newton iteration leaves the committed history untouched.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FiberState {
    /// Plastic strain of the bilinear steel law.
    pub plastic_strain: f64,
    /// Largest compressive strain magnitude reached (concrete law), >= 0.
    pub compression_max: f64,
    /// Largest tensile strain reached (concrete law), >= 0.
    pub tension_max: f64,
    /// Maximum scalar damage reached (Mazars law), in [0, 1].
    pub damage: f64,
}

/// Uniaxial material law used by the fiber element: the laws of decision 0029,
/// the OOFEM `isoasymm1d` asymmetric elastic law (decision 0032), and the
/// concrete and Mazars damage laws of decision 0049.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FiberMaterial {
    /// Bilinear kinematic hardening; `hardening` is Et/E in (-1, 1). Zero is
    /// elastic-perfectly plastic, negative is linear softening (decision
    /// 0046); `fy = inf` is linear elastic.
    Bilinear { e: f64, fy: f64, hardening: f64 },
    /// OOFEM `isoasymm1d` (LGPL-2.1-or-later): different moduli in tension and
    /// compression, smooth transition `0.5*(Et-Ec)*ln(cosh(m eps))/m` and
    /// optional failure strains (stress and tangent zero beyond them).
    AsymmetricElastic { ec: f64, et: f64, tension_failure: Option<f64>, compression_failure: Option<f64>, m: f64 },
    /// Concrete with parabolic compression, linear softening to residual
    /// strength, linear tension softening and hysteretic unloading/reloading.
    Concrete { e: f64, fc: f64, eps_c0: f64, fc_u: f64, eps_cu: f64, lambda: f64, ft: f64, e_ts: f64 },
    /// One-dimensional Mazars scalar damage law (OOFEM `mazarsmodel`).
    Mazars { e: f64, nu: f64, e0: f64, at: f64, bt: f64, ac: f64, bc: f64, beta: f64 },
}

impl FiberMaterial {
    pub fn elastic(e: f64) -> Self {
        FiberMaterial::Bilinear { e, fy: f64::INFINITY, hardening: 0.0 }
    }

    pub fn new(e: f64, nu: f64, law: UniaxialLaw) -> Self {
        match law {
            UniaxialLaw::Bilinear { yield_stress, hardening } => {
                FiberMaterial::Bilinear { e, fy: yield_stress, hardening }
            }
            UniaxialLaw::ElasticPerfectlyPlastic { yield_stress } => {
                FiberMaterial::Bilinear { e, fy: yield_stress, hardening: 0.0 }
            }
            UniaxialLaw::AsymmetricElastic {
                tension_modulus,
                tension_failure_strain,
                compression_failure_strain,
                smoothing,
            } => FiberMaterial::AsymmetricElastic {
                ec: e,
                et: tension_modulus,
                tension_failure: tension_failure_strain,
                compression_failure: compression_failure_strain,
                m: smoothing,
            },
            UniaxialLaw::Concrete {
                compressive_strength,
                peak_strain,
                residual_strength,
                ultimate_strain,
                unloading_slope_ratio,
                tensile_strength,
                tension_softening_modulus,
            } => FiberMaterial::Concrete {
                e,
                fc: compressive_strength,
                eps_c0: peak_strain,
                fc_u: residual_strength,
                eps_cu: ultimate_strain,
                lambda: unloading_slope_ratio,
                ft: tensile_strength,
                e_ts: tension_softening_modulus,
            },
            UniaxialLaw::Mazars {
                threshold_strain,
                tensile_parameter,
                tensile_rate,
                compressive_parameter,
                compressive_rate,
                beta,
            } => FiberMaterial::Mazars {
                e,
                nu,
                e0: threshold_strain,
                at: tensile_parameter,
                bt: tensile_rate,
                ac: compressive_parameter,
                bc: compressive_rate,
                beta,
            },
        }
    }

    /// Trial stress, tangent and trial state for a total strain, from the
    /// committed state (linear kinematic hardening return mapping, or the
    /// OOFEM asymmetric elastic law which has no path state).
    pub fn response(&self, strain: f64, committed: FiberState) -> MaterialPoint {
        match *self {
            FiberMaterial::Bilinear { e, fy, hardening } => {
                let ep = committed.plastic_strain;
                let sigma_trial = e * (strain - ep);
                // Kinematic hardening modulus h = b E/(1-b), valid for b in
                // (-1, 1): h = 0 is perfect plasticity and b < 0 softens.
                let h = hardening * e / (1.0 - hardening);
                let eta = sigma_trial - h * ep;
                // At the yield surface the return mapping has a one-sided
                // tangent: continued loading is plastic, unloading is elastic.
                // Taking the plastic tangent at the boundary itself keeps the
                // Newton tangent on the active plastic branch after a step has
                // committed a yielded state; points strictly inside the elastic
                // domain still get the elastic tangent.
                let boundary_tol = 1e-12 * fy.abs().max(1.0);
                if fy.is_infinite() || eta.abs() < fy - boundary_tol {
                    return MaterialPoint { stress: sigma_trial, tangent: e, state: committed };
                }
                let sign = if eta >= 0.0 { 1.0 } else { -1.0 };
                let dgamma = ((eta.abs() - fy) / (e + h)).max(0.0);
                let new_ep = ep + dgamma * sign;
                let stress = e * (strain - new_ep);
                let tangent = if e + h > 0.0 { e * h / (e + h) } else { 0.0 };
                MaterialPoint { stress, tangent, state: FiberState { plastic_strain: new_ep, ..committed } }
            }
            FiberMaterial::AsymmetricElastic { ec, et, tension_failure, compression_failure, m } => {
                let failed_tension = strain > 0.0 && tension_failure.is_some_and(|limit| strain > limit);
                let failed_compression = strain < 0.0 && compression_failure.is_some_and(|limit| strain < limit);
                if failed_tension || failed_compression {
                    return MaterialPoint { stress: 0.0, tangent: 0.0, state: committed };
                }
                let x = m * strain;
                let ax = x.abs();
                // ln(cosh(x)) = |x| + ln((1 + exp(-2|x|)) / 2), stable for large |x|.
                let log_cosh = ax + ((1.0 + (-2.0 * ax).exp()) * 0.5).ln();
                let stress = 0.5 * (et - ec) * (log_cosh / m) + strain * 0.5 * (ec + et);
                let tangent = ec + 0.5 * (1.0 + x.tanh()) * (et - ec);
                MaterialPoint { stress, tangent, state: committed }
            }
            FiberMaterial::Concrete { e, fc, eps_c0, fc_u, eps_cu, lambda, ft, e_ts } => {
                concrete_response(e, fc, eps_c0, fc_u, eps_cu, lambda, ft, e_ts, strain, committed)
            }
            FiberMaterial::Mazars { e, nu, e0, at, bt, ac, bc, beta } => {
                mazars_response(e, nu, e0, at, bt, ac, bc, beta, strain, committed)
            }
        }
    }
}

/// Compression envelope of the concrete law at compression magnitude `c =
/// -strain`: returns `(stress, d stress / d strain)`.
fn concrete_compression(e: f64, fc: f64, eps_c0: f64, fc_u: f64, eps_cu: f64, c: f64) -> (f64, f64) {
    if c <= eps_c0 {
        let r = c / eps_c0;
        (-fc * (2.0 * r - r * r), e * (1.0 - r))
    } else if c <= eps_cu {
        let slope = (fc - fc_u) / (eps_cu - eps_c0);
        (-fc + slope * (c - eps_c0), -slope)
    } else {
        (-fc_u, 0.0)
    }
}

/// Tension envelope of the concrete law: returns `(stress, tangent)`.
fn concrete_tension(e: f64, ft: f64, e_ts: f64, strain: f64) -> (f64, f64) {
    if strain <= 0.0 || ft <= 0.0 {
        return (0.0, 0.0);
    }
    let eps_t0 = ft / e;
    if strain <= eps_t0 {
        (e * strain, e)
    } else {
        let eps_tu = eps_t0 + ft / e_ts;
        if strain >= eps_tu { (0.0, 0.0) } else { (ft - e_ts * (strain - eps_t0), -e_ts) }
    }
}

/// Unloading slope of the concrete law for a committed compression maximum
/// `compression_max`: `e` up to `peak_strain`, degrading linearly to
/// `lambda * e` at `ultimate_strain`.
fn concrete_unloading_slope(e: f64, eps_c0: f64, eps_cu: f64, lambda: f64, compression_max: f64) -> f64 {
    let frac = ((compression_max - eps_c0) / (eps_cu - eps_c0)).clamp(0.0, 1.0);
    e * (1.0 - (1.0 - lambda) * frac)
}

#[allow(clippy::too_many_arguments)]
fn concrete_response(
    e: f64,
    fc: f64,
    eps_c0: f64,
    fc_u: f64,
    eps_cu: f64,
    lambda: f64,
    ft: f64,
    e_ts: f64,
    strain: f64,
    committed: FiberState,
) -> MaterialPoint {
    let mut state = committed;
    if strain <= -committed.compression_max {
        let c = -strain;
        let (stress, tangent) = concrete_compression(e, fc, eps_c0, fc_u, eps_cu, c);
        state.compression_max = committed.compression_max.max(c);
        MaterialPoint { stress, tangent, state }
    } else if strain < 0.0 {
        let cmax = committed.compression_max;
        let (sigma_c, _) = concrete_compression(e, fc, eps_c0, fc_u, eps_cu, cmax);
        let e_un = concrete_unloading_slope(e, eps_c0, eps_cu, lambda, cmax);
        // Zero-stress residual compressive strain of the unloading line.
        let eps_p = (-cmax - sigma_c / e_un).min(0.0);
        if strain <= eps_p {
            // Reloading along the line from (eps_p, 0) to the maximum point.
            MaterialPoint { stress: e_un * (strain - eps_p), tangent: e_un, state }
        } else {
            // Open gap between the compressive residual strain and zero.
            MaterialPoint { stress: 0.0, tangent: 0.0, state }
        }
    } else {
        let tmax = committed.tension_max;
        if strain > tmax {
            let (stress, tangent) = concrete_tension(e, ft, e_ts, strain);
            state.tension_max = strain;
            MaterialPoint { stress, tangent, state }
        } else {
            let (sig_max, _) = concrete_tension(e, ft, e_ts, tmax);
            let e_sec = if tmax > 0.0 { sig_max / tmax } else { e };
            MaterialPoint { stress: e_sec * strain, tangent: e_sec, state }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn mazars_response(
    e: f64,
    nu: f64,
    e0: f64,
    at: f64,
    bt: f64,
    ac: f64,
    bc: f64,
    beta: f64,
    strain: f64,
    committed: FiberState,
) -> MaterialPoint {
    let sqrt2_nu = std::f64::consts::SQRT_2 * nu;
    let (kappa, dkappa_deps) = if strain > 0.0 {
        (strain, 1.0)
    } else if strain < 0.0 {
        (-sqrt2_nu * strain, -sqrt2_nu)
    } else {
        (0.0, 0.0)
    };
    let (gt, dgt) = if kappa > e0 {
        let q = (-bt * (kappa - e0)).exp();
        let g = 1.0 - (1.0 - at) * e0 / kappa - at * q;
        let dg = (1.0 - at) * e0 / (kappa * kappa) + at * bt * q;
        (g.clamp(0.0, 1.0), dg)
    } else {
        (0.0, 0.0)
    };
    let (gc, dgc) = if kappa > e0 {
        let q = (-bc * (kappa - e0)).exp();
        let g = 1.0 - (1.0 - ac) * e0 / kappa - ac * q;
        let dg = (1.0 - ac) * e0 / (kappa * kappa) + ac * bc * q;
        (g.clamp(0.0, 1.0), dg)
    } else {
        (0.0, 0.0)
    };
    // Uniaxial state: alpha is 1 in tension and 0 in compression, so the two
    // powers keep the same convention as the multi-axial combination in OOFEM.
    let alpha: f64 = if strain > 0.0 { 1.0 } else { 0.0 };
    let alpha_t = alpha.powf(beta);
    let alpha_c = (1.0 - alpha).powf(beta);
    let candidate = alpha_t * gt + alpha_c * gc;
    let domega_deps = (alpha_t * dgt + alpha_c * dgc) * dkappa_deps;
    let omega = committed.damage.max(candidate);
    let stress = (1.0 - omega) * e * strain;
    let tangent =
        if candidate > committed.damage { (1.0 - omega) * e - e * strain * domega_deps } else { (1.0 - omega) * e };
    MaterialPoint { stress, tangent, state: FiberState { damage: omega, ..committed } }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaterialPoint {
    pub stress: f64,
    pub tangent: f64,
    pub state: FiberState,
}

/// Number of Gauss integration points along the frame length.
pub const FIBER_GAUSS_POINTS: usize = 5;

const GAUSS5: [(f64, f64); FIBER_GAUSS_POINTS] = [
    (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
    (-0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
    (0.0, 0.568_888_888_888_888_9),
    (0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
    (0.906_179_845_938_664, 0.236_926_885_056_189_1),
];

/// Length of the state vector of a fiber frame with `n_fibers` fibers.
pub fn fiber_state_len(n_fibers: usize) -> usize {
    FIBER_GAUSS_POINTS * n_fibers
}

/// Rows of the section strain matrix B(xi): `[eps0, kappa2, kappa3] =
/// B * u_local`, for local DOFs `[I: u1,u2,u3,r1,r2,r3, J: ...]`.
pub fn strain_rows(l: f64, xi: f64) -> [[f64; 12]; 3] {
    let l2 = l * l;
    let mut rows = [[0.0; 12]; 3];
    // Axial strain: linear interpolation.
    rows[0][0] = -1.0 / l;
    rows[0][6] = 1.0 / l;
    // Hermite second derivatives / L^2: d2n_i in 1/L or 1/L^2.
    let d2n1 = (-6.0 + 12.0 * xi) / l2;
    let d2n2 = (-4.0 + 6.0 * xi) / l;
    let d2n3 = (6.0 - 12.0 * xi) / l2;
    let d2n4 = (-2.0 + 6.0 * xi) / l;
    // kappa2 = r2' = -w'': plane 1-3 uses (u3, r2).
    rows[1][2] = -d2n1;
    rows[1][4] = d2n2;
    rows[1][8] = -d2n3;
    rows[1][10] = d2n4;
    // kappa3 = r3' = v'': plane 1-2 uses (u2, r3).
    rows[2][1] = d2n1;
    rows[2][5] = d2n2;
    rows[2][7] = d2n3;
    rows[2][11] = d2n4;
    rows
}

fn dot12(a: &[f64; 12], b: &[f64; 12]) -> f64 {
    (0..12).map(|k| a[k] * b[k]).sum()
}

#[derive(Debug, Clone)]
pub struct FiberElementResponse {
    /// Local end forces at I and J from the fibers and elastic torsion.
    pub end_forces: [f64; 12],
    /// Local tangent stiffness at the trial state.
    pub tangent: Mat12,
    /// Trial committed-state candidate of every integration point and fiber.
    pub trial_states: Vec<FiberState>,
}

/// Integrates the fiber section along the member for the local end
/// displacements `u_local` (Euler–Bernoulli, elastic torsion G·J).
pub fn fiber_element_response(
    l: f64,
    material: FiberMaterial,
    g: f64,
    j: f64,
    fibers: &[FiberPoint],
    committed: &[FiberState],
    u_local: &[f64; 12],
) -> FiberElementResponse {
    let expected = fiber_state_len(fibers.len());
    debug_assert_eq!(committed.len(), expected);
    let mut force = [0.0; 12];
    let mut tangent = [[0.0; 12]; 12];
    let mut trial_states = vec![FiberState::default(); expected];
    for (ip, &(gp, weight)) in GAUSS5.iter().enumerate() {
        let xi = 0.5 * (gp + 1.0);
        let wx = 0.5 * l * weight;
        let rows = strain_rows(l, xi);
        let strain = [dot12(&rows[0], u_local), dot12(&rows[1], u_local), dot12(&rows[2], u_local)];
        let mut sf = [0.0; 3];
        let mut st = [[0.0; 3]; 3];
        for (k, fiber) in fibers.iter().enumerate() {
            let eps = strain[0] + fiber.z * strain[1] - fiber.y * strain[2];
            let out = material.response(eps, committed[ip * fibers.len() + k]);
            trial_states[ip * fibers.len() + k] = out.state;
            let w = [1.0, fiber.z, -fiber.y];
            for a in 0..3 {
                sf[a] += w[a] * out.stress * fiber.area;
                for b in 0..3 {
                    st[a][b] += w[a] * w[b] * out.tangent * fiber.area;
                }
            }
        }
        for r in 0..12 {
            force[r] += wx * (rows[0][r] * sf[0] + rows[1][r] * sf[1] + rows[2][r] * sf[2]);
        }
        for a in 0..3 {
            for b in 0..3 {
                let d = wx * st[a][b];
                if d == 0.0 {
                    continue;
                }
                for i in 0..12 {
                    if rows[a][i] == 0.0 {
                        continue;
                    }
                    for k in 0..12 {
                        if rows[b][k] != 0.0 {
                            tangent[i][k] += d * rows[a][i] * rows[b][k];
                        }
                    }
                }
            }
        }
    }
    let gj = g * j / l;
    force[3] += gj * (u_local[3] - u_local[9]);
    force[9] += gj * (u_local[9] - u_local[3]);
    tangent[3][3] += gj;
    tangent[3][9] -= gj;
    tangent[9][3] -= gj;
    tangent[9][9] += gj;
    FiberElementResponse { end_forces: force, tangent, trial_states }
}

/// Section properties of a fiber layout (centroid at the origin):
/// area, i33 = sum A y^2 (about local 3) and i22 = sum A z^2 (about local 2).
pub fn fiber_section_properties(fibers: &[FiberPoint]) -> [f64; 3] {
    let mut area = 0.0;
    let mut i33 = 0.0;
    let mut i22 = 0.0;
    for f in fibers {
        area += f.area;
        i33 += f.area * f.y * f.y;
        i22 += f.area * f.z * f.z;
    }
    [area, i33, i22]
}

/// Elastic local stiffness that the fiber element must reproduce when every
/// fiber is elastic (Euler–Bernoulli bending, zero shear areas).
pub fn elastic_reference(l: f64, e: f64, g: f64, j: f64, fibers: &[FiberPoint]) -> Mat12 {
    let [area, i33, i22] = fiber_section_properties(fibers);
    crate::frame3d::local_stiffness(l, &SectionProps { e, g, area, i33, i22, j, as2: 0.0, as3: 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rectangle_fibers(depth: f64, width: f64, ny: usize, nz: usize) -> Vec<FiberPoint> {
        let mut out = Vec::with_capacity(ny * nz);
        let (dy, dz) = (depth / ny as f64, width / nz as f64);
        for iy in 0..ny {
            let y = -0.5 * depth + (iy as f64 + 0.5) * dy;
            for iz in 0..nz {
                let z = -0.5 * width + (iz as f64 + 0.5) * dz;
                out.push(FiberPoint { area: dy * dz, y, z });
            }
        }
        out
    }

    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    #[test]
    #[allow(clippy::needless_range_loop)]
    fn elastic_fibers_reproduce_the_frame_stiffness_and_end_forces() {
        let fibers = rectangle_fibers(0.3, 0.2, 4, 2);
        let (e, g, j, l) = (200e9, 76.923e9, 3e-4, 4.2);
        let material = FiberMaterial::Bilinear { e, fy: 1e12, hardening: 0.01 };
        let committed = vec![FiberState::default(); fiber_state_len(fibers.len())];
        let u: [f64; 12] = [0.01, -0.02, 0.03, 0.004, -0.005, 0.006, -0.007, 0.008, -0.009, -0.002, 0.003, -0.004];
        let r = fiber_element_response(l, material, g, j, &fibers, &committed, &u);
        let k = elastic_reference(l, e, g, j, &fibers);
        let scale = k.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for i in 0..12 {
            for q in 0..12 {
                close(r.tangent[i][q], k[i][q], 1e-11 * scale);
            }
        }
        let f_ref = crate::frame3d::mat_vec(&k, &u);
        let fscale = f_ref.iter().fold(0.0_f64, |m, v| m.max(v.abs())).max(1.0);
        for i in 0..12 {
            close(r.end_forces[i], f_ref[i], 1e-10 * fscale);
        }
    }

    #[test]
    fn bilinear_material_yields_hardens_and_unloads_elastically() {
        let (e, fy, b) = (200e9, 250e6, 0.01);
        let mat = FiberMaterial::Bilinear { e, fy, hardening: b };
        let ey = fy / e;
        let elastic = mat.response(0.5 * ey, FiberState::default());
        close(elastic.stress, 0.5 * fy, 1e-6);
        close(elastic.tangent, e, 1e-6);
        let yielded = mat.response(3.0 * ey, FiberState::default());
        close(yielded.stress, fy + b * e * (3.0 * ey - ey), 1e-4);
        close(yielded.tangent, b * e, 1e-3);
        assert!(yielded.state.plastic_strain > 0.0);
        // Unloading from the plastic state is elastic back toward zero stress.
        let unloaded = mat.response(yielded.state.plastic_strain, yielded.state);
        close(unloaded.stress, 0.0, 1e-6);
        close(unloaded.tangent, e, 1e-6);
        let residual = mat.response(yielded.state.plastic_strain - 0.5 * ey, yielded.state);
        close(residual.stress, -0.5 * fy, 1e-4);
        // Reloading to the same strain recovers the same stress and state.
        let again = mat.response(3.0 * ey, yielded.state);
        close(again.stress, yielded.stress, 1e-6);
        close(again.state.plastic_strain, yielded.state.plastic_strain, 1e-12);
    }

    #[test]
    fn oofem_asymmetric_elastic_matches_the_formula_and_failure_strains() {
        let (ec, et, m) = (10e9, 30e9, 15.0);
        let law = UniaxialLaw::AsymmetricElastic {
            tension_modulus: et,
            tension_failure_strain: Some(0.02),
            compression_failure_strain: Some(-0.03),
            smoothing: m,
        };
        let mat = FiberMaterial::new(ec, 0.2, law);
        for eps in [-0.015, -0.002, 0.0, 0.002, 0.01] {
            let r = mat.response(eps, FiberState::default());
            let x = m * eps;
            let stress_ref = 0.5 * (et - ec) * (x.cosh().ln() / m) + eps * 0.5 * (ec + et);
            let tangent_ref = ec + 0.5 * (1.0 + x.tanh()) * (et - ec);
            close(r.stress, stress_ref, 1e-6 * stress_ref.abs().max(1.0));
            close(r.tangent, tangent_ref, 1e-6 * tangent_ref.abs());
        }
        let failed_t = mat.response(0.025, FiberState::default());
        assert_eq!((failed_t.stress, failed_t.tangent), (0.0, 0.0));
        let failed_c = mat.response(-0.035, FiberState::default());
        assert_eq!((failed_c.stress, failed_c.tangent), (0.0, 0.0));
        // Different moduli in tension and compression.
        let tension = mat.response(0.001, FiberState::default());
        let compression = mat.response(-0.001, FiberState::default());
        assert!(tension.tangent > compression.tangent);
        assert!(tension.stress > -compression.stress);
    }

    #[test]
    fn negative_hardening_softens_with_the_expected_tangent() {
        let (e, fy, b) = (200e9, 250e6, -0.05);
        let mat = FiberMaterial::Bilinear { e, fy, hardening: b };
        let ey = fy / e;
        let beyond = mat.response(2.0 * ey, FiberState::default());
        close(beyond.stress, fy + b * e * ey, 1e-4);
        close(beyond.tangent, b * e, 1e-3);
        assert!(beyond.tangent < 0.0);
        let bigger = mat.response(3.0 * ey, FiberState::default());
        close(bigger.stress, fy + b * e * 2.0 * ey, 1e-4);
        assert!(bigger.stress < beyond.stress);
        // Unloading from the softened state is elastic.
        let unloaded = mat.response(1.5 * ey, beyond.state);
        close(unloaded.stress, beyond.stress - 0.5 * e * ey, 1e-2 * fy);
        close(unloaded.tangent, e, 1e-6);
    }

    #[test]
    fn perfectly_plastic_material_caps_stress_and_has_zero_tangent() {
        let (e, fy) = (200e9, 250e6);
        let law = UniaxialLaw::ElasticPerfectlyPlastic { yield_stress: fy };
        let mat = FiberMaterial::new(e, 0.2, law);
        let ey = fy / e;
        let yield_point = mat.response(ey, FiberState::default());
        close(yield_point.stress, fy, 1e-3);
        let beyond = mat.response(10.0 * ey, FiberState::default());
        close(beyond.stress, fy, 1e-3);
        close(beyond.tangent, 0.0, 1e-6);
        let compressed = mat.response(-10.0 * ey, FiberState::default());
        close(compressed.stress, -fy, 1e-3);
        close(compressed.tangent, 0.0, 1e-6);
        // Unloading from yield: elastic with the original modulus.
        let unloaded = mat.response(yield_point.state.plastic_strain - 0.25 * ey, yield_point.state);
        close(unloaded.stress, -0.25 * fy, 1e-2);
        close(unloaded.tangent, e, 1e-6);
    }

    fn concrete_test_material() -> FiberMaterial {
        FiberMaterial::Concrete {
            e: 30e9,
            fc: 30e6,
            eps_c0: 0.002,
            fc_u: 5e6,
            eps_cu: 0.01,
            lambda: 0.1,
            ft: 3e6,
            e_ts: 3e10,
        }
    }

    #[test]
    fn concrete_envelopes_match_the_parabolic_softening_and_tension_laws() {
        let mat = concrete_test_material();
        let s = FiberState::default();
        let elastic = mat.response(-0.001, s);
        close(elastic.stress, -22.5e6, 1e-3);
        close(elastic.tangent, 15e9, 1e-3);
        let peak = mat.response(-0.002, s);
        close(peak.stress, -30e6, 1e-3);
        close(peak.tangent, 0.0, 1e-6);
        let softening = mat.response(-0.005, s);
        close(softening.stress, -20.625e6, 1e-3);
        close(softening.tangent, -3.125e9, 1e-3);
        let residual = mat.response(-0.012, s);
        close(residual.stress, -5e6, 1e-3);
        close(residual.tangent, 0.0, 1e-6);
        for (eps, sig, tangent) in [
            (0.00005, 1.5e6, 30e9),
            (0.0001, 3e6, 30e9),
            (0.00015, 1.5e6, -3e10),
            (0.0002, 0.0, 0.0),
            (0.0003, 0.0, 0.0),
        ] {
            let r = mat.response(eps, s);
            close(r.stress, sig, 1e-3);
            close(r.tangent, tangent, 1e-3);
        }
    }

    #[test]
    fn concrete_hysteresis_unloads_to_residual_strain_and_reloads() {
        let mat = concrete_test_material();
        let loaded = mat.response(-0.005, FiberState::default());
        close(loaded.state.compression_max, 0.005, 1e-12);
        let e_un = 19.875e9;
        let eps_p = -0.005 + 20.625e6 / e_un;
        let unload = mat.response(eps_p, loaded.state);
        close(unload.stress, 0.0, 1e-2);
        close(unload.tangent, e_un, 1e-3);
        let reload = mat.response(-0.0045, loaded.state);
        close(reload.stress, e_un * (-0.0045 - eps_p), 1e-2);
        close(reload.tangent, e_un, 1e-3);
        // The gap between the residual compressive strain and zero has no stress.
        let gap = mat.response(-0.002, loaded.state);
        assert_eq!((gap.stress, gap.tangent), (0.0, 0.0));
        // Tension after compression uses the virgin tensile envelope.
        let tension = mat.response(0.00015, loaded.state);
        close(tension.stress, 1.5e6, 1e-3);
        close(tension.tangent, -3e10, 1e-3);
        assert_eq!(tension.state.tension_max, 0.00015);
        assert_eq!(tension.state.compression_max, 0.005);

        // Unload from tension along the degraded secant to the origin.
        let t_loaded = mat.response(0.00015, FiberState::default());
        let t_sec = 1.5e6 / 0.00015;
        let t_unload = mat.response(0.000075, t_loaded.state);
        close(t_unload.stress, t_sec * 0.000075, 1e-3);
        close(t_unload.tangent, t_sec, 1e-3);
        let t_beyond = mat.response(0.00025, t_loaded.state);
        assert_eq!((t_beyond.stress, t_beyond.tangent), (0.0, 0.0));
        assert_eq!(t_beyond.state.tension_max, 0.00025);
    }

    #[test]
    fn mazars_damage_matches_the_uniaxial_formula_and_unloads_with_secant_stiffness() {
        let (e, nu) = (30e9, 0.2);
        let law = UniaxialLaw::Mazars {
            threshold_strain: 1e-4,
            tensile_parameter: 0.8,
            tensile_rate: 2000.0,
            compressive_parameter: 0.8,
            compressive_rate: 1000.0,
            beta: 1.06,
        };
        let mat = FiberMaterial::new(e, nu, law);
        let elastic = mat.response(5e-5, FiberState::default());
        close(elastic.stress, e * 5e-5, 1e-3);
        close(elastic.tangent, e, 1e-3);
        assert_eq!(elastic.state.damage, 0.0);

        let eps_t: f64 = 4e-4;
        let damage_t = 1.0 - 0.2 * 1e-4 / eps_t - 0.8 * (-2000.0 * (eps_t - 1e-4)).exp();
        let r = mat.response(eps_t, FiberState::default());
        close(r.state.damage, damage_t, 1e-9);
        close(r.stress, (1.0 - damage_t) * e * eps_t, 1e-2);
        let tangent_t = (1.0 - damage_t) * e
            - e * eps_t * (0.2 * 1e-4 / (eps_t * eps_t) + 0.8 * 2000.0 * (-2000.0 * (eps_t - 1e-4)).exp());
        close(r.tangent, tangent_t, 1e-6 * tangent_t.abs());

        // Unloading keeps the maximum damage and uses the secant stiffness.
        let unloaded = mat.response(1e-4, r.state);
        close(unloaded.stress, (1.0 - damage_t) * e * 1e-4, 1e-2);
        close(unloaded.tangent, (1.0 - damage_t) * e, 1e-6 * e);
        close(unloaded.state.damage, damage_t, 1e-12);
        // Reloading to the previous strain recovers the previous point.
        let again = mat.response(eps_t, r.state);
        close(again.stress, r.stress, 1e-6);
        close(again.state.damage, damage_t, 1e-12);

        // Compression equivalent strain includes the lateral Poisson strain.
        let eps_c = -0.001;
        let kappa_c = std::f64::consts::SQRT_2 * nu * (-eps_c);
        let damage_c = 1.0 - 0.2 * 1e-4 / kappa_c - 0.8 * (-1000.0 * (kappa_c - 1e-4)).exp();
        let c = mat.response(eps_c, FiberState::default());
        close(c.state.damage, damage_c, 1e-9);
        close(c.stress, (1.0 - damage_c) * e * eps_c, 1e-2);
        let dc_deps = (0.2 * 1e-4 / (kappa_c * kappa_c) + 0.8 * 1000.0 * (-1000.0 * (kappa_c - 1e-4)).exp())
            * (-std::f64::consts::SQRT_2 * nu);
        close(c.tangent, (1.0 - damage_c) * e - e * eps_c * dc_deps, 1e-6 * e);

        // A later compression with smaller damage does not heal the material.
        let healed = mat.response(-0.0005, r.state);
        close(healed.state.damage, damage_t, 1e-12);
        close(healed.tangent, (1.0 - damage_t) * e, 1e-6 * e);

        // Finite-difference check of the tangent while damage grows.
        let h = 1e-7;
        let plus = mat.response(eps_t + h, FiberState::default());
        let minus = mat.response(eps_t - h, FiberState::default());
        close(r.tangent, (plus.stress - minus.stress) / (2.0 * h), 1e-6 * r.tangent.abs().max(1.0));
        let cplus = mat.response(eps_c + h, FiberState::default());
        let cminus = mat.response(eps_c - h, FiberState::default());
        close(c.tangent, (cplus.stress - cminus.stress) / (2.0 * h), 1e-6 * c.tangent.abs().max(1.0));
    }
}
