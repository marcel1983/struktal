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

use struktal_core::UniaxialLaw;

use crate::frame3d::{Mat12, SectionProps};

/// A fiber of the section, in local axes: `y` along axis 2, `z` along axis 3.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FiberPoint {
    pub area: f64,
    pub y: f64,
    pub z: f64,
}

/// Committed state of one material point: plastic strain.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FiberState {
    pub plastic_strain: f64,
}

/// Uniaxial material law used by the fiber element (decision 0029) plus the
/// OOFEM `isoasymm1d` asymmetric elastic law (decision 0032).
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
}

impl FiberMaterial {
    pub fn elastic(e: f64) -> Self {
        FiberMaterial::Bilinear { e, fy: f64::INFINITY, hardening: 0.0 }
    }

    pub fn new(e: f64, law: UniaxialLaw) -> Self {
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
                MaterialPoint { stress, tangent, state: FiberState { plastic_strain: new_ep } }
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
        }
    }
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
        let mat = FiberMaterial::new(ec, law);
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
        let mat = FiberMaterial::new(e, law);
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
}
