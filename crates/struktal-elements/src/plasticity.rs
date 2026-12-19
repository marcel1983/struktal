//! Concentrated plastic hinges for frame ends, ported from PyNiteFEA 3.3.0
//! (MIT license, see `THIRD_PARTY_NOTICES.md`; decision 0045).
//!
//! A steel section yields when the axial force and the two bending moments
//! reach the interaction surface of `Section.SteelSection.Phi` (McGuire,
//! Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed., Eq. 10.18). The
//! gradient of that surface gives the plastic flow direction; with it, the
//! plastic reduction matrix `[km] = −[ke][G]([G]ᵀ[ke][G])⁻¹[G]ᵀ[ke]` removes
//! from the element tangent only the stiffness that would push a hinged end
//! force point through the surface (`Member3D.km`).
//!
//! No residual stiffness is added at a hinge: the tangent loses rank in the
//! plastic direction and a global collapse mechanism shows up as a singular
//! tangent.

#![allow(clippy::needless_range_loop)] // 12x12 matrices: indices mirror the formulas

use crate::frame3d::{Mat12, mat_vec};

/// An end is treated as a plastic hinge once `Phi >= 1 - PLASTIC_TOL`
/// (PyNiteFEA `Section.PLASTIC_TOL`).
pub const PLASTIC_TOL: f64 = 1e-3;

/// Yield strengths derived from `fy`, the section area and the plastic moduli
/// about local axes 2 and 3, in the element's force units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteelYield {
    /// fy · A
    pub py: f64,
    /// fy · z22 (bending about local axis 2, moment My)
    pub mpy: f64,
    /// fy · z33 (bending about local axis 3, moment Mz)
    pub mpz: f64,
}

impl SteelYield {
    pub fn new(yield_stress: f64, area: f64, z22: f64, z33: f64) -> Self {
        Self { py: yield_stress * area, mpy: yield_stress * z22, mpz: yield_stress * z33 }
    }

    /// PyNiteFEA `SteelSection.Phi`: less than 1 inside the yield surface,
    /// 1 on it, more than 1 outside. Even in every force.
    pub fn phi(&self, fx: f64, my: f64, mz: f64) -> f64 {
        let p = fx.abs() / self.py;
        let my = my.abs() / self.mpy;
        let mz = mz.abs() / self.mpz;
        p.powi(2)
            + mz.powi(2)
            + my.powi(4)
            + 3.5 * p.powi(2) * mz.powi(2)
            + 3.0 * p.powi(6) * my.powi(2)
            + 4.5 * mz.powi(4) * my.powi(2)
    }

    /// Gradient of `Phi` with respect to the six local end forces
    /// `[Fx, Fy, Fz, Mx, My, Mz]`; shear and torsion components are zero.
    /// Same expression as PyNiteFEA `SteelSection.G`, written with the force
    /// ratios to avoid losing precision in the large powers.
    pub fn gradient6(&self, fx: f64, my: f64, mz: f64) -> [f64; 6] {
        let p = fx.abs() / self.py;
        let my_r = my.abs() / self.mpy;
        let mz_r = mz.abs() / self.mpz;
        let s = |v: f64| {
            if v > 0.0 {
                1.0
            } else if v < 0.0 {
                -1.0
            } else {
                0.0
            }
        };
        let dfx = s(fx) * (2.0 * p + 7.0 * p * mz_r * mz_r + 18.0 * p.powi(5) * my_r * my_r) / self.py;
        let dmy = s(my) * (6.0 * p.powi(6) * my_r + 4.0 * my_r.powi(3) + 9.0 * my_r * mz_r.powi(4)) / self.mpy;
        let dmz = s(mz) * (7.0 * p.powi(2) * mz_r + 2.0 * mz_r + 18.0 * my_r * my_r * mz_r.powi(3)) / self.mpz;
        [dfx, 0.0, 0.0, 0.0, dmy, dmz]
    }

    pub fn is_plastic_end(&self, f_local: &[f64; 12], end: usize) -> bool {
        let [fx, my, mz] = end_forces(f_local, end);
        self.phi(fx, my, mz) >= 1.0 - PLASTIC_TOL
    }
}

/// `[Fx, My, Mz]` at one end of the local end-force vector: `end = 0` is I,
/// `end = 1` is J.
pub fn end_forces(f_local: &[f64; 12], end: usize) -> [f64; 3] {
    let k = if end == 0 { 0 } else { 6 };
    [f_local[k], f_local[k + 4], f_local[k + 5]]
}

/// Embeds the six-component gradient at one end into the 12 local DOFs.
pub fn gradient_column(gradient6: [f64; 6], end: usize) -> [f64; 12] {
    let mut col = [0.0; 12];
    let k = if end == 0 { 0 } else { 6 };
    col[k..k + 6].copy_from_slice(&gradient6);
    col
}

/// Inverse (or Moore–Penrose pseudo-inverse) of a symmetric positive
/// semidefinite matrix of order 1 or 2. Gradients are normalized before use,
/// so the diagonals are order one unless the direction is a mechanism.
fn symmetric_pinv(s: &[Vec<f64>]) -> Vec<Vec<f64>> {
    match s.len() {
        0 => Vec::new(),
        1 => {
            let d = s[0][0];
            vec![vec![if d > 1e-300 { 1.0 / d } else { 0.0 }]]
        }
        2 => {
            let (s00, s01, s11) = (s[0][0], 0.5 * (s[0][1] + s[1][0]), s[1][1]);
            let trace = s00 + s11;
            let disc = ((s00 - s11).powi(2) + 4.0 * s01 * s01).sqrt();
            let l1 = 0.5 * (trace + disc);
            let l2 = 0.5 * (trace - disc);
            let scale = l1.abs().max(1e-300);
            let (u1, u2) = if s01.abs() > 1e-12 * scale {
                let v = [s01, l1 - s00];
                let n = (v[0] * v[0] + v[1] * v[1]).sqrt();
                ([v[0] / n, v[1] / n], [-v[1] / n, v[0] / n])
            } else if s00 >= s11 {
                ([1.0, 0.0], [0.0, 1.0])
            } else {
                ([0.0, 1.0], [-1.0, 0.0])
            };
            let i1 = if l1 > 1e-14 * scale { 1.0 / l1 } else { 0.0 };
            let i2 = if l2 > 1e-14 * scale { 1.0 / l2 } else { 0.0 };
            vec![
                vec![i1 * u1[0] * u1[0] + i2 * u2[0] * u2[0], i1 * u1[0] * u1[1] + i2 * u2[0] * u2[1]],
                vec![i1 * u1[1] * u1[0] + i2 * u2[1] * u2[0], i1 * u1[1] * u1[1] + i2 * u2[1] * u2[1]],
            ]
        }
        _ => unreachable!("at most two hinges per frame end pair"),
    }
}

struct Prepared {
    /// `B = ke · G_norm`, one column per active gradient.
    b: Vec<[f64; 12]>,
    /// `S = G_normᵀ · B`, symmetric.
    s: Vec<Vec<f64>>,
}

/// Normalizes every gradient column and computes `B = ke · G_norm` and
/// `S = G_normᵀ · B`.
fn prepare(ke: &Mat12, gradients: &[[f64; 12]]) -> Prepared {
    let n = gradients.len();
    let mut g_norm = Vec::with_capacity(n);
    let mut b = Vec::with_capacity(n);
    for g in gradients {
        let norm = g.iter().map(|v| v * v).sum::<f64>().sqrt();
        let gn = if norm > 0.0 { g.map(|v| v / norm) } else { [0.0; 12] };
        g_norm.push(gn);
        b.push(mat_vec(ke, &gn));
    }
    let mut s = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..n {
            let v1: f64 = g_norm[i].iter().zip(&b[j]).map(|(a, b)| a * b).sum();
            let v2: f64 = g_norm[j].iter().zip(&b[i]).map(|(a, b)| a * b).sum();
            s[i][j] = 0.5 * (v1 + v2);
        }
    }
    Prepared { b, s }
}

/// Local plastic reduction matrix `[km]` (PyNiteFEA `Member3D.km`):
/// `−[ke][G]([G]ᵀ[ke][G])⁻¹[G]ᵀ[ke]`, built from the active hinge gradient
/// columns of the two ends. An empty slice gives the zero matrix. No residual
/// stiffness is kept along the hinge direction.
pub fn plastic_reduction(ke: &Mat12, gradients: &[[f64; 12]]) -> Mat12 {
    let mut km = [[0.0; 12]; 12];
    if gradients.is_empty() {
        return km;
    }
    let Prepared { b, s } = prepare(ke, gradients);
    let inv = symmetric_pinv(&s);
    let n = gradients.len();
    for i in 0..12 {
        for j in 0..12 {
            let mut v = 0.0;
            for a in 0..n {
                for c in 0..n {
                    v += b[a][i] * inv[a][c] * b[c][j];
                }
            }
            km[i][j] = -v;
        }
    }
    // Symmetrize to remove rounding asymmetry (ke is symmetric).
    for i in 0..12 {
        for j in i + 1..12 {
            let v = 0.5 * (km[i][j] + km[j][i]);
            km[i][j] = v;
            km[j][i] = v;
        }
    }
    km
}

/// Plastic deformation magnitudes of the active hinge directions under the
/// local displacement increment `delta_d` (PyNiteFEA `Member3D.lamb`). The
/// values are in the normalized gradient coordinates, whose sign is the same
/// as the unnormalized `lambda`: negative means the hinge is unloading
/// elastically from the yield surface.
pub fn plastic_deformation(ke: &Mat12, gradients: &[[f64; 12]], delta_d: &[f64; 12]) -> Vec<f64> {
    if gradients.is_empty() {
        return Vec::new();
    }
    let Prepared { b, s } = prepare(ke, gradients);
    let inv = symmetric_pinv(&s);
    let rhs: Vec<f64> = b.iter().map(|bi| bi.iter().zip(delta_d).map(|(a, b)| a * b).sum()).collect();
    let n = gradients.len();
    let mut out = vec![0.0; n];
    for i in 0..n {
        out[i] = (0..n).map(|j| inv[i][j] * rhs[j]).sum();
    }
    out
}

/// Fraction `tau ∈ (0, 1]` of a force increment `f0 → f0 + df` at which the
/// force point reaches the yield surface, by the Illinois false-position
/// method of PyNiteFEA `Analysis._yield_fraction` (McGuire Eq. 12.35). Returns
/// 1.0 when the surface is not crossed (or the point starts on/outside it).
pub fn yield_fraction(yield_surface: &SteelYield, f0: [f64; 3], df: [f64; 3]) -> f64 {
    let g = |tau: f64| yield_surface.phi(f0[0] + tau * df[0], f0[1] + tau * df[1], f0[2] + tau * df[2]) - 1.0;
    let (mut tau_l, mut tau_u) = (0.0, 1.0);
    let (mut g_l, mut g_u) = (g(tau_l), g(tau_u));
    if g_l >= 0.0 || g_u <= 0.0 {
        return 1.0;
    }
    let mut side = 0i32;
    for _ in 0..100 {
        let tau_r = tau_u - g_u * (tau_l - tau_u) / (g_l - g_u);
        let g_r = g(tau_r);
        if g_r.abs() <= 1e-9 {
            return tau_r;
        }
        if g_r * g_l > 0.0 {
            tau_l = tau_r;
            g_l = g_r;
            if side == -1 {
                g_u /= 2.0;
            }
            side = -1;
        } else {
            tau_u = tau_r;
            g_u = g_r;
            if side == 1 {
                g_l /= 2.0;
            }
            side = 1;
        }
    }
    tau_l
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{SectionProps, local_stiffness};

    fn close(a: f64, b: f64, rel: f64) {
        assert!((a - b).abs() <= rel * a.abs().max(b.abs()).max(1.0), "{a} vs {b}");
    }

    fn surface() -> SteelYield {
        // fy = 250 MPa, A = 0.01 m², Z22 = 2e-4 m³, Z33 = 3e-4 m³
        SteelYield::new(250e6, 0.01, 2e-4, 3e-4)
    }

    #[test]
    fn phi_matches_the_pynite_formula_and_is_symmetric() {
        let y = surface();
        let (fx, my, mz) = (2.0e5, 1.2e4, 2.5e4);
        let p = fx / y.py;
        let my_r = my / y.mpy;
        let mz_r = mz / y.mpz;
        let expected = p.powi(2)
            + mz_r.powi(2)
            + my_r.powi(4)
            + 3.5 * p.powi(2) * mz_r.powi(2)
            + 3.0 * p.powi(6) * my_r.powi(2)
            + 4.5 * mz_r.powi(4) * my_r.powi(2);
        close(y.phi(fx, my, mz), expected, 1e-14);
        close(y.phi(-fx, my, mz), expected, 1e-14);
        close(y.phi(fx, -my, -mz), expected, 1e-14);
    }

    #[test]
    fn gradient_matches_central_differences() {
        let y = surface();
        let (fx, my, mz) = (4.0e5, -1.5e4, 3.0e4);
        let g = y.gradient6(fx, my, mz);
        let h = 1e-3;
        let num = |a: f64, b: f64, c: f64| (y.phi(a + h, b, c) - y.phi(a - h, b, c)) / (2.0 * h);
        let num_my = |a: f64, b: f64, c: f64| (y.phi(a, b + h, c) - y.phi(a, b - h, c)) / (2.0 * h);
        let num_mz = |a: f64, b: f64, c: f64| (y.phi(a, b, c + h) - y.phi(a, b, c - h)) / (2.0 * h);
        close(g[0], num(fx, my, mz), 1e-5);
        close(g[4], num_my(fx, my, mz), 1e-5);
        close(g[5], num_mz(fx, my, mz), 1e-5);
        assert_eq!([g[1], g[2], g[3]], [0.0, 0.0, 0.0]);
        // Zero force gives zero gradient (sign of zero is not +1).
        assert_eq!(y.gradient6(0.0, 0.0, 0.0), [0.0; 6]);
    }

    #[test]
    fn yield_fraction_matches_the_closed_root() {
        let y = surface();
        // Pure moment mz: Phi = mz² reaches 1 at |mz| = fy z33.
        let mpz = y.mpz;
        let tau = yield_fraction(&y, [0.0, 0.0, 0.5 * mpz], [0.0, 0.0, 1.0 * mpz]);
        close(tau, 0.5, 1e-8);
        // Pure axial: p² = 1 at |fx| = fy A.
        let py = y.py;
        let tau = yield_fraction(&y, [0.5 * py, 0.0, 0.0], [1.0 * py, 0.0, 0.0]);
        close(tau, 0.5, 1e-8);
        // No crossing returns 1.
        assert_eq!(yield_fraction(&y, [0.1 * py, 0.0, 0.0], [0.1 * py, 0.0, 0.0]), 1.0);
        // Mixed surface: compare against bisection.
        let f0 = [0.2 * py, 0.3 * y.mpy, 0.4 * y.mpz];
        let df = [0.6 * py, 0.8 * y.mpy, 0.9 * y.mpz];
        let tau = yield_fraction(&y, f0, df);
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            let phi = y.phi(f0[0] + mid * df[0], f0[1] + mid * df[1], f0[2] + mid * df[2]);
            if phi < 1.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        close(tau, 0.5 * (lo + hi), 1e-10);
    }

    fn beam_ke() -> Mat12 {
        let p = SectionProps { e: 200e9, g: 76.923e9, area: 0.01, i33: 1e-4, i22: 1e-4, j: 2e-4, as2: 0.0, as3: 0.0 };
        local_stiffness(4.0, &p)
    }

    #[test]
    fn plastic_reduction_removes_only_the_plastic_direction() {
        let y = surface();
        let ke = beam_ke();
        let g6 = y.gradient6(2.0e5, 1.0e4, 2.0e4);
        let g = gradient_column(g6, 0);
        let km = plastic_reduction(&ke, &[g]);
        // K + km is symmetric and annihilates the gradient direction.
        let mut kt = ke;
        for i in 0..12 {
            for j in 0..12 {
                kt[i][j] += km[i][j];
            }
        }
        let kg = mat_vec(&kt, &g);
        let scale = g.iter().len() as f64;
        assert!(kg.iter().all(|v| v.abs() <= 1e-10 * scale), "{kg:?}");
        for i in 0..12 {
            for j in 0..12 {
                assert!((kt[i][j] - kt[j][i]).abs() <= 1e-9 * ke[i][j].abs().max(1.0));
            }
        }
        // No active hinges: no reduction.
        assert_eq!(plastic_reduction(&ke, &[]), [[0.0; 12]; 12]);
        // Two hinges at opposite ends have independent gradient columns.
        let gj = gradient_column(y.gradient6(-2.0e5, -1.0e4, 2.5e4), 1);
        let km2 = plastic_reduction(&ke, &[g, gj]);
        let mut kt2 = ke;
        for i in 0..12 {
            for j in 0..12 {
                kt2[i][j] += km2[i][j];
            }
        }
        assert!(mat_vec(&kt2, &g).iter().all(|v| v.abs() <= 1e-9));
        assert!(mat_vec(&kt2, &gj).iter().all(|v| v.abs() <= 1e-9));
    }

    #[test]
    fn plastic_deformation_is_positive_when_yielding_and_negative_on_unloading() {
        let y = surface();
        let ke = beam_ke();
        let g = gradient_column(y.gradient6(2.0e5, 1.0e4, 2.0e4), 0);
        // A displacement increment that stretches/rotates in the gradient
        // direction increases the force point: positive plastic deformation.
        let grad_force = mat_vec(&ke, &g);
        let sign = g.iter().zip(&grad_force).map(|(a, b)| a * b).sum::<f64>();
        let toward = if sign > 0.0 { g } else { g.map(|v| -v) };
        let mut d_pos = [0.0; 12];
        d_pos[5] = toward[5];
        let lam = plastic_deformation(&ke, &[g], &d_pos);
        assert!(lam[0].abs() > 0.0);
        // Reverse the increment: negative lambda (unloading).
        let lam_rev = plastic_deformation(&ke, &[g], &d_pos.map(|v| -v));
        assert!(lam_rev[0] * lam[0] < 0.0);
        assert!(plastic_deformation(&ke, &[], &d_pos).is_empty());
    }
}
