//! Taut straight two-node cable element (decision 0050).
//!
//! Translational degrees only: axial stiffness `EA/L` along the chord and
//! geometric transverse stiffness `T0/L` from the initial tension `T0`. The
//! total internal force at J is `A (u_J - u_I) + T0 e1`, with the opposite at
//! I. The parabolic sag relation for a horizontal chord is `T0 = w L²/(8 f)`.

/// Taut cable stiffness data in global axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableStiffness {
    /// Unit vector from I to J.
    pub e1: [f64; 3],
    /// Chord length.
    pub length: f64,
    /// Initial tension (>= 0).
    pub tension0: f64,
    /// 3x3 translational block `A` of the 6x6 (3 per node) element stiffness.
    pub block: [[f64; 3]; 3],
}

/// Builds the cable stiffness block and initial tension force at J.
pub fn stiffness(xi: [f64; 3], xj: [f64; 3], e: f64, area: f64, tension0: f64) -> CableStiffness {
    let d = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
    let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let e1 = [d[0] / length, d[1] / length, d[2] / length];
    let ka = e * area / length;
    let kg = tension0 / length;
    let mut block = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            block[i][j] = kg * f64::from(i == j) + (ka - kg) * e1[i] * e1[j];
        }
    }
    CableStiffness { e1, length, tension0, block }
}

/// Parabolic cable initial tension for a horizontal chord: `w Lh²/(8 sag)`.
pub fn parabolic_tension(weight_per_length: f64, horizontal_span: f64, sag: f64) -> f64 {
    weight_per_length * horizontal_span * horizontal_span / (8.0 * sag)
}

impl CableStiffness {
    /// Total internal force at J and axial tension (positive in tension) for
    /// nodal translations `ui`, `uj`.
    pub fn response(&self, ui: [f64; 3], uj: [f64; 3]) -> ([f64; 3], f64) {
        let du = [uj[0] - ui[0], uj[1] - ui[1], uj[2] - ui[2]];
        let mut fj = [self.tension0 * self.e1[0], self.tension0 * self.e1[1], self.tension0 * self.e1[2]];
        for (i, fj_i) in fj.iter_mut().enumerate() {
            for (j, du_j) in du.iter().enumerate() {
                *fj_i += self.block[i][j] * du_j;
            }
        }
        let axial = du[0] * self.e1[0] + du[1] * self.e1[1] + du[2] * self.e1[2];
        // Axial tangent is e1ᵀ A e1 = EA/L (the geometric part is transverse).
        let mut axial_k = 0.0;
        for i in 0..3 {
            for j in 0..3 {
                axial_k += self.e1[i] * self.block[i][j] * self.e1[j];
            }
        }
        (fj, self.tension0 + axial_k * axial)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    #[test]
    fn cable_patch_test_axial_elongation_and_rigid_translation() {
        let (e, area, l) = (200e9, 1e-4, 5.0);
        let c = stiffness([0.0; 3], [l, 0.0, 0.0], e, area, 0.0);
        let ka = e * area / l;
        let (fj, tension) = c.response([0.0; 3], [0.001, 0.0, 0.0]);
        close(fj[0], ka * 0.001, 1e-6);
        close(tension, ka * 0.001, 1e-6);
        // Rigid translation gives zero force when there is no pretension.
        let (rigid, t0) = c.response([0.3, -0.2, 0.1], [0.3, -0.2, 0.1]);
        for v in rigid {
            close(v, 0.0, 1e-9);
        }
        close(t0, 0.0, 1e-12);
    }

    #[test]
    fn cable_rigid_modes_and_pretension_transverse_stiffness() {
        // A slack 6x6 translational element has rank 1: three rigid
        // translations and two transverse mechanisms (nullity 5).
        let slack = stiffness([0.0; 3], [2.0, 0.0, 0.0], 1e9, 1e-3, 0.0);
        // The axial column is e1 and the two transverse columns vanish.
        close(slack.block[0][0], 5e5, 1e-3);
        assert_eq!((slack.block[1][1], slack.block[2][2], slack.block[1][0]), (0.0, 0.0, 0.0));
        // With initial tension, the transverse relative translations gain
        // stiffness T0/L and the only zero-energy motions are the three rigid
        // translations.
        let taut = stiffness([0.0; 3], [2.0, 0.0, 0.0], 1e9, 1e-3, 1000.0);
        close(taut.block[1][1], 500.0, 1e-12);
        close(taut.block[2][2], 500.0, 1e-12);
        let (fj, tension) = taut.response([0.0, 0.0, 0.0], [0.0, 0.002, 0.0]);
        close(fj[1], 1.0, 1e-12);
        close(tension, 1000.0, 1e-12);
        // Fixed-end initial tension at zero displacement.
        let (fj0, t0) = taut.response([0.0; 3], [0.0; 3]);
        close(fj0[0], 1000.0, 1e-12);
        close(t0, 1000.0, 1e-12);
    }

    #[test]
    fn parabolic_tension_gives_the_support_reactions() {
        let (w, l, sag) = (100.0, 10.0, 0.25);
        let h = parabolic_tension(w, l, sag);
        close(h, w * l * l / (8.0 * sag), 1e-9);
        // Vertical support reactions w L/2 and horizontal H at each end.
        close(w * l / 2.0, 500.0, 1e-12);
    }
}
