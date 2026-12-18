//! Two-node 3D frame element, Timoshenko (shear-deformable) bending in each
//! plane when a shear area is given, Euler–Bernoulli when it is zero, with
//! optional rigid end offsets. No geometric stiffness. See decisions 0003,
//! 0007 and 0010.
//!
//! Local DOF order per end: [u1, u2, u3, r1, r2, r3], end I then end J.
//! Rotations are right-handed about local axes. They are cross-section
//! rotations: r3 = dv/dx − γ2 (v = u2) and r2 = −(dw/dx − γ3) (w = u3), with
//! γ the shear strains (zero in the Euler–Bernoulli limit).

#![allow(clippy::needless_range_loop)] // small dense matrices: index form mirrors the formulas

pub type Vec3 = [f64; 3];
pub type Mat12 = [[f64; 12]; 12];

/// sin of the angle between the member and the global Z axis below which the
/// member is treated as vertical for the default local-axis rule.
/// SAP2000's exact threshold is pending confirmation (oracle_pending).
pub const VERTICAL_SIN_TOL: f64 = 1e-3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionProps {
    pub e: f64,
    pub g: f64,
    pub area: f64,
    pub i33: f64,
    pub i22: f64,
    pub j: f64,
    /// Shear area for V2 (bending in the 1-2 plane); 0 neglects shear
    /// deformation in that plane.
    pub as2: f64,
    /// Shear area for V3 (bending in the 1-3 plane); 0 neglects it.
    pub as3: f64,
}

/// Flexural data of one bending plane in "primed" form: displacement v and
/// rotation θ with θ = dv/dx − γ, positive moment producing positive θ.
#[derive(Debug, Clone, Copy)]
struct Plane {
    ei: f64,
    /// G·As; `None` = rigid in shear (Euler–Bernoulli).
    gas: Option<f64>,
}

impl Plane {
    /// Φ = 12 EI / (G As L²)
    fn phi(&self, l: f64) -> f64 {
        self.gas.map_or(0.0, |gas| 12.0 * self.ei / (gas * l * l))
    }
    /// Shear compliance term 1/(G As), zero if rigid in shear.
    fn shear_flex(&self) -> f64 {
        self.gas.map_or(0.0, |gas| 1.0 / gas)
    }
}

fn planes(p: &SectionProps) -> (Plane, Plane) {
    let gas = |a: f64| (a > 0.0).then_some(p.g * a);
    (Plane { ei: p.e * p.i33, gas: gas(p.as2) }, Plane { ei: p.e * p.i22, gas: gas(p.as3) })
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

pub fn length(xi: Vec3, xj: Vec3) -> f64 {
    norm(sub(xj, xi))
}

/// Rows are local axes 1, 2, 3 expressed in global coordinates.
///
/// Default rule (SAP2000 documentation, to be confirmed against the build):
/// axis 1 runs from I to J; for non-vertical members the 1-2 plane contains
/// global Z and axis 2 points upward; for vertical members axis 2 is global +X.
/// Axis 3 = 1 × 2. `angle_deg` then rotates axes 2 and 3 about axis 1.
pub fn local_axes(xi: Vec3, xj: Vec3, angle_deg: f64) -> [Vec3; 3] {
    let d = sub(xj, xi);
    let l = norm(d);
    let e1 = scale(d, 1.0 / l);
    let horiz = (e1[0] * e1[0] + e1[1] * e1[1]).sqrt();
    let e2 = if horiz < VERTICAL_SIN_TOL {
        [1.0, 0.0, 0.0]
    } else {
        let z = [0.0, 0.0, 1.0];
        let v = sub(z, scale(e1, dot(z, e1)));
        scale(v, 1.0 / norm(v))
    };
    // Re-orthogonalize in the vertical case (nearly vertical members).
    let e2 = {
        let v = sub(e2, scale(e1, dot(e2, e1)));
        scale(v, 1.0 / norm(v))
    };
    let e3 = cross(e1, e2);
    let (s, c) = angle_deg.to_radians().sin_cos();
    let r2 = [c * e2[0] + s * e3[0], c * e2[1] + s * e3[1], c * e2[2] + s * e3[2]];
    let r3 = [-s * e2[0] + c * e3[0], -s * e2[1] + c * e3[1], -s * e2[2] + c * e3[2]];
    [e1, r2, r3]
}

pub fn local_stiffness(l: f64, p: &SectionProps) -> Mat12 {
    let mut k = [[0.0; 12]; 12];
    let ea = p.e * p.area / l;
    let gj = p.g * p.j / l;
    k[0][0] = ea;
    k[6][6] = ea;
    k[0][6] = -ea;
    k[6][0] = -ea;
    k[3][3] = gj;
    k[9][9] = gj;
    k[3][9] = -gj;
    k[9][3] = -gj;
    // Exact prismatic Timoshenko stiffness (Przemieniecki 1968, §5.6);
    // reduces to Euler–Bernoulli for Φ = 0.
    let place = |k: &mut Mat12, idx: [usize; 4], pl: Plane, sgn: f64| {
        let phi = pl.phi(l);
        let f = pl.ei / ((1.0 + phi) * l * l * l);
        let a = 12.0 * f;
        let b = sgn * 6.0 * l * f;
        let c4 = (4.0 + phi) * l * l * f;
        let c2 = (2.0 - phi) * l * l * f;
        let m = [[a, b, -a, b], [b, c4, -b, c2], [-a, -b, a, -b], [b, c2, -b, c4]];
        for r in 0..4 {
            for c in 0..4 {
                k[idx[r]][idx[c]] = m[r][c];
            }
        }
    };
    let (p12, p13) = planes(p);
    // Bending in 1-2 plane about axis 3: (u2, r3).
    place(&mut k, [1, 5, 7, 11], p12, 1.0);
    // Bending in 1-3 plane about axis 2: (u3, r2), primed rotation = −r2.
    place(&mut k, [2, 4, 8, 10], p13, -1.0);
    k
}

/// Consistent geometric stiffness in local axes for axial force `n` (tension
/// positive): N ∫ N_i' N_j' dx with the cubic Hermite shape functions of the
/// bending modes, in both bending planes; axial and torsion have no geometric
/// stiffness. It is zero for `n = 0`, stiffens tension and softens
/// compression, and becomes singular at the Euler buckling load. The same
/// geometric stiffness is used with shear-deformable sections (decision 0028).
pub fn geometric_stiffness(l: f64, n: f64) -> Mat12 {
    let mut k = [[0.0; 12]; 12];
    if n == 0.0 {
        return k;
    }
    let place = |k: &mut Mat12, idx: [usize; 4], sgn: f64| {
        let f = n / (30.0 * l);
        let l2 = l * l;
        let m = [
            [36.0, 3.0 * l, -36.0, 3.0 * l],
            [3.0 * l, 4.0 * l2, -3.0 * l, -l2],
            [-36.0, -3.0 * l, 36.0, -3.0 * l],
            [3.0 * l, -l2, -3.0 * l, 4.0 * l2],
        ];
        // Plane 1-2 uses (u2, r3); plane 1-3 uses (u3, r2) with primed
        // rotation -r2, the same sign mapping as `local_stiffness`.
        let s = [1.0, sgn, 1.0, sgn];
        for r in 0..4 {
            for c in 0..4 {
                k[idx[r]][idx[c]] = f * s[r] * s[c] * m[r][c];
            }
        }
    };
    place(&mut k, [1, 5, 7, 11], 1.0);
    place(&mut k, [2, 4, 8, 10], -1.0);
    k
}

/// 12×12 block-diagonal transformation T with u_local = T u_global.
pub fn transformation(axes: &[Vec3; 3]) -> Mat12 {
    let mut t = [[0.0; 12]; 12];
    for b in 0..4 {
        for r in 0..3 {
            for c in 0..3 {
                t[3 * b + r][3 * b + c] = axes[r][c];
            }
        }
    }
    t
}

/// T R, with R the rigid kinematics from the joints to the offset element
/// ends: u_end = u_joint + θ_joint × r, θ_end = θ_joint, for an offset r in
/// global axes. It replaces T in every transformation, so u_local = (T R) u
/// and forces on the joints are (T R)ᵀ f.
pub fn offset_transformation(t: &Mat12, off_i: Vec3, off_j: Vec3) -> Mat12 {
    let mut r = [[0.0; 12]; 12];
    for k in 0..12 {
        r[k][k] = 1.0;
    }
    for (b, o) in [(0, off_i), (6, off_j)] {
        r[b][b + 4] = o[2];
        r[b][b + 5] = -o[1];
        r[b + 1][b + 3] = -o[2];
        r[b + 1][b + 5] = o[0];
        r[b + 2][b + 3] = o[1];
        r[b + 2][b + 4] = -o[0];
    }
    let mut out = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            out[i][j] = (0..12).map(|m| t[i][m] * r[m][j]).sum();
        }
    }
    out
}

/// Tᵀ K T
pub fn to_global(k_local: &Mat12, t: &Mat12) -> Mat12 {
    let mut kt = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for m in 0..12 {
                s += k_local[i][m] * t[m][j];
            }
            kt[i][j] = s;
        }
    }
    let mut out = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for m in 0..12 {
                s += t[m][i] * kt[m][j];
            }
            out[i][j] = s;
        }
    }
    out
}

pub fn mat_vec(m: &Mat12, v: &[f64; 12]) -> [f64; 12] {
    let mut out = [0.0; 12];
    for i in 0..12 {
        out[i] = (0..12).map(|j| m[i][j] * v[j]).sum();
    }
    out
}

pub fn mat_t_vec(m: &Mat12, v: &[f64; 12]) -> [f64; 12] {
    let mut out = [0.0; 12];
    for i in 0..12 {
        out[i] = (0..12).map(|j| m[j][i] * v[j]).sum();
    }
    out
}

/// Intensity per unit length varying linearly from `start` at distance `a`
/// from end I to `end` at `b`, in local components.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinearSegment {
    pub a: f64,
    pub b: f64,
    pub start: Vec3,
    pub end: Vec3,
}

impl LinearSegment {
    /// Three-point Gauss rule over [lo, hi] ⊂ [a, b]: (position, weighted
    /// resultant). It is exact for polynomials up to degree 5, and every
    /// integral below is at most a linear intensity times a cubic.
    pub fn gauss(&self, lo: f64, hi: f64) -> [(f64, Vec3); 3] {
        const NODE: f64 = 0.774_596_669_241_483_4; // sqrt(3/5)
        let (mid, half) = (0.5 * (lo + hi), 0.5 * (hi - lo));
        [(-NODE, 5.0 / 9.0), (0.0, 8.0 / 9.0), (NODE, 5.0 / 9.0)].map(|(n, w)| {
            let s = mid + half * n;
            let t = (s - self.a) / (self.b - self.a);
            (s, [0, 1, 2].map(|k| (self.start[k] + t * (self.end[k] - self.start[k])) * w * half))
        })
    }
}

/// Span loads in local components: uniform force per length over the full
/// member, and at absolute distances from end I: concentrated forces, linearly
/// varying forces, concentrated moments and linearly varying moments.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LocalSpanLoads {
    pub uniform: Vec3,
    pub points: Vec<(f64, Vec3)>,
    pub segments: Vec<LinearSegment>,
    pub moments: Vec<(f64, Vec3)>,
    pub moment_segments: Vec<LinearSegment>,
}

impl LocalSpanLoads {
    /// Concentrated forces plus the Gauss points of the force segments.
    fn all_points(&self) -> Vec<(f64, Vec3)> {
        let mut out = self.points.clone();
        out.extend(self.segments.iter().flat_map(|s| s.gauss(s.a, s.b)));
        out
    }

    /// Concentrated moments plus the Gauss points of the moment segments.
    fn all_moments(&self) -> Vec<(f64, Vec3)> {
        let mut out = self.moments.clone();
        out.extend(self.moment_segments.iter().flat_map(|s| s.gauss(s.a, s.b)));
        out
    }
}

/// Transverse load in one primed plane: uniform q over the full length, point
/// forces (a, P) and point moments (a, M) with M = sign × component `m_comp`.
struct PlaneLoads<'a> {
    q: f64,
    points: &'a [(f64, Vec3)],
    comp: usize,
    moments: &'a [(f64, Vec3)],
    m_comp: usize,
    m_sign: f64,
}

/// Fixed-end forces [V_I, M_I, V_J, M_J] exerted by the supports on a
/// clamped–clamped prismatic member in one primed plane, by the flexibility
/// method on the cantilever clamped at I (exact for Timoshenko and
/// Euler–Bernoulli members).
fn fixed_end_plane(l: f64, pl: Plane, loads: &PlaneLoads) -> [f64; 4] {
    let (ei, cs) = (pl.ei, pl.shear_flex());
    if ei == 0.0 {
        // No bending stiffness in this plane (e.g. I22 = 0 in a 2D frame):
        // fixed-end reactions are undefined and the transverse DOFs are
        // restrained or reported as a mechanism elsewhere. Return zero instead
        // of dividing by zero when there are no loads in the plane.
        return [0.0; 4];
    }
    // Tip deflection and rotation of the cantilever under the span loads.
    let q = loads.q;
    let mut v = q * l.powi(4) / (8.0 * ei) + q * l * l / 2.0 * cs;
    let mut t = q * l.powi(3) / (6.0 * ei);
    let mut total = q * l;
    let mut moment_i = q * l * l / 2.0;
    for &(a, p) in loads.points {
        let pv = p[loads.comp];
        v += pv * a.powi(3) / (3.0 * ei) + pv * a * cs + pv * a * a * (l - a) / (2.0 * ei);
        t += pv * a * a / (2.0 * ei);
        total += pv;
        moment_i += pv * a;
    }
    // A moment bends only [0, a], and shear plays no part.
    for &(a, m) in loads.moments {
        let mv = loads.m_sign * m[loads.m_comp];
        v += mv * a * a / (2.0 * ei) + mv * a * (l - a) / ei;
        t += mv * a / ei;
        moment_i += mv;
    }
    // Tip flexibility for (V, M) applied at J.
    let f11 = l.powi(3) / (3.0 * ei) + l * cs;
    let f12 = l * l / (2.0 * ei);
    let f22 = l / ei;
    let det = f11 * f22 - f12 * f12;
    let vj = -(f22 * v - f12 * t) / det;
    let mj = -(-f12 * v + f11 * t) / det;
    // Statics of the whole member: ΣF = 0 and ΣM about I = 0.
    let vi = -(total + vj);
    let mi = -(moment_i + vj * l + mj);
    [vi, mi, vj, mj]
}

/// Equivalent nodal loads in local coordinates: f = −(fixed-end reactions).
/// Exact for prismatic members, so nodal displacements are exact for the
/// supported span loads (Euler–Bernoulli and Timoshenko).
pub fn equivalent_nodal_loads(l: f64, p: &SectionProps, loads: &LocalSpanLoads) -> [f64; 12] {
    let mut f = [0.0; 12];
    let [q1, q2, q3] = loads.uniform;
    let points = loads.all_points();
    let moments = loads.all_moments();
    f[0] += q1 * l / 2.0;
    f[6] += q1 * l / 2.0;
    for &(a, [p1, _, _]) in &points {
        f[0] += p1 * (l - a) / l;
        f[6] += p1 * a / l;
    }
    for &(a, [m1, _, _]) in &moments {
        f[3] += m1 * (l - a) / l;
        f[9] += m1 * a / l;
    }
    let (p12, p13) = planes(p);
    // Plane 1-2: (v, θ) = (u2, r3), so a positive M3 is a positive primed moment.
    let plane = PlaneLoads { q: q2, points: &points, comp: 1, moments: &moments, m_comp: 2, m_sign: 1.0 };
    let r = fixed_end_plane(l, p12, &plane);
    f[1] -= r[0];
    f[5] -= r[1];
    f[7] -= r[2];
    f[11] -= r[3];
    // Plane 1-3: (v, θ) = (u3, −r2), so a positive M2 is a negative primed moment.
    let plane = PlaneLoads { q: q3, points: &points, comp: 2, moments: &moments, m_comp: 1, m_sign: -1.0 };
    let r = fixed_end_plane(l, p13, &plane);
    f[2] -= r[0];
    f[4] += r[1];
    f[8] -= r[2];
    f[10] += r[3];
    f
}

/// Element end forces in local axes, acting on the element:
/// F = K_local T u_global − f_eq.
pub fn end_forces_local(k_local: &Mat12, t: &Mat12, u_global: &[f64; 12], f_eq: &[f64; 12]) -> [f64; 12] {
    let ul = mat_vec(t, u_global);
    let ku = mat_vec(k_local, &ul);
    let mut f = [0.0; 12];
    for i in 0..12 {
        f[i] = ku[i] - f_eq[i];
    }
    f
}

/// Section actions at distance x from end I: [P, V2, V3, T, M2, M3].
///
/// struktal convention (decision 0003): components of the force and moment
/// vectors exerted on the positive cut face (outward normal +1), i.e. by the
/// part beyond x on the part [0, x]. P > 0 is tension. Point loads located
/// exactly at x are excluded (value just before the load). The mapping to
/// SAP2000 sign conventions for V2, V3, M2, M3 is pending (oracle_pending).
pub fn station_actions(end_i: &[f64; 12], loads: &LocalSpanLoads, x: f64) -> [f64; 6] {
    let [q1, q2, q3] = loads.uniform;
    let mut f = [end_i[0] + q1 * x, end_i[1] + q2 * x, end_i[2] + q3 * x];
    let mut t = end_i[3];
    let mut m2 = end_i[4] + x * end_i[2] + x * x * q3 / 2.0;
    let mut m3 = end_i[5] - x * end_i[1] - x * x * q2 / 2.0;
    let mut add_force = |a: f64, [p1, p2, p3]: Vec3| {
        f[0] += p1;
        f[1] += p2;
        f[2] += p3;
        m2 += (x - a) * p3;
        m3 -= (x - a) * p2;
    };
    for &(a, p) in &loads.points {
        if a < x {
            add_force(a, p);
        }
    }
    for s in &loads.segments {
        if s.a < x {
            for (a, p) in s.gauss(s.a, x.min(s.b)) {
                add_force(a, p);
            }
        }
    }
    let mut add_moment = |[m1, m_2, m_3]: Vec3| {
        t += m1;
        m2 += m_2;
        m3 += m_3;
    };
    for &(a, m) in &loads.moments {
        if a < x {
            add_moment(m);
        }
    }
    for s in &loads.moment_segments {
        if s.a < x {
            for (_, m) in s.gauss(s.a, x.min(s.b)) {
                add_moment(m);
            }
        }
    }
    [-f[0], -f[1], -f[2], -t, -m2, -m3]
}

#[cfg(test)]
mod tests {
    use super::*;

    const P: SectionProps =
        SectionProps { e: 200e9, g: 76.923e9, area: 0.01, i33: 1e-4, i22: 2e-4, j: 3e-4, as2: 0.004, as3: 0.006 };
    const P_EB: SectionProps = SectionProps { as2: 0.0, as3: 0.0, ..P };

    fn assert_close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b}");
    }

    #[test]
    fn axes_horizontal_x_member() {
        let ax = local_axes([0.0; 3], [3.0, 0.0, 0.0], 0.0);
        assert_eq!(ax[0], [1.0, 0.0, 0.0]);
        assert_eq!(ax[1], [0.0, 0.0, 1.0]);
        assert_eq!(ax[2], [0.0, -1.0, 0.0]);
    }

    #[test]
    fn axes_vertical_member_and_angle() {
        let ax = local_axes([0.0; 3], [0.0, 0.0, 3.0], 0.0);
        assert_eq!(ax[1], [1.0, 0.0, 0.0]);
        assert_eq!(ax[2], [0.0, 1.0, 0.0]);
        let ax = local_axes([0.0; 3], [0.0, 0.0, 3.0], 90.0);
        assert_close(ax[1][1], 1.0, 1e-15);
        assert_close(ax[2][0], -1.0, 1e-15);
    }

    #[test]
    fn axes_orthonormal_right_handed_oblique() {
        let ax = local_axes([1.0, -2.0, 0.5], [4.0, 2.0, 3.0], 37.0);
        for i in 0..3 {
            for j in 0..3 {
                let expect = if i == j { 1.0 } else { 0.0 };
                assert_close(dot(ax[i], ax[j]), expect, 1e-14);
            }
        }
        let c = cross(ax[0], ax[1]);
        for k in 0..3 {
            assert_close(c[k], ax[2][k], 1e-14);
        }
        // Default axis 2 has upward component.
        let ax0 = local_axes([1.0, -2.0, 0.5], [4.0, 2.0, 3.0], 0.0);
        assert!(ax0[1][2] > 0.0);
    }

    #[test]
    fn stiffness_symmetric_and_rigid_body_modes_force_free() {
        let (xi, xj) = ([1.0, -2.0, 0.5], [4.0, 2.0, 3.0]);
        let ax = local_axes(xi, xj, 25.0);
        let kl = local_stiffness(length(xi, xj), &P);
        let kg = to_global(&kl, &transformation(&ax));
        let scale = kg.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for i in 0..12 {
            for j in 0..12 {
                assert_close(kg[i][j], kg[j][i], 1e-12 * scale);
            }
        }
        // Six rigid-body motions built from geometry, independent of K.
        let mut modes: Vec<[f64; 12]> = Vec::new();
        for d in 0..3 {
            let mut u = [0.0; 12];
            u[d] = 1.0;
            u[6 + d] = 1.0;
            modes.push(u);
        }
        for d in 0..3 {
            let mut w = [0.0; 3];
            w[d] = 1.0;
            let ui = cross(w, xi);
            let uj = cross(w, xj);
            let mut u = [0.0; 12];
            u[..3].copy_from_slice(&ui);
            u[3..6].copy_from_slice(&w);
            u[6..9].copy_from_slice(&uj);
            u[9..12].copy_from_slice(&w);
            modes.push(u);
        }
        for u in modes {
            let f = mat_vec(&kg, &u);
            for v in f {
                assert!(v.abs() <= 1e-6 * scale, "rigid body force {v}");
            }
        }
    }

    #[test]
    fn offsets_keep_symmetry_and_force_free_rigid_body_modes() {
        // Joints and offsets chosen so the element ends are not on the joint line.
        let (pi, pj) = ([1.0, -2.0, 0.5], [4.0, 2.0, 3.0]);
        let (oi, oj) = ([0.3, 0.1, -0.2], [-0.4, 0.25, 0.6]);
        let xi = [pi[0] + oi[0], pi[1] + oi[1], pi[2] + oi[2]];
        let xj = [pj[0] + oj[0], pj[1] + oj[1], pj[2] + oj[2]];
        let t = offset_transformation(&transformation(&local_axes(xi, xj, 25.0)), oi, oj);
        let kg = to_global(&local_stiffness(length(xi, xj), &P), &t);
        let scale = kg.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for i in 0..12 {
            for j in 0..12 {
                assert_close(kg[i][j], kg[j][i], 1e-12 * scale);
            }
        }
        // Rigid-body motions of the joints, built from the joint positions.
        for d in 0..6 {
            let mut w = [0.0; 3];
            let mut u = [0.0; 12];
            if d < 3 {
                u[d] = 1.0;
                u[6 + d] = 1.0;
            } else {
                w[d - 3] = 1.0;
                u[..3].copy_from_slice(&cross(w, pi));
                u[3..6].copy_from_slice(&w);
                u[6..9].copy_from_slice(&cross(w, pj));
                u[9..12].copy_from_slice(&w);
            }
            for v in mat_vec(&kg, &u) {
                assert!(v.abs() <= 1e-6 * scale, "rigid body force {v}");
            }
            // No deformation either: the element ends move as the same body.
            let ul = mat_vec(&t, &u);
            let kl = local_stiffness(length(xi, xj), &P);
            for v in mat_vec(&kl, &ul) {
                assert!(v.abs() <= 1e-6 * scale, "rigid body end force {v}");
            }
        }
    }

    #[test]
    fn zero_offset_is_the_plain_transformation() {
        let t = transformation(&local_axes([0.0; 3], [2.0, 1.0, 3.0], 10.0));
        assert_eq!(offset_transformation(&t, [0.0; 3], [0.0; 3]), t);
    }

    #[test]
    fn equivalent_loads_preserve_resultant_and_moment() {
        let l = 4.0;
        let loads =
            LocalSpanLoads { uniform: [1.0, -2.0, 3.0], points: vec![(1.0, [5.0, 7.0, -11.0])], ..Default::default() };
        let f = equivalent_nodal_loads(l, &P, &loads);
        // Force resultants.
        assert_close(f[0] + f[6], 1.0 * l + 5.0, 1e-12);
        assert_close(f[1] + f[7], -2.0 * l + 7.0, 1e-12);
        assert_close(f[2] + f[8], 3.0 * l - 11.0, 1e-12);
        // Moment about end I, axis 3: Σ x·F2 + M3 terms.
        let m3_exact = -2.0 * l * l / 2.0 + 7.0 * 1.0;
        assert_close(f[5] + f[11] + l * f[7], m3_exact, 1e-12);
        // Axis 2: moment of F3 at x is −x·F3.
        let m2_exact = -(3.0 * l * l / 2.0) - (-11.0 * 1.0);
        assert_close(f[4] + f[10] - l * f[8], m2_exact, 1e-12);
    }

    /// Old closed-form Euler–Bernoulli consistent loads (Hermite), kept here
    /// as an independent reference for the flexibility-based routine.
    fn hermite_reference(l: f64, loads: &LocalSpanLoads) -> [f64; 12] {
        let mut f = [0.0; 12];
        let [q1, q2, q3] = loads.uniform;
        let l2 = l * l;
        let l3 = l2 * l;
        f[0] += q1 * l / 2.0;
        f[6] += q1 * l / 2.0;
        f[1] += q2 * l / 2.0;
        f[5] += q2 * l2 / 12.0;
        f[7] += q2 * l / 2.0;
        f[11] -= q2 * l2 / 12.0;
        f[2] += q3 * l / 2.0;
        f[4] -= q3 * l2 / 12.0;
        f[8] += q3 * l / 2.0;
        f[10] += q3 * l2 / 12.0;
        for &(a, [p1, p2, p3]) in &loads.points {
            let b = l - a;
            f[0] += p1 * b / l;
            f[6] += p1 * a / l;
            f[1] += p2 * b * b * (3.0 * a + b) / l3;
            f[5] += p2 * a * b * b / l2;
            f[7] += p2 * a * a * (a + 3.0 * b) / l3;
            f[11] -= p2 * a * a * b / l2;
            f[2] += p3 * b * b * (3.0 * a + b) / l3;
            f[4] -= p3 * a * b * b / l2;
            f[8] += p3 * a * a * (a + 3.0 * b) / l3;
            f[10] += p3 * a * a * b / l2;
        }
        f
    }

    #[test]
    fn euler_bernoulli_limit_matches_hermite_loads() {
        let l = 4.0;
        let loads = LocalSpanLoads {
            uniform: [1.0, -2.0, 3.0],
            points: vec![(1.0, [5.0, 7.0, -11.0]), (3.5, [0.0, -2.0, 4.0])],
            ..Default::default()
        };
        let f = equivalent_nodal_loads(l, &P_EB, &loads);
        let r = hermite_reference(l, &loads);
        for k in 0..12 {
            assert_close(f[k], r[k], 1e-12 * (1.0 + r[k].abs()));
        }
    }

    #[test]
    fn timoshenko_uniform_fixed_end_moment_is_independent_of_shear() {
        let l = 2.0;
        let loads = LocalSpanLoads { uniform: [0.0, -3.0, 5.0], ..Default::default() };
        let f = equivalent_nodal_loads(l, &P, &loads);
        let r = hermite_reference(l, &loads);
        for k in 0..12 {
            assert_close(f[k], r[k], 1e-12 * (1.0 + r[k].abs()));
        }
    }

    fn close_12(a: &[f64; 12], b: &[f64; 12], rel: f64) {
        let scale = a.iter().chain(b).fold(1.0_f64, |m, v| m.max(v.abs()));
        for k in 0..12 {
            assert!((a[k] - b[k]).abs() <= rel * scale, "dof {k}: {} vs {}", a[k], b[k]);
        }
    }

    #[test]
    fn full_constant_segment_equals_the_uniform_load() {
        let l = 3.0;
        let q = [2.0, -7.0, 5.0];
        let uniform = LocalSpanLoads { uniform: q, ..Default::default() };
        let segment =
            LocalSpanLoads { segments: vec![LinearSegment { a: 0.0, b: l, start: q, end: q }], ..Default::default() };
        for p in [&P, &P_EB] {
            close_12(&equivalent_nodal_loads(l, p, &uniform), &equivalent_nodal_loads(l, p, &segment), 1e-13);
        }
        let end = [0.0; 12];
        for x in [0.0, 0.4, 1.7, 3.0] {
            let (a, b) = (station_actions(&end, &uniform, x), station_actions(&end, &segment, x));
            for k in 0..6 {
                assert_close(a[k], b[k], 1e-12);
            }
        }
    }

    #[test]
    fn segments_add_up_and_a_short_one_tends_to_a_point_load() {
        let l = 5.0;
        // One linear load, cut in two at x = 2: same load, so same result.
        let at = |x: f64| [0.0, 3.0 + 2.0 * x, -1.0 + 4.0 * x];
        let whole = LocalSpanLoads {
            segments: vec![LinearSegment { a: 1.0, b: 4.0, start: at(1.0), end: at(4.0) }],
            ..Default::default()
        };
        let cut = LocalSpanLoads {
            segments: vec![
                LinearSegment { a: 1.0, b: 2.0, start: at(1.0), end: at(2.0) },
                LinearSegment { a: 2.0, b: 4.0, start: at(2.0), end: at(4.0) },
            ],
            ..Default::default()
        };
        close_12(&equivalent_nodal_loads(l, &P, &whole), &equivalent_nodal_loads(l, &P, &cut), 1e-13);

        let w = 1e-5;
        let short = LocalSpanLoads {
            segments: vec![LinearSegment {
                a: 2.0 - w / 2.0,
                b: 2.0 + w / 2.0,
                start: [0.0, 8.0 / w, -3.0 / w],
                end: [0.0, 8.0 / w, -3.0 / w],
            }],
            ..Default::default()
        };
        let point = LocalSpanLoads { points: vec![(2.0, [0.0, 8.0, -3.0])], ..Default::default() };
        close_12(&equivalent_nodal_loads(l, &P, &short), &equivalent_nodal_loads(l, &P, &point), 1e-8);
    }

    #[test]
    fn point_moment_matches_classic_fixed_end_moments_and_statics() {
        // Clamped beam, moment M about local 3 at a, from the slopes of the
        // Hermite shapes (Euler–Bernoulli): f_I = M b (b - 2a) / L²,
        // f_J = M a (a - 2b) / L², forces ∓6 M a b / L³. All of M goes to the
        // near end as a tends to that end.
        let (l, a, m) = (5.0_f64, 2.0_f64, 100.0_f64);
        let b = l - a;
        let loads = LocalSpanLoads { moments: vec![(a, [0.0, 0.0, m])], ..Default::default() };
        let f = equivalent_nodal_loads(l, &P_EB, &loads);
        assert_close(f[5], m * b * (b - 2.0 * a) / (l * l), 1e-11);
        assert_close(f[11], m * a * (a - 2.0 * b) / (l * l), 1e-11);
        assert_close(f[1], -6.0 * m * a * b / l.powi(3), 1e-11);
        assert_close(f[7], 6.0 * m * a * b / l.powi(3), 1e-11);
        // The same about local 2, with and without shear: statics in every case.
        for p in [&P, &P_EB] {
            let loads = LocalSpanLoads { moments: vec![(a, [7.0, m, -m])], ..Default::default() };
            let f = equivalent_nodal_loads(l, p, &loads);
            assert_close(f[1] + f[7], 0.0, 1e-11);
            assert_close(f[2] + f[8], 0.0, 1e-11);
            assert_close(f[5] + f[11] + l * f[7], -m, 1e-10);
            assert_close(f[4] + f[10] - l * f[8], m, 1e-10);
            assert_close(f[3] + f[9], 7.0, 1e-12);
        }
    }

    #[test]
    fn stations_of_new_loads_close_at_end_j() {
        // End I carries what statics demand, so the cut just past the loads
        // has nothing left and the actions there must vanish.
        let loads = LocalSpanLoads {
            segments: vec![LinearSegment { a: 0.5, b: 3.0, start: [1.0, -2.0, 3.0], end: [4.0, 5.0, -6.0] }],
            moments: vec![(1.0, [2.0, -3.0, 4.0])],
            moment_segments: vec![LinearSegment { a: 1.0, b: 2.5, start: [1.0, 2.0, 3.0], end: [0.5, -1.0, 2.0] }],
            ..Default::default()
        };
        let mut end = [0.0; 12];
        let (mut f, mut m) = ([0.0; 3], [0.0; 3]);
        for s in &loads.segments {
            for (x, p) in s.gauss(s.a, s.b) {
                for k in 0..3 {
                    f[k] += p[k];
                }
                // Moment of the force about end I: r = x e1.
                m[1] -= x * p[2];
                m[2] += x * p[1];
            }
        }
        for (_, v) in loads.all_moments() {
            for k in 0..3 {
                m[k] += v[k];
            }
        }
        for k in 0..3 {
            end[k] = -f[k];
            end[3 + k] = -m[k];
        }
        for v in station_actions(&end, &loads, 3.5) {
            assert!(v.abs() < 1e-11, "{v}");
        }
    }

    #[test]
    fn geometric_stiffness_is_zero_without_axial_force_and_symmetric() {
        assert_eq!(geometric_stiffness(4.0, 0.0), [[0.0; 12]; 12]);
        let kg = geometric_stiffness(4.0, -1000.0);
        let scale = kg.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(scale > 0.0);
        for i in 0..12 {
            for j in 0..12 {
                assert_close(kg[i][j], kg[j][i], 1e-14 * scale);
            }
        }
    }

    #[test]
    fn geometric_stiffness_quadratic_form_is_axial_force_times_slope_energy() {
        // Independent reference: N * ∫ v'(x)² dx for the cubic Hermite field
        // of each bending plane, integrated with 4-point Gauss on [0, L].
        let l = 3.7;
        let n = 1234.5;
        let kg = geometric_stiffness(l, n);
        let d = [0.3, -0.2, 0.4, 0.1, -0.5, 0.6, 0.25, -0.15, 0.35, 0.2, -0.45, 0.12];
        let mut quad = 0.0;
        for i in 0..12 {
            for j in 0..12 {
                quad += d[i] * kg[i][j] * d[j];
            }
        }
        // Hermite shape derivatives for [v_I, theta_I, v_J, theta_J] at x.
        let slope = |x: f64, v: [f64; 4]| -> f64 {
            let xi = x / l;
            let n1 = -6.0 * xi + 6.0 * xi * xi;
            let n2 = l * (1.0 - 4.0 * xi + 3.0 * xi * xi);
            let n3 = 6.0 * xi - 6.0 * xi * xi;
            let n4 = l * (-2.0 * xi + 3.0 * xi * xi);
            (n1 * v[0] + n2 * v[1] + n3 * v[2] + n4 * v[3]) / l
        };
        // Plane 1-2: (u2, r3) = DOFs [1, 5, 7, 11].
        // Plane 1-3: (u3, -r2) = DOFs [2, -4, 8, -10].
        let p12 = [d[1], d[5], d[7], d[11]];
        let p13 = [d[2], -d[4], d[8], -d[10]];
        let nodes =
            [-0.861_136_311_594_052_6, -0.339_981_043_584_856_3, 0.339_981_043_584_856_3, 0.861_136_311_594_052_6];
        let weights =
            [0.347_854_845_137_453_8, 0.652_145_154_862_546_1, 0.652_145_154_862_546_1, 0.347_854_845_137_453_8];
        let mut energy = 0.0;
        for (&g, &w) in nodes.iter().zip(&weights) {
            let x = 0.5 * l * (1.0 + g);
            let (s12, s13) = (slope(x, p12), slope(x, p13));
            energy += 0.5 * l * w * (s12 * s12 + s13 * s13);
        }
        assert_close(quad, n * energy, 1e-11 * (n.abs() * energy).max(1.0));
    }

    #[test]
    fn tension_stiffens_and_compression_softens_lateral_stiffness() {
        // Tip flexibility of a single-element cantilever in plane 1-2.
        let l = 2.0;
        let ke = local_stiffness(l, &P);
        let flex = |n: f64| -> f64 {
            let kg = geometric_stiffness(l, n);
            let mut k = [[0.0; 12]; 12];
            for i in 0..12 {
                for j in 0..12 {
                    k[i][j] = ke[i][j] + kg[i][j];
                }
            }
            let (a, b, d) = (k[7][7], k[7][11], k[11][11]);
            d / (a * d - b * b)
        };
        let zero = flex(0.0);
        let ei = P.e * P.i33;
        assert!(flex(0.1 * ei / (l * l)) < zero);
        assert!(flex(-0.1 * ei / (l * l)) > zero);
    }

    #[test]
    fn zero_bending_stiffness_has_finite_zero_fixed_end_loads() {
        // A 2D-frame section with I22 = 0 and no shear area: the out-of-plane
        // plane has no stiffness and no loads, and must not divide by zero.
        let p = SectionProps { i22: 0.0, as3: 0.0, ..P };
        let f = equivalent_nodal_loads(4.0, &p, &LocalSpanLoads::default());
        assert!(f.iter().all(|v| v.is_finite() && *v == 0.0), "{f:?}");
    }

    #[test]
    fn timoshenko_cantilever_flexibility() {
        // Clamp end I; invert the 2×2 block (v_J, θ_J) of each plane and
        // compare with L³/3EI + L/GAs, L²/2EI, L/EI.
        let l = 1.5;
        let k = local_stiffness(l, &P);
        for (iv, it, ei, gas, sgn) in [(7, 11, P.e * P.i33, P.g * P.as2, 1.0), (8, 10, P.e * P.i22, P.g * P.as3, -1.0)]
        {
            let (a, b, d) = (k[iv][iv], k[iv][it], k[it][it]);
            let det = a * d - b * b;
            let (f11, f12, f22) = (d / det, -b / det, a / det);
            assert_close(f11, l.powi(3) / (3.0 * ei) + l / gas, 1e-12 * f11.abs());
            assert_close(sgn * f12, l * l / (2.0 * ei), 1e-12 * f12.abs());
            assert_close(f22, l / ei, 1e-12 * f22.abs());
        }
    }

    #[test]
    fn timoshenko_equivalent_loads_preserve_resultant_and_moment() {
        let l = 3.0;
        let loads =
            LocalSpanLoads { uniform: [0.0, 4.0, -6.0], points: vec![(0.7, [0.0, 9.0, 2.0])], ..Default::default() };
        let f = equivalent_nodal_loads(l, &P, &loads);
        assert_close(f[1] + f[7], 4.0 * l + 9.0, 1e-12);
        assert_close(f[5] + f[11] + l * f[7], 4.0 * l * l / 2.0 + 9.0 * 0.7, 1e-12);
        assert_close(f[2] + f[8], -6.0 * l + 2.0, 1e-12);
        assert_close(f[4] + f[10] - l * f[8], 6.0 * l * l / 2.0 - 2.0 * 0.7, 1e-12);
    }

    #[test]
    fn station_actions_match_end_j_and_beam_theory() {
        // Simply supported span L with uniform q2 (no K needed): end forces
        // from statics. F_I2 = −q L/2 (support pushes against load).
        let (l, q) = (6.0, -5000.0);
        let loads = LocalSpanLoads { uniform: [0.0, q, 0.0], ..Default::default() };
        let mut end_i = [0.0; 12];
        end_i[1] = -q * l / 2.0;
        let s = station_actions(&end_i, &loads, l / 2.0);
        assert_close(s[5], -q * l * l / 8.0, 1e-9);
        assert_close(s[1], 0.0, 1e-9);
        let s_end = station_actions(&end_i, &loads, l);
        assert_close(s_end[5], 0.0, 1e-9);
    }
}
