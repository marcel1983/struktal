//! 3D co-rotational frame kinematics and consistent tangent (decision 0048).
//!
//! The element ends are joined by the current chord and the local triad follows
//! the mean nodal rotation. The local deformation vector holds the axial chord
//! elongation and the two end rotations relative to the local triad; the
//! transverse end translations vanish because the local axis 1 is the chord.
//! An existing small-strain element (elastic Timoshenko or fiber
//! Euler-Bernoulli) is evaluated on that vector, and the global internal force
//! and tangent are obtained by the chain rule. First and second derivatives of
//! the kinematics are propagated with forward-mode dual numbers so the tangent
//! is consistent with the internal force, including the geometric terms of the
//! rigid motion and of the axial force.
//!
//! The formulation is mathematically standard (co-rotational beam-column with
//! the mean nodal triad); OOFEM `libeam3dnl.C` and the OpenSees Corotational
//! transformation were studied as conceptual references, but no code is
//! copied from either (see THIRD_PARTY_NOTICES.md and decision 0048).

#![allow(clippy::needless_range_loop)] // small fixed-size vectors and matrices

use std::ops::{Add, Div, Mul, Neg, Sub};

use crate::frame3d::{Mat12, Vec3};

const N: usize = 12;

/// Geometry of a frame element in its reference configuration: end positions,
/// initial length and initial local axes (axis 1, 2 and 3 in global coordinates).
#[derive(Debug, Clone, Copy)]
pub struct CorotGeometry {
    pub xi: Vec3,
    pub xj: Vec3,
    pub length: f64,
    /// Local axes in global coordinates: `axes[k]` is local axis k+1.
    pub axes: [Vec3; 3],
}

impl CorotGeometry {
    pub fn new(xi: Vec3, xj: Vec3, axes: [Vec3; 3]) -> Self {
        Self { xi, xj, length: crate::frame3d::length(xi, xj), axes }
    }
}

/// Global internal force and tangent of a co-rotational frame for a given
/// small-strain local response (`local_force` and `local_tangent`).
#[derive(Debug, Clone)]
pub struct CorotResponse {
    /// Global nodal internal force (same sign convention as `frame3d::local_stiffness`).
    pub force: [f64; 12],
    /// Consistent global tangent, symmetric to rounding.
    pub tangent: Mat12,
}

/// Local deformation vector of the frame for the global nodal displacement
/// `u_global` (12 DOFs, end I then end J). Its non-zero entries are the axial
/// chord elongation at local DOF 6 and the relative rotations at local DOFs
/// 3..5 (end I) and 9..11 (end J); local translations I and transverse J are
/// zero because the chord is the local axis 1.
pub fn local_deformation(geom: &CorotGeometry, u_global: &[f64; 12]) -> [f64; 12] {
    kinematics(geom, u_global)
}

/// Evaluates the co-rotational transformation around the local small-strain
/// force/tangent. `local_force` and `local_tangent` are expressed in the
/// current local j-axes.
pub fn response(
    geom: &CorotGeometry,
    u_global: &[f64; 12],
    local_force: &[f64; 12],
    local_tangent: &Mat12,
) -> CorotResponse {
    let u: [Jet; N] = std::array::from_fn(|k| Jet::variable(u_global[k], k));
    let q = kinematics_jet(geom, &u);

    let mut jac = [[0.0_f64; N]; N];
    for i in 0..N {
        jac[i] = q[i].g;
    }

    // F = J^T f.
    let mut force = [0.0_f64; N];
    for j in 0..N {
        let mut s = 0.0_f64;
        for i in 0..N {
            s += jac[i][j] * local_force[i];
        }
        force[j] = s;
    }

    // K = J^T k J + sum_i f_i Hessian(q_i).
    let mut tangent = [[0.0_f64; N]; N];
    for i in 0..N {
        for l in 0..N {
            let kil = local_tangent[i][l];
            if kil == 0.0 {
                continue;
            }
            for j in 0..N {
                let a = jac[i][j] * kil;
                if a == 0.0 {
                    continue;
                }
                for k in 0..N {
                    tangent[j][k] += a * jac[l][k];
                }
            }
        }
    }
    for i in 0..N {
        let fi = local_force[i];
        if fi == 0.0 {
            continue;
        }
        for j in 0..N {
            for k in 0..N {
                tangent[j][k] += fi * q[i].h[j][k];
            }
        }
    }
    // The exact tangent is symmetric; average the rounding-level asymmetry so
    // symmetric factorization remains valid.
    for j in 0..N {
        for k in (j + 1)..N {
            let v = 0.5 * (tangent[j][k] + tangent[k][j]);
            tangent[j][k] = v;
            tangent[k][j] = v;
        }
    }
    CorotResponse { force, tangent }
}

fn kinematics_jet(geom: &CorotGeometry, u: &[Jet; N]) -> [Jet; N] {
    kinematics_generic(geom, u)
}

fn kinematics(geom: &CorotGeometry, u: &[f64; N]) -> [f64; N] {
    kinematics_generic(geom, u)
}

// ---------------------------------------------------------------------------
// Generic kinematics and dual numbers
// ---------------------------------------------------------------------------

trait Ad:
    Copy + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self> + Neg<Output = Self>
{
    fn constant(value: f64) -> Self;
    fn sqrt(self) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
    fn atan2(self, other: Self) -> Self;
    fn value(self) -> f64;
}

impl Ad for f64 {
    fn constant(value: f64) -> Self {
        value
    }
    fn sqrt(self) -> Self {
        f64::sqrt(self)
    }
    fn sin(self) -> Self {
        f64::sin(self)
    }
    fn cos(self) -> Self {
        f64::cos(self)
    }
    fn atan2(self, other: Self) -> Self {
        f64::atan2(self, other)
    }
    fn value(self) -> f64 {
        self
    }
}

#[derive(Clone, Copy)]
struct Jet {
    v: f64,
    g: [f64; N],
    h: [[f64; N]; N],
}

impl Jet {
    fn constant(value: f64) -> Self {
        Self { v: value, g: [0.0; N], h: [[0.0; N]; N] }
    }

    fn variable(value: f64, index: usize) -> Self {
        let mut g = [0.0; N];
        g[index] = 1.0;
        Self { v: value, g, h: [[0.0; N]; N] }
    }
}

fn nan_jet() -> Jet {
    Jet { v: f64::NAN, g: [f64::NAN; N], h: [[f64::NAN; N]; N] }
}

impl Add for Jet {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        let mut out = Self { v: self.v + other.v, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = self.g[i] + other.g[i];
            for j in 0..N {
                out.h[i][j] = self.h[i][j] + other.h[i][j];
            }
        }
        out
    }
}

impl Sub for Jet {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        let mut out = Self { v: self.v - other.v, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = self.g[i] - other.g[i];
            for j in 0..N {
                out.h[i][j] = self.h[i][j] - other.h[i][j];
            }
        }
        out
    }
}

impl Neg for Jet {
    type Output = Self;
    fn neg(self) -> Self {
        let mut out = Self { v: -self.v, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = -self.g[i];
            for j in 0..N {
                out.h[i][j] = -self.h[i][j];
            }
        }
        out
    }
}

impl Mul for Jet {
    type Output = Self;
    fn mul(self, other: Self) -> Self {
        let mut out = Self { v: self.v * other.v, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = self.g[i] * other.v + self.v * other.g[i];
        }
        for i in 0..N {
            for j in 0..N {
                out.h[i][j] =
                    self.h[i][j] * other.v + self.g[i] * other.g[j] + other.g[i] * self.g[j] + self.v * other.h[i][j];
            }
        }
        out
    }
}

impl Div for Jet {
    type Output = Self;
    fn div(self, other: Self) -> Self {
        let inverse = other.inverse();
        Mul::mul(self, inverse)
    }
}

impl Jet {
    fn inverse(self) -> Self {
        if self.v == 0.0 || !self.v.is_finite() {
            return nan_jet();
        }
        let inv = 1.0 / self.v;
        let mut out = Self { v: inv, g: [0.0; N], h: [[0.0; N]; N] };
        let inv2 = inv * inv;
        for i in 0..N {
            out.g[i] = -self.g[i] * inv2;
        }
        let coeff = 2.0 * inv * inv * inv;
        for i in 0..N {
            for j in 0..N {
                out.h[i][j] = -self.h[i][j] * inv2 + coeff * self.g[i] * self.g[j];
            }
        }
        out
    }
}

impl Ad for Jet {
    fn constant(value: f64) -> Self {
        Jet::constant(value)
    }
    fn sqrt(self) -> Self {
        let s = self.v.sqrt();
        if s <= 0.0 || !s.is_finite() {
            return nan_jet();
        }
        let first = 0.5 / s;
        let second = 0.25 / (self.v * s);
        let mut out = Self { v: s, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = self.g[i] * first;
        }
        for i in 0..N {
            for j in 0..N {
                out.h[i][j] = self.h[i][j] * first - self.g[i] * self.g[j] * second;
            }
        }
        out
    }
    fn sin(self) -> Self {
        let (s, c) = self.v.sin_cos();
        let mut out = Self { v: s, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = c * self.g[i];
        }
        for i in 0..N {
            for j in 0..N {
                out.h[i][j] = c * self.h[i][j] - s * self.g[i] * self.g[j];
            }
        }
        out
    }
    fn cos(self) -> Self {
        let (s, c) = self.v.sin_cos();
        let mut out = Self { v: c, g: [0.0; N], h: [[0.0; N]; N] };
        for i in 0..N {
            out.g[i] = -s * self.g[i];
        }
        for i in 0..N {
            for j in 0..N {
                out.h[i][j] = -s * self.h[i][j] - c * self.g[i] * self.g[j];
            }
        }
        out
    }
    /// `self.atan2(other)` = atan2(y = self, x = other).
    fn atan2(self, other: Self) -> Self {
        let y = self;
        let x = other;
        let r2 = x.v * x.v + y.v * y.v;
        if r2 <= 0.0 || !r2.is_finite() {
            return nan_jet();
        }
        let mut out = Self { v: y.v.atan2(x.v), g: [0.0; N], h: [[0.0; N]; N] };
        let mut numerator = [0.0; N];
        for i in 0..N {
            numerator[i] = x.v * y.g[i] - y.v * x.g[i];
            out.g[i] = numerator[i] / r2;
        }
        let dr2 = |j: usize| 2.0 * (x.v * x.g[j] + y.v * y.g[j]);
        for i in 0..N {
            for j in 0..N {
                let dnum = x.v * y.h[i][j] + x.g[j] * y.g[i] - y.v * x.h[i][j] - y.g[j] * x.g[i];
                out.h[i][j] = dnum / r2 - numerator[i] * dr2(j) / (r2 * r2);
            }
        }
        out
    }
    fn value(self) -> f64 {
        self.v
    }
}

type Mat3<T> = [[T; 3]; 3];

fn add3<T: Ad>(a: [T; 3], b: [T; 3]) -> [T; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub3<T: Ad>(a: [T; 3], b: [T; 3]) -> [T; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale3<T: Ad>(a: [T; 3], s: T) -> [T; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot3<T: Ad>(a: [T; 3], b: [T; 3]) -> T {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross3<T: Ad>(a: [T; 3], b: [T; 3]) -> [T; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm3<T: Ad>(a: [T; 3]) -> T {
    dot3(a, a).sqrt()
}
fn matvec3<T: Ad>(m: Mat3<T>, v: [T; 3]) -> [T; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}
fn matmul3<T: Ad>(a: Mat3<T>, b: Mat3<T>) -> Mat3<T> {
    let z = T::constant(0.0);
    let mut out = [[z; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}
fn transpose3<T: Ad>(a: Mat3<T>) -> Mat3<T> {
    [[a[0][0], a[1][0], a[2][0]], [a[0][1], a[1][1], a[2][1]], [a[0][2], a[1][2], a[2][2]]]
}
fn column3<T: Ad>(m: Mat3<T>, col: usize) -> [T; 3] {
    [m[0][col], m[1][col], m[2][col]]
}
#[cfg(test)]
fn skew3<T: Ad>(v: [T; 3]) -> Mat3<T> {
    let z = T::constant(0.0);
    [[z, -v[2], v[1]], [v[2], z, -v[0]], [-v[1], v[0], z]]
}
#[cfg(test)]
fn identity3<T: Ad>() -> Mat3<T> {
    let z = T::constant(0.0);
    let o = T::constant(1.0);
    [[o, z, z], [z, o, z], [z, z, o]]
}

/// Exponential map of a rotation vector to a rotation matrix.
#[cfg(test)]
fn rotation_matrix<T: Ad>(theta: [T; 3]) -> Mat3<T> {
    let n2 = dot3(theta, theta);
    let one = T::constant(1.0);
    let (a, b) = if n2.value() < 1e-6 {
        let n4 = n2 * n2;
        (
            one - n2 / T::constant(6.0) + n4 / T::constant(120.0),
            T::constant(0.5) - n2 / T::constant(24.0) + n4 / T::constant(720.0),
        )
    } else {
        let s = n2.sqrt();
        let half = T::constant(0.5);
        let a = s.sin() / s;
        let h = (half * s).sin() / (half * s);
        (a, half * h * h)
    };
    let s = skew3(theta);
    let s2 = matmul3(s, s);
    let id: Mat3<T> = identity3();
    let z = T::constant(0.0);
    let mut r: Mat3<T> = [[z; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = id[i][j] * one + s[i][j] * a + s2[i][j] * b;
        }
    }
    r
}

/// Unit quaternion `[w, x, y, z]` of a rotation vector.
fn quaternion<T: Ad>(theta: [T; 3]) -> [T; 4] {
    let n2 = dot3(theta, theta);
    let one = T::constant(1.0);
    if n2.value() < 1e-10 {
        let n4 = n2 * n2;
        let n6 = n4 * n2;
        let w = one - n2 / T::constant(8.0) + n4 / T::constant(384.0) - n6 / T::constant(46_080.0);
        let f = T::constant(0.5) - n2 / T::constant(48.0) + n4 / T::constant(3_840.0) - n6 / T::constant(645_120.0);
        [w, theta[0] * f, theta[1] * f, theta[2] * f]
    } else {
        let s = n2.sqrt();
        let half = T::constant(0.5);
        let h = half * s;
        let w = h.cos();
        let f = h.sin() / s;
        [w, theta[0] * f, theta[1] * f, theta[2] * f]
    }
}

fn dot4<T: Ad>(a: [T; 4], b: [T; 4]) -> T {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
}

fn average_quaternion<T: Ad>(a: [T; 4], b: [T; 4]) -> [T; 4] {
    let sign = if dot4(a, b).value() < 0.0 { T::constant(-1.0) } else { T::constant(1.0) };
    let mut s = [a[0] + b[0] * sign, a[1] + b[1] * sign, a[2] + b[2] * sign, a[3] + b[3] * sign];
    let n = dot4(s, s).sqrt();
    for v in &mut s {
        *v = *v / n;
    }
    s
}

/// Rotation matrix of a unit quaternion `[w, x, y, z]`.
fn rotation_from_quaternion<T: Ad>(q: [T; 4]) -> Mat3<T> {
    let [w, x, y, z] = q;
    let one = T::constant(1.0);
    let two = T::constant(2.0);
    [
        [one - two * (y * y + z * z), two * (x * y - w * z), two * (x * z + w * y)],
        [two * (x * y + w * z), one - two * (x * x + z * z), two * (y * z - w * x)],
        [two * (x * z - w * y), two * (y * z + w * x), one - two * (x * x + y * y)],
    ]
}

/// Rotation vector (logarithm) of a rotation matrix whose angle is below pi.
fn rotation_vector<T: Ad>(r: Mat3<T>) -> [T; 3] {
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    let r2 = dot3(v, v);
    let c = (r[0][0] + r[1][1] + r[2][2] - T::constant(1.0)) * T::constant(0.5);
    let factor = if r2.value() < 1e-8 {
        // Stable series for theta / (2 sin(theta)); theta -> 0 as v -> 0.
        let t2 = r2 / (T::constant(4.0) * c * c);
        let series =
            T::constant(1.0) - t2 / T::constant(3.0) + t2 * t2 / T::constant(5.0) - t2 * t2 * t2 / T::constant(7.0);
        series / (T::constant(2.0) * c)
    } else {
        let s = r2.sqrt() * T::constant(0.5);
        s.atan2(c) / (T::constant(2.0) * s)
    };
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

fn kinematics_generic<T: Ad>(geom: &CorotGeometry, u: &[T; 12]) -> [T; 12] {
    let zero = T::constant(0.0);
    let xi = [T::constant(geom.xi[0]), T::constant(geom.xi[1]), T::constant(geom.xi[2])];
    let xj = [T::constant(geom.xj[0]), T::constant(geom.xj[1]), T::constant(geom.xj[2])];
    let ui = [u[0], u[1], u[2]];
    let uj = [u[6], u[7], u[8]];
    let d = sub3(add3(xj, uj), add3(xi, ui));
    let ln = norm3(d);
    let e1 = scale3(d, T::constant(1.0) / ln);

    // Initial local axes as columns of E0 (global components of local axes).
    let e0: Mat3<T> = [
        [T::constant(geom.axes[0][0]), T::constant(geom.axes[1][0]), T::constant(geom.axes[2][0])],
        [T::constant(geom.axes[0][1]), T::constant(geom.axes[1][1]), T::constant(geom.axes[2][1])],
        [T::constant(geom.axes[0][2]), T::constant(geom.axes[1][2]), T::constant(geom.axes[2][2])],
    ];

    let qi = quaternion([u[3], u[4], u[5]]);
    let qj = quaternion([u[9], u[10], u[11]]);
    let ri = rotation_from_quaternion(qi);
    let rj = rotation_from_quaternion(qj);
    let rbar = rotation_from_quaternion(average_quaternion(qi, qj));

    let r2 = matvec3(rbar, column3(e0, 1));
    let r3 = matvec3(rbar, column3(e0, 2));
    let mut e2_raw = sub3(r2, scale3(e1, dot3(r2, e1)));
    let n2 = dot3(e2_raw, e2_raw);
    if n2.value() < 1e-12 {
        e2_raw = sub3(r3, scale3(e1, dot3(r3, e1)));
    }
    let e2 = scale3(e2_raw, T::constant(1.0) / norm3(e2_raw));
    let e3 = cross3(e1, e2);
    let ecur: Mat3<T> = [[e1[0], e2[0], e3[0]], [e1[1], e2[1], e3[1]], [e1[2], e2[2], e3[2]]];
    let ecur_t = transpose3(ecur);

    let rel_i = matmul3(matmul3(ecur_t, ri), e0);
    let rel_j = matmul3(matmul3(ecur_t, rj), e0);
    let thi = rotation_vector(rel_i);
    let thj = rotation_vector(rel_j);

    let mut q = [zero; 12];
    q[3] = thi[0];
    q[4] = thi[1];
    q[5] = thi[2];
    q[6] = ln - T::constant(geom.length);
    q[9] = thj[0];
    q[10] = thj[1];
    q[11] = thj[2];
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Mat12, SectionProps, local_stiffness, to_global, transformation};

    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    fn geometry() -> (CorotGeometry, Mat12) {
        let xi = [1.0, -2.4, 0.3];
        let xj = [3.7, 1.1, 2.6];
        let axes = crate::frame3d::local_axes(xi, xj, 17.0);
        let geom = CorotGeometry::new(xi, xj, axes);
        let t = transformation(&axes);
        (geom, t)
    }

    #[test]
    fn local_deformation_is_zero_for_a_rigid_motion() {
        let (geom, _) = geometry();
        // Rigid rotation vector and translation of the whole element.
        let phi = [0.31, -0.47, 0.22];
        let q = rotation_matrix(phi);
        let origin = [0.4, -0.3, 0.9];
        let p_xi = [geom.xi[0] - origin[0], geom.xi[1] - origin[1], geom.xi[2] - origin[2]];
        let p_xj = [geom.xj[0] - origin[0], geom.xj[1] - origin[1], geom.xj[2] - origin[2]];
        let t_xi = matvec3(q, p_xi);
        let t_xj = matvec3(q, p_xj);
        let mut u = [0.0; 12];
        for k in 0..3 {
            u[k] = t_xi[k] + origin[k] - geom.xi[k];
            u[6 + k] = t_xj[k] + origin[k] - geom.xj[k];
            u[3 + k] = phi[k];
            u[9 + k] = phi[k];
        }
        let qloc = local_deformation(&geom, &u);
        for (k, v) in qloc.iter().enumerate() {
            assert!(v.abs() < 1e-12, "local dof {k}: {v}");
        }
        // A rigid motion produces no local force for any local stiffness.
        let props = SectionProps { e: 200e9, g: 77e9, area: 0.02, i33: 3e-4, i22: 2e-4, j: 1e-4, as2: 0.0, as3: 0.0 };
        let local = local_stiffness(geom.length, &props);
        let force = response(&geom, &u, &[0.0; 12], &local).force;
        assert!(force.iter().all(|v| v.abs() < 1e-6), "{force:?}");
    }

    #[test]
    fn tangent_is_symmetric_and_matches_finite_differences_of_the_force() {
        let (geom, _) = geometry();
        let props = SectionProps { e: 200e9, g: 77e9, area: 0.02, i33: 3e-4, i22: 2e-4, j: 1e-4, as2: 0.0, as3: 0.0 };
        let local = local_stiffness(geom.length, &props);
        // Moderately large deformation, including rotation and axial stretch.
        let u = [0.01, -0.02, 0.03, 0.12, -0.08, 0.05, -0.04, 0.03, 0.02, -0.1, 0.06, 0.14];
        let qloc = local_deformation(&geom, &u);
        let local_force = crate::frame3d::mat_vec(&local, &qloc);
        let r = response(&geom, &u, &local_force, &local);
        let scale = r.tangent.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for i in 0..12 {
            for j in 0..12 {
                assert!((r.tangent[i][j] - r.tangent[j][i]).abs() <= 1e-10 * scale);
            }
        }
        // Finite-difference check of the global tangent, with local force fixed
        // and with the elastic material response fully re-evaluated.
        let h = 1e-6;
        for j in 0..12 {
            let mut up = u;
            let mut um = u;
            up[j] += h;
            um[j] -= h;
            let qp = local_deformation(&geom, &up);
            let qm = local_deformation(&geom, &um);
            let fp = response(&geom, &up, &crate::frame3d::mat_vec(&local, &qp), &local).force;
            let fm = response(&geom, &um, &crate::frame3d::mat_vec(&local, &qm), &local).force;
            for i in 0..12 {
                let fd = (fp[i] - fm[i]) / (2.0 * h);
                let tol = 1e-8 * scale.max(1.0) + 1e-7 * fd.abs();
                close(r.tangent[i][j], fd, tol);
            }
        }
    }

    #[test]
    fn tangent_matches_a_yielded_fiber_element_with_fixed_committed_state() {
        use crate::fibers::{FiberMaterial, FiberPoint, FiberState, fiber_element_response, fiber_state_len};
        let xi = [0.0, 0.0, 0.0];
        let xj = [2.0, 0.0, 0.0];
        let axes = crate::frame3d::local_axes(xi, xj, 0.0);
        let geom = CorotGeometry::new(xi, xj, axes);
        let l = geom.length;
        let fibers = vec![
            FiberPoint { area: 0.01, y: -0.1, z: -0.05 },
            FiberPoint { area: 0.01, y: 0.1, z: -0.05 },
            FiberPoint { area: 0.01, y: -0.1, z: 0.05 },
            FiberPoint { area: 0.01, y: 0.1, z: 0.05 },
        ];
        let mat = FiberMaterial::Bilinear { e: 200e9, fy: 250e6, hardening: 0.01 };
        let g = 76.9e9;
        let j = 1e-4;
        let committed = vec![FiberState { plastic_strain: 0.002, ..Default::default() }; fiber_state_len(fibers.len())];
        let u = [0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 0.004, 0.0, 0.0, 0.0, 0.0, 0.05];
        let q = local_deformation(&geom, &u);
        let resp = fiber_element_response(l, mat, g, j, &fibers, &committed, &q);
        // Check local tangent by finite differences within the plastic branch.
        let h = 1e-7;
        let local_tol = resp.tangent.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        // The axial tangent diagonal is yielded (E*hardening), far below the elastic E.
        assert!(resp.tangent[0][0] < 0.2 * 200e9 * 0.01 * 4.0, "state is not plastic: {}", resp.tangent[0][0]);
        for col in 0..12 {
            let mut qp = q;
            let mut qm = q;
            qp[col] += h;
            qm[col] -= h;
            let fp = fiber_element_response(l, mat, g, j, &fibers, &committed, &qp).end_forces;
            let fm = fiber_element_response(l, mat, g, j, &fibers, &committed, &qm).end_forces;
            for row in 0..12 {
                let fd = (fp[row] - fm[row]) / (2.0 * h);
                let tol = 1e-8 * local_tol.max(1.0);
                if (resp.tangent[row][col] - fd).abs() > tol {
                    panic!("local tangent {} {}: {} vs {}", row, col, resp.tangent[row][col], fd);
                }
            }
        }
        let force_local = |uu: &[f64; 12]| -> [f64; 12] {
            let qq = local_deformation(&geom, uu);
            fiber_element_response(l, mat, g, j, &fibers, &committed, &qq).end_forces
        };
        let global = response(&geom, &u, &resp.end_forces, &resp.tangent);
        let hg = 1e-6;
        let scale = global.tangent.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for col in 0..12 {
            let mut up = u;
            let mut um = u;
            up[col] += hg;
            um[col] -= hg;
            let fp = response(&geom, &up, &force_local(&up), &resp.tangent).force;
            let fm = response(&geom, &um, &force_local(&um), &resp.tangent).force;
            for row in 0..12 {
                let fd = (fp[row] - fm[row]) / (2.0 * hg);
                let tol = 1e-8 * scale.max(1.0) + 1e-8 * fd.abs();
                close(global.tangent[row][col], fd, tol);
            }
        }
    }

    #[test]
    fn tiny_displacements_stay_linear() {
        let xi = [0.0, 0.0, 0.0];
        let xj = [0.3125, 0.0, 0.0];
        let axes = crate::frame3d::local_axes(xi, xj, 0.0);
        let geom = CorotGeometry::new(xi, xj, axes);
        let props = SectionProps { e: 200e9, g: 77e9, area: 0.01, i33: 1e-4, i22: 2e-4, j: 2e-4, as2: 0.0, as3: 0.0 };
        let local = local_stiffness(geom.length, &props);
        let t = transformation(&axes);
        let global = to_global(&local, &t);
        let base = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        for scale in [1e-2, 1e-4, 1e-6, 1e-8, 1e-10] {
            let u: [f64; 12] = base.map(|v| v * scale);
            let q = local_deformation(&geom, &u);
            let f = crate::frame3d::mat_vec(&local, &q);
            let r = response(&geom, &u, &f, &local);
            let lin = crate::frame3d::mat_vec(&global, &u);
            let fscale = lin.iter().fold(0.0_f64, |m, v| m.max(v.abs())).max(1e-30);
            let mut ferr = 0.0_f64;
            for i in 0..12 {
                ferr = ferr.max((r.force[i] - lin[i]).abs() / fscale);
            }
            let tscale = global.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
            let mut terr = 0.0_f64;
            for i in 0..12 {
                for j in 0..12 {
                    terr = terr.max((r.tangent[i][j] - global[i][j]).abs() / tscale);
                }
            }
            assert!(ferr <= 1e-12, "scale {scale:e}: force relative error {ferr:e}");
            assert!(terr <= 10.0 * scale, "scale {scale:e}: tangent relative error {terr:e}");
        }
    }

    #[test]
    fn small_displacement_stiffness_matches_the_linear_frame() {
        let (geom, t) = geometry();
        let props = SectionProps { e: 200e9, g: 77e9, area: 0.02, i33: 3e-4, i22: 2e-4, j: 1e-4, as2: 0.0, as3: 0.0 };
        let local = local_stiffness(geom.length, &props);
        let global = to_global(&local, &t);
        let r = response(&geom, &[0.0; 12], &[0.0; 12], &local);
        let scale = global.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for i in 0..12 {
            for j in 0..12 {
                close(r.tangent[i][j], global[i][j], 1e-9 * scale);
            }
        }
    }
}
