//! Small affine maths for the hub models: column vectors, `p' = r·p + t`.

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn mul(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}
/// `a` scaled to unit length (`fallback` if it has none).
pub fn unit_or(a: V3, fallback: V3) -> V3 {
    let l = len(a);
    if l > 1e-12 {
        mul(a, 1.0 / l)
    } else {
        fallback
    }
}
pub fn lerp(a: V3, b: V3, t: f64) -> V3 {
    add(a, mul(sub(b, a), t))
}

/// An affine map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xf {
    /// Rows of the linear part.
    pub r: [[f64; 3]; 3],
    pub t: V3,
}

impl Default for Xf {
    fn default() -> Self {
        Xf::ID
    }
}

impl Xf {
    pub const ID: Xf = Xf { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    pub fn tr(t: V3) -> Xf {
        Xf { t, ..Xf::ID }
    }
    /// Turn by `a` rad about `axis` (right hand) through the origin.
    pub fn rot(axis: V3, a: f64) -> Xf {
        let [x, y, z] = unit_or(axis, [0.0, 1.0, 0.0]);
        let (s, c) = a.sin_cos();
        let k = 1.0 - c;
        Xf {
            r: [[c + x * x * k, x * y * k - z * s, x * z * k + y * s], [y * x * k + z * s, c + y * y * k, y * z * k - x * s], [z * x * k - y * s, z * y * k + x * s, c + z * z * k]],
            t: [0.0; 3],
        }
    }
    /// Turn by `a` about `axis` through point `p`.
    pub fn about(axis: V3, a: f64, p: V3) -> Xf {
        Xf::tr(p) * Xf::rot(axis, a) * Xf::tr(mul(p, -1.0))
    }
    pub fn scale(s: V3) -> Xf {
        Xf { r: [[s[0], 0.0, 0.0], [0.0, s[1], 0.0], [0.0, 0.0, s[2]]], t: [0.0; 3] }
    }
    /// The map taking the unit axes to `x`, `y`, `z` and the origin to `o`.
    pub fn basis(x: V3, y: V3, z: V3, o: V3) -> Xf {
        Xf { r: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]], t: o }
    }
    /// A rod frame: local y runs from `a` (y = 0) to `b` (y = 1), x and z stay unit, so a unit rod
    /// along y keeps its radius.
    pub fn rod(a: V3, b: V3) -> Xf {
        let d = sub(b, a);
        let y = unit_or(d, [0.0, 1.0, 0.0]);
        let hint = if y[1].abs() < 0.9 { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };
        let x = unit_or(cross(y, hint), [1.0, 0.0, 0.0]);
        let z = cross(x, y);
        Xf::basis(x, d, z, a)
    }
    pub fn p(&self, v: V3) -> V3 {
        add(self.d(v), self.t)
    }
    pub fn d(&self, v: V3) -> V3 {
        let r = &self.r;
        [dot(r[0], v), dot(r[1], v), dot(r[2], v)]
    }
    /// Column of the linear part: where unit axis `i` goes.
    pub fn axis(&self, i: usize) -> V3 {
        [self.r[0][i], self.r[1][i], self.r[2][i]]
    }
    /// Inverse of a rigid map (rotation + translation).
    pub fn rigid_inv(&self) -> Xf {
        let r = &self.r;
        let rt = [[r[0][0], r[1][0], r[2][0]], [r[0][1], r[1][1], r[2][1]], [r[0][2], r[1][2], r[2][2]]];
        let x = Xf { r: rt, t: [0.0; 3] };
        Xf { t: mul(x.d(self.t), -1.0), ..x }
    }
    /// Column-major 4x4 (OpenGL order).
    pub fn gl(&self) -> [f32; 16] {
        let r = &self.r;
        [
            r[0][0] as f32, r[1][0] as f32, r[2][0] as f32, 0.0, //
            r[0][1] as f32, r[1][1] as f32, r[2][1] as f32, 0.0, //
            r[0][2] as f32, r[1][2] as f32, r[2][2] as f32, 0.0, //
            self.t[0] as f32, self.t[1] as f32, self.t[2] as f32, 1.0,
        ]
    }
}

/// `a * b`: apply `b`, then `a`.
impl std::ops::Mul for Xf {
    type Output = Xf;
    fn mul(self, o: Xf) -> Xf {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = (0..3).map(|k| self.r[i][k] * o.r[k][j]).sum();
            }
        }
        Xf { r, t: self.p(o.t) }
    }
}

pub const X: V3 = [1.0, 0.0, 0.0];
pub const Y: V3 = [0.0, 1.0, 0.0];
pub const Z: V3 = [0.0, 0.0, 1.0];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn about_and_rod() {
        let m = Xf::about(Z, std::f64::consts::FRAC_PI_2, [1.0, 0.0, 0.0]);
        let p = m.p([2.0, 0.0, 0.0]);
        assert!((p[0] - 1.0).abs() < 1e-12 && (p[1] - 1.0).abs() < 1e-12);
        let r = Xf::rod([1.0, 2.0, 3.0], [1.0, 2.0, 5.0]);
        assert!(len(sub(r.p([0.0, 1.0, 0.0]), [1.0, 2.0, 5.0])) < 1e-12);
        assert!((len(r.d(X)) - 1.0).abs() < 1e-12);
        let q = Xf::rot([0.3, 0.5, 0.1], 0.7) * Xf::tr([1.0, 2.0, 3.0]);
        let back = q.rigid_inv() * q;
        assert!(len(sub(back.p([0.4, 0.5, 0.6]), [0.4, 0.5, 0.6])) < 1e-12);
    }
}

/// Where a ray from `o` along `dir` meets a triangle (either side): its distance in `dir`s and
/// the hit's barycentric weights of corners 1 and 2.
pub fn ray_triangle(o: V3, dir: V3, p: [V3; 3]) -> Option<(f64, f64, f64)> {
    let (e1, e2) = (sub(p[1], p[0]), sub(p[2], p[0]));
    let h = cross(dir, e2);
    let a = dot(e1, h);
    if a.abs() < 1e-12 {
        return None;
    }
    let s = sub(o, p[0]);
    let u = dot(s, h) / a;
    let q = cross(s, e1);
    let v = dot(dir, q) / a;
    let t = dot(e2, q) / a;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0).then_some((t, u, v))
}
