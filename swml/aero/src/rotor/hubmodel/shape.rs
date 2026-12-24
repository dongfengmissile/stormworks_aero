//! Triangle meshes for the heads (flat-shaded, the game's rotor palette) and placing the asset
//! files' pieces into them (`asset`).

use super::m::*;

/// The game's rotor palette (vertex colours as the rotor meshes store them).
pub type Rgba = [u8; 4];
pub const DARK: Rgba = [0x54, 0x54, 0x54, 0xFF];
pub const LIGHT: Rgba = [0xC7, 0xC7, 0xC7, 0xFF];
pub const STEEL: Rgba = [0x9A, 0x9E, 0xA3, 0xFF];

/// Triangles, three vertices each (no sharing: flat shading).
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub pos: Vec<[f32; 3]>,
    pub nrm: Vec<[f32; 3]>,
    pub col: Vec<Rgba>,
}

impl Mesh {
    pub fn tris(&self) -> usize {
        self.pos.len() / 3
    }
    /// Append `o` mapped by `xf` (normals by its inverse transpose, renormalised; a mirroring map
    /// turns the triangles round so they still face out).
    pub fn append(&mut self, o: &Mesh, xf: &Xf) {
        let r = &xf.r;
        let cof = |i: usize, j: usize| {
            let (a, b) = ((i + 1) % 3, (i + 2) % 3);
            let (c, d) = ((j + 1) % 3, (j + 2) % 3);
            r[a][c] * r[b][d] - r[a][d] * r[b][c]
        };
        // Cofactor matrix: the inverse transpose times the determinant.
        let n_xf = Xf { r: std::array::from_fn(|i| std::array::from_fn(|j| cof(i, j))), t: [0.0; 3] };
        let det: f64 = (0..3).map(|j| r[0][j] * cof(0, j)).sum();
        let order: [usize; 3] = if det < 0.0 { [0, 2, 1] } else { [0, 1, 2] };
        let s = det.signum();
        for t in 0..o.pos.len() / 3 {
            for k in order.map(|k| 3 * t + k) {
                let p = o.pos[k].map(|x| x as f64);
                let n = o.nrm[k].map(|x| x as f64);
                self.pos.push(xf.p(p).map(|x| x as f32));
                self.nrm.push(unit_or(mul(n_xf.d(n), s), Y).map(|x| x as f32));
                self.col.push(o.col[k]);
            }
        }
    }
    /// Flat triangles (all three normals alike) get their normal from their corners again.
    pub fn reflat(&mut self) {
        for t in 0..self.pos.len() / 3 {
            let n = &self.nrm[3 * t..3 * t + 3];
            if n[0] != n[1] || n[1] != n[2] {
                continue;
            }
            let p: [V3; 3] = std::array::from_fn(|k| self.pos[3 * t + k].map(|x| x as f64));
            let f = cross(sub(p[1], p[0]), sub(p[2], p[0]));
            if len(f) > 1e-14 {
                let f = unit_or(f, Y).map(|x| x as f32);
                for k in 0..3 {
                    self.nrm[3 * t + k] = f;
                }
            }
        }
    }
    /// Farthest point from the y axis.
    pub fn radius(&self) -> f64 {
        self.pos.iter().map(|p| (p[0] as f64).hypot(p[2] as f64)).fold(0.0, f64::max)
    }
    /// Lowest and highest point.
    pub fn bounds(&self) -> ([f64; 3], [f64; 3]) {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for p in &self.pos {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i] as f64);
                hi[i] = hi[i].max(p[i] as f64);
            }
        }
        (lo, hi)
    }
}

/// Builds into a mesh through a current transform.
pub struct B<'a> {
    pub m: &'a mut Mesh,
    pub xf: Xf,
}

impl<'a> B<'a> {
    pub fn new(m: &'a mut Mesh) -> Self {
        B { m, xf: Xf::ID }
    }

    /// A piece from the asset files, through `xf` (local frame).
    pub fn put(&mut self, p: &super::asset::Piece, xf: Xf) {
        self.put_mesh(&p.mesh, xf);
    }

    pub fn put_mesh(&mut self, m: &Mesh, xf: Xf) {
        let x = self.xf * xf;
        self.m.append(m, &x);
    }

    /// Run `f` with `xf` applied after the current transform's own (local frame `xf`).
    pub fn with(&mut self, xf: Xf, f: impl FnOnce(&mut B)) {
        let keep = self.xf;
        self.xf = keep * xf;
        f(self);
        self.xf = keep;
    }

    /// A frame with local y along `a`→`b` (x, z unit, perpendicular).
    pub fn along(a: V3, b: V3) -> Xf {
        let d = sub(b, a);
        let l = len(d);
        let f = Xf::rod(a, b);
        Xf { r: [[f.r[0][0], d[0] / l, f.r[0][2]], [f.r[1][0], d[1] / l, f.r[1][2]], [f.r[2][0], d[2] / l, f.r[2][2]]], t: a }
    }
}
