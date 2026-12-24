//! The heads' parts as meshes from glTF binary files (`crates/aero/assets/hubs/*.glb`, embedded
//! in the DLL). The code only places, repeats, turns and stretches them (docs/HUB_MODELS.md,
//! "Assets").
//!
//! A file's pieces are its mesh objects (nodes with a mesh not under another mesh node), by name.
//! A piece's frame is its object's own: where the object sits in the file is only layout. Mesh
//! objects parented to a piece are part of it; empties parented to it are its marks, named
//! `<piece>:<mark>` (the part after the last `:` counts). Units: the head's unit `u` (`Fit::unit`)
//! unless the piece's doc says metres. Colours: the vertex colours (`COLOR_0`) if any, else the
//! material's base colour; both linear in the file, sRGB bytes in the game's meshes.
//!
//! Stretching (`Piece::sliced`): marks `a` and `b` mark a zone along the line through them, `ra`
//! and `rb` one in radius about the piece's y axis. What lies before `a` moves with `a`, what lies
//! past `b` moves with `b`, the zone between is stretched; so a link's eyes or a ring's lips keep
//! their shape. Flat-shaded triangles get their normals again after it.

use std::collections::HashMap;
use std::sync::OnceLock;

#[cfg(feature = "standalone")]
use serde_json::Value;
#[cfg(not(feature = "standalone"))]
use swml::json::Value;

#[cfg(feature = "standalone")]
mod jv {
    use super::Value;
    pub fn parse(b: &[u8]) -> Result<Value, String> {
        serde_json::from_slice(b).map_err(|e| e.to_string())
    }
    pub fn key<'a>(v: &'a Value, k: &str) -> Option<&'a Value> {
        v.get(k)
    }
    pub fn idx<'a>(v: &'a Value, i: usize) -> Option<&'a Value> {
        v.get(i)
    }
    pub fn as_u64(v: &Value) -> Option<u64> {
        v.as_u64()
    }
    pub fn as_f64(v: &Value) -> Option<f64> {
        v.as_f64()
    }
    pub fn as_str(v: &Value) -> Option<&str> {
        v.as_str()
    }
    pub fn as_bool(v: &Value) -> Option<bool> {
        v.as_bool()
    }
    pub fn as_array(v: &Value) -> Option<&[Value]> {
        v.as_array().map(|a| a.as_slice())
    }
}

#[cfg(not(feature = "standalone"))]
mod jv {
    use super::Value;
    pub fn parse(b: &[u8]) -> Result<Value, String> {
        let s = std::str::from_utf8(b).map_err(|e| e.to_string())?;
        swml::json::parse(s).map_err(|e| e.to_string())
    }
    pub fn key<'a>(v: &'a Value, k: &str) -> Option<&'a Value> {
        v.get(k)
    }
    pub fn idx<'a>(v: &'a Value, i: usize) -> Option<&'a Value> {
        v.at(i)
    }
    pub fn as_u64(v: &Value) -> Option<u64> {
        let n = v.as_f64()?;
        (n >= 0.0 && n.fract() == 0.0 && n <= u64::MAX as f64).then_some(n as u64)
    }
    pub fn as_f64(v: &Value) -> Option<f64> {
        v.as_f64()
    }
    pub fn as_str(v: &Value) -> Option<&str> {
        v.as_str()
    }
    pub fn as_bool(v: &Value) -> Option<bool> {
        v.as_bool()
    }
    pub fn as_array(v: &Value) -> Option<&[Value]> {
        v.as_array()
    }
}

use super::m::*;
use super::shape::{Mesh, Rgba};

/// The files, by the name their pieces are looked up under (`<file>/<piece>`).
#[cfg(feature = "standalone")]
const FILES: [(&str, &[u8]); 5] = [
    ("common", include_bytes!("../../../assets/hubs/common.glb")),
    ("swash", include_bytes!("../../../assets/hubs/swash.glb")),
    ("hinged", include_bytes!("../../../assets/hubs/hinged.glb")),
    ("teeter", include_bytes!("../../../assets/hubs/teeter.glb")),
    ("hingeless", include_bytes!("../../../assets/hubs/hingeless.glb")),
];
#[cfg(not(feature = "standalone"))]
const FILE_NAMES: [&str; 5] = ["common", "swash", "hinged", "teeter", "hingeless"];

/// One part: triangles in its own frame and its marks.
#[derive(Clone, Debug, Default)]
pub struct Piece {
    pub mesh: Mesh,
    pub marks: Vec<(String, V3)>,
}

/// A piece's stretch zone: along `dir` (coordinates of `a` and `b` along it from the piece's
/// origin), or in radius about y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slice {
    pub radial: bool,
    pub dir: V3,
    pub at: [f64; 2],
}

impl Piece {
    pub fn mark(&self, name: &str) -> Option<V3> {
        self.marks.iter().find(|m| m.0 == name).map(|m| m.1)
    }

    pub fn slice(&self) -> Option<Slice> {
        if let (Some(a), Some(b)) = (self.mark("ra"), self.mark("rb")) {
            return Some(Slice { radial: true, dir: Y, at: [a[0].hypot(a[2]), b[0].hypot(b[2])] });
        }
        let (a, b) = (self.mark("a")?, self.mark("b")?);
        let dir = unit_or(sub(b, a), Y);
        Some(Slice { radial: false, dir, at: [dot(a, dir), dot(b, dir)] })
    }

    /// The mesh with its slice's `a` moved to `to[0]` and `b` to `to[1]` (coordinates along the
    /// slice, as `Slice::at`). No slice: unchanged.
    pub fn sliced(&self, to: [f64; 2]) -> Mesh {
        let Some(s) = self.slice() else { return self.mesh.clone() };
        let map = |t: f64| {
            if t <= s.at[0] {
                t + to[0] - s.at[0]
            } else if t >= s.at[1] {
                t + to[1] - s.at[1]
            } else {
                to[0] + (t - s.at[0]) * (to[1] - to[0]) / (s.at[1] - s.at[0])
            }
        };
        let mut m = self.mesh.clone();
        for p in &mut m.pos {
            let q = p.map(|x| x as f64);
            let q = if s.radial {
                let r = q[0].hypot(q[2]);
                if r < 1e-12 {
                    q
                } else {
                    let k = map(r) / r;
                    [q[0] * k, q[1], q[2] * k]
                }
            } else {
                let t = dot(q, s.dir);
                add(q, mul(s.dir, map(t) - t))
            };
            *p = q.map(|x| x as f32);
        }
        m.reflat();
        m
    }

    /// How long a piece built along +y is: its `end` mark, else its `b` (stretch pieces run from
    /// their origin to there).
    pub fn length(&self) -> f64 {
        self.mark("end").or_else(|| self.mark("b")).map_or(1.0, |p| p[1])
    }

    /// A piece built along +y stretched to run `d` (its own units) instead of `length`: its zone
    /// takes the difference.
    pub fn stretched(&self, d: f64) -> Mesh {
        match self.slice() {
            Some(s) => self.sliced([s.at[0], s.at[1] + d - self.length()]),
            None => self.mesh.clone(),
        }
    }
}

/// A piece by `<file>/<name>`. Missing: an empty piece (tests fail on it).
pub fn piece(key: &str) -> &'static Piece {
    static EMPTY: OnceLock<Piece> = OnceLock::new();
    match library().get(key) {
        Some(p) => p,
        None => {
            debug_assert!(false, "hub asset piece {key} missing");
            EMPTY.get_or_init(Piece::default)
        }
    }
}

pub fn library() -> &'static HashMap<String, Piece> {
    static LIB: OnceLock<HashMap<String, Piece>> = OnceLock::new();
    LIB.get_or_init(|| {
        let mut all = HashMap::new();
        #[cfg(feature = "standalone")]
        for (file, bytes) in FILES {
            match parse(bytes) {
                Ok(pieces) => {
                    for (name, p) in pieces {
                        all.insert(format!("{file}/{name}"), p);
                    }
                }
                Err(e) => {
                    debug_assert!(false, "hub asset {file}.glb: {e}");
                }
            }
        }
        #[cfg(not(feature = "standalone"))]
        for file in FILE_NAMES {
            if let Some(bytes) = swml::assets::read(&format!("hubs/{file}.glb")) {
                match parse(&bytes) {
                    Ok(pieces) => {
                        for (name, p) in pieces {
                            all.insert(format!("{file}/{name}"), p);
                        }
                    }
                    Err(e) => {
                        debug_assert!(false, "hub asset {file}.glb: {e}");
                    }
                }
            }
        }
        all
    })
}

pub fn srgb_to_linear(c: u8) -> f64 {
    let c = c as f64 / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

pub fn linear_to_srgb(c: f64) -> u8 {
    let c = c.clamp(0.0, 1.0);
    let s = if c <= 0.0031308 { 12.92 * c } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 };
    (s * 255.0).round() as u8
}

/// The pieces of one `.glb`.
pub fn parse(b: &[u8]) -> Result<Vec<(String, Piece)>, String> {
    let rd = |o: usize| b.get(o..o + 4).map(|s| u32::from_le_bytes(s.try_into().unwrap()) as usize).ok_or("truncated");
    if b.get(..4) != Some(b"glTF") || rd(4)? != 2 {
        return Err("not a glTF 2 binary".into());
    }
    let (jlen, jtype) = (rd(12)?, rd(16)?);
    if jtype != 0x4E4F_534A {
        return Err("first chunk is not JSON".into());
    }
    let json: Value = jv::parse(b.get(20..20 + jlen).ok_or("truncated JSON")?)?;
    let mut bin: &[u8] = &[];
    let o = 20 + jlen;
    if o + 8 <= b.len() && rd(o + 4)? == 0x004E_4942 {
        bin = b.get(o + 8..o + 8 + rd(o)?).ok_or("truncated BIN")?;
    }
    let d = Doc { j: &json, bin };
    let nodes = jv::key(&json, "nodes").and_then(jv::as_array).unwrap_or(&[]);
    let mut child = vec![false; nodes.len()];
    for n in nodes {
        for c in jv::key(n, "children").and_then(jv::as_array).into_iter().flatten() {
            if let Some(c) = jv::as_u64(c).and_then(|c| child.get_mut(c as usize)) {
                *c = true;
            }
        }
    }
    let scene_idx = jv::key(&json, "scene").and_then(jv::as_u64).unwrap_or(0) as usize;
    let roots: Vec<usize> = match jv::key(&json, "scenes").and_then(|s| jv::idx(s, scene_idx)).and_then(|s| jv::key(s, "nodes")).and_then(jv::as_array) {
        Some(r) => r.iter().filter_map(jv::as_u64).map(|v| v as usize).collect(),
        None => (0..nodes.len()).filter(|&i| !child[i]).collect(),
    };
    let mut out = Vec::new();
    for r in roots {
        d.find(r, &mut out, 0)?;
    }
    Ok(out)
}

struct Doc<'a> {
    j: &'a Value,
    bin: &'a [u8],
}

impl Doc<'_> {
    fn node(&self, i: usize) -> Result<&Value, String> {
        jv::key(self.j, "nodes").and_then(|n| jv::idx(n, i)).ok_or_else(|| format!("node {i} missing"))
    }

    /// Pieces at and under node `i` (not inside a piece).
    fn find(&self, i: usize, out: &mut Vec<(String, Piece)>, depth: usize) -> Result<(), String> {
        if depth > 64 {
            return Err("node tree too deep".into());
        }
        let n = self.node(i)?;
        if jv::key(n, "mesh").and_then(jv::as_u64).is_some() {
            let name = jv::key(n, "name").and_then(jv::as_str).unwrap_or("").to_string();
            let mut p = Piece::default();
            self.gather(i, Xf::ID, &mut p, &name, 0)?;
            out.push((name, p));
            return Ok(());
        }
        for c in jv::key(n, "children").and_then(jv::as_array).into_iter().flatten().filter_map(jv::as_u64) {
            self.find(c as usize, out, depth + 1)?;
        }
        Ok(())
    }

    /// Node `i`'s mesh (mapped by `xf`) into the piece, its empties as marks, then its children.
    fn gather(&self, i: usize, xf: Xf, p: &mut Piece, piece: &str, depth: usize) -> Result<(), String> {
        if depth > 64 {
            return Err("node tree too deep".into());
        }
        let n = self.node(i)?;
        match jv::key(n, "mesh").and_then(jv::as_u64) {
            Some(m) => self.mesh(m as usize, &xf, &mut p.mesh)?,
            None if depth > 0 => {
                let name = jv::key(n, "name").and_then(jv::as_str).unwrap_or("");
                let short = name.rsplit(':').next().unwrap_or(name);
                let short = if short == name { name.strip_prefix(piece).map_or(name, |s| s.trim_start_matches(['.', '_'])) } else { short };
                p.marks.push((short.to_string(), xf.p([0.0; 3])));
            }
            None => {}
        }
        for c in jv::key(n, "children").and_then(jv::as_array).into_iter().flatten().filter_map(jv::as_u64) {
            let cx = xf * local(self.node(c as usize)?);
            self.gather(c as usize, cx, p, piece, depth + 1)?;
        }
        Ok(())
    }

    fn mesh(&self, m: usize, xf: &Xf, out: &mut Mesh) -> Result<(), String> {
        let flip = det(xf) < 0.0;
        for prim in jv::key(self.j, "meshes").and_then(|ms| jv::idx(ms, m)).and_then(|m| jv::key(m, "primitives")).and_then(jv::as_array).into_iter().flatten() {
            if jv::key(prim, "mode").and_then(jv::as_u64).unwrap_or(4) != 4 {
                continue; // points and lines are not drawn
            }
            let at = jv::key(prim, "attributes").ok_or("primitive without attributes")?;
            let pos = self.accessor(jv::key(at, "POSITION").and_then(jv::as_u64).ok_or("primitive without POSITION")? as usize)?;
            let nrm = match jv::key(at, "NORMAL").and_then(jv::as_u64) {
                Some(a) => Some(self.accessor(a as usize)?),
                None => None,
            };
            let mat_i = jv::key(prim, "material").and_then(jv::as_u64).unwrap_or(u64::MAX) as usize;
            let base = jv::key(self.j, "materials")
                .and_then(|ms| jv::idx(ms, mat_i))
                .and_then(|m| jv::key(m, "pbrMetallicRoughness"))
                .and_then(|p| jv::key(p, "baseColorFactor"))
                .and_then(jv::as_array)
                .map(|c| [0, 1, 2].map(|k| c.get(k).and_then(jv::as_f64).unwrap_or(1.0)))
                .unwrap_or([1.0; 3]);
            let col: Vec<Rgba> = match jv::key(at, "COLOR_0").and_then(jv::as_u64) {
                Some(a) => self.accessor(a as usize)?.iter().map(|c| [linear_to_srgb(c[0]), linear_to_srgb(c[1]), linear_to_srgb(c[2]), 0xFF]).collect(),
                None => vec![[linear_to_srgb(base[0]), linear_to_srgb(base[1]), linear_to_srgb(base[2]), 0xFF]; pos.len()],
            };
            let idx: Vec<usize> = match jv::key(prim, "indices").and_then(jv::as_u64) {
                Some(a) => self.accessor(a as usize)?.iter().map(|v| v[0] as usize).collect(),
                None => (0..pos.len()).collect(),
            };
            for t in idx.chunks_exact(3) {
                let t = if flip { [t[0], t[2], t[1]] } else { [t[0], t[1], t[2]] };
                if t.iter().any(|&k| k >= pos.len()) {
                    return Err("index out of range".into());
                }
                let ps: [V3; 3] = t.map(|k| xf.p([pos[k][0], pos[k][1], pos[k][2]]));
                let flat = unit_or(cross(sub(ps[1], ps[0]), sub(ps[2], ps[0])), Y);
                for (j, &k) in t.iter().enumerate() {
                    let n = nrm.as_ref().map_or(flat, |n| unit_or(xf.d([n[k][0], n[k][1], n[k][2]]), flat));
                    out.pos.push(ps[j].map(|x| x as f32));
                    out.nrm.push(n.map(|x| x as f32));
                    out.col.push(col.get(k).copied().unwrap_or([0xFF; 4]));
                }
            }
        }
        Ok(())
    }

    /// An accessor's elements as up to four f64 each (normalized integers scaled to 0..1).
    fn accessor(&self, i: usize) -> Result<Vec<[f64; 4]>, String> {
        let a = jv::key(self.j, "accessors").and_then(|as_| jv::idx(as_, i)).ok_or("accessor missing")?;
        let count = jv::key(a, "count").and_then(jv::as_u64).ok_or("accessor without count")? as usize;
        let comps = match jv::key(a, "type").and_then(jv::as_str) {
            Some("SCALAR") => 1,
            Some("VEC2") => 2,
            Some("VEC3") => 3,
            Some("VEC4") => 4,
            t => return Err(format!("accessor type {t:?}")),
        };
        let ct = jv::key(a, "componentType").and_then(jv::as_u64).unwrap_or(0);
        let size = match ct {
            5120 | 5121 => 1,
            5122 | 5123 => 2,
            5125 | 5126 => 4,
            _ => return Err(format!("component type {ct}")),
        };
        let norm = jv::key(a, "normalized").and_then(jv::as_bool).unwrap_or(false);
        let Some(v) = jv::key(a, "bufferView").and_then(jv::as_u64) else { return Ok(vec![[0.0; 4]; count]) };
        let bv = jv::key(self.j, "bufferViews").and_then(|bvs| jv::idx(bvs, v as usize)).ok_or("bufferView missing")?;
        let start = jv::key(bv, "byteOffset").and_then(jv::as_u64).unwrap_or(0) as usize + jv::key(a, "byteOffset").and_then(jv::as_u64).unwrap_or(0) as usize;
        let stride = jv::key(bv, "byteStride").and_then(jv::as_u64).map_or(comps * size, |s| s as usize);
        let mut out = Vec::with_capacity(count);
        for e in 0..count {
            let mut v = [0.0; 4];
            for (k, x) in v.iter_mut().enumerate().take(comps) {
                let o = start + e * stride + k * size;
                let s = self.bin.get(o..o + size).ok_or("accessor past the buffer")?;
                *x = match ct {
                    5126 => f32::from_le_bytes(s.try_into().unwrap()) as f64,
                    5125 => u32::from_le_bytes(s.try_into().unwrap()) as f64,
                    5123 => u16::from_le_bytes(s.try_into().unwrap()) as f64 / if norm { 65535.0 } else { 1.0 },
                    5122 => (i16::from_le_bytes(s.try_into().unwrap()) as f64 / if norm { 32767.0 } else { 1.0 }).max(-1.0),
                    5121 => s[0] as f64 / if norm { 255.0 } else { 1.0 },
                    _ => (s[0] as i8 as f64 / if norm { 127.0 } else { 1.0 }).max(-1.0),
                };
            }
            out.push(v);
        }
        Ok(out)
    }
}

fn det(x: &Xf) -> f64 {
    let r = &x.r;
    r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
}

/// A node's own transform (matrix, or translation · rotation · scale).
fn local(n: &Value) -> Xf {
    let f = |v: Option<&Value>, k: usize, d: f64| v.and_then(|v| jv::idx(v, k)).and_then(jv::as_f64).unwrap_or(d);
    if let Some(m) = jv::key(n, "matrix").and_then(jv::as_array).filter(|m| m.len() == 16) {
        let g = |k: usize| jv::as_f64(&m[k]).unwrap_or(0.0);
        // Column-major.
        return Xf { r: [[g(0), g(4), g(8)], [g(1), g(5), g(9)], [g(2), g(6), g(10)]], t: [g(12), g(13), g(14)] };
    }
    let t = jv::key(n, "translation");
    let q = jv::key(n, "rotation");
    let s = jv::key(n, "scale");
    let (x, y, z, w) = (f(q, 0, 0.0), f(q, 1, 0.0), f(q, 2, 0.0), f(q, 3, 1.0));
    let rot = [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ];
    let sc = [f(s, 0, 1.0), f(s, 1, 1.0), f(s, 2, 1.0)];
    Xf { r: std::array::from_fn(|i| std::array::from_fn(|j| rot[i][j] * sc[j])), t: [f(t, 0, 0.0), f(t, 1, 0.0), f(t, 2, 0.0)] }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn files_parse() {
        for (f, b) in FILES {
            let p = parse(b).unwrap_or_else(|e| panic!("{f}.glb: {e}"));
            assert!(!p.is_empty() && p.iter().all(|(_, x)| x.mesh.tris() > 0), "{f}.glb: a piece without triangles");
        }
        assert_eq!(library().len(), FILES.iter().map(|(_, b)| parse(b).unwrap().len()).sum::<usize>(), "piece names repeat across a file");
    }

    #[test]
    fn colours_survive_the_linear_round_trip() {
        for c in 0..=255u8 {
            assert_eq!(linear_to_srgb(srgb_to_linear(c)), c);
        }
    }

    #[test]
    fn stretching_moves_only_the_zone() {
        // A link along y with eyes at both ends: the eyes keep their size.
        let p = piece("hinged/horn_arm");
        let l = p.length();
        let m = p.stretched(2.0 * l);
        let (lo, hi) = (m.bounds(), p.mesh.bounds());
        assert!((lo.1[1] - (hi.1[1] + l)).abs() < 1e-5, "the far end moves by the stretch");
        assert!((lo.0[1] - hi.0[1]).abs() < 1e-6, "the near end stays");
        // A ring widened in radius: its inner edge goes where asked.
        let r = piece("swash/stat_ring");
        let s = r.slice().unwrap();
        assert!(s.radial);
        let m = r.sliced([0.2, 0.6]);
        let inner = m.pos.iter().map(|p| (p[0] as f64).hypot(p[2] as f64)).fold(f64::MAX, f64::min);
        assert!((inner - 0.2).abs() < 1e-5 && (m.radius() - 0.6).abs() < 1e-5);
    }
}
