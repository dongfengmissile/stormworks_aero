//! Bent copies of a rotor's blade mesh (mesh_1). The game's blades are a few long triangles (one
//! spans 2.2 m of a 4.2 m blade), so a curved blade needs new vertices: the blade is cut across
//! its span into short pieces and bent up or down along it. The plugin has the game load a few
//! bend levels as its own meshes and draws the nearest one; the rest of the bend is made up by
//! turning the blade at the hub (`bladepose`), so the tip follows the rotor model exactly.
//!
//! Mesh frame: the blade lies along its mesh x (the game's blades along −x), y is the shaft.

use std::collections::HashMap;

/// A `.mesh` vertex: position, colour (RGBA8, as stored), normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vert {
    pub pos: [f32; 3],
    pub rgba: [u8; 4],
    pub normal: [f32; 3],
}

/// A submesh record: its index range, two u16 (unknown, shader), its box (min xyz, max xyz) and
/// the rest of the record as read (two strings, three floats), written back unchanged.
#[derive(Clone, Debug, PartialEq)]
pub struct Sub {
    pub first: u32,
    pub count: u32,
    pub flags: [u16; 2],
    pub aabb: [f32; 6],
    pub tail: Vec<u8>,
}

/// A `.mesh` file: "mesh", version 7, one vertex block of format 0x13 (28-byte vertices), u16
/// indices, submeshes, a trailing u16 0 (`knowledge/rendering.md`, "Definition mesh objects").
#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub verts: Vec<Vert>,
    pub indices: Vec<u32>,
    pub subs: Vec<Sub>,
}

const MAGIC: &[u8; 8] = b"mesh\x07\x00\x01\x00";
const FORMAT: u32 = 0x13;

struct Rd<'a>(&'a [u8], usize);

impl Rd<'_> {
    fn take(&mut self, n: usize) -> Option<&[u8]> {
        let s = self.0.get(self.1..self.1 + n)?;
        self.1 += n;
        Some(s)
    }
    fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn f3(&mut self) -> Option<[f32; 3]> {
        Some([self.f32()?, self.f32()?, self.f32()?])
    }
}

/// A `.mesh` file's contents; None if it is not one the game's loader keeps whole.
pub fn parse(b: &[u8]) -> Option<Mesh> {
    if b.get(..8)? != MAGIC {
        return None;
    }
    let mut r = Rd(b, 8);
    let vc = r.u16()? as usize;
    if r.u32()? != FORMAT {
        return None;
    }
    let verts = (0..vc)
        .map(|_| {
            let pos = r.f3()?;
            let rgba = r.take(4)?.try_into().ok()?;
            Some(Vert { pos, rgba, normal: r.f3()? })
        })
        .collect::<Option<Vec<_>>>()?;
    let ic = r.u32()? as usize;
    let indices = (0..ic).map(|_| r.u16().map(u32::from)).collect::<Option<Vec<_>>>()?;
    if indices.iter().any(|&i| i as usize >= vc) {
        return None;
    }
    let ns = r.u16()? as usize;
    let subs = (0..ns)
        .map(|_| {
            let (first, count) = (r.u32()?, r.u32()?);
            let flags = [r.u16()?, r.u16()?];
            let aabb = [r.f32()?, r.f32()?, r.f32()?, r.f32()?, r.f32()?, r.f32()?];
            let start = r.1;
            for _ in 0..2 {
                let n = r.u16()? as usize;
                r.take(n)?;
            }
            r.take(12)?;
            let tail = b[start..r.1].to_vec();
            (first as usize + count as usize <= ic).then_some(Sub { first, count, flags, aabb, tail })
        })
        .collect::<Option<Vec<_>>>()?;
    Some(Mesh { verts, indices, subs })
}

/// The mesh as a `.mesh` file; None past the format's 65535 vertices.
pub fn write(m: &Mesh) -> Option<Vec<u8>> {
    let vc = u16::try_from(m.verts.len()).ok()?;
    let mut b = Vec::with_capacity(32 + 28 * m.verts.len() + 2 * m.indices.len());
    b.extend_from_slice(MAGIC);
    b.extend(vc.to_le_bytes());
    b.extend(FORMAT.to_le_bytes());
    for v in &m.verts {
        v.pos.iter().for_each(|x| b.extend(x.to_le_bytes()));
        b.extend(v.rgba);
        v.normal.iter().for_each(|x| b.extend(x.to_le_bytes()));
    }
    b.extend((m.indices.len() as u32).to_le_bytes());
    for &i in &m.indices {
        b.extend(u16::try_from(i).ok()?.to_le_bytes());
    }
    b.extend((m.subs.len() as u16).to_le_bytes());
    for s in &m.subs {
        b.extend(s.first.to_le_bytes());
        b.extend(s.count.to_le_bytes());
        s.flags.iter().for_each(|x| b.extend(x.to_le_bytes()));
        s.aabb.iter().for_each(|x| b.extend(x.to_le_bytes()));
        b.extend(&s.tail);
    }
    b.extend(0u16.to_le_bytes());
    Some(b)
}

/// Where a blade bends: along its mesh x with `sign` (−1: toward −x), from `root` (the
/// innermost point along the span) over `len` to its tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub sign: f64,
    pub root: f64,
    pub len: f64,
}

/// The blade's span from its points: it lies along the x the mesh reaches furthest.
pub fn span_of(m: &Mesh) -> Option<Span> {
    let (lo, hi) = m.verts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v.pos[0] as f64), hi.max(v.pos[0] as f64)));
    if lo > hi {
        return None;
    }
    let sign = if -lo >= hi { -1.0 } else { 1.0 };
    let (a, b) = if sign < 0.0 { (-hi, -lo) } else { (lo, hi) };
    let root = a.max(0.0);
    (b - root > 1e-3).then_some(Span { sign, root, len: b - root })
}

#[derive(Clone, Copy)]
struct P {
    pos: [f64; 3],
    normal: [f64; 3],
    rgba: [u8; 4],
}

fn lerp_p(a: &P, b: &P, t: f64) -> P {
    // Each cut point from the edge in one order, so neighbouring triangles share it exactly.
    let (a, b, t) = if (a.pos, a.normal) <= (b.pos, b.normal) { (a, b, t) } else { (b, a, 1.0 - t) };
    let l = |x: [f64; 3], y: [f64; 3]| std::array::from_fn(|k| x[k] + (y[k] - x[k]) * t);
    let n: [f64; 3] = l(a.normal, b.normal);
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    // A cut between two colours takes the nearer one: a blend would match no paint marker.
    P { pos: l(a.pos, b.pos), normal: if len > 1e-9 { n.map(|x| x / len) } else { a.normal }, rgba: if t < 0.5 { a.rgba } else { b.rgba } }
}

/// The part of a convex polygon where `side(p) >= 0` (`side` linear along the polygon's edges).
fn clip(poly: &[P], side: impl Fn(&P) -> f64) -> Vec<P> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    for i in 0..poly.len() {
        let (a, b) = (&poly[i], &poly[(i + 1) % poly.len()]);
        let (sa, sb) = (side(a), side(b));
        if sa >= 0.0 {
            out.push(*a);
        }
        if (sa >= 0.0) != (sb >= 0.0) {
            out.push(lerp_p(a, b, sa / (sa - sb)));
        }
    }
    out
}

/// The mesh cut across the span at `stations` (span distances, increasing): no triangle crosses
/// one, so a bend can curve the blade between them. Winding, colours and submeshes are kept.
pub fn subdivide(m: &Mesh, span: Span, stations: &[f64]) -> Mesh {
    let mut verts: Vec<Vert> = Vec::new();
    let mut seen: HashMap<([u32; 3], [u32; 3], [u8; 4]), u32> = HashMap::new();
    let mut add = |p: &P| -> u32 {
        let v = Vert { pos: p.pos.map(|x| x as f32), rgba: p.rgba, normal: p.normal.map(|x| x as f32) };
        *seen.entry((v.pos.map(f32::to_bits), v.normal.map(f32::to_bits), v.rgba)).or_insert_with(|| {
            verts.push(v);
            verts.len() as u32 - 1
        })
    };
    let at = |i: u32| {
        let v = m.verts[i as usize];
        P { pos: v.pos.map(f64::from), normal: v.normal.map(f64::from), rgba: v.rgba }
    };
    let u = |p: &P| span.sign * p.pos[0];
    let mut bounds = vec![f64::MIN];
    bounds.extend_from_slice(stations);
    bounds.push(f64::MAX);
    let mut indices = Vec::with_capacity(m.indices.len() * 4);
    let mut subs = Vec::with_capacity(m.subs.len());
    for s in &m.subs {
        let first = indices.len() as u32;
        for t in m.indices[s.first as usize..(s.first + s.count) as usize].chunks_exact(3) {
            let tri = [at(t[0]), at(t[1]), at(t[2])];
            let (lo, hi) = tri.iter().map(u).fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
            for w in bounds.windows(2) {
                if w[1] <= lo || w[0] >= hi {
                    continue;
                }
                let piece = clip(&clip(&tri, |p| u(p) - w[0]), |p| w[1] - u(p));
                for k in 1..piece.len().saturating_sub(1) {
                    let ids = [add(&piece[0]), add(&piece[k]), add(&piece[k + 1])];
                    if ids[0] != ids[1] && ids[1] != ids[2] && ids[0] != ids[2] {
                        indices.extend(ids);
                    }
                }
            }
        }
        subs.push(Sub { first, count: indices.len() as u32 - first, ..s.clone() });
    }
    let mut out = Mesh { verts, indices, subs };
    fit_boxes(&mut out);
    out
}

/// Each submesh's box around its vertices.
fn fit_boxes(m: &mut Mesh) {
    for s in &mut m.subs {
        let mut b = [f32::MAX, f32::MAX, f32::MAX, f32::MIN, f32::MIN, f32::MIN];
        for &i in &m.indices[s.first as usize..(s.first + s.count) as usize] {
            let p = m.verts[i as usize].pos;
            for k in 0..3 {
                b[k] = b[k].min(p[k]);
                b[k + 3] = b[k + 3].max(p[k]);
            }
        }
        if s.count > 0 {
            s.aabb = b;
        }
    }
}

/// The bend's shape along the span (s = 0 at the root, 1 at the tip): a blade's deflection under
/// an even load, (6s² − 4s³ + s⁴)/3, 1 at the tip. Its slope, d/ds.
fn shape_slope(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    (12.0 * s - 12.0 * s * s + 4.0 * s * s * s) / 3.0
}

/// Steps the bent centreline is traced in.
const TRACE: usize = 512;

/// Arc-length lookup shared by a sharp blade and the rings of its blurred disc.
pub struct Bend {
    span: Span,
    lift: f64,
    table: Vec<(f64, f64)>,
}

impl Bend {
    pub fn new(span: Span, lift: f64) -> Self {
        Self { span, lift, table: trace(lift) }
    }

    pub fn radius(&self) -> f64 {
        self.span.root + self.span.len
    }

    /// Mesh x, height and rotation about +z at unbent radius `r`. The grip stays straight.
    pub fn centre(&self, r: f64) -> (f64, f64, f64) {
        let span = self.span;
        let s = (r - span.root) / span.len;
        let th = self.lift * shape_slope(s);
        let (a, y) = if s <= 0.0 {
            return (span.sign * r, 0.0, 0.0);
        } else if s >= 1.0 {
            let (a, y) = self.table[TRACE];
            (a + (s - 1.0) * th.cos(), y + (s - 1.0) * th.sin())
        } else {
            let f = s * TRACE as f64;
            let i = (f as usize).min(TRACE - 1);
            let t = f - i as f64;
            let (a0, y0) = self.table[i];
            let (a1, y1) = self.table[i + 1];
            (a0 + (a1 - a0) * t, y0 + (y1 - y0) * t)
        };
        (span.sign * (span.root + a * span.len), y * span.len, span.sign * th)
    }

    /// Widen each section before turning it with the local slope. Its normal takes the
    /// inverse transpose of the section scale, never a scale of the curved centreline.
    pub fn mesh(&self, m: &Mesh, width: f64) -> Mesh {
        let verts = m.verts.iter().map(|v| {
            let (x, y, angle) = self.centre(self.span.sign * v.pos[0] as f64);
            let (sn, cs) = angle.sin_cos();
            let h = v.pos[1] as f64 * width;
            let [nx, ny, nz] = v.normal.map(f64::from);
            let nx = nx * width;
            let norm = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-12);
            Vert {
                pos: [(x - h * sn) as f32, (y + h * cs) as f32, (v.pos[2] as f64 * width) as f32],
                rgba: v.rgba,
                normal: [nx * cs - ny * sn, nx * sn + ny * cs, nz].map(|n| (n / norm) as f32),
            }
        }).collect();
        let mut out = Mesh { verts, indices: m.indices.clone(), subs: m.subs.clone() };
        fit_boxes(&mut out);
        out
    }
}

pub fn bend(m: &Mesh, span: Span, lift: f64) -> Mesh {
    Bend::new(span, lift).mesh(m, 1.0)
}

/// The bent centreline (along, up) in blade lengths at `TRACE + 1` even steps: it turns by
/// θ(s) = lift · shape′(s), so the tip rises lift · len for small turns.
fn trace(lift: f64) -> Vec<(f64, f64)> {
    let mut table = Vec::with_capacity(TRACE + 1);
    let (mut along, mut up) = (0.0, 0.0);
    table.push((0.0, 0.0));
    let ds = 1.0 / TRACE as f64;
    for k in 0..TRACE {
        let th = lift * shape_slope((k as f64 + 0.5) * ds);
        along += th.cos() * ds;
        up += th.sin() * ds;
        table.push((along, up));
    }
    table
}

/// Where `bend(.., lift)` puts the tip seen from the hub (the mesh origin, which the blade is
/// turned about): its angle above the unbent span, rad.
pub fn tip_angle(span: Span, lift: f64) -> f64 {
    let (a, u) = trace(lift)[TRACE];
    (u * span.len).atan2(span.root + a * span.len)
}

/// The lift that puts the tip `angle` rad above the unbent span seen from the hub (`tip_angle`).
pub fn lift_for(span: Span, angle: f64) -> f64 {
    // tip_angle is smooth and nearly linear in lift: a few secant steps.
    let (mut a, mut b) = (0.0, angle.tan() * (span.root + span.len) / span.len);
    let (mut fa, mut fb) = (-angle, tip_angle(span, b) - angle);
    for _ in 0..6 {
        if (fb - fa).abs() < 1e-15 {
            break;
        }
        let c = b - fb * (b - a) / (fb - fa);
        (a, fa, b) = (b, fb, c);
        fb = tip_angle(span, b) - angle;
    }
    b
}

/// Span cuts for bending: `pieces` even steps from root to tip.
pub fn stations(span: Span, pieces: usize) -> Vec<f64> {
    (1..pieces).map(|k| span.root + span.len * k as f64 / pieces as f64).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat blade 0.2 m wide from 0.1 to 4.1 m along −x, top and bottom, two long triangles each.
    fn plank() -> Mesh {
        let v = |x: f32, z: f32, y: f32, ny: f32| Vert { pos: [x, y, z], rgba: [0x54, 0x54, 0x54, 0xFF], normal: [0.0, ny, 0.0] };
        let verts = vec![v(-0.1, -0.1, 0.0, 1.0), v(-4.1, -0.1, 0.0, 1.0), v(-4.1, 0.1, 0.0, 1.0), v(-0.1, 0.1, 0.0, 1.0), v(-0.1, -0.1, -0.02, -1.0), v(-4.1, -0.1, -0.02, -1.0), v(-4.1, 0.1, -0.02, -1.0), v(-0.1, 0.1, -0.02, -1.0)];
        let indices = vec![0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6];
        let subs = vec![Sub { first: 0, count: 12, flags: [0, 0], aabb: [0.0; 6], tail: vec![0, 0, 4, 0, b'I', b'D', b'4', b'4', 0, 0, 0x80, 0x3F, 0, 0, 0x80, 0x3F, 0, 0, 0x80, 0x3F] }];
        Mesh { verts, indices, subs }
    }

    fn area(m: &Mesh) -> f64 {
        m.indices
            .chunks_exact(3)
            .map(|t| {
                let p = |i: u32| crate::math::v3(m.verts[i as usize].pos[0] as f64, m.verts[i as usize].pos[1] as f64, m.verts[i as usize].pos[2] as f64);
                0.5 * (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0])).len()
            })
            .sum()
    }

    #[test]
    fn round_trip_and_cut() {
        let m = plank();
        let b = write(&m).unwrap();
        let back = parse(&b).unwrap();
        assert_eq!(back.indices, m.indices);
        assert_eq!(back.subs[0].tail, m.subs[0].tail);
        assert!(crate::defs::mesh_triangles(&b).is_some());
        let span = span_of(&m).unwrap();
        assert_eq!(span.sign, -1.0);
        assert!((span.root - 0.1).abs() < 1e-6 && (span.len - 4.0).abs() < 1e-6);
        let cut = subdivide(&m, span, &stations(span, 16));
        assert!((area(&cut) - area(&m)).abs() < 1e-4, "{} vs {}", area(&cut), area(&m));
        // No triangle crosses a station, every piece at most 1/16 of the blade long.
        for t in cut.indices.chunks_exact(3) {
            let xs: Vec<f64> = t.iter().map(|&i| cut.verts[i as usize].pos[0] as f64).collect();
            let w = xs.iter().cloned().fold(f64::MIN, f64::max) - xs.iter().cloned().fold(f64::MAX, f64::min);
            assert!(w <= 0.25 + 1e-5, "piece {w} m long");
        }
        // Winding kept: top faces still face +y.
        for t in cut.indices.chunks_exact(3) {
            let p = |i: u32| crate::math::v3(cut.verts[i as usize].pos[0] as f64, cut.verts[i as usize].pos[1] as f64, cut.verts[i as usize].pos[2] as f64);
            let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
            assert!(n.y * cut.verts[t[0] as usize].normal[1] as f64 > 0.0);
        }
        assert!(parse(&write(&cut).unwrap()).is_some());
    }

    #[test]
    fn width_only_scales_the_section_not_bend_or_droop() {
        let m = plank();
        let span = span_of(&m).unwrap();
        for angle in [-0.08, 0.14] {
            let bend = Bend::new(span, lift_for(span, angle));
            let reference = bend.mesh(&m, 1.0);
            for w in [0.25, 0.5, 1.0, 1.5, 2.0] {
                let b = bend.mesh(&m, w);
                let tip = &b.verts[1];
                assert_eq!(tip.pos[..2], reference.verts[1].pos[..2]);
                assert_eq!(tip.normal, reference.verts[1].normal);
                assert!((tip.pos[2] as f64 + w * 0.1).abs() < 1e-7);
                let h = b.verts[5].pos;
                let thickness = (tip.pos[0] - h[0]).hypot(tip.pos[1] - h[1]);
                assert!((thickness as f64 - w * 0.02).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn blur_rings_follow_the_drawn_bent_centreline_and_normals() {
        use crate::math::v3;
        let m = plank();
        let span = span_of(&m).unwrap();
        let cut = subdivide(&m, span, &stations(span, 24));
        for angle in [-0.06, 0.13] {
            let curve = Bend::new(span, lift_for(span, angle));
            let bent = curve.mesh(&cut, 1.0);
            let (s, c) = 0.04_f64.sin_cos();
            let axes = [v3(c, -s, 0.0), v3(s, c, 0.0), v3(0.0, 0.0, 1.0)];
            for (p, q) in cut.verts.iter().zip(&bent.verts).filter(|(p, _)| p.pos[1] == 0.0) {
                let (centre, frame) = super::super::bladepose::blade_ring(Some(&curve), -p.pos[0] as f64, axes);
                let height = axes[0].y * q.pos[0] as f64 + axes[1].y * q.pos[1] as f64;
                assert!((centre.y - height).abs() < 1e-6);
                assert!((frame[1].y - (axes[0].y * q.normal[0] as f64 + axes[1].y * q.normal[1] as f64)).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn bend_lifts_tip_keeps_length() {
        let m = plank();
        let span = span_of(&m).unwrap();
        let cut = subdivide(&m, span, &stations(span, 24));
        let lift = 0.06;
        let b = bend(&cut, span, lift);
        let tip = b.verts.iter().zip(&cut.verts).filter(|(_, o)| o.pos[0] < -4.09 && o.pos[1] == 0.0).map(|(v, _)| v).next().unwrap();
        // Tip up by about lift · len, pulled in a little: the blade keeps its length.
        assert!((tip.pos[1] as f64 - lift * 4.0).abs() < 0.01 * lift * 4.0, "tip at {}", tip.pos[1]);
        let reach = ((tip.pos[0] as f64 + 0.1).powi(2) + (tip.pos[1] as f64).powi(2)).sqrt();
        assert!(reach < 4.0 && reach > 4.0 - 0.01, "reach {reach}");
        // The root does not move; normals stay unit and lean back toward the hub at the tip.
        let root = b.verts.iter().zip(&cut.verts).find(|(_, o)| o.pos[0] > -0.11).unwrap();
        assert_eq!(root.0.pos, root.1.pos);
        let n = tip.normal;
        assert!(((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) - 1.0).abs() < 1e-5 && n[0] > 0.0);
        // A droop is the mirror image.
        let d = bend(&cut, span, -lift);
        let dtip = d.verts.iter().zip(&cut.verts).filter(|(_, o)| o.pos[0] < -4.09 && o.pos[1] == 0.0).map(|(v, _)| v).next().unwrap();
        assert!((dtip.pos[1] + tip.pos[1]).abs() < 1e-4 && (dtip.pos[0] - tip.pos[0]).abs() < 1e-4);
        assert!(b.subs[0].aabb[4] > 0.2 && d.subs[0].aabb[1] < -0.2);
        // The tip seen from the hub, and the lift that puts it at an angle.
        let want = (tip.pos[1] as f64).atan2(-tip.pos[0] as f64);
        assert!((tip_angle(span, lift) - want).abs() < 1e-4, "{} vs {want}", tip_angle(span, lift));
        for deg in [-4.0f64, 1.0, 8.0] {
            let a = deg.to_radians();
            assert!((tip_angle(span, lift_for(span, a)) - a).abs() < 1e-9, "{deg} deg");
        }
    }

    /// The game's own small rotor blade: the file reads back to the same bytes, and its cut copy
    /// stays well inside the format's vertex limit.
    #[test]
    fn game_blade() {
        let path = std::path::PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".local/share/Steam/steamapps/common/Stormworks/rom/meshes/component_coaxial_rotor_small_blades.mesh");
        let Ok(b) = std::fs::read(path) else { return };
        let m = parse(&b).unwrap();
        assert_eq!(write(&m).unwrap(), b);
        let span = span_of(&m).unwrap();
        let cut = subdivide(&m, span, &stations(span, 24));
        assert!((area(&cut) - area(&m)).abs() < 1e-3 * area(&m), "{} vs {}", area(&cut), area(&m));
        assert!(cut.verts.len() < 8000, "{} vertices", cut.verts.len());
        let out = write(&bend(&cut, span, 0.05)).unwrap();
        assert!(crate::defs::mesh_triangles(&out).is_some());
    }
}
