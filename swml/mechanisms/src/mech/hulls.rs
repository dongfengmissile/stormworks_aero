//! Bullet collision hulls, voxel record merging, and rounded penetration depth.

use std::collections::HashMap;

use crate::defs::Library;
use crate::math::{v3, V3};
use crate::pose::Pose;
use crate::shape::{voxel_solid, Solid};
use crate::vehicle::Comp;

// --- Collision (knowledge/vehicle-model.md "Body collision shapes and filtering", "Contacts between
// a vehicle's bodies"): every body of a vehicle collides with every other, the two bodies of a joint
// included, through the physics shapes of the voxels with `flags & 1`, which the game merges per
// body into records (`records`). A record with no cut plane is a box, 2 mm inside its voxels'
// outer faces; two boxes meet with sharp corners (Bullet's box-box test). A record with a plane
// is a hull: its core (0.042 m inside) rounded by a 0.04 m margin. A box in a pair with a hull is
// its core rounded by its own margin, `box_margin`: about 1 cm for a one-voxel box, so its
// corners are nearly sharp (both margins read in game, 2026-11). The game's solver lets shapes sink `SLOP` into each other before a contact pushes back.

/// Bullet's collision margin, and how far inside the voxel a hull's core sits, metres.
pub(super) const MARGIN: f64 = 0.04;
/// A btBoxShape's margin from its outer half extents, metres: Bullet's `setSafeMargin`, 0.1 of
/// the smallest, at most `MARGIN` (0.0123 for one voxel, as read in game).
pub(super) fn box_margin(half: f64) -> f64 {
    (0.1 * half).min(MARGIN)
}
pub(super) const CORE: f64 = 0.042;
/// Bullet's `linearSlop`, which the game sets to 0.05 (`physics_world_create` `0x1A36A0`): a contact
/// shallower than this adds no push-out, so a joint turns on until its parts are 5 cm deep.
pub(super) const SLOP: f64 = 0.05;

/// One convex piece of a part's collision shape, aero frame metres, as built: its core, rounded
/// by `margin`, and for a piece of a box its sharp outer box.
#[derive(Clone, Debug)]
pub struct Hull {
    pub comp: u32,
    pub body: usize,
    pub(super) pts: Vec<V3>,
    pub(super) outer: Option<Vec<V3>>,
    margin: f64,
    pub(super) normals: Vec<V3>,
    edges: Vec<V3>,
}

pub(super) fn to_aero(p: V3) -> V3 {
    v3(p.z * 0.25, p.x * 0.25, -p.y * 0.25)
}

fn push_dir(v: &mut Vec<V3>, d: V3) {
    let l = d.len();
    if l > 1e-9 && !v.iter().any(|e| e.dot(d).abs() > l * (1.0 - 1e-9)) {
        v.push(d * (1.0 / l));
    }
}

impl Hull {
    /// From a placed solid in grid units (`voxel::place`).
    pub fn from_solid(comp: u32, body: usize, s: &Solid) -> Hull {
        let mut h = Hull { comp, body, pts: Vec::new(), outer: None, margin: MARGIN, normals: Vec::new(), edges: Vec::new() };
        for f in s.iter().filter(|f| f.len() >= 3) {
            let f: Vec<V3> = f.iter().map(|p| to_aero(*p)).collect();
            push_dir(&mut h.normals, (f[1] - f[0]).cross(f[2] - f[0]));
            for (k, p) in f.iter().enumerate() {
                push_dir(&mut h.edges, f[(k + 1) % f.len()] - *p);
                if !h.pts.iter().any(|q| (*q - *p).len() < 1e-9) {
                    h.pts.push(*p);
                }
            }
        }
        h
    }

    /// A box piece: `s` is its sharp outer box (placed, grid units), `margin` out from the core.
    pub fn with_outer(mut self, s: &Solid, margin: f64) -> Hull {
        self.margin = margin;
        let mut pts: Vec<V3> = Vec::new();
        for p in s.iter().flatten().map(|p| to_aero(*p)) {
            if !pts.iter().any(|q| (*q - p).len() < 1e-9) {
                pts.push(p);
            }
        }
        self.outer = Some(pts);
        self
    }

    pub(super) fn moved(&self, t: &Pose) -> Hull {
        let pts = |v: &[V3]| v.iter().map(|p| t.apply(*p)).collect();
        Hull { comp: self.comp, body: self.body, pts: pts(&self.pts), outer: self.outer.as_deref().map(pts), margin: self.margin, normals: self.normals.iter().map(|n| t.dir(*n)).collect(), edges: self.edges.iter().map(|e| t.dir(*e)).collect() }
    }

    pub(super) fn bounds(&self) -> (V3, V3) {
        let lo = self.pts.iter().fold(v3(f64::MAX, f64::MAX, f64::MAX), |a, p| v3(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)));
        let hi = self.pts.iter().fold(v3(f64::MIN, f64::MIN, f64::MIN), |a, p| v3(a.x.max(p.x), a.y.max(p.y), a.z.max(p.z)));
        (lo, hi)
    }

    /// Whether the shapes are at least `SLOP` deep in each other.
    pub(super) fn hits(&self, o: &Hull) -> bool {
        self.depth(o, SLOP) >= SLOP
    }

    /// How deep the shapes are in each other as Bullet measures it, metres: the least overlap over
    /// the separating axes (below 0: apart). Two box pieces: their sharp outer boxes. Otherwise
    /// the cores plus both margins: exact while the cores are apart, conservative once they
    /// overlap. Stops early once below `enough`.
    pub(super) fn depth(&self, o: &Hull, enough: f64) -> f64 {
        let (a, b, pad) = match (&self.outer, &o.outer) {
            (Some(a), Some(b)) => (a, b, 0.0),
            _ => (&self.pts, &o.pts, self.margin + o.margin),
        };
        let over = |ax: V3| {
            let l = ax.len();
            if l < 1e-9 {
                return f64::INFINITY;
            }
            let ax = ax * (1.0 / l);
            let span = |pts: &[V3]| pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.dot(ax)), hi.max(p.dot(ax))));
            let ((a0, a1), (b0, b1)) = (span(a), span(b));
            // How far to push either way to part them: a thin part right through a block is deep.
            (a1 - b0).min(b1 - a0)
        };
        let mut d = f64::INFINITY;
        for ax in self.normals.iter().chain(&o.normals).copied().chain(self.edges.iter().flat_map(|&e| o.edges.iter().map(move |&f| e.cross(f)))) {
            d = d.min(over(ax));
            if d + pad < enough {
                return d + pad;
            }
        }
        if d < 0.0 && pad > 0.0 {
            // Cores apart: their distance may also run corner to corner or corner to edge.
            // shortcut: tries every vertex against every edge direction through every vertex, a superset; fine for pieces of a few dozen points.
            let near = |p: &[V3], q: &[V3], edges: &[V3]| {
                let mut d = f64::INFINITY;
                for &x in p {
                    for &y in q {
                        let w = x - y;
                        d = d.min(over(w));
                        for &e in edges {
                            d = d.min(over(w - e * w.dot(e)));
                        }
                    }
                }
                d
            };
            d = d.min(near(a, b, &o.edges)).min(near(b, a, &self.edges));
        }
        d + pad
    }
}

/// The game's cut plane of each physics shape id 1..=41 (`physics_cell_ctor` 0x473D00): normal
/// and a point on it, in a lattice where the cell is [-1, 1]^3 (knowledge/vehicle-model.md "Cut
/// plane").
const CUTS: [([i32; 3], [i32; 3]); 41] = [
    ([0, 1, -1], [-1, -1, -1]),
    ([-1, 1, -1], [1, -1, -1]),
    ([-1, 1, -1], [-1, -1, -1]),
    ([0, 2, -1], [-1, -1, -3]),
    ([0, 2, -1], [-1, -1, -1]),
    ([0, 4, -1], [-1, -1, -7]),
    ([0, 4, -1], [-1, -1, -5]),
    ([0, 4, -1], [-1, -1, -3]),
    ([0, 4, -1], [-1, -1, -1]),
    ([-2, 2, -1], [1, -1, -3]),
    ([-2, 2, -1], [1, -1, -1]),
    ([-4, 4, -1], [1, -1, -7]),
    ([-4, 4, -1], [1, -1, -5]),
    ([-4, 4, -1], [1, -1, -3]),
    ([-4, 4, -1], [1, -1, -1]),
    ([-1, 2, -1], [1, -1, -3]),
    ([-1, 2, -1], [1, -1, -1]),
    ([-2, 4, -1], [1, -1, -7]),
    ([-2, 4, -1], [1, -1, -5]),
    ([-2, 4, -1], [1, -1, -3]),
    ([-2, 4, -1], [1, -1, -1]),
    ([-1, 4, -1], [1, -1, -7]),
    ([-1, 4, -1], [1, -1, -5]),
    ([-1, 4, -1], [1, -1, -3]),
    ([-1, 4, -1], [1, -1, -1]),
    ([-2, 2, -1], [-1, -1, -3]),
    ([-2, 2, -1], [-1, -1, -1]),
    ([-4, 4, -1], [-1, -1, -7]),
    ([-4, 4, -1], [-1, -1, -5]),
    ([-4, 4, -1], [-1, -1, -3]),
    ([-4, 4, -1], [-1, -1, -1]),
    ([-1, 2, -1], [-1, -1, -3]),
    ([-1, 2, -1], [-1, -1, -1]),
    ([-2, 4, -1], [-1, -1, -7]),
    ([-2, 4, -1], [-1, -1, -5]),
    ([-2, 4, -1], [-1, -1, -3]),
    ([-2, 4, -1], [-1, -1, -1]),
    ([-1, 4, -1], [-1, -1, -7]),
    ([-1, 4, -1], [-1, -1, -5]),
    ([-1, 4, -1], [-1, -1, -3]),
    ([-1, 4, -1], [-1, -1, -1]),
];

/// A cut plane as the game keeps it on a cell (`physics_cell_ctor` 0x473D00): int normal and plane
/// point in cell-corner units (the cell at `pos` is [pos, pos + 1]), `n·x <= n·pt` kept.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cut {
    n: [i32; 3],
    pt: [i32; 3],
    id: i32,
}

/// Shape `id`'s cut for a cell at `pos`: through the voxel's matrix `a6` then the part's `rot`
/// (mirror folded in), raw integers, so a stretched part skews the plane but never the cell.
pub(super) fn cut_at(id: i32, a6: &[i32; 9], rot: &[i32; 9], pos: [i32; 3]) -> Option<Cut> {
    let (n, p) = CUTS.get(usize::try_from(id).ok()?.checked_sub(1)?)?;
    let mul = |v: [i32; 3], m: &[i32; 9]| [0, 1, 2].map(|k| v[0] * m[k] + v[1] * m[3 + k] + v[2] * m[6 + k]);
    let (n, p) = (mul(mul(*n, a6), rot), mul(mul(*p, a6), rot));
    // (P + 1) / 2 as the game's C division rounds it.
    Some(Cut { n, pt: [0, 1, 2].map(|k| pos[k] + (p[k] + 1) / 2), id })
}

fn fv(a: [i32; 3]) -> V3 {
    v3(a[0] as f64, a[1] as f64, a[2] as f64)
}

#[cfg(test)]
/// The cut plane of shape `id` in the vehicle grid (`n·p <= d`, voxel units, cell centre origin).
pub(super) fn cut_plane(id: i32, a6: &[i32; 9], rot: &[i32; 9]) -> Option<crate::shape::Plane> {
    let c = cut_at(id, a6, rot, [0; 3])?;
    Some(crate::shape::Plane { n: fv(c.n), d: fv(c.n).dot(fv(c.pt) - v3(0.5, 0.5, 0.5)) })
}

/// The 1:4 slopes, whose cut plane the game does not move in (`physics_cells_build_records`).
fn flush_cut(id: i32) -> bool {
    matches!(id, 6..=9 | 12..=15 | 18..=25 | 28..=31)
}

/// Shape ids whose cut face is a triangle (`0x47EBF0`); the rest are quads.
fn tri_cut(id: i32) -> bool {
    matches!(id, 2 | 3 | 11 | 15 | 17 | 21 | 25 | 26 | 28 | 32 | 34 | 38)
}

/// One `flags & 1` voxel of a body, in the order the game adds them (`body_build_physics_cells`).
pub(super) struct Cell {
    comp: u32,
    pos: [i32; 3],
    cut: Option<Cut>,
    /// The cut cell's corners from its centre (voxel units), for `compare`.
    pub(super) verts: Vec<V3>,
}

impl Cell {
    pub(super) fn new(comp: u32, pos: [i32; 3], cut: Option<Cut>) -> Cell {
        let verts = cut.map_or(Vec::new(), |c| {
            let plane = crate::shape::Plane { n: fv(c.n), d: fv(c.n).dot(fv(c.pt) - fv(pos) - v3(0.5, 0.5, 0.5)) };
            let mut v: Vec<V3> = Vec::new();
            for p in crate::shape::clip_solid(&voxel_solid(None), &plane).into_iter().flatten() {
                if !v.iter().any(|q| (*q - p).len() < 1e-9) {
                    v.push(p);
                }
            }
            v
        });
        Cell { comp, pos, cut, verts }
    }
}

fn idot(a: [i32; 3], b: [i32; 3]) -> i64 {
    (0..3).map(|k| a[k] as i64 * b[k] as i64).sum()
}

fn isub(a: [i32; 3], b: [i32; 3]) -> [i32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Cell [p, p + 1] against a plane (`0x47F140`): 1 outside (or touching it from outside),
/// 0 straddling, -1 inside (or touching it from inside).
fn class(p: [i32; 3], c: &Cut) -> i32 {
    let lo = [0, 1, 2].map(|k| p[k] + (c.n[k] < 0) as i32);
    let hi = [0, 1, 2].map(|k| p[k] + (c.n[k] > 0) as i32);
    if idot(c.n, isub(lo, c.pt)) >= 0 {
        1
    } else if idot(c.n, isub(hi, c.pt)) > 0 {
        0
    } else {
        -1
    }
}

/// A cell against a record plane (`0x47EBF0`): -1 fits inside, 0 lies on it, 1 conflicts.
fn compare(cell: &Cell, pl: &Cut) -> i32 {
    let lo = [0, 1, 2].map(|k| cell.pos[k] + (pl.n[k] < 0) as i32);
    let hi = [0, 1, 2].map(|k| cell.pos[k] + (pl.n[k] > 0) as i32);
    let (l, h) = (idot(pl.n, isub(lo, pl.pt)), idot(pl.n, isub(hi, pl.pt)));
    if l >= 0 {
        return 1;
    }
    if h < 0 {
        return -1;
    }
    let Some(c) = &cell.cut else { return if h == 0 { 0 } else { 1 } };
    if h == 0 {
        return -1;
    }
    if c.n == pl.n {
        // As decoded (rub RE, sign not cross-checked on a real case).
        return match idot(pl.n, isub(c.pt, pl.pt)) {
            d if d > 0 => -1,
            0 => 0,
            _ => 1,
        };
    }
    let n = fv(pl.n).norm();
    let origin = fv(pl.pt) - v3(0.5, 0.5, 0.5);
    let mut on = 0;
    for v in &cell.verts {
        let s = n.dot(fv(cell.pos) + *v - origin);
        if s > 0.01 {
            return 1;
        }
        on += (s.abs() <= 0.01) as usize;
    }
    (on as i32 - if tri_cut(c.id) { 3 } else { 4 }).signum()
}

/// One collision record of a body: its box of positions (inclusive), cut planes, and the cells it
/// took in (the seed first).
pub(super) struct Record {
    pub(super) lo: [i32; 3],
    pub(super) hi: [i32; 3],
    pub(super) planes: Vec<Cut>,
    pub(super) cells: Vec<usize>,
}

fn positions(lo: [i32; 3], hi: [i32; 3]) -> impl Iterator<Item = [i32; 3]> {
    (lo[0]..=hi[0]).flat_map(move |x| (lo[1]..=hi[1]).flat_map(move |y| (lo[2]..=hi[2]).map(move |z| [x, y, z])))
}

/// The game's collision records for one body's cells (`physics_cells_build_records` 0x480980,
/// greedy merge 0x47F220; knowledge/vehicle-model.md "Merging").
pub(super) fn records(cells: &[Cell]) -> Vec<Record> {
    // One leaf per position; a later cell there replaces the earlier one.
    let oct: HashMap<[i32; 3], usize> = cells.iter().enumerate().map(|(i, c)| (c.pos, i)).collect();
    let mut used = vec![false; cells.len()];
    let mut out = Vec::new();
    for seed in 0..cells.len() {
        if used[seed] {
            continue;
        }
        let mut r = Record { lo: cells[seed].pos, hi: cells[seed].pos, planes: cells[seed].cut.into_iter().collect(), cells: vec![seed] };
        let mut blocked = [false; 6];
        loop {
            let mut changed = false;
            for f in 0..6 {
                let (ax, up) = (f % 3, f < 3);
                if blocked[f] {
                    continue;
                }
                if (up && r.hi[ax] >= 255) || (!up && r.lo[ax] <= -256) {
                    blocked[f] = true;
                    continue;
                }
                let layer = if up { r.hi[ax] + 1 } else { r.lo[ax] - 1 };
                let (a1, a2) = [(1, 2), (0, 2), (0, 1)][ax];
                let (lo, hi) = (r.lo, r.hi);
                let slab: Vec<[i32; 3]> = (lo[a1]..=hi[a1])
                    .flat_map(|u| {
                        (lo[a2]..=hi[a2]).map(move |w| {
                            let mut p = [0; 3];
                            (p[ax], p[a1], p[a2]) = (layer, u, w);
                            p
                        })
                    })
                    .collect();
                match grow(&r, &slab, cells, &oct, &used) {
                    None => blocked[f] = true,
                    Some(None) => {}
                    Some(Some(pending)) => {
                        for pl in pending {
                            if !r.planes.iter().any(|q| q.n == pl.n && idot(q.n, isub(pl.pt, q.pt)) == 0) {
                                r.planes.push(pl);
                            }
                        }
                        if up {
                            r.hi[ax] += 1;
                        } else {
                            r.lo[ax] -= 1;
                        }
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        // Consumed: every position in the box inside or straddling all its planes.
        used[seed] = true;
        for p in positions(r.lo, r.hi) {
            if r.planes.iter().all(|pl| class(p, pl) <= 0) {
                if let Some(&i) = oct.get(&p) {
                    if !used[i] && p != cells[seed].pos {
                        r.cells.push(i);
                    }
                    used[i] = true;
                }
            }
        }
        out.push(r);
    }
    out
}

/// One layer `slab` against record `r`: None blocks that face, Some(None) adds nothing, else the
/// layer joins with these new planes.
fn grow(r: &Record, slab: &[[i32; 3]], cells: &[Cell], oct: &HashMap<[i32; 3], usize>, used: &[bool]) -> Option<Option<Vec<Cut>>> {
    let outside = |p: [i32; 3]| r.planes.iter().any(|pl| class(p, pl) > 0);
    let (mut pending, mut absorbed) = (Vec::new(), false);
    for &p in slab {
        if outside(p) {
            continue; // cut away: neither taken nor in the way
        }
        let &i = oct.get(&p)?;
        if used[i] {
            return None;
        }
        let leaf = &cells[i];
        let Some(c) = &leaf.cut else {
            if r.planes.iter().any(|pl| class(p, pl) >= 0) {
                return None; // a plain cell across a cut
            }
            absorbed = true;
            continue;
        };
        if r.planes.iter().any(|pl| pl.n == c.n && idot(pl.n, isub(c.pt, pl.pt)) == 0) {
            absorbed = true;
            continue;
        }
        let mut on = false;
        for pl in r.planes.iter().filter(|pl| class(p, pl) == 0) {
            match compare(leaf, pl) {
                1 => return None,
                0 => on = true,
                _ => {}
            }
        }
        if !on {
            // Its plane must not cut the record's cells.
            for q in positions(r.lo, r.hi).filter(|q| class(*q, c) >= 0) {
                if let Some(&b) = oct.get(&q) {
                    if cells[b].cut.is_none() || compare(&cells[b], c) > 0 {
                        return None;
                    }
                }
            }
        }
        pending.push(*c);
        absorbed = true;
    }
    if !absorbed {
        return Some(None);
    }
    for &p in slab.iter().filter(|p| !pending.is_empty() && !outside(**p)) {
        let Some(&i) = oct.get(&p) else { continue };
        let leaf = &cells[i];
        let ok = leaf.cut.is_some() && pending.iter().chain(&r.planes).any(|pl| class(p, pl) == 0 && compare(leaf, pl) == 0);
        if pending.iter().any(|pl| class(p, pl) == 0) && !ok {
            return None;
        }
    }
    Some(Some(pending))
}

/// A box from `lo` to `hi`, as faces.
pub(super) fn box_solid(a: V3, b: V3) -> Solid {
    let corner = |k: usize| v3(if k & 1 == 0 { a.x } else { b.x }, if k & 2 == 0 { a.y } else { b.y }, if k & 4 == 0 { a.z } else { b.z });
    let faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    faces.iter().map(|f| f.iter().map(|&k| corner(k)).collect()).collect()
}

/// Every part's collision pieces as the game builds them when the vehicle spawns
/// (knowledge/vehicle-model.md "Body collision shapes"): each body's `flags & 1` voxels (unit cells
/// at their grid cells; the part's matrix moves them but never stretches them) merged into records
/// (`records`), each record cut into one piece per cell so contacts name a part. A cell inside its
/// record reaches its neighbours (no gap); on the record's outside it sits 2 mm in (outer box) or
/// 0.042 m in (core).
/// shortcut: depth is taken per cell piece, not per record; it differs only where the deepest way
/// out runs along a merged row, check the contact log if a case looks off.
pub fn hulls(comps: &[Comp], lib: &mut Library) -> Vec<Hull> {
    const IN: f64 = CORE / crate::voxel::VOXEL_M;
    const OUT: f64 = 0.002 / crate::voxel::VOXEL_M;
    let mut bodies: Vec<Vec<Cell>> = Vec::new();
    let mut out = Vec::new();
    for (i, c) in comps.iter().enumerate() {
        let (comp, body) = (i as u32, c.body as usize);
        if bodies.len() <= body {
            bodies.resize_with(body + 1, Vec::new);
        }
        let Some(def) = lib.get(&c.def) else {
            bodies[body].push(Cell::new(comp, c.pos, None));
            continue;
        };
        // A resized microcontroller repeats its voxel over width x length cells.
        let [w, l] = c.size.map_or([1, 1], |s| s.map(|n| n.clamp(1, 16)));
        for v in &def.collision {
            for (x, z) in (0..w).flat_map(|x| (0..l).map(move |z| (x, z))) {
                let g = c.cell([v.pos[0] + x, v.pos[1], v.pos[2] + z]);
                bodies[body].push(Cell::new(comp, g, if v.shape == 0 { None } else { cut_at(v.shape, &v.rot, &c.rot, g) }));
            }
        }
        if let Some((lo, hi)) = def.collision_box {
            // Its own child, a box: part frame metres -> voxel units; Bullet keeps the margin inside.
            let half = hi - lo;
            let margin = box_margin(half.x.min(half.y).min(half.z) / 2.0);
            let m = margin / crate::voxel::VOXEL_M;
            let (a, b) = (lo * 4.0 + v3(m, m, m), hi * 4.0 - v3(m, m, m));
            if a.x < b.x && a.y < b.y && a.z < b.z {
                // The game turns it by the part's raw matrix, stretched or not.
                out.push(Hull::from_solid(comp, body, &crate::voxel::place(&box_solid(a, b), c)).with_outer(&crate::voxel::place(&box_solid(lo * 4.0, hi * 4.0), c), margin));
            }
        }
    }
    for (body, cells) in bodies.iter().enumerate() {
        for r in records(cells) {
            // A cell's box: flush with its neighbours inside the record, `inset` in on its outside.
            let cell_box = |pos: [i32; 3], inset: f64| {
                let side = |k: usize, up: bool| if (up && pos[k] == r.hi[k]) || (!up && pos[k] == r.lo[k]) { 0.5 - inset } else { 0.5 };
                box_solid(v3(-side(0, false), -side(1, false), -side(2, false)), v3(side(0, true), side(1, true), side(2, true)))
            };
            let at = |pos: [i32; 3]| Comp { pos, rot: crate::vehicle::IDENTITY, ..comps[cells[r.cells[0]].comp as usize].clone() };
            if r.planes.is_empty() {
                let thin = (0..3).map(|k| r.hi[k] - r.lo[k] + 1).min().unwrap_or(1);
                let margin = box_margin(thin as f64 * crate::voxel::VOXEL_M / 2.0 - 0.002);
                for &i in &r.cells {
                    let c = &cells[i];
                    let core = cell_box(c.pos, OUT + margin / crate::voxel::VOXEL_M);
                    out.push(Hull::from_solid(c.comp, body, &crate::voxel::place(&core, &at(c.pos))).with_outer(&crate::voxel::place(&cell_box(c.pos, OUT), &at(c.pos)), margin));
                }
                continue;
            }
            // A hull: the record's core box cut by its planes (the 1:4 slopes not moved in).
            let planes = |pos: [i32; 3]| -> Vec<crate::shape::Plane> {
                (r.planes.iter())
                    .map(|pl| {
                        let n = fv(pl.n);
                        crate::shape::Plane { n, d: n.dot(fv(pl.pt) - v3(0.5, 0.5, 0.5) - fv(pos)) - if flush_cut(pl.id) { 0.0 } else { IN * n.len() } }
                    })
                    .collect()
            };
            let cut = |s: Solid, pos: [i32; 3]| planes(pos).iter().fold(s, |s, p| crate::shape::clip_solid(&s, p));
            let whole = cut(box_solid(fv(r.lo) - v3(0.5 - IN, 0.5 - IN, 0.5 - IN), fv(r.hi) + v3(0.5 - IN, 0.5 - IN, 0.5 - IN)), [0; 3]);
            if whole.len() < 4 {
                continue; // fewer than 4 points: the game adds no shape at all
            }
            for &i in &r.cells {
                let c = &cells[i];
                let solid = cut(cell_box(c.pos, IN), c.pos);
                if solid.len() >= 4 {
                    out.push(Hull::from_solid(c.comp, body, &crate::voxel::place(&solid, &at(c.pos))));
                }
            }
        }
    }
    out
}
