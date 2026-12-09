//! Wing auto-detection, wing grouping, control role helpers, and wing palette hues.

use std::collections::HashSet;

use super::{Designations, Model};
use crate::defs::Library;
use crate::math::V3;
use crate::physics::body::aero_pos;
use crate::physics::wing::{Panel, Role};
use crate::vehicle::Comp;
use crate::voxel::{Grid, EMPTY, INTERIOR};

/// Panels on different bodies join only through a control surface or a shared wing number, so a
/// static sub-grid (a wingtip built as its own grid) is a wing of its own, while ailerons and
/// flaps stay with their wing.
pub(super) fn wing_groups(grid: &Grid, panel_of: &[usize], n: usize, joins: &dyn Fn(usize, usize) -> bool) -> Vec<usize> {
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for (c, &a) in panel_of.iter().enumerate() {
        if a == usize::MAX {
            continue;
        }
        let at = grid.cell(c);
        for d in [[1, 0, 0], [0, 1, 0], [0, 0, 1]] {
            let Some(b) = grid.index([at[0] + d[0], at[1] + d[1], at[2] + d[2]]).map(|j| panel_of[j]) else {
                continue;
            };
            if b != usize::MAX && joins(a, b) {
                let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
                parent[ra] = rb;
            }
        }
    }
    (0..n).map(|i| root(&mut parent, i)).collect()
}


/// Bodies whose control role sits on one of their blocks (not on a vanilla control surface)
/// while none of their blocks is marked as wing.
/// What the role helpers need of a part definition: (a control surface, lifts as its own plates
/// once marked). A closure, so the workbench can answer from a cache without the library lock
/// (a model build holds it for tens of milliseconds).
pub type PartKind<'a> = dyn FnMut(&str) -> (bool, bool) + 'a;

pub fn part_kind(lib: &mut Library, def: &str) -> (bool, bool) {
    lib.get(def).map_or((false, false), |d| {
        let plates = !d.plates.is_empty() && !d.block && ![crate::defs::TYPE_RUDDER, crate::defs::TYPE_MULTIBODY].contains(&d.type_);
        (d.is_control_surface(), plates)
    })
}

pub(super) fn bare_role_bodies(comps: &[Comp], des: &Designations, kind: &mut PartKind) -> HashSet<u32> {
    let marked: HashSet<u32> = comps.iter().filter(|c| des.wings.contains(&c.pos)).map(|c| c.body).collect();
    comps
        .iter()
        .filter(|c| des.roles.get(&c.pos).is_some_and(|r| *r != Role::None) && !marked.contains(&c.body))
        .filter(|c| !kind(&c.def).0)
        .map(|c| c.body)
        .collect()
}

/// Blocks a control role makes lift with no wing marks: those of a body whose role sits on one
/// of its blocks while none of them is marked (`bare_role_bodies`), but its control surfaces and
/// parts that lift as their own plates once marked. Vehicles from before the Wing tool gave a
/// whole sub-grid a role this way. `Model::build` counts them as wing blocks; the workbench marks
/// them on load (so they can be selected and erased), and `drop_bare_roles` after each edit.
pub fn bare_role_blocks(comps: &[Comp], des: &Designations, kind: &mut PartKind) -> Vec<[i32; 3]> {
    let bodies = bare_role_bodies(comps, des, kind);
    comps.iter().filter(|c| bodies.contains(&c.body) && kind(&c.def) == (false, false)).map(|c| c.pos).collect()
}

/// An edit left a body with a role but no wing blocks (the Eraser took the last): its role goes
/// too, or `bare_role_blocks` would make the whole body lift again.
pub fn drop_bare_roles(comps: &[Comp], des: &mut Designations, kind: &mut PartKind) {
    let bodies = bare_role_bodies(comps, des, kind);
    for c in comps.iter().filter(|c| bodies.contains(&c.body)) {
        if !kind(&c.def).0 {
            des.roles.remove(&c.pos);
        }
    }
}

/// Colours for the plain wings (`separate` 0) and the numbered ones: palettes of this many.
/// Few, because no wing colour may be one the role view uses (overlay `MADE` / `PLAIN`).
pub const PLAIN_HUES: usize = 4;
pub const NUMBERED_HUES: usize = 5;

/// Per panel, its wing's colour index: greedy in wing order, so that two wings of the same kind
/// (plain or numbered) whose cells come within one cell of each other differ. A numbered wing
/// starts at its number's colour, a plain one at the first; each takes the next one free.
pub fn wing_hues(grid: &Grid, panels: &[Panel], panel_of: &[usize], wing_of: &[usize], separate: &[u32]) -> Vec<usize> {
    let wings = wing_of.iter().copied().max().map_or(0, |w| w + 1);
    let mut near: Vec<std::collections::BTreeSet<usize>> = vec![Default::default(); wings];
    for (p, panel) in panels.iter().enumerate() {
        for &c in &panel.cells {
            let at = grid.cell(c);
            for d in 0..27 {
                let o = [d % 3, d / 3 % 3, d / 9].map(|k| k as i32 - 1);
                let Some(q) = grid.index([at[0] + o[0], at[1] + o[1], at[2] + o[2]]).and_then(|j| panel_of.get(j)).copied().filter(|&q| q < wing_of.len()) else { continue };
                if wing_of[q] != wing_of[p] && (separate[q] == 0) == (separate[p] == 0) {
                    near[wing_of[p]].insert(wing_of[q]);
                    near[wing_of[q]].insert(wing_of[p]);
                }
            }
        }
    }
    // Each wing's kind and first wing number, in wing order.
    let mut kind: Vec<Option<u32>> = vec![None; wings];
    for (p, &w) in wing_of.iter().enumerate() {
        kind[w].get_or_insert(separate[p]);
    }
    let mut hue: Vec<Option<usize>> = vec![None; wings];
    for w in 0..wings {
        let Some(n) = kind[w] else { continue };
        let (len, start) = if n == 0 { (PLAIN_HUES, 0) } else { (NUMBERED_HUES, (n as usize - 1) % NUMBERED_HUES) };
        let taken: Vec<usize> = near[w].iter().filter_map(|&v| hue[v]).collect();
        hue[w] = Some((0..len).map(|k| (start + k) % len).find(|h| !taken.contains(h)).unwrap_or(start));
    }
    wing_of.iter().map(|&w| hue[w].unwrap_or(0)).collect()
}


impl Model {
    /// Guess what nobody marked yet (the Detect button): wing blocks, and the roles of vanilla
    /// control surfaces without one. Existing marks stay.
    ///
    /// Wing blocks: slabs at most 4 cells thick standing in open air (`voxel::slab_cells`'s
    /// rule), of at least half a square metre, at least twice as wide as thick both ways (so no
    /// thin tail boom), and with nothing of the vehicle above and below most of them (so no
    /// wall or floor of a hollow hull, which faces the opposite wall).
    /// Roles: a surface standing upright is a rudder; a flat one on the widest wing is an aileron
    /// on its outer half and a flap on its inner half; any other flat one is an elevator. With no
    /// elevator found, the flaps are elevons.
    pub fn detect(&self, des: &Designations, lib: &mut Library) -> Designations {
        let g = &self.grid;
        let n = g.owner.len();
        let is_cs: Vec<bool> = self.comps.iter().map(|c| lib.get(&c.def).is_some_and(|d| d.is_control_surface())).collect();
        let solid = |i: usize| g.owner[i] != EMPTY && g.owner[i] != INTERIOR;
        let plain = |i: usize| solid(i) && !is_cs[g.owner[i] as usize];
        let body = |i: usize| self.comps[g.owner[i] as usize].body;
        let step = |i: usize, axis: usize, s: i32| {
            let mut c = g.cell(i);
            c[axis] += s;
            g.index(c)
        };
        let mut out = des.clone();
        for axis in 0..3 {
            let mut seen = vec![false; n];
            for start in 0..n {
                if seen[start] || !plain(start) {
                    continue;
                }
                let b = body(start);
                let member = |i: usize| plain(i) && body(i) == b;
                let (mut cells, mut cols, mut clear) = (Vec::new(), 0usize, 0usize);
                let mut queue = std::collections::VecDeque::from([start]);
                while let Some(i) = queue.pop_front() {
                    if seen[i] || !member(i) {
                        continue;
                    }
                    let mut col = vec![i];
                    let mut ends = [None; 2];
                    for (k, s) in [1, -1].into_iter().enumerate() {
                        let mut j = step(i, axis, s);
                        while let Some(x) = j.filter(|&x| member(x)) {
                            col.push(x);
                            j = step(x, axis, s);
                        }
                        ends[k] = j;
                    }
                    col.iter().for_each(|&c| seen[c] = true);
                    if col.len() > 4 || ends.iter().any(|e| e.is_some_and(|j| g.owner[j] == INTERIOR)) {
                        continue;
                    }
                    // Nothing of the vehicle further out along the axis, either way.
                    let open = |k: usize, s: i32| {
                        let mut j = ends[k];
                        while let Some(x) = j {
                            if g.owner[x] != EMPTY {
                                return false;
                            }
                            j = step(x, axis, s);
                        }
                        true
                    };
                    cols += 1;
                    clear += (open(0, 1) && open(1, -1)) as usize;
                    for &c in &col {
                        cells.push((c, col.len() as i32));
                        let at = g.cell(c);
                        for d in crate::voxel::DIRS.iter().filter(|d| d[axis] == 0) {
                            if let Some(j) = g.index([at[0] + d[0], at[1] + d[1], at[2] + d[2]]) {
                                if !seen[j] {
                                    queue.push_back(j);
                                }
                            }
                        }
                    }
                }
                if cols < 8 || clear * 2 < cols {
                    continue;
                }
                // Each cell: the slab runs at least twice its thickness through it, both ways.
                let inside: HashSet<usize> = cells.iter().map(|c| c.0).collect();
                let run = |c: usize, a: usize| {
                    let reach = |s: i32| std::iter::successors(step(c, a, s), |&j| step(j, a, s)).take_while(|j| inside.contains(j)).count() as i32;
                    1 + reach(1) + reach(-1)
                };
                let wide = cells.iter().filter(|&&(c, thick)| (0..3).filter(|&a| a != axis).all(|a| run(c, a) >= 2 * thick));
                out.wings.extend(wide.map(|&(c, _)| self.comps[g.owner[c] as usize].pos));
            }
        }
        // Whole wings of the marked blocks: the width they span (body y), lying flat, and the
        // length and height they span (body x and z).
        let wing = |i: usize| plain(i) && out.wings.contains(&self.comps[g.owner[i] as usize].pos);
        let mut group_of = vec![usize::MAX; n];
        let mut groups: Vec<((f64, f64), bool, (f64, f64), (f64, f64))> = Vec::new();
        for start in 0..n {
            if group_of[start] != usize::MAX || !wing(start) {
                continue;
            }
            let (mut x, mut y, mut z) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
            let mut queue = vec![start];
            group_of[start] = groups.len();
            while let Some(i) = queue.pop() {
                let p = aero_pos(g.cell(i));
                (x, y, z) = ((x.0.min(p.x), x.1.max(p.x)), (y.0.min(p.y), y.1.max(p.y)), (z.0.min(p.z), z.1.max(p.z)));
                let at = g.cell(i);
                for d in crate::voxel::DIRS {
                    if let Some(j) = g.index([at[0] + d[0], at[1] + d[1], at[2] + d[2]]).filter(|&j| group_of[j] == usize::MAX && wing(j)) {
                        group_of[j] = groups.len();
                        queue.push(j);
                    }
                }
            }
            groups.push((y, z.1 - z.0 < 0.5 * (y.1 - y.0), x, z));
        }
        // The flat wings' middle and half width; the widest reach at least 80% of it.
        let (y0, y1) = groups.iter().filter(|w| w.1).fold((f64::MAX, f64::MIN), |a, w| (a.0.min(w.0 .0), a.1.max(w.0 .1)));
        let (mid, span) = if y1 > y0 { (0.5 * (y0 + y1), 0.5 * (y1 - y0)) } else { (self.com.y, 0.0) };
        let reach = |y: (f64, f64)| (y.0 - mid).abs().max((y.1 - mid).abs());
        // On the widest wings (a left and a right half are two): beside or just behind one. Not
        // by touching cells: a surface's hinge leaves a gap to the wing.
        let on_main = |c: V3| {
            let within = |v: f64, r: (f64, f64), pad: f64| v >= r.0 - pad && v <= r.1 + pad;
            groups.iter().any(|w| w.1 && reach(w.0) >= 0.8 * span && within(c.x, w.2, 0.75) && within(c.z, w.3, 0.5))
        };
        let mut guessed: Vec<([i32; 3], Role)> = Vec::new();
        for p in &self.panels {
            let Some(&o) = p.cells.first().map(|&c| &g.owner[c]).filter(|&&o| (o as usize) < is_cs.len() && is_cs[o as usize]) else {
                continue;
            };
            let pos = self.comps[o as usize].pos;
            if des.roles.contains_key(&pos) {
                continue;
            }
            let role = if p.n.y.abs() > 0.7 {
                Role::Yaw
            } else if !on_main(p.centroid) {
                Role::Pitch
            } else if (p.centroid.y - mid).abs() > 0.5 * span {
                Role::Roll
            } else {
                Role::Flap
            };
            guessed.push((pos, role));
        }
        let pitch = des.roles.values().chain(guessed.iter().map(|g| &g.1)).any(|r| *r == Role::Pitch);
        for (pos, role) in guessed {
            out.roles.insert(pos, if role == Role::Flap && !pitch { Role::Pitch } else { role });
        }
        out
    }
}
