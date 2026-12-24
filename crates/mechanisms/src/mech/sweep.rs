//! Joint travel sweep and loop-rubbing contact search.

use std::collections::{HashMap, HashSet};

use super::hulls::{Hull, MARGIN, SLOP};
use crate::joints::JointLink;
use crate::math::{v3, V3};
use crate::pose::body_poses;

/// Two parts in contact: one on the moving sub-grids, one elsewhere.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Contact {
    pub moving: u32,
    pub other: u32,
}

/// How far a joint moves one way from its setting: to the setting `to` (as `body_poses` takes
/// it), where it first touches `hit`, or its end of travel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reach {
    pub to: f64,
    pub hit: Option<Contact>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// Contacts at the current setting (left out of the sweep: they stay in contact).
    pub now: Vec<Contact>,
    pub down: Reach,
    pub up: Reach,
    /// Turns without limit and touches nothing all the way round.
    pub all_round: bool,
}

/// Sweeps posing joint `j` (`tree`, `model::joint_links`) from its setting both ways with the
/// other joints held at theirs (`settings`), against the parts it does not carry.
pub fn sweep(tree: &[JointLink], j: usize, settings: &[f64], n_bodies: usize, hulls: &[Hull]) -> Sweep {
    sweep_in(tree, j, settings, n_bodies, hulls, tree[j].travel)
}

/// Like `sweep`, over an explicit travel range `travel` (e.g. intersected with coaxial mates).
pub(super) fn sweep_in(tree: &[JointLink], j: usize, settings: &[f64], n_bodies: usize, hulls: &[Hull], travel: (f64, f64)) -> Sweep {
    let joint = &tree[j];
    let mut moving = vec![false; n_bodies];
    moving[joint.child] = true;
    for l in tree {
        if moving[l.parent] {
            moving[l.child] = true;
        }
    }
    let at = |v: f64| body_poses(tree, n_bodies, &|i, _| if i == j { v } else { settings[i] });
    let cur = settings[j];
    let poses = at(cur);
    // The rest, posed, in a hash of 0.5 m cells.
    const CELL: f64 = 0.5;
    let cell = |p: V3| [p.x, p.y, p.z].map(|v| (v / CELL).floor() as i32);
    let rest: Vec<Hull> = hulls.iter().filter(|h| !moving[h.body]).map(|h| h.moved(&poses[h.body])).collect();
    let mut grid: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
    let pad = v3(MARGIN, MARGIN, MARGIN); // the cores' bounds, not the shapes'
    for (k, h) in rest.iter().enumerate() {
        let (lo, hi) = h.bounds();
        let (lo, hi) = (lo - pad, hi + pad);
        let (a, b) = (cell(lo), cell(hi));
        for x in a[0]..=b[0] {
            for y in a[1]..=b[1] {
                for z in a[2]..=b[2] {
                    grid.entry([x, y, z]).or_default().push(k as u32);
                }
            }
        }
    }
    let carried: Vec<&Hull> = hulls.iter().filter(|h| moving[h.body]).collect();
    let mut stamp = vec![usize::MAX; rest.len()];
    let mut pass = 0;
    let mut contacts = |v: f64, skip: &[Contact], first: bool| -> Vec<Contact> {
        let poses = at(v);
        let mut out = Vec::new();
        for h in &carried {
            let m = h.moved(&poses[h.body]);
            let (lo, hi) = m.bounds();
            let (lo, hi) = (lo - pad, hi + pad);
            let (a, b) = (cell(lo), cell(hi));
            pass += 1;
            for x in a[0]..=b[0] {
                for y in a[1]..=b[1] {
                    for z in a[2]..=b[2] {
                        for &k in grid.get(&[x, y, z]).map(Vec::as_slice).unwrap_or_default() {
                            if stamp[k as usize] == pass {
                                continue;
                            }
                            stamp[k as usize] = pass;
                            let c = Contact { moving: h.comp, other: rest[k as usize].comp };
                            if !skip.contains(&c) && !out.contains(&c) && m.hits(&rest[k as usize]) {
                                out.push(c);
                                if first {
                                    return out;
                                }
                            }
                        }
                    }
                }
            }
        }
        out
    };
    let now = contacts(cur, &[], false);
    // Steps that move no carried point more than 3 cm.
    let parent = poses[joint.parent];
    let (q, a) = (parent.apply(joint.point), parent.dir(joint.axis).norm());
    let reach = carried.iter().flat_map(|h| h.moved(&poses[h.body]).pts).map(|p| (p - q).reject(a).len()).fold(0.1f64, f64::max);
    let step = if joint.slide { 0.03 } else { 0.03 / reach };
    let all_round = !joint.slide && travel.1 - travel.0 >= 2.0 * std::f64::consts::PI - 1e-6;
    let mut go = |end: f64| -> Reach {
        let dir = (end - cur).signum();
        let mut prev = cur;
        while (end - prev) * dir > 1e-12 {
            let next = if (end - prev).abs() <= step { end } else { prev + dir * step };
            if let Some(&c) = contacts(next, &now, true).first() {
                // Narrow down the first contact.
                let (mut free, mut hit, mut what) = (prev, next, c);
                for _ in 0..12 {
                    let mid = 0.5 * (free + hit);
                    match contacts(mid, &now, true).first() {
                        Some(&c) => (hit, what) = (mid, c),
                        None => free = mid,
                    }
                }
                return Reach { to: free, hit: Some(what) };
            }
            prev = next;
        }
        Reach { to: end, hit: None }
    };
    let (lo, hi) = if all_round { (cur - std::f64::consts::PI, cur + std::f64::consts::PI) } else { (travel.0.min(cur), travel.1.max(cur)) };
    let (down, up) = (go(lo), go(hi));
    let all_round = all_round && down.hit.is_none() && up.hit.is_none();
    Sweep { now, down, up, all_round }
}

/// Two parts of a loop's sub-grids that sink into each other while the loop moves. Under the game's
/// 5 cm slack a contact never pushes, but the loop's joints stretch under load (about 1 cm seen),
/// and at 5 cm the contact fights the loop: phantom forces that shove the whole vehicle
/// (knowledge/vehicle-model.md "Contact slack", from the in-game contact log).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rub {
    /// The driving joint (`tree`), the part that sinks in, the part it sinks into (on the sub-grid
    /// nearer the fixed one), how deep at most (m) and the joint's setting there, and whether it
    /// reaches the 5 cm stop.
    pub joint: usize,
    pub part: u32,
    pub on: u32,
    pub depth: f64,
    pub at: f64,
    pub hit: bool,
}

/// Deeper than this inside a loop can reach the 5 cm stop under load.
/// shortcut: from one vehicle (4.7 cm by geometry reached 5 cm and pushed, 4.3 cm did not, 2 cm
/// fixed it); tune with more contact logs.
const RUB_WARN: f64 = 0.04;

/// Drives joint `t` of `tree` through its travel (`pose::reach`), the loops closed, and lists the
/// parts of the sub-grids `group` that sink `RUB_WARN` or more into each other (`Rub`), up to where
/// a part first goes 5 cm in (the game stops it there: a hit). Parts built 5 cm or more in each
/// other are left out. `fixed`: per body, it stays put.
pub fn loop_rubs(tree: &[JointLink], links: &[JointLink], n_bodies: usize, settings: &[f64], hulls: &[Hull], fixed: &[bool], t: usize, group: &[usize]) -> Vec<Rub> {
    // Only loops inside `group` follow, so unrelated loops elsewhere on the vehicle stay put.
    let loops: Vec<usize> = links
        .iter()
        .filter(|l| !tree.iter().any(|j| j.comp == l.comp) && group.contains(&l.parent) && group.contains(&l.child))
        .flat_map(|l| [l.parent, l.child])
        .collect();
    let free: Vec<usize> = crate::pose::above(tree, loops).into_iter().filter(|&i| i != t).collect();
    let mut follow = tree.to_vec();
    for &i in &free {
        follow[i].free = true;
    }
    let (lo, hi) = crate::pose::reach(tree, links, n_bodies, settings, t);
    let cur = settings[t];
    let (lo, hi) = (if lo.is_finite() { lo } else { cur - std::f64::consts::PI }, if hi.is_finite() { hi } else { cur + std::f64::consts::PI });
    let still = |b: usize| fixed.get(b).copied().unwrap_or(false);
    const CELL: f64 = 0.5;
    let cell = |v: V3| [v.x, v.y, v.z].map(|x| (x / CELL).floor() as i32);
    let cells = |h: &Hull| {
        let (a, b) = h.bounds();
        let (a, b) = (cell(a - v3(MARGIN, MARGIN, MARGIN)), cell(b + v3(MARGIN, MARGIN, MARGIN)));
        (a[0]..=b[0]).flat_map(move |x| (a[1]..=b[1]).flat_map(move |y| (a[2]..=b[2]).map(move |z| [x, y, z])))
    };
    // The fixed sub-grids' parts in a grid once; the moving ones each step.
    let poses0 = body_poses(tree, n_bodies, &|i, _| settings[i]);
    let fixed_hulls: Vec<Hull> = hulls.iter().filter(|h| group.contains(&h.body) && still(h.body)).map(|h| h.moved(&poses0[h.body])).collect();
    let mut fixed_grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for (k, h) in fixed_hulls.iter().enumerate() {
        for c in cells(h) {
            fixed_grid.entry(c).or_default().push(k);
        }
    }
    let moving: Vec<&Hull> = hulls.iter().filter(|h| group.contains(&h.body) && !still(h.body)).collect();
    let mut level = vec![0usize; n_bodies];
    for l in tree {
        level[l.child] = level[l.parent] + 1;
    }
    // Each step's touching pairs of parts (the one that rubs, the one rubbed on) and how deep.
    let touching = |s: &[f64]| -> HashMap<(u32, u32), f64> {
        let p = body_poses(tree, n_bodies, &|i, _| s[i]);
        let moved: Vec<Hull> = moving.iter().map(|h| h.moved(&p[h.body])).collect();
        let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
        let mut near: HashSet<(bool, usize, usize)> = HashSet::new();
        for (k, h) in moved.iter().enumerate() {
            for c in cells(h) {
                near.extend(fixed_grid.get(&c).into_iter().flatten().map(|&o| (true, o, k)));
                let here = grid.entry(c).or_default();
                near.extend(here.iter().filter(|&&o| moved[o].body != h.body).map(|&o| (false, o, k)));
                here.push(k);
            }
        }
        let mut out: HashMap<(u32, u32), f64> = HashMap::new();
        for (on_fixed, o, k) in near {
            let other = if on_fixed { &fixed_hulls[o] } else { &moved[o] };
            let m = &moved[k];
            let pair = if on_fixed || (level[other.body], other.comp) < (level[m.body], m.comp) { (m.comp, other.comp) } else { (other.comp, m.comp) };
            let d = m.depth(other, 0.0);
            if d > 0.0 {
                let e = out.entry(pair).or_insert(d);
                *e = e.max(d);
            }
        }
        out
    };
    let start = touching(settings);
    let built: HashSet<(u32, u32)> = start.iter().filter(|(_, d)| **d >= SLOP).map(|(pk, _)| *pk).collect();
    // Per pair of parts: deepest, where, and whether it stops the joint.
    let mut seen: HashMap<(u32, u32), (f64, f64, bool)> = HashMap::new();
    let mut note = |pairs: &HashMap<(u32, u32), f64>, at: f64| {
        for (&pk, &d) in pairs.iter().filter(|(pk, _)| !built.contains(pk)) {
            let e = seen.entry(pk).or_insert((0.0, at, false));
            if d > e.0 {
                *e = (d, at, d >= SLOP);
            }
        }
    };
    note(&start, cur);
    for end in [lo, hi] {
        let step = if tree[t].slide { 0.01 } else { 0.02 };
        let n = ((end - cur).abs() / step).ceil().clamp(1.0, 100.0) as usize;
        let mut s = settings.to_vec();
        for k in 1..=n {
            s[t] = cur + (end - cur) * k as f64 / n as f64;
            if crate::pose::settle(&follow, links, n_bodies, &mut s, &free, &|_, _| {}) > crate::pose::JAM {
                break;
            }
            let pairs = touching(&s);
            note(&pairs, s[t]);
            if pairs.iter().any(|(pk, d)| *d >= SLOP && !built.contains(pk)) {
                break; // a real hit: the game stops the joint here
            }
        }
    }
    (seen.into_iter())
        .filter(|(_, (d, _, _))| *d >= RUB_WARN)
        .map(|((part, on), (depth, at, hit))| Rub { joint: t, part, on, depth: depth.min(SLOP), at, hit })
        .collect()
}
