//! Contact- and loop-constrained sequence-frame settler.

use std::collections::HashMap;

use super::report::Report;
use crate::math::{v3, V3};
use crate::pose::{body_poses, Pose};

// --- Sequence frames: free joints held by loops and by contact.

/// Poses sequence frames as the game would: driven joints at their values, free ones moved so
/// loops stay joined and their parts stay out of the rest (a piston between its cylinder walls).
/// Goes in small steps from the last frame, so parts cannot jump through each other, and stops
/// where a loop can go no further or a moving part is as deep in another as the game lets it
/// sink (`SLOP`, the depth Check uses).
#[derive(Default)]
pub struct Settler {
    last: Vec<f64>,
    /// Hull pairs already in each other at the workbench pose: built that way, left alone.
    built: std::collections::HashSet<(usize, usize)>,
    /// Driven joints (`tree`) held short of the last frame: their mechanism can move no further.
    /// shortcut: one stop holds every driven joint, other mechanisms included; settle each
    /// mechanism on its own if sequences moving several at once need it.
    pub stuck: Vec<usize>,
    /// How far the last frame got before it stopped, 0..1 of the way from the frame before.
    pub stop: Option<f64>,
    /// The parts (components) that stopped it, the moving one first; none: a loop did.
    pub hit: Option<(u32, u32)>,
    /// Parts pass through each other: no contacts at all.
    pub ignore: bool,
}

impl Settler {
    /// Start again from the workbench pose (a new analysis, the sequence back at its start).
    pub fn reset(&mut self) {
        self.last.clear();
    }

    /// The last frame's joint settings (`tree`), if any since `reset`.
    pub fn pose(&self) -> Option<&[f64]> {
        (!self.last.is_empty()).then_some(&self.last[..])
    }

    pub fn frame(&mut self, r: &Report, target: &[f64]) -> Vec<f64> {
        let tree = &r.tree;
        (self.stop, self.hit) = (None, None);
        self.stuck.clear();
        // The bodies carried by the joints `own` picks.
        let carried = |own: &dyn Fn(usize) -> bool| {
            let mut m = vec![false; r.n_bodies];
            for (i, j) in tree.iter().enumerate() {
                if j.child < r.n_bodies {
                    m[j.child] = own(i) || m.get(j.parent).copied().unwrap_or(false);
                }
            }
            m
        };
        let free_moved = carried(&|i| tree[i].free);
        // Pairs of bodies joined to each other: a free joint lets those sink into each other.
        let joined: std::collections::HashSet<(usize, usize)> = r.links.iter().flat_map(|j| [(j.parent, j.child), (j.child, j.parent)]).collect();
        // Hull pairs near each other, one of them on a `moved` body.
        let pairs = |s: &[f64], moved: &[bool]| -> Vec<(usize, usize)> {
            let poses = body_poses(tree, r.n_bodies, &|i, _| s[i]);
            let at = |b: usize| poses.get(b).copied().unwrap_or(Pose::IDENTITY);
            const CELL: f64 = 0.5;
            let cell = |p: V3| [p.x, p.y, p.z].map(|v| (v / CELL).floor() as i32);
            let bounds: Vec<(V3, V3)> = r.hulls.iter().map(|h| h.moved(&at(h.body)).bounds()).collect();
            let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
            for (k, (lo, hi)) in bounds.iter().enumerate() {
                let (a, b) = (cell(*lo), cell(*hi));
                for x in a[0]..=b[0] {
                    for y in a[1]..=b[1] {
                        for z in a[2]..=b[2] {
                            grid.entry([x, y, z]).or_default().push(k);
                        }
                    }
                }
            }
            let mut out = std::collections::BTreeSet::new();
            for (i, h) in r.hulls.iter().enumerate().filter(|(_, h)| moved.get(h.body).copied().unwrap_or(false)) {
                let pad = v3(0.1, 0.1, 0.1);
                let (lo, hi) = (bounds[i].0 - pad, bounds[i].1 + pad);
                let (a, b) = (cell(lo), cell(hi));
                for x in a[0]..=b[0] {
                    for y in a[1]..=b[1] {
                        for z in a[2]..=b[2] {
                            for &k in grid.get(&[x, y, z]).map(Vec::as_slice).unwrap_or_default() {
                                let o = &r.hulls[k];
                                let near = (0..3).all(|c| bounds[k].0.get(c) <= hi.get(c) && bounds[k].1.get(c) >= lo.get(c));
                                if o.body != h.body && near && (!moved[o.body] || i < k) {
                                    out.insert((i, k));
                                }
                            }
                        }
                    }
                }
            }
            out.into_iter().collect()
        };
        let depth = |p: &[Pose], (i, k): (usize, usize)| {
            let (a, b) = (&r.hulls[i], &r.hulls[k]);
            a.moved(&p[a.body]).depth(&b.moved(&p[b.body]), 0.0)
        };
        if self.last.len() != tree.len() {
            self.last = r.settings.clone();
            let poses = body_poses(tree, r.n_bodies, &|i, _| r.settings[i]);
            self.built = pairs(&r.settings, &carried(&|_| true)).into_iter().filter(|&pk| depth(&poses, pk) > 0.0).collect();
        }
        // A joint without stops looping round (360° back to 0°): the same pose, so no turn back.
        for i in (0..tree.len()).filter(|&i| !tree[i].slide && tree[i].travel.1.is_infinite()) {
            let tau = 2.0 * std::f64::consts::PI;
            self.last[i] += tau * ((target[i] - self.last[i]) / tau).round();
        }
        if self.last[..] == target[..] {
            return self.last.clone();
        }
        let (built, ignore) = (&self.built, self.ignore);
        let mut hit = None;
        let (s, stop) = crate::pose::march(tree, &self.last, target, &mut |s| {
            let moved = carried(&|i| tree[i].free || (s[i] - r.settings[i]).abs() > 1e-12);
            let near: Vec<(usize, usize)> = if ignore { Vec::new() } else { pairs(s, &moved).into_iter().filter(|pk| !built.contains(pk)).collect() };
            // Free joints push their parts out of anything but the body they are joined to.
            let push: Vec<(usize, usize)> = (near.iter().copied())
                .filter(|&(i, k)| {
                    let (a, b) = (r.hulls[i].body, r.hulls[k].body);
                    (free_moved[a] || free_moved[b]) && !joined.contains(&(a, b))
                })
                .collect();
            let loops = r.links.iter().filter(|l| !tree.iter().any(|t| t.comp == l.comp)).flat_map(|l| [l.parent, l.child]);
            let free = crate::pose::free_above(tree, loops.chain(push.iter().flat_map(|&(i, k)| [r.hulls[i].body, r.hulls[k].body])));
            let e = crate::pose::settle(tree, &r.links, r.n_bodies, s, &free, &|p, out| out.extend(push.iter().map(|&pk| depth(p, pk).max(0.0))));
            if e > crate::pose::JAM {
                hit = None;
                return e;
            }
            let p = body_poses(tree, r.n_bodies, &|i, _| s[i]);
            let deep = |&&(i, k): &&(usize, usize)| r.hulls[i].moved(&p[r.hulls[i].body]).hits(&r.hulls[k].moved(&p[r.hulls[k].body]));
            match near.iter().find(deep) {
                Some(&(i, k)) => {
                    hit = Some((r.hulls[i].comp, r.hulls[k].comp));
                    f64::INFINITY
                }
                None => e,
            }
        });
        // The driven joints a stop holds short of the sequence.
        self.stuck = if stop.is_some() { (0..tree.len()).filter(|&i| !tree[i].free && (s[i] - target[i]).abs() > 1e-9).collect() } else { Vec::new() };
        (self.stop, self.hit) = (stop, hit);
        self.last = s;
        self.last.clone()
    }
}
