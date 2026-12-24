//! Workbench mechanism report, status, paint colors, and text descriptions.

use super::hulls::{hulls, Hull};
use super::mobility::{fixed_bodies, loop_mates, mechanisms, mobility_near, Mobility};
use super::sweep::{loop_rubs, sweep_in, Contact, Rub, Sweep};
use crate::defs::Library;
use crate::joints::JointLink;
use crate::math::{v3, V3};
use crate::pose::{body_poses, Pose};
use crate::vehicle::Comp;

// --- Report: what the Mechanisms mode shows for one state of the vehicle.

pub struct Report {
    /// Posing joints (`model::joint_links`) and every joint (`model::all_joint_links`).
    pub tree: Vec<JointLink>,
    pub all: Vec<JointLink>,
    /// `all` and the welds holding a group's other fixed bodies (`joints::welds`): what the
    /// solver closes. Per body: it stays put (`fixed_bodies`).
    pub links: Vec<JointLink>,
    pub fixed: Vec<bool>,
    pub n_bodies: usize,
    /// Each posing joint's workbench setting, where its loops let it get to it (`settings`), and
    /// the bodies posed by them.
    pub wanted: Vec<f64>,
    pub settings: Vec<f64>,
    pub poses: Vec<Pose>,
    /// Per joint of `all`, at the workbench pose.
    pub mobility: Vec<Mobility>,
    /// Each body's mechanism (`mechanisms`), and each mechanism's degrees of freedom.
    pub mech_of: Vec<usize>,
    pub dof: Vec<usize>,
    pub hulls: Vec<Hull>,
    /// Per posing joint, once checked: None for a joint that is locked or in a loop.
    pub sweeps: Option<Vec<Option<Sweep>>>,
    /// Once checked: parts that rub while a loop's driving joint moves.
    pub rubs: Vec<Rub>,
}

/// How a joint's result reads at a glance (the tooltip title and the paint).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Free,
    /// Touches something now, or stops before its end of travel.
    Hits,
    /// Rubs inside a loop as the loop moves (`Rub`): parts only, not joints.
    Rubs,
    Locked,
}

impl Report {
    pub fn new(comps: &[Comp], lib: &mut Library, des: &crate::marks::Designations, check: bool) -> Report {
        let all = crate::joints::all_joint_links(comps, lib);
        // The sub-grids the user fixed (a part of each marked), lowest first.
        let mut chosen: Vec<usize> = comps.iter().filter(|c| des.fixed.contains(&c.pos)).map(|c| c.body as usize).collect();
        chosen.sort_unstable();
        chosen.dedup();
        let tree = crate::joints::tree_links(all.clone(), comps, &chosen);
        let links: Vec<JointLink> = all.iter().cloned().chain(crate::joints::welds(&tree, &chosen)).collect();
        let n_bodies = crate::pose::body_count(comps);
        let fixed = fixed_bodies(&tree, &links, n_bodies);
        let wanted = crate::pose::joint_settings(&tree, comps, &des.joint_angles, &des.joint_offsets);
        let (settings, _) = crate::pose::workbench_settings(&tree, &links, n_bodies, &wanted);
        let poses = body_poses(&tree, n_bodies, &|i, _| settings[i]);
        let (mut mobility, dof) = mobility_near(&tree, &links, n_bodies, &settings);
        mobility.truncate(all.len());
        let mech_of = mechanisms(&tree, &links, n_bodies);
        let hulls = hulls(comps, lib);
        let mut r = Report { tree, all, links, fixed, n_bodies, wanted, settings, poses, mobility, mech_of, dof, hulls, sweeps: None, rubs: Vec::new() };
        if check {
            r.run_check();
        }
        r
    }

    pub(super) fn run_check(&mut self) {
        self.rubs = (0..self.tree.len())
            .filter_map(|t| Some((t, self.loop_group(t)?)))
            .flat_map(|(t, g)| loop_rubs(&self.tree, &self.links, self.n_bodies, &self.settings, &self.hulls, &self.fixed, t, &g))
            .collect();
        self.sweeps = Some(
            (0..self.tree.len())
                .map(|t| {
                    self.sweepable(t).then(|| {
                        let travel = self.sweep_travel(t);
                        sweep_in(&self.tree, t, &self.settings, self.n_bodies, &self.hulls, travel)
                    })
                })
                .collect(),
        );
    }

    /// `all` index of posing joint `t`.
    fn joint_of(&self, t: usize) -> Option<usize> {
        self.all.iter().position(|j| j.comp == self.tree[t].comp)
    }

    /// The sub-grids of the loop driven posing joint `t` moves, if it is driven, free and on one.
    fn loop_group(&self, t: usize) -> Option<Vec<usize>> {
        let a = self.joint_of(t).filter(|&a| !self.tree[t].free && self.mobility[a] == Mobility::Free)?;
        let mates = loop_mates(&self.links, a);
        let mut g: Vec<usize> = mates.iter().chain([&a]).flat_map(|&i| [self.links[i].parent, self.links[i].child]).collect();
        g.sort_unstable();
        g.dedup();
        // shortcut: loops of two sub-grids (two pivots in line on one control surface) are left out as
        // harmless; check that if phantom forces show up on one.
        (g.len() > 2).then_some(g)
    }

    /// True when `a`'s biconnected loop (if any) only joins its own two bodies (e.g. coaxial
    /// dual pivots on one sub-grid), so sweeping its tree joint moves it without pulling any
    /// multi-body linkage apart.
    fn two_body_only(&self, a: usize) -> bool {
        let (p, c) = (self.all[a].parent, self.all[a].child);
        loop_mates(&self.links, a)
            .into_iter()
            .all(|m| (self.links[m].parent == p && self.links[m].child == c) || (self.links[m].parent == c && self.links[m].child == p))
    }

    /// Free and not in a multi-body loop (two-body coaxial pairs sweep as one hinge).
    fn sweepable(&self, t: usize) -> bool {
        self.joint_of(t).is_some_and(|a| self.mobility[a] == Mobility::Free && self.two_body_only(a))
    }

    /// Travel range for sweeping `t`, narrowed by any parallel coaxial mates.
    fn sweep_travel(&self, t: usize) -> (f64, f64) {
        if self.joint_of(t).is_some_and(|a| !loop_mates(&self.links, a).is_empty()) {
            crate::pose::reach(&self.tree, &self.links, self.n_bodies, &self.settings, t)
        } else {
            self.tree[t].travel
        }
    }

    /// Posing joint in `tree` representing `all[a]`: itself, or its parallel coaxial mate when
    /// `all[a]` is a closing joint of a two-body pair.
    fn tree_of(&self, a: usize) -> Option<usize> {
        if let Some(t) = self.tree.iter().position(|l| l.comp == self.all[a].comp) {
            return Some(t);
        }
        if self.mobility[a] == Mobility::Free && self.two_body_only(a) {
            let (p, c) = (self.all[a].parent, self.all[a].child);
            return self.tree.iter().position(|l| (l.parent == p && l.child == c) || (l.parent == c && l.child == p));
        }
        None
    }

    /// Sign converting `tree[t]`'s internal setting to `all[a]`'s user input value.
    fn input_sign(&self, t: usize, a: usize) -> f64 {
        let (lt, la) = (&self.tree[t], &self.all[a]);
        if lt.comp == la.comp {
            return lt.sign;
        }
        let rel = if la.parent == lt.parent && la.child == lt.child { 1.0 } else { -1.0 };
        let axis_dir = if la.axis.dot(lt.axis) < 0.0 { -1.0 } else { 1.0 };
        la.sign * rel * axis_dir
    }

    /// Posing joint `t` is held short of its workbench setting by its loop.
    fn short(&self, t: usize) -> bool {
        (self.settings[t] - self.wanted[t]).abs() > 1e-6
    }

    pub fn status(&self, a: usize) -> Status {
        match &self.mobility[a] {
            Mobility::Locked { .. } => Status::Locked,
            Mobility::Fixed => Status::Free,
            Mobility::Free => {
                let t = self.tree_of(a);
                if t.is_some_and(|t| self.short(t) || self.rubs.iter().any(|r| r.joint == t && r.hit)) {
                    return Status::Hits;
                }
                let s = t.and_then(|t| self.sweeps.as_ref()?.get(t)?.as_ref());
                if s.is_some_and(|s| !s.now.is_empty() || s.down.hit.is_some() || s.up.hit.is_some()) {
                    Status::Hits
                } else {
                    Status::Free
                }
            }
        }
    }

    /// The vehicle's box as built, aero frame (zero without collision pieces).
    pub fn extent(&self) -> (V3, V3) {
        let all = self.hulls.iter().map(Hull::bounds);
        let lo = all.clone().map(|b| b.0).reduce(|a, p| v3(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z))).unwrap_or(V3::ZERO);
        let hi = all.map(|b| b.1).reduce(|a, p| v3(a.x.max(p.x), a.y.max(p.y), a.z.max(p.z))).unwrap_or(V3::ZERO);
        (lo, hi)
    }

    /// Where part `c` shows: the middle of its collision pieces, posed.
    pub fn anchor(&self, c: usize) -> Option<V3> {
        let hs: Vec<&Hull> = self.hulls.iter().filter(|h| h.comp as usize == c).collect();
        let pts: Vec<V3> = hs.iter().flat_map(|h| h.pts.iter().copied()).collect();
        let mid = pts.iter().fold(V3::ZERO, |a, p| a + *p) * (1.0 / pts.len().max(1) as f64);
        Some(self.poses.get(hs.first()?.body).map_or(mid, |t| t.apply(mid)))
    }

    /// Where joint `j` shows: its part, or its other half when the part has no collision pieces
    /// (a micro pivot's base).
    pub fn joint_anchor(&self, j: &JointLink) -> Option<V3> {
        self.anchor(j.comp).or_else(|| self.anchor(j.half))
    }

    /// The joint a part belongs to: one of its halves, or a part its sub-grid carries.
    pub fn joint_at(&self, comps: &[Comp], c: usize) -> Option<usize> {
        let body = comps.get(c)?.body as usize;
        self.all.iter().position(|j| j.comp == c || j.half == c).or_else(|| {
            let t = self.tree.iter().position(|l| l.child == body)?;
            self.joint_of(t)
        })
    }

    /// Parts to paint: in contact or stopping a joint (`Hits`), or the halves of a locked joint.
    pub fn paint(&self) -> Vec<(u32, Status)> {
        let mut out = Vec::new();
        for (a, j) in self.all.iter().enumerate() {
            if matches!(self.mobility[a], Mobility::Locked { .. }) {
                out.extend([(j.comp as u32, Status::Locked), (j.half as u32, Status::Locked)]);
            }
        }
        out.extend(self.rubs.iter().flat_map(|r| {
            let s = if r.hit { Status::Hits } else { Status::Rubs };
            [(r.part, s), (r.on, s)]
        }));
        for s in self.sweeps.iter().flatten().flatten() {
            for c in s.now.iter().chain(s.down.hit.iter()).chain(s.up.hit.iter()) {
                out.extend([(c.moving, Status::Hits), (c.other, Status::Hits)]);
            }
        }
        out
    }

    /// Tooltip title and text for part `c`: its joint's result, or what it touches.
    pub fn describe(&self, comps: &[Comp], name: &dyn Fn(usize) -> String, c: usize) -> Option<(String, String, Status)> {
        let Some(a) = self.joint_at(comps, c) else {
            // A part on no sub-grid: what touches it.
            let touching: Vec<&Contact> = self.sweeps.iter().flatten().flatten().flat_map(|s| s.now.iter()).filter(|k| k.other as usize == c).collect();
            let k = touching.first()?;
            return Some((name(c), format!("Touches {}", name(k.moving as usize)), Status::Hits));
        };
        let j = &self.all[a];
        let title = name(j.comp);
        let text = match &self.mobility[a] {
            Mobility::Fixed => "Fixed".to_string(),
            Mobility::Locked { .. } => "Locked".to_string(),
            Mobility::Free => match self.tree_of(a) {
                Some(t) if self.short(t) => {
                    let l = &self.tree[t];
                    let v = self.input_sign(t, a) * self.settings[t];
                    format!("Stops at {}", if l.slide { format!("{v:+.2} m") } else { format!("{:+.0}°", v.to_degrees()) })
                }
                Some(t) if self.rubs.iter().any(|r| r.joint == t && r.hit) => {
                    let l = &self.tree[t];
                    let sign = self.input_sign(t, a);
                    let fmt = |v: f64| if l.slide { format!("{:+.2} m", sign * v) } else { format!("{:+.0}°", (sign * v).to_degrees()) };
                    let mut hits: Vec<&Rub> = self.rubs.iter().filter(|r| r.joint == t && r.hit).collect();
                    hits.sort_by(|x, y| (sign * x.at).total_cmp(&(sign * y.at)));
                    let mut lines: Vec<String> = hits.iter().map(|r| format!("Hits {} at {}", name(r.on as usize), fmt(r.at))).collect();
                    if lines.len() > 4 {
                        let more = lines.len() - 3;
                        lines.truncate(3);
                        lines.push(format!("and {more} more parts"));
                    }
                    lines.push("May cause phantom forces".into());
                    lines.join("\n")
                }
                Some(t) => match self.sweeps.as_ref().and_then(|s| s.get(t)?.as_ref()) {
                    Some(s) => self.sweep_text(t, a, s, name),
                    None => "Free".to_string(),
                },
                None => "Free".to_string(),
            },
        };
        Some((title, text, self.status(a)))
    }

    /// One note per part sunk into: the part, the parts that sink into it, the text (one line per
    /// part, deepest first, then what it does) and the status (a hit or a rub).
    pub fn rub_notes(&self) -> Vec<(u32, Vec<u32>, String, Status)> {
        // Hits show on their joint's label (`describe`).
        let mut on: Vec<u32> = self.rubs.iter().filter(|r| !r.hit).map(|r| r.on).collect();
        on.sort_unstable();
        on.dedup();
        (on.into_iter())
            .map(|c| {
                let mut rubs: Vec<&Rub> = self.rubs.iter().filter(|r| r.on == c && !r.hit).collect();
                rubs.sort_by(|x, y| y.depth.total_cmp(&x.depth));
                let parts = [c].into_iter().chain(rubs.iter().map(|r| r.part)).collect();
                (c, parts, "Rubbing: may cause phantom forces".into(), Status::Rubs)
            })
            .collect()
    }

    fn sweep_text(&self, t: usize, a: usize, s: &Sweep, name: &dyn Fn(usize) -> String) -> String {
        let j = &self.tree[t];
        let sign = self.input_sign(t, a);
        let fmt = |v: f64| if j.slide { format!("{:+.2} m", sign * v) } else { format!("{:+.0}°", (sign * v).to_degrees()) };
        let mut stops: Vec<(f64, Contact)> = [s.down, s.up].iter().filter_map(|r| Some((r.to, r.hit?))).collect();
        stops.sort_by(|x, y| (sign * x.0).total_cmp(&(sign * y.0)));
        let mut lines: Vec<String> = stops.iter().map(|(at, c)| format!("Hits {} at {}", name(c.other as usize), fmt(*at))).collect();
        lines.extend(s.now.first().map(|c| format!("Touches {}", name(c.other as usize))));
        if lines.is_empty() {
            lines.push("Free".to_string());
        }
        lines.join("\n")
    }
}
