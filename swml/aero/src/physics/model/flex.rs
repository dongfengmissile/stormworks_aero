//! Wing-flex structural topology discovery, live stepping, and visual/preview deformation on `Model`.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use super::{atmosphere, grid_to_aero, Designations, JointLink, LiveBody, Model};
use crate::defs::Library;
use crate::math::{v3, V3};
use crate::physics::body::aero_pos;
use crate::physics::flex::{cantilever_dphi, deform_aero_point, FlexInput, FlexPanelLoad, WingFlexSpec, WingFlexState};
use crate::physics::wing::{Panel, Role, AEROFOILS};
use crate::vehicle::Comp;
use crate::voxel::{Grid, VOXEL_M};

/// Attachment of a child sub-grid to a flexing parent wing panel (for seamless visual riding).
#[derive(Clone, Debug)]
pub struct FlexRide {
    pub child_body: usize,
    pub parent_body: usize,
    pub parent_panel: usize,
    pub anchor_aero: V3,
}

/// A control surface (flap, aileron, slat) whose vertices deform directly along its parent wing's
/// cantilever bending & twist curve (works whether on the main body or a deflected sub-grid).
#[derive(Clone, Debug)]
pub struct FlexFollower {
    pub child_body: usize,
    pub child_panel: usize,
    pub parent_body: usize,
    pub parent_panel: usize,
    /// True for outboard wingtip sub-grids so all vertices on that sub-grid (lights, rails, tips)
    /// follow the parent's continuous Euler-Bernoulli cantilever curve seamlessly.
    pub whole_body: bool,
}

pub(super) struct FlexBuild {
    pub specs: Vec<WingFlexSpec>,
    pub bb: Vec<([f32; 3], [f32; 3])>,
    pub voxels: Vec<Arc<HashSet<[i32; 3]>>>,
    pub rides: Vec<FlexRide>,
    pub followers: Vec<FlexFollower>,
    pub body_dry: Vec<(f64, V3)>,
}

/// Discover flexing wing specs, continuous followers (wingtips, strips, control surfaces),
/// and rigid riders (pylons, pods, landing gear) from the analysed vehicle geometry.
#[allow(clippy::too_many_arguments)]
pub(super) fn build_flex(
    comps: &[Comp],
    grid: &Grid,
    lib: &mut Library,
    _des: &Designations,
    panels: &[Panel],
    wing_of: &[usize],
    joints: &[JointLink],
    mass: f64,
    s_ref: f64,
    panel_body: &dyn Fn(usize) -> usize,
) -> FlexBuild {
    // Per-component cell count so voxel mass distributes evenly across multi-cell components.
    let mut comp_cells = vec![0u32; comps.len()];
    for &o in &grid.owner {
        if (o as usize) < comps.len() {
            comp_cells[o as usize] += 1;
        }
    }
    let comp_mass_per_cell: Vec<f64> = comps
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let m = lib.get(&c.def).map_or(0.0, |d| d.mass as f64);
            let n = comp_cells[i].max(1) as f64;
            m / n
        })
        .collect();
    let cell_mass = |ci: usize| -> f64 {
        let o = grid.owner[ci] as usize;
        comp_mass_per_cell.get(o).copied().unwrap_or(0.0)
    };
    // Per-body dry mass and centroid (aero frame as built), parts weighed as `mass_properties` does.
    let n_bodies = comps.iter().map(|c| c.body as usize + 1).chain(joints.iter().map(|l| l.parent.max(l.child) + 1)).max().unwrap_or(1);
    let mut body_dry = vec![(0.0f64, V3::ZERO); n_bodies];
    for c in comps {
        let m = c.size.map(|s| (s[0] * s[1]) as f64).or_else(|| lib.get(&c.def).map(|d| d.mass as f64)).unwrap_or(1.0);
        let e = &mut body_dry[c.body as usize];
        (e.0, e.1) = (e.0 + m, e.1 + aero_pos(c.pos) * m);
    }
    for e in &mut body_dry {
        e.1 = if e.0 > 0.0 { e.1 * (1.0 / e.0) } else { V3::ZERO };
    }
    // Bodies the aircraft can drop never stiffen its spars: those under a hardpoint or connector
    // joint, what they carry, and bodies no joint ties to the airframe (a store held only by a hardpoint).
    // Joints come parent first, so one pass gives each jointed group its root.
    let mut group: Vec<usize> = (0..n_bodies).collect();
    for jl in joints {
        group[jl.child] = group[jl.parent];
    }
    let mut group_parts = vec![0usize; n_bodies];
    comps.iter().for_each(|c| group_parts[group[c.body as usize]] += 1);
    let airframe = (0..n_bodies).max_by_key(|&g| (group_parts[g], std::cmp::Reverse(g))).unwrap_or(0);
    let mut detachable: Vec<bool> = group.iter().map(|&g| g != airframe).collect();
    for jl in joints {
        let dock = comps.get(jl.comp).is_some_and(|c| c.def.contains("hardpoint") || c.def.contains("connector"));
        if dock || detachable[jl.parent] {
            detachable[jl.child] = true;
        }
    }
    let detachable_mass: f64 = body_dry.iter().zip(&detachable).filter(|(_, &d)| d).map(|(e, _)| e.0).sum();
    let airframe_mass = (mass - detachable_mass).max(10.0);
    let flex_voxels: Vec<Arc<HashSet<[i32; 3]>>> = panels.iter().map(|p| Arc::new(p.cells.iter().map(|&ci| grid.cell(ci)).collect())).collect();

    // Compute chained total span and continuous root_frac (0 = fuselage root, -> 1 = free tip)
    // for any 1, 2, or N-segment fixed-wing chain — following both face-adjacent `tip_next` links
    // (only between fixed wings, never from a rudder/aileron!) and `joints` connecting a parent
    // wing panel to an outboard fixed-wing sub-grid.
    let mut next_panel: Vec<Option<usize>> = panels
        .iter()
        .map(|p| (p.role == Role::None).then(|| p.tip_next.map(|(j, _)| j).filter(|&j| panels[j].role == Role::None)).flatten())
        .collect();
    for jl in joints {
        let (pb, cb) = (jl.parent as usize, jl.child as usize);
        if cb == pb {
            continue;
        }
        let jp = comps[jl.comp].pos;
        let mut best_p: Option<(usize, i32)> = None;
        for (pi, vox) in flex_voxels.iter().enumerate() {
            if panels[pi].role != Role::None || panels[pi].b < 1.0 || panel_body(pi) != pb {
                continue;
            }
            'jwalk: for dx in -2..=2 {
                for dy in -2..=2 {
                    for dz in -2..=2 {
                        if vox.contains(&[jp[0] + dx, jp[1] + dy, jp[2] + dz]) {
                            let d2 = dx * dx + dy * dy + dz * dz;
                            if best_p.is_none_or(|(_, bd)| d2 < bd) {
                                best_p = Some((pi, d2));
                            }
                            if d2 == 0 {
                                break 'jwalk;
                            }
                        }
                    }
                }
            }
        }
        if let Some((pi, _)) = best_p {
            if next_panel[pi].is_none() {
                if let Some(cj) = (0..panels.len()).find(|&cj| cj != pi && panel_body(cj) == cb && panels[cj].role == Role::None && panels[cj].b >= 1.0) {
                    next_panel[pi] = Some(cj);
                }
            }
        }
    }
    let mut inboard_span = vec![0.0f64; panels.len()];
    let mut outboard_span = vec![0.0f64; panels.len()];
    for i in 0..panels.len() {
        let mut acc = panels[i].b.max(0.25);
        let mut cur = next_panel[i];
        let mut hops = 0;
        while let Some(j) = cur {
            if hops >= 8 || j >= panels.len() || j == i {
                break;
            }
            inboard_span[j] = inboard_span[j].max(acc);
            acc += panels[j].b.max(0.25);
            cur = next_panel[j];
            hops += 1;
        }
        outboard_span[i] = acc;
    }

    // Unify fragmented fixed-wing strips on the same body — whether sharing `wing_of` OR
    // chordwise-adjacent via `aft`/`fwd` — so only the largest-area panel in each connected
    // same-body wing box owns the 2-DOF structural solver, and secondary strips follow it.
    let mut uf: Vec<usize> = (0..panels.len()).collect();
    let uf_find = |uf: &mut [usize], mut x: usize| -> usize {
        while uf[x] != x {
            uf[x] = uf[uf[x]];
            x = uf[x];
        }
        x
    };
    let is_fixed_wing = |i: usize| panels[i].role == Role::None && panels[i].b >= 1.0 && !panels[i].cells.is_empty();
    for i in 0..panels.len() {
        if !is_fixed_wing(i) {
            continue;
        }
        let bi = panel_body(i);
        for j in (i + 1)..panels.len() {
            if !is_fixed_wing(j) || panel_body(j) != bi {
                continue;
            }
            let chord_adj = panels[i].aft.iter().chain(&panels[i].fwd).any(|&(k, ov)| k == j && ov > 0.1)
                || panels[j].aft.iter().chain(&panels[j].fwd).any(|&(k, ov)| k == i && ov > 0.1);
            if wing_of[i] == wing_of[j] || chord_adj {
                let ri = uf_find(&mut uf, i);
                let rj = uf_find(&mut uf, j);
                if ri != rj {
                    uf[rj] = ri;
                }
            }
        }
    }
    let mut primary_of_group: HashMap<usize, usize> = HashMap::new();
    for i in 0..panels.len() {
        if !is_fixed_wing(i) {
            continue;
        }
        let root = uf_find(&mut uf, i);
        let replace = primary_of_group.get(&root).is_none_or(|&prev| panels[i].area > panels[prev].area);
        if replace {
            primary_of_group.insert(root, i);
        }
    }
    let is_primary: Vec<bool> = (0..panels.len())
        .map(|i| is_fixed_wing(i) && primary_of_group.get(&uf_find(&mut uf, i)) == Some(&i) && inboard_span[i] < 1.0)
        .collect();
    let flex_bb: Vec<([f32; 3], [f32; 3])> = panels
        .iter()
        .map(|p| {
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for &ci in &p.cells {
                let c = grid.cell(ci);
                for k in 0..3 {
                    let v = c[k] as f32 * VOXEL_M as f32;
                    lo[k] = lo[k].min(v - 0.20);
                    hi[k] = hi[k].max(v + 0.20);
                }
            }
            (lo, hi)
        })
        .collect();

    // 1. Continuous followers: chained outboard wingtips, secondary wing strips, and control surfaces.
    let mut flex_followers: Vec<FlexFollower> = Vec::new();
    let mut follower_panels: HashSet<usize> = HashSet::new();
    let mut follower_bodies: HashMap<usize, (usize, usize)> = HashMap::new();
    let mut active_primaries: Vec<usize> = (0..panels.len()).filter(|&pi| is_primary[pi]).collect();
    active_primaries.sort_by(|&a, &b| panels[b].area.total_cmp(&panels[a].area));
    for pi in active_primaries {
        let p = &panels[pi];
        let pb = panel_body(pi);
        let root_pi = uf_find(&mut uf, pi);
        let mut try_follow = |cj: usize, whole_body: bool| {
            if cj == pi || is_primary[cj] || panels[cj].cells.is_empty() || !follower_panels.insert(cj) {
                return;
            }
            let cb = panel_body(cj);
            if cb != pb {
                follower_bodies.entry(cb).or_insert((pb, pi));
            }
            flex_followers.push(FlexFollower { child_body: cb, child_panel: cj, parent_body: pb, parent_panel: pi, whole_body });
        };
        let mut cur = next_panel[pi];
        let mut hops = 0;
        while let Some(cj) = cur {
            if hops >= 8 || cj >= panels.len() || cj == pi {
                break;
            }
            try_follow(cj, panel_body(cj) != pb);
            cur = next_panel[cj];
            hops += 1;
        }
        for cj in 0..panels.len() {
            if cj != pi && is_fixed_wing(cj) && uf_find(&mut uf, cj) == root_pi {
                try_follow(cj, false);
            }
        }
        for &(j, ov) in &p.aft {
            if ov > 0.1 && (panels[j].role != Role::None || panel_body(j) == pb) {
                try_follow(j, false);
            }
        }
        for &(j, ov) in &p.fwd {
            if ov > 0.1 && (panels[j].role != Role::None || panel_body(j) == pb) {
                try_follow(j, false);
            }
        }
        for (cj, cp) in panels.iter().enumerate() {
            if cj != pi && wing_of[cj] == wing_of[pi] && (cp.role != Role::None || panel_body(cj) == pb) {
                try_follow(cj, false);
            }
        }
    }
    // Area each primary's spar carries: itself plus its continuous followers.
    let mut carried_area: Vec<f64> = panels.iter().map(|p| p.area).collect();
    for fl in &flex_followers {
        carried_area[fl.parent_panel] += panels[fl.child_panel].area;
    }
    let mut flex_specs: Vec<WingFlexSpec> = panels
        .iter()
        .enumerate()
        .map(|(i, p)| {
            if !is_primary[i] {
                return WingFlexSpec::default();
            }
            let total_wing = (inboard_span[i] + outboard_span[i]).max(p.b.max(0.25));
            let root_frac = (inboard_span[i] / total_wing).clamp(0.0, 0.75);
            WingFlexSpec::from_panel(p, grid, &cell_mass, airframe_mass, s_ref, outboard_span[i], root_frac, carried_area[i])
        })
        .collect();
    for pi in 0..panels.len() {
        if !flex_specs[pi].active {
            continue;
        }
        let mut all_cells: Vec<usize> = panels[pi].cells.clone();
        for fl in &flex_followers {
            if fl.parent_panel == pi {
                all_cells.extend_from_slice(&panels[fl.child_panel].cells);
            }
        }
        flex_specs[pi].fit_swept_ea(grid, all_cells);
    }

    // 2. Rigid riders: pylons, tanks, pods, landing gear, and multi-hop grandchildren.
    let mut flex_rides: Vec<FlexRide> = Vec::new();
    let mut ridden: HashSet<usize> = HashSet::new();
    for (pi, p) in panels.iter().enumerate() {
        if !flex_specs[pi].active {
            continue;
        }
        let pb = panel_body(pi);
        if let Some((cj, _)) = p.tip_next {
            let cb = panel_body(cj);
            if cb != pb && !follower_bodies.contains_key(&cb) && ridden.insert(cb) {
                let anchor = joints
                    .iter()
                    .find(|jl| jl.parent as usize == pb && jl.child as usize == cb)
                    .map(|jl| crate::physics::body::aero_pos(comps[jl.comp].pos))
                    .unwrap_or_else(|| {
                        let sp = &flex_specs[pi];
                        let c = panels[cj].centroid;
                        let s_clamped = c.dot(sp.e_s).clamp(sp.s_root, sp.s_root + sp.span);
                        sp.e_s * s_clamped + sp.e_u * sp.ea_u + sp.e_n * sp.n_mid
                    });
                flex_rides.push(FlexRide { child_body: cb, parent_body: pb, parent_panel: pi, anchor_aero: anchor });
            }
        }
    }
    let mut ride_of: HashMap<usize, usize> = flex_rides.iter().enumerate().map(|(idx, r)| (r.child_body, idx)).collect();
    for jl in joints {
        let (pb, cb) = (jl.parent as usize, jl.child as usize);
        if cb == pb || ridden.contains(&cb) || follower_bodies.contains_key(&cb) {
            continue;
        }
        let jp = comps[jl.comp].pos;
        let jp_aero = crate::physics::body::aero_pos(jp);
        let mut best: Option<(usize, i32)> = None;
        for (pi, vox) in flex_voxels.iter().enumerate() {
            if !flex_specs[pi].active || panel_body(pi) != pb {
                continue;
            }
            let sp = &flex_specs[pi];
            let eta_j = (jp_aero.dot(sp.e_s) - sp.s_root) / sp.visual_span.max(sp.span).max(0.25);
            if eta_j < 0.08 {
                continue;
            }
            'outer: for dx in -2..=2 {
                for dy in -2..=2 {
                    for dz in -2..=2 {
                        if vox.contains(&[jp[0] + dx, jp[1] + dy, jp[2] + dz]) {
                            let d2 = dx * dx + dy * dy + dz * dz;
                            if best.is_none_or(|(_, bd)| d2 < bd) {
                                best = Some((pi, d2));
                            }
                            if d2 == 0 {
                                break 'outer;
                            }
                        }
                    }
                }
            }
        }
        if let Some((pi, _)) = best {
            let child_ctrl: Vec<usize> = (0..panels.len())
                .filter(|&cj| panel_body(cj) == cb && panels[cj].role != Role::None && !follower_panels.contains(&cj))
                .collect();
            if !child_ctrl.is_empty() {
                follower_bodies.entry(cb).or_insert((pb, pi));
                for cj in child_ctrl {
                    follower_panels.insert(cj);
                    flex_followers.push(FlexFollower { child_body: cb, child_panel: cj, parent_body: pb, parent_panel: pi, whole_body: false });
                }
            } else {
                ridden.insert(cb);
                let idx = flex_rides.len();
                flex_rides.push(FlexRide { child_body: cb, parent_body: pb, parent_panel: pi, anchor_aero: crate::physics::body::aero_pos(jp) });
                ride_of.insert(cb, idx);
            }
        } else if let Some(&(root_b, root_p)) = follower_bodies.get(&pb) {
            ridden.insert(cb);
            let idx = flex_rides.len();
            flex_rides.push(FlexRide { child_body: cb, parent_body: root_b, parent_panel: root_p, anchor_aero: crate::physics::body::aero_pos(jp) });
            ride_of.insert(cb, idx);
        } else if let Some(&p_idx) = ride_of.get(&pb) {
            let pr = flex_rides[p_idx].clone();
            ridden.insert(cb);
            let idx = flex_rides.len();
            flex_rides.push(FlexRide { child_body: cb, parent_body: pr.parent_body, parent_panel: pr.parent_panel, anchor_aero: pr.anchor_aero });
            ride_of.insert(cb, idx);
        }
    }

    FlexBuild { specs: flex_specs, bb: flex_bb, voxels: flex_voxels, rides: flex_rides, followers: flex_followers, body_dry }
}

impl Model {
    pub fn fresh_flex(&self) -> Vec<WingFlexState> {
        vec![WingFlexState::default(); self.panels.len()]
    }

    /// Static equilibrium wing-flex states for editor visual previews at `load_g` and `stiffness_scale`.
    pub fn flex_static_states(&self, load_g: f64, stiffness_scale: f64) -> Vec<WingFlexState> {
        self.flex_specs.iter().zip(self.flex_workbench_loads()).map(|(spec, load)| spec.static_state(load_g, stiffness_scale, load)).collect()
    }

    /// Per-panel carried masses as built (editor previews): sub-grids riding on flexing wings and
    /// separate-body followers (wingtips, control surfaces), dry, at their centroids.
    pub fn flex_workbench_loads(&self) -> Vec<FlexPanelLoad> {
        let mut loads = vec![FlexPanelLoad::default(); self.panels.len()];
        let mut seen = HashSet::new();
        let rides = self.flex_rides.iter().map(|r| (r.child_body, r.parent_panel, 0.35));
        let followers = self.flex_followers.iter().filter(|f| f.child_body != f.parent_body).map(|f| (f.child_body, f.parent_panel, 0.25));
        for (body, panel, r_g) in rides.chain(followers) {
            if let (true, Some(&(m, at)), Some(spec), Some(load)) = (seen.insert(body), self.flex_body_dry.get(body), self.flex_specs.get(panel), loads.get_mut(panel)) {
                spec.add_point_mass(load, m, at, r_g);
            }
        }
        loads
    }

    /// The active flexing wing panel of body `body_idx` that aero-frame point `pos_aero` lies on
    /// (span within root..tip + 0.25 m, chord within 1.25 semi-chords of mid-chord, near the
    /// midplane), the closest if several.
    pub fn panel_for_aero_point(&self, body_idx: usize, pos_aero: V3) -> Option<usize> {
        let mut best: Option<(usize, f64)> = None;
        for (pi, (p, spec)) in self.panels.iter().zip(&self.flex_specs).enumerate() {
            if !spec.active || self.panel_body(p) != body_idx {
                continue;
            }
            let s = pos_aero.dot(spec.e_s) - spec.s_root;
            // Mid-chord lies `a_ea` semi-chords ahead (+e_u) of the swept elastic axis.
            let u_mid = spec.ea_u - s * spec.ea_sweep + spec.a_ea * spec.semi_chord;
            let half_thick = (AEROFOILS[p.foil.min(AEROFOILS.len() - 1)].t_c * spec.mac * 0.5).max(0.5 * VOXEL_M);
            let (lim_u, lim_n) = (spec.semi_chord * 1.25, half_thick + 0.45);
            let (du, dn) = ((pos_aero.dot(spec.e_u) - u_mid).abs(), (pos_aero.dot(spec.e_n) - spec.n_mid).abs());
            if !(0.0..=spec.visual_span.max(spec.span) + 0.25).contains(&s) || du > lim_u || dn > lim_n {
                continue;
            }
            let d = du / lim_u.max(1e-6) + dn / lim_n;
            if best.is_none_or(|(_, bd)| d < bd) {
                best = Some((pi, d));
            }
        }
        best.map(|(pi, _)| pi)
    }

    /// Per-body `LiveBody` transforms for the workbench (identity as built, or from `self.poses`
    /// when Mechanisms Workbench Pose is active), so `flex_visual_bodies` works identically in the editor.
    pub fn workbench_live_bodies(&self) -> Vec<LiveBody> {
        let n = crate::pose::body_count(&self.comps).max(self.poses.len()).max(1);
        (0..n)
            .map(|b| {
                let pose = self.poses.get(b).copied().unwrap_or(crate::pose::Pose::IDENTITY);
                let [r0, r1, r2, sh] = crate::pose::grid_move(&pose);
                let rot = [v3(r0[0], r0[1], r0[2]), v3(r1[0], r1[1], r1[2]), v3(r2[0], r2[1], r2[2])];
                let trans = v3(sh[0], sh[1], sh[2]);
                LiveBody { origin: V3::ZERO, rot, trans, com: trans, vel: V3::ZERO, omega: V3::ZERO, wind: V3::ZERO }
            })
            .collect()
    }

    /// Transform a body-local aero-frame point `p_local` (on `body_idx`, optionally on `panel_idx`)
    /// through wing flex `flex` and workbench pose `lbs` into final
    /// posed+deformed aero coordinates (metres).
    pub fn deform_preview_point(
        &self,
        body_idx: usize,
        panel_opt: Option<usize>,
        p_local: V3,
        flex: &[WingFlexState],
        lbs: &[LiveBody],
    ) -> V3 {
        let pose_apply = |b: usize, p: V3| self.poses.get(b).map_or(p, |t| t.apply(p));
        let world_to_posed_aero = |w: V3| grid_to_aero(w);

        // 1. Rigidly ridden sub-grid (pylon, tank, landing gear, pod).
        if let Some(r) = self.flex_rides.iter().find(|r| r.child_body == body_idx) {
            if let (Some(lb_p), Some(lb_c), Some(spec), Some(st)) = (
                lbs.get(r.parent_body),
                lbs.get(r.child_body),
                self.flex_specs.get(r.parent_panel),
                flex.get(r.parent_panel),
            ) {
                let total_h = st.q[0];
                if spec.active && (total_h.abs() > 1e-6 || st.q[1].abs() > 1e-6) {
                    let vspan = spec.visual_span.max(spec.span).max(0.25);
                    let eta = ((r.anchor_aero.dot(spec.e_s) - spec.s_root) / vspan).clamp(0.0, 1.0);
                    if eta > 1e-3 {
                        let (anchor_def, _) = deform_aero_point(spec, total_h, st.q[1], r.anchor_aero, spec.e_n);
                        let disp_a = anchor_def - r.anchor_aero;
                        let (st_t, ct_t) = (eta * st.q[1]).sin_cos();
                        let (sb, cb) = (cantilever_dphi(eta) * total_h / vspan).atan().sin_cos();
                        let w = lb_c.to_world(p_local);
                        let p_a = grid_to_aero(lb_p.world_to_grid(w));
                        let d = p_a - r.anchor_aero;
                        let (du, dn, ds) = (d.dot(spec.e_u), d.dot(spec.e_n), d.dot(spec.e_s));
                        let du1 = du * ct_t - dn * st_t;
                        let dn1 = du * st_t + dn * ct_t;
                        let ds2 = ds * cb - dn1 * sb;
                        let dn2 = ds * sb + dn1 * cb;
                        let p_a2 = r.anchor_aero + disp_a + spec.e_u * du1 + spec.e_n * dn2 + spec.e_s * ds2;
                        return world_to_posed_aero(lb_p.to_world(p_a2));
                    }
                }
            }
            return pose_apply(body_idx, p_local);
        }

        // 2. Active primary flexing wing panel.
        if let Some(pi) = panel_opt {
            if let (Some(spec), Some(st)) = (self.flex_specs.get(pi), flex.get(pi)) {
                if spec.active {
                    let total_h = st.q[0];
                    if total_h.abs() > 1e-6 || st.q[1].abs() > 1e-6 {
                        let (p_def, _) = deform_aero_point(spec, total_h, st.q[1], p_local, spec.e_n);
                        return pose_apply(body_idx, p_def);
                    }
                    return pose_apply(body_idx, p_local);
                }
            }
        }

        // 3. Continuous follower (outboard wingtip sub-grid or control surface / secondary strip).
        let follower = panel_opt
            .and_then(|pi| self.flex_followers.iter().find(|fl| fl.child_panel == pi))
            .or_else(|| self.flex_followers.iter().find(|fl| fl.whole_body && fl.child_body == body_idx));
        if let Some(fl) = follower {
            if let (Some(lb_p), Some(lb_c), Some(spec), Some(st)) = (
                lbs.get(fl.parent_body),
                lbs.get(fl.child_body),
                self.flex_specs.get(fl.parent_panel),
                flex.get(fl.parent_panel),
            ) {
                let total_h = st.q[0];
                if spec.active && (total_h.abs() > 1e-6 || st.q[1].abs() > 1e-6) {
                    let p_in_parent = if fl.child_body == fl.parent_body {
                        p_local
                    } else {
                        grid_to_aero(lb_p.world_to_grid(lb_c.to_world(p_local)))
                    };
                    let (p_def, _) = deform_aero_point(spec, total_h, st.q[1], p_in_parent, spec.e_n);
                    return world_to_posed_aero(lb_p.to_world(p_def));
                }
            }
        }

        pose_apply(body_idx, p_local)
    }

    /// Advance all flexible wing panels by `dt` (s) using live body motion, airspeed, stall,
    /// aft control deflections, and main-body world acceleration (`accel_world`, m/s², +y up).
    /// Returns per-panel `deflect` delta (`-n_sign * delta_aoa`) ready to add into `live_forces`.
    #[allow(clippy::too_many_arguments)]
    pub fn step_flex(
        &self,
        bodies: &[LiveBody],
        main: usize,
        dt: f64,
        accel_world: V3,
        stall: &[f64],
        deflect: &[f64],
        flex: &mut [WingFlexState],
        stiffness_scale: f64,
        panel_loads: &[FlexPanelLoad],
    ) -> Vec<f64> {
        let mut out = vec![0.0; self.panels.len()];
        let Some(mb) = bodies.get(main) else {
            return out;
        };
        let at = atmosphere(mb.to_world(self.com).y);
        let g_eff_w = v3(0.0, -9.81, 0.0) - accel_world;
        let owner: Vec<usize> = self.panels.iter().map(|p| self.panel_body(p).min(bodies.len().saturating_sub(1))).collect();

        for (i, ((p, spec), st)) in self.panels.iter().zip(&self.flex_specs).zip(flex.iter_mut()).enumerate() {
            if !spec.active {
                continue;
            }
            let lb = &bodies[owner[i]];
            let pos_w = lb.to_world(p.centroid);
            let e_n_w = lb.dir_to_world(spec.e_n);
            let e_u_w = lb.dir_to_world(spec.e_u);
            let v = lb.vel + lb.omega.cross(pos_w - lb.com) - lb.wind;
            let speed = v.len();
            let mach = speed / at.a.max(1.0);
            let af = &AEROFOILS[p.foil.min(AEROFOILS.len() - 1)];
            let cl_alpha = crate::physics::wing::flex_lift_slope(p, mach);
            let alpha_rigid = if speed > 0.5 {
                let vn = v * (1.0 / speed);
                let camber = af.camber_aoa() * (1.0 - ((mach - 0.65) / 0.35).clamp(0.0, 1.0));
                let raw = (-e_n_w.dot(vn)).clamp(-1.0, 1.0).asin() + camber;
                let alpha_cap = (af.cl_max.max(1.0) / cl_alpha.max(1.0)).clamp(0.14, 0.30);
                alpha_cap * (raw / alpha_cap).tanh()
            } else {
                0.0
            };

            let mut cm_control = 0.0;
            for &(j, infl) in &p.aft {
                if let Some(oj) = self.panels.get(j) {
                    let defl_j = deflect.get(j).copied().unwrap_or(0.0);
                    let lb_j = &bodies[owner[j]];
                    let n_j_w = lb_j.dir_to_world(oj.n);
                    let tilt = if defl_j.abs() > 1e-4 {
                        -defl_j * spec.n_sign
                    } else {
                        -n_j_w.dot(e_u_w) * oj.n.dot(spec.e_n).signum()
                    };
                    cm_control -= 0.25 * infl * tilt.clamp(-0.7, 0.7);
                }
            }

            let fb = st.step(
                spec,
                &FlexInput {
                    dt,
                    rho: at.rho,
                    mach,
                    speed,
                    alpha_rigid,
                    cl_alpha,
                    stall: stall.get(i).copied().unwrap_or(0.0),
                    cm_control,
                    accel_n: g_eff_w.dot(e_n_w),
                    stiffness_scale,
                    load: panel_loads.get(i).copied().unwrap_or_default(),
                },
            );
            out[i] = -spec.n_sign * fb.delta_aoa;
        }
        out
    }

    /// Build GPU-ready `FlexBody` descriptors per body index (exact voxel-masked shadow-VBO wings
    /// plus rigid `mat_world` ride transforms for child sub-grids attached to flexing parent wings).
    #[cfg(windows)]
    pub(crate) fn flex_visual_bodies(
        &self,
        bodies: &[LiveBody],
        flex: &[WingFlexState],
        geom_key: u64,
    ) -> HashMap<usize, crate::flex::FlexBody> {
        let to_body = |v: V3| [v.y as f32, (-v.z) as f32, v.x as f32];
        let mut wings_by_body: HashMap<usize, Vec<crate::flex::FlexWing>> = HashMap::new();
        for (i, ((p, spec), st)) in self.panels.iter().zip(&self.flex_specs).zip(flex).enumerate() {
            if !spec.active {
                continue;
            }
            let (bb_min, bb_max) = self.flex_bb[i];
            let body_idx = self.panel_body(p);
            wings_by_body.entry(body_idx).or_default().push(crate::flex::FlexWing {
                e_n: to_body(spec.e_n),
                e_u: to_body(spec.e_u),
                e_s: to_body(spec.e_s),
                s_root: spec.s_root as f32,
                span: spec.visual_span.max(spec.span) as f32,
                ea_u: spec.ea_u as f32,
                ea_sweep: spec.ea_sweep as f32,
                n_mid: spec.n_mid as f32,
                bb_min,
                bb_max,
                voxels: self.flex_voxels[i].clone(),
                whole_body: false,
                prev_tip_h: (st.prev_q[0]) as f32,
                prev_tip_alpha: st.prev_q[1] as f32,
                tip_h: (st.q[0]) as f32,
                tip_alpha: st.q[1] as f32,
            });
        }

        for fl in &self.flex_followers {
            let (Some(lb_p), Some(lb_c), Some(spec), Some(st)) = (
                bodies.get(fl.parent_body),
                bodies.get(fl.child_body),
                self.flex_specs.get(fl.parent_panel),
                flex.get(fl.parent_panel),
            ) else {
                continue;
            };
            if !spec.active {
                continue;
            }
            let (bb_min, bb_max) = self.flex_bb[fl.child_panel];
            let (e_n, e_u, e_s, s_root, ea_u, n_mid) = if fl.child_body == fl.parent_body {
                (to_body(spec.e_n), to_body(spec.e_u), to_body(spec.e_s), spec.s_root as f32, spec.ea_u as f32, spec.n_mid as f32)
            } else {
                let dir_p_to_c = |d_a: V3| -> [f32; 3] {
                    let g = lb_c.world_dir_to_grid(lb_p.dir_to_world(d_a)).norm();
                    [g.x as f32, g.y as f32, g.z as f32]
                };
                let p0_a = spec.e_s * spec.s_root + spec.e_u * spec.ea_u + spec.e_n * spec.n_mid;
                let p0_c = lb_c.world_to_grid(lb_p.to_world(p0_a));
                let en = dir_p_to_c(spec.e_n);
                let eu = dir_p_to_c(spec.e_u);
                let es = dir_p_to_c(spec.e_s);
                let dot = |a: [f32; 3], b: V3| a[0] * b.x as f32 + a[1] * b.y as f32 + a[2] * b.z as f32;
                (en, eu, es, dot(es, p0_c), dot(eu, p0_c), dot(en, p0_c))
            };
            wings_by_body.entry(fl.child_body).or_default().push(crate::flex::FlexWing {
                e_n,
                e_u,
                e_s,
                s_root,
                span: spec.visual_span.max(spec.span) as f32,
                ea_u,
                ea_sweep: spec.ea_sweep as f32,
                n_mid,
                bb_min,
                bb_max,
                voxels: self.flex_voxels[fl.child_panel].clone(),
                whole_body: fl.whole_body,
                prev_tip_h: (st.prev_q[0]) as f32,
                prev_tip_alpha: st.prev_q[1] as f32,
                tip_h: (st.q[0]) as f32,
                tip_alpha: st.q[1] as f32,
            });
        }

        let mut rides_by_body: HashMap<usize, (Option<[f32; 16]>, Option<[f32; 16]>)> = HashMap::new();
        for r in &self.flex_rides {
            let (Some(lb_p), Some(lb_c), Some(spec), Some(st)) = (
                bodies.get(r.parent_body),
                bodies.get(r.child_body),
                self.flex_specs.get(r.parent_panel),
                flex.get(r.parent_panel),
            ) else {
                continue;
            };
            let prev_h = st.prev_q[0];
            let cur_h = st.q[0];
            let has_dyn = cur_h.abs() >= 1e-5 || st.q[1].abs() >= 1e-5 || prev_h.abs() >= 1e-5 || st.prev_q[1].abs() >= 1e-5;
            if !spec.active || !has_dyn {
                continue;
            }
            let vspan = spec.visual_span.max(spec.span).max(0.25);
            let eta = ((r.anchor_aero.dot(spec.e_s) - spec.s_root) / vspan).clamp(0.0, 1.0);
            if eta <= 1e-3 {
                continue;
            }
            let build_ride = |tip_h: f64, tip_a: f64| -> [f32; 16] {
                let (anchor_deformed, _) = deform_aero_point(spec, tip_h, tip_a, r.anchor_aero, spec.e_n);
                let disp_a = anchor_deformed - r.anchor_aero;
                let theta = eta * tip_a;
                let (st_t, ct_t) = theta.sin_cos();
                let (sb, cb) = (cantilever_dphi(eta) * tip_h / vspan).atan().sin_cos();

                let flex_parent_aero = |p_a: V3| -> V3 {
                    let d = p_a - r.anchor_aero;
                    let du = d.dot(spec.e_u);
                    let dn = d.dot(spec.e_n);
                    let ds = d.dot(spec.e_s);
                    let du1 = du * ct_t - dn * st_t;
                    let dn1 = du * st_t + dn * ct_t;
                    let ds2 = ds * cb - dn1 * sb;
                    let dn2 = ds * sb + dn1 * cb;
                    r.anchor_aero + disp_a + spec.e_u * du1 + spec.e_n * dn2 + spec.e_s * ds2
                };
                let xform_child_grid = |g_c: V3| -> V3 {
                    let w = lb_c.grid_dir_to_world(g_c - lb_c.origin) + lb_c.trans;
                    let p_a = grid_to_aero(lb_p.world_to_grid(w));
                    let p_a2 = flex_parent_aero(p_a);
                    let w2 = lb_p.to_world(p_a2);
                    lb_c.world_to_grid(w2)
                };
                let o = xform_child_grid(V3::ZERO);
                let c0 = xform_child_grid(v3(1.0, 0.0, 0.0)) - o;
                let c1 = xform_child_grid(v3(0.0, 1.0, 0.0)) - o;
                let c2 = xform_child_grid(v3(0.0, 0.0, 1.0)) - o;
                [
                    c0.x as f32, c0.y as f32, c0.z as f32, 0.0,
                    c1.x as f32, c1.y as f32, c1.z as f32, 0.0,
                    c2.x as f32, c2.y as f32, c2.z as f32, 0.0,
                    o.x as f32, o.y as f32, o.z as f32, 1.0,
                ]
            };
            rides_by_body.insert(r.child_body, (Some(build_ride(prev_h, st.prev_q[1])), Some(build_ride(cur_h, st.q[1]))));
        }

        let mut all_bodies: HashSet<usize> = wings_by_body.keys().copied().collect();
        all_bodies.extend(rides_by_body.keys().copied());
        let empty_wings = Arc::new(Vec::new());
        all_bodies
            .into_iter()
            .map(|b| {
                let wings = wings_by_body.remove(&b).map(Arc::new).unwrap_or_else(|| empty_wings.clone());
                let (prev_ride, ride) = rides_by_body.remove(&b).unwrap_or((None, None));
                (b, crate::flex::FlexBody { geom_key, prev_ride, ride, wings })
            })
            .collect()
    }
}
