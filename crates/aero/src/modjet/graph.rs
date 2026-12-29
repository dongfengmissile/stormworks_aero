//! Voxel-grid topology solver for modular jet assemblies.
//!
//! Works identically on workbench snapshots (`crate::vehicle::Comp`) and live spawned
//! vehicle bodies by matching opposing port faces (`cell_a + normal_a == cell_b`,
//! `normal_a == -normal_b`, equal port size class, compatible port roles).

use std::collections::{HashMap, VecDeque};

use crate::marks::{
    JetIntakeType, JetMark, JetNozzleMode, JetSpool, JetTvcStyle, JetVectorMode, Mark,
};
use crate::math::{v3, V3};
use crate::modjet::catalog::{lookup, PartKind, PartSpec, PortRole, SizeClass};
use crate::modjet::sim::{EngineSpec, StaticSpec};
use crate::physics::model::Designations;
use crate::vehicle::Comp;

/// One component node fed into the topology solver.
#[derive(Clone, Debug)]
pub struct NodeInput {
    /// Index in the caller's component list.
    pub index: usize,
    /// Live component pointer (`0` in workbench / XML tests).
    pub comp_ptr: usize,
    pub def: String,
    pub pos: [i32; 3],
    pub rot: [i32; 9],
    pub body: u32,
    /// Definition mirror bitmask (`def+0x40 & 7`: bit 0 = X, bit 1 = Y, bit 2 = Z).
    pub mirror: i32,
    pub mark: JetMark,
}

/// Diagnostic warning or error produced during topology validation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    pub fatal: bool,
    pub message: String,
}

/// Maximum span (metres) of a flexible exhaust/intake duct coupling before disconnect.
pub const FLEX_DUCT_MAX_DIST_M: f64 = 6.0;

/// Resolve the facing coupling ends `(end_a, dir_a, end_b, dir_b)` for two Flex Duct collars
/// at centers `(center_a, center_b)` with local `+Y` axes `(axis_a, axis_b)`.
/// Picks whichever face (`+Y` or `-Y`) of each collar faces into the span so collars work
/// identically whether placed facing each other or aligned with engine flow.
pub fn flex_collar_endpoints(
    center_a: V3,
    axis_a: V3,
    center_b: V3,
    axis_b: V3,
) -> (V3, V3, V3, V3) {
    let chord = center_b - center_a;
    let ya = axis_a.norm();
    let yb = axis_b.norm();
    let dir_a = if ya.dot(chord) >= 0.0 { ya } else { -ya };
    let dir_b = if yb.dot(-chord) >= 0.0 { yb } else { -yb };
    (center_a + dir_a * 0.125, dir_a, center_b + dir_b * 0.125, dir_b)
}

/// Compute total-pressure loss (`0.0..=0.25`) for a flexible duct bridging two collars.
/// `dir_a` and `dir_b` are each collar's outward coupling axis (facing each other when straight).
pub fn flex_duct_loss(dist_m: f64, dir_a: V3, dir_b: V3, delta_ab: V3) -> f64 {
    let d = dist_m.max(0.0);
    let dist_loss = 0.025 * d;
    let bend = if d > 1e-3 {
        let chord = delta_ab * (1.0 / d);
        let a_dev = (1.0 - dir_a.dot(chord).clamp(-1.0, 1.0)) * 0.5;
        let b_dev = (1.0 - (-dir_b).dot(chord).clamp(-1.0, 1.0)) * 0.5;
        a_dev + b_dev
    } else {
        (1.0 - dir_a.dot(-dir_b).clamp(-1.0, 1.0)) * 0.5
    };
    let bend_loss = 0.09 * bend;
    (dist_loss + bend_loss).clamp(0.0, 0.25)
}

/// One active Rope-linked flexible duct pair bridging two parts (possibly on different bodies).
#[derive(Clone, Debug)]
pub struct FlexLinkInfo {
    pub node_a: usize,
    pub node_b: usize,
    pub comp_a: usize,
    pub comp_b: usize,
    pub size: SizeClass,
    pub show_tunnel: bool,
    pub bench_dist_m: f64,
    pub bench_loss: f64,
}

/// Metadata for one nozzle belonging to an assembled engine.
#[derive(Clone, Debug)]
pub struct NozzleInfo {
    pub node_index: usize,
    pub comp_ptr: usize,
    pub body: u32,
    pub label: &'static str,
    pub size: SizeClass,
    /// Effective nozzle width in voxels (`1..=2`, `3..=4`, `5..=7`).
    pub width_voxels: u8,
    pub is_tvc: bool,
    pub tvc_style: Option<JetTvcStyle>,
    pub is_2d_tvc: bool,
    pub allow_vtol: bool,
    pub mode: JetNozzleMode,
    pub vec_mode: JetVectorMode,
    pub max_angle_deg: f64,
    /// Exhaust exit offset along part-local `+Y`, metres.
    pub exit_offset_y: f64,
    /// Fine user mount offset in part-local metres (`-0.5..=0.5`, step `0.125`).
    pub offset_m: [f64; 3],
    /// Fine user cant angles (radians).
    pub cant_pitch_rad: f64,
    pub cant_yaw_rad: f64,
    /// Definition mirror bitmask (`def+0x40 & 7`).
    pub mirror: i32,
    /// Local grid position of nozzle origin.
    pub pos: [i32; 3],
    /// Local transform matrix (voxel space).
    pub rot: [i32; 9],
    /// Nozzle exhaust axis (`+Y` in local part frame) transformed into body grid space.
    pub exhaust_grid_dir: V3,
    /// Nozzle local `+X` (pitch gimbal axis) in body grid space.
    pub pitch_grid_axis: V3,
    /// Nozzle local `+Z` (yaw gimbal axis) in body grid space.
    pub yaw_grid_axis: V3,
}

/// One connected modular jet assembly discovered on a vehicle (may span sub-bodies via Flex Ducts).
#[derive(Clone, Debug)]
pub struct EngineAssembly {
    pub engine_key: u64,
    pub body: u32,
    /// Body index holding the engine core (combustor); receives cross-subgrid nozzle thrust.
    pub core_body: u32,
    /// Indices into the input `nodes` slice (sorted).
    pub node_indices: Vec<usize>,
    /// Live component pointers of all parts in this assembly.
    pub comp_ptrs: Vec<usize>,
    /// Component pointer -> static catalog spec for fast bridge dispatch.
    pub part_specs: Vec<(usize, &'static PartSpec)>,
    /// Body index and body-local voxel origin of each part, including linked sub-bodies.
    pub part_voxels: Vec<(u32, [i32; 3])>,
    pub nozzles: Vec<NozzleInfo>,
    /// Static duct loss from rigid ducts, bends, and splitters (before live flex-duct loss).
    pub base_duct_loss: f64,
    /// Active Rope-linked flexible duct couplings inside this assembly.
    pub flex_links: Vec<FlexLinkInfo>,
    /// Representative intake model name for workbench display.
    pub intake_label: &'static str,
    /// Representative intake position & forward axis (`-Y` local) in grid voxel coords.
    pub intake_pos: [i32; 3],
    pub exhaust_pos: [i32; 3],
    pub forward_grid_dir: V3,
    pub spec: EngineSpec,
    pub static_spec: StaticSpec,
    pub diagnostics: Vec<Diagnostic>,
}

/// Rotate a local integer vector `d` by row-vector voxel matrix `r` (matching `Comp::cell`).
pub fn rot_dir(r: &[i32; 9], d: [i32; 3]) -> [i32; 3] {
    [
        r[0] * d[0] + r[3] * d[1] + r[6] * d[2],
        r[1] * d[0] + r[4] * d[1] + r[7] * d[2],
        r[2] * d[0] + r[5] * d[1] + r[8] * d[2],
    ]
}

fn cell_of(pos: [i32; 3], rot: &[i32; 9], o: [i32; 3]) -> [i32; 3] {
    let d = rot_dir(rot, o);
    [pos[0] + d[0], pos[1] + d[1], pos[2] + d[2]]
}

fn grid_unit(r: &[i32; 9], d: [i32; 3]) -> V3 {
    let v = rot_dir(r, d);
    v3(v[0] as f64, v[1] as f64, v[2] as f64).norm()
}

/// Analyze a workbench vehicle from its components and parallel `Mark` list.
pub fn analyze_vehicle(comps: &[Comp], marks: &[Mark]) -> Vec<EngineAssembly> {
    analyze_vehicle_with_links(comps, marks, &[])
}

/// Analyze a workbench vehicle including cross-subgrid Rope (`type == 8`) logic links.
pub fn analyze_vehicle_with_links(
    comps: &[Comp],
    marks: &[Mark],
    rope_links: &[([i32; 3], [i32; 3])],
) -> Vec<EngineAssembly> {
    let nodes: Vec<NodeInput> = comps
        .iter()
        .enumerate()
        .filter(|(_, c)| lookup(&c.def).is_some())
        .map(|(i, c)| NodeInput {
            index: i,
            comp_ptr: 0,
            def: c.def.clone(),
            pos: c.pos,
            rot: c.rot,
            body: c.body,
            mirror: c.mirror,
            mark: marks.get(i).and_then(|m| m.jet).unwrap_or_default(),
        })
        .collect();
    analyze_nodes_with_links(&nodes, rope_links)
}

/// Analyze a workbench vehicle from its components and `Designations`.
pub fn analyze_vehicle_des(comps: &[Comp], des: &Designations) -> Vec<EngineAssembly> {
    let nodes: Vec<NodeInput> = comps
        .iter()
        .enumerate()
        .filter(|(_, c)| lookup(&c.def).is_some())
        .map(|(i, c)| NodeInput {
            index: i,
            comp_ptr: 0,
            def: c.def.clone(),
            pos: c.pos,
            rot: c.rot,
            body: c.body,
            mirror: c.mirror,
            mark: des.jet_marks.get(&c.pos).copied().unwrap_or_default(),
        })
        .collect();
    analyze_nodes(&nodes)
}

#[derive(Clone, Copy)]
struct WorldPort {
    node: usize,
    cell: [i32; 3],
    normal: [i32; 3],
    size: SizeClass,
    role: PortRole,
}

/// Discover all connected modular jet engine assemblies from `nodes`.
pub fn analyze_nodes(nodes: &[NodeInput]) -> Vec<EngineAssembly> {
    analyze_nodes_with_links(nodes, &[])
}

/// Discover all connected modular jet engine assemblies, bridging Flex Duct pairs connected by Rope links.
pub fn analyze_nodes_with_links(
    nodes: &[NodeInput],
    rope_links: &[([i32; 3], [i32; 3])],
) -> Vec<EngineAssembly> {
    let specs: Vec<Option<&'static PartSpec>> = nodes.iter().map(|n| lookup(&n.def)).collect();
    let active: Vec<usize> = specs
        .iter()
        .enumerate()
        .filter_map(|(i, s)| s.map(|_| i))
        .collect();
    if active.is_empty() {
        return Vec::new();
    }

    // Index all ports by (body, cell) so opposing face lookups are O(1).
    let mut port_map: HashMap<(u32, [i32; 3]), Vec<WorldPort>> = HashMap::new();
    let mut node_ports: Vec<Vec<WorldPort>> = vec![Vec::new(); nodes.len()];
    let mut flex_at_pos: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for &i in &active {
        let n = &nodes[i];
        let spec = specs[i].unwrap();
        if spec.kind == PartKind::FlexDuct {
            flex_at_pos.entry(n.pos).or_default().push(i);
        }
        for p in spec.ports {
            let wp = WorldPort {
                node: i,
                cell: cell_of(n.pos, &n.rot, p.offset),
                normal: rot_dir(&n.rot, p.normal),
                size: p.size,
                role: p.role,
            };
            port_map.entry((n.body, wp.cell)).or_default().push(wp);
            node_ports[i].push(wp);
        }
    }

    // Build undirected adjacency across matching opposing ports.
    // A turbofan's outlet may bolt directly onto a smaller core without an adapter duct.
    let sizes_compatible = |a: WorldPort, a_kind: PartKind, b: WorldPort, b_kind: PartKind| -> bool {
        a.size == b.size
            || (a_kind == PartKind::Fan && a.role == PortRole::Outlet && b.size < a.size)
            || (b_kind == PartKind::Fan && b.role == PortRole::Outlet && a.size < b.size)
    };
    let flows_to = |a: WorldPort, b: WorldPort| -> bool {
        matches!(a.role, PortRole::Outlet | PortRole::BiDir)
            && matches!(b.role, PortRole::Inlet | PortRole::BiDir)
    };
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
    let mut flow_adj: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
    for &i in &active {
        let body = nodes[i].body;
        let kind_i = specs[i].unwrap().kind;
        for wp in &node_ports[i] {
            let neighbor_cell = [
                wp.cell[0] + wp.normal[0],
                wp.cell[1] + wp.normal[1],
                wp.cell[2] + wp.normal[2],
            ];
            let want_normal = [-wp.normal[0], -wp.normal[1], -wp.normal[2]];
            if let Some(cands) = port_map.get(&(body, neighbor_cell)) {
                for other in cands {
                    let kind_o = specs[other.node].unwrap().kind;
                    if other.node != i
                        && other.normal == want_normal
                        && sizes_compatible(*wp, kind_i, *other, kind_o)
                        && wp.role.compatible(other.role)
                    {
                        if !adj[i].contains(&other.node) {
                            adj[i].push(other.node);
                        }
                        if flows_to(*wp, *other) && !flow_adj[i].contains(&other.node) {
                            flow_adj[i].push(other.node);
                        }
                    }
                }
            }
        }
    }

    // Bridge matching Flex Duct collars wired by Rope (`type == 8`) logic links (strict 1-to-1, same size).
    let mut flex_used = vec![false; nodes.len()];
    let mut flex_links_all: Vec<FlexLinkInfo> = Vec::new();
    let mut node_diags: Vec<Vec<Diagnostic>> = vec![Vec::new(); nodes.len()];
    for &(p0, p1) in rope_links {
        let (Some(cands0), Some(cands1)) = (flex_at_pos.get(&p0), flex_at_pos.get(&p1)) else {
            continue;
        };
        let Some(&a) = cands0.iter().find(|&&i| !flex_used[i]).or_else(|| cands0.first()) else {
            continue;
        };
        let Some(&b) = cands1
            .iter()
            .find(|&&i| i != a && !flex_used[i])
            .or_else(|| cands1.iter().find(|&&i| i != a))
        else {
            continue;
        };
        if a == b {
            continue;
        }
        let (sa, sb) = (specs[a].unwrap(), specs[b].unwrap());
        if sa.size != sb.size {
            let msg = format!(
                "Flex Duct size mismatch ({} linked to {}); use a Size Adapter",
                sa.size.label(),
                sb.size.label()
            );
            node_diags[a].push(Diagnostic { fatal: false, message: msg.clone() });
            node_diags[b].push(Diagnostic { fatal: false, message: msg });
            continue;
        }
        if flex_used[a] || flex_used[b] {
            let msg = "Flex Duct allows only 1 Rope link; use a T-Splitter for multiple ducts".to_string();
            if flex_used[a] {
                node_diags[a].push(Diagnostic { fatal: false, message: msg.clone() });
            }
            if flex_used[b] {
                node_diags[b].push(Diagnostic { fatal: false, message: msg });
            }
            continue;
        }
        flex_used[a] = true;
        flex_used[b] = true;
        let (na, nb) = (&nodes[a], &nodes[b]);
        let ca = v3(na.pos[0] as f64, na.pos[1] as f64, na.pos[2] as f64) * 0.25;
        let cb = v3(nb.pos[0] as f64, nb.pos[1] as f64, nb.pos[2] as f64) * 0.25;
        let (pos_a, dir_a, pos_b, dir_b) =
            flex_collar_endpoints(ca, grid_unit(&na.rot, [0, 1, 0]), cb, grid_unit(&nb.rot, [0, 1, 0]));
        let delta = pos_b - pos_a;
        let bench_dist_m = delta.len();
        let bench_loss = flex_duct_loss(bench_dist_m, dir_a, dir_b, delta);
        if bench_dist_m > FLEX_DUCT_MAX_DIST_M {
            node_diags[a].push(Diagnostic {
                fatal: false,
                message: format!(
                    "Flex Duct span ({bench_dist_m:.1} m) exceeds {FLEX_DUCT_MAX_DIST_M:.0} m max in workbench; disconnects if >{FLEX_DUCT_MAX_DIST_M:.0} m in flight"
                ),
            });
        }
        if !adj[a].contains(&b) {
            adj[a].push(b);
        }
        if !adj[b].contains(&a) {
            adj[b].push(a);
        }
        if !flow_adj[a].contains(&b) {
            flow_adj[a].push(b);
        }
        if !flow_adj[b].contains(&a) {
            flow_adj[b].push(a);
        }
        let (lo, hi) = if (na.body, na.pos, na.index) <= (nb.body, nb.pos, nb.index) {
            (a, b)
        } else {
            (b, a)
        };
        flex_links_all.push(FlexLinkInfo {
            node_a: lo,
            node_b: hi,
            comp_a: nodes[lo].comp_ptr,
            comp_b: nodes[hi].comp_ptr,
            size: sa.size,
            show_tunnel: !nodes[lo].mark.hide_tunnel && !nodes[hi].mark.hide_tunnel,
            bench_dist_m,
            bench_loss,
        });
    }

    // Connected components via BFS.
    let mut visited = vec![false; nodes.len()];
    let mut assemblies = Vec::new();
    for &start in &active {
        if visited[start] {
            continue;
        }
        let mut comp = Vec::new();
        let mut q = VecDeque::new();
        visited[start] = true;
        q.push_back(start);
        while let Some(u) = q.pop_front() {
            comp.push(u);
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    q.push_back(v);
                }
            }
        }
        comp.sort_by_key(|&i| (nodes[i].body, nodes[i].pos, nodes[i].index));
        let links: Vec<FlexLinkInfo> = flex_links_all
            .iter()
            .filter(|l| comp.contains(&l.node_a))
            .cloned()
            .collect();
        let extra_diags: Vec<Diagnostic> = comp
            .iter()
            .flat_map(|&i| node_diags[i].iter().cloned())
            .collect();
        assemblies.push(build_assembly(nodes, &specs, &comp, &flow_adj, links, extra_diags));
    }
    assemblies.sort_by_key(|a| (a.body, a.engine_key));
    assemblies
}

fn build_assembly(
    nodes: &[NodeInput],
    specs: &[Option<&'static PartSpec>],
    members: &[usize],
    flow_adj: &[Vec<usize>],
    flex_links: Vec<FlexLinkInfo>,
    extra_diags: Vec<Diagnostic>,
) -> EngineAssembly {
    let mut core_body = nodes[members[0]].body;
    let mut has_core_body = false;
    let mut key: u64 = 0xcbf29ce484222325;
    for &i in members {
        key = (key ^ (nodes[i].body as u64)).wrapping_mul(0x100000001b3);
        for v in nodes[i].pos {
            key = (key ^ (v as u64)).wrapping_mul(0x100000001b3);
        }
    }

    let mut intake_count = 0u32;
    let mut intake_size = SizeClass::Small;
    let mut intake_type = JetIntakeType::Pitot;
    let mut intake_label: &'static str = "None";
    let mut intake_pos = nodes[members[0]].pos;
    let mut forward_grid_dir = v3(0.0, -1.0, 0.0);

    let mut fan_count = 0u32;
    let mut fan_size = SizeClass::Small;
    let mut bpr_sum = 0.0f64;

    let mut hp_comp = 0u32;
    let mut lp_comp = 0u32;
    let mut hp_pr_sum = 0.0;
    let mut lp_pr_sum = 0.0;
    let mut hp_hi_pr = 0u32;
    let mut lp_hi_pr = 0u32;

    let mut comb_count = 0u32;
    let mut core_size = SizeClass::Small;
    let mut fuel_trim_sum = 0.0f64;
    let mut spool_rate_sum = 0.0;

    let mut hp_turb = 0u32;
    let mut lp_turb = 0u32;
    let mut turbs: Vec<(SizeClass, JetSpool, u32)> = Vec::new();
    let mut max_lp_comp_dist: Option<u32> = None;
    let mut min_hp_comp_dist: Option<u32> = None;
    let mut max_hp_turb_dist: Option<u32> = None;
    let mut min_lp_turb_dist: Option<u32> = None;

    // Directed flow-order BFS from intakes (falling back to fans/compressors) for spool order checks.
    let mut flow_dist: HashMap<usize, u32> = HashMap::new();
    let mut fq: VecDeque<usize> = VecDeque::new();
    for seed_kind in [PartKind::Intake, PartKind::Fan, PartKind::Compressor] {
        for &i in members {
            if specs[i].unwrap().kind == seed_kind {
                flow_dist.insert(i, 0);
                fq.push_back(i);
            }
        }
        if !fq.is_empty() {
            break;
        }
    }
    while let Some(u) = fq.pop_front() {
        let d = flow_dist[&u];
        for &v in &flow_adj[u] {
            if !flow_dist.contains_key(&v) {
                flow_dist.insert(v, d + 1);
                fq.push_back(v);
            }
        }
    }

    let mut pto_count = 0u32;
    let mut pto_gear_sum = 0.0f64;
    let mut pto_gov_sum = 0.0f64;

    let mut ab_count = 0u32;
    let mut ab_boost_sum = 0.0f64;
    let mut plume_style = 0u8;
    let mut plume_scale = 1.0;

    let mut duct_count = 0u32;
    let mut bend_count = 0u32;
    let mut splitter_count = 0u32;

    let mut nozzles = Vec::new();
    let mut comp_ptrs = Vec::with_capacity(members.len());
    let mut part_specs = Vec::with_capacity(members.len());
    let mut part_voxels = Vec::with_capacity(members.len());

    for &i in members {
        let n = &nodes[i];
        let s = specs[i].unwrap();
        let m = n.mark;
        comp_ptrs.push(n.comp_ptr);
        part_specs.push((n.comp_ptr, s));
        part_voxels.push((n.body, n.pos));

        match s.kind {
            PartKind::Intake => {
                if intake_count == 0 || s.size > intake_size {
                    intake_size = s.size;
                    intake_type = if s.is_block_variant() {
                        JetIntakeType::Airliner
                    } else {
                        m.intake_for_size(s.size)
                    };
                    intake_label = intake_type.label();
                    intake_pos = n.pos;
                    forward_grid_dir = grid_unit(&n.rot, [0, -1, 0]);
                }
                intake_count += 1;
            }
            PartKind::Fan => {
                if fan_count == 0 || s.size > fan_size {
                    fan_size = s.size;
                }
                fan_count += 1;
                bpr_sum += m.bpr() as f64;
            }
            PartKind::Compressor => {
                if comb_count == 0 && s.size > core_size {
                    core_size = s.size;
                }
                let cnt = u32::from(m.comp_stages());
                let pr = f64::from(m.stage_pr_x100) / 100.0;
                let dist = flow_dist.get(&i).copied();
                match m.spool {
                    JetSpool::Hp => {
                        hp_comp += cnt;
                        hp_pr_sum += pr * f64::from(cnt);
                        if pr >= 1.33 {
                            hp_hi_pr += cnt;
                        }
                        if let Some(d) = dist {
                            min_hp_comp_dist = Some(min_hp_comp_dist.map_or(d, |cur| cur.min(d)));
                        }
                    }
                    JetSpool::Lp => {
                        lp_comp += cnt;
                        lp_pr_sum += pr * f64::from(cnt);
                        if pr >= 1.33 {
                            lp_hi_pr += cnt;
                        }
                        if let Some(d) = dist {
                            max_lp_comp_dist = Some(max_lp_comp_dist.map_or(d, |cur| cur.max(d)));
                        }
                    }
                }
            }
            PartKind::Combustor => {
                if !has_core_body || s.size > core_size {
                    core_body = n.body;
                    has_core_body = true;
                }
                if comb_count == 0 || s.size > core_size {
                    core_size = s.size;
                }
                comb_count += 1;
                fuel_trim_sum += m.fuel_trim() as f64;
                spool_rate_sum += f64::from(m.spool_rate_x100) / 100.0;
            }
            PartKind::Turbine => {
                let st = u32::from(m.turb_stages());
                let dist = flow_dist.get(&i).copied();
                turbs.push((s.size, m.spool, st));
                match m.spool {
                    JetSpool::Hp => {
                        hp_turb += st;
                        if let Some(d) = dist {
                            max_hp_turb_dist = Some(max_hp_turb_dist.map_or(d, |cur| cur.max(d)));
                        }
                    }
                    JetSpool::Lp => {
                        lp_turb += st;
                        if let Some(d) = dist {
                            min_lp_turb_dist = Some(min_lp_turb_dist.map_or(d, |cur| cur.min(d)));
                        }
                    }
                }
            }
            PartKind::Pto => {
                pto_count += 1;
                pto_gear_sum += m.gear_ratio() as f64;
                pto_gov_sum += m.gov_rps_f32() as f64;
            }
            PartKind::Afterburner => {
                if ab_count == 0 {
                    plume_style = m.plume.index() as u8;
                    plume_scale = m.plume_scale();
                }
                ab_count += 1;
                ab_boost_sum += m.reheat_boost() as f64;
            }
            PartKind::NozzleVar => {
                let style = m.nozzle_style.clamp_for_size(s.size);
                let off = m.nozzle_offset_m();
                let width_voxels = s.size.nozzle_width_voxels(m.nozzle_size_extra);
                nozzles.push(NozzleInfo {
                    node_index: n.index,
                    comp_ptr: n.comp_ptr,
                    body: n.body,
                    label: style.label(),
                    size: s.size,
                    width_voxels,
                    is_tvc: false,
                    tvc_style: None,
                    is_2d_tvc: false,
                    allow_vtol: false,
                    mode: style.mode(),
                    vec_mode: JetVectorMode::Pitch2D,
                    max_angle_deg: 0.0,
                    exit_offset_y: SizeClass::nozzle_exit_y_for_width(width_voxels),
                    offset_m: [off[0] as f64, off[1] as f64, off[2] as f64],
                    cant_pitch_rad: (m.nozzle_cant_pitch_deg() as f64).to_radians(),
                    cant_yaw_rad: (m.nozzle_cant_yaw_deg() as f64).to_radians(),
                    mirror: n.mirror,
                    pos: n.pos,
                    rot: n.rot,
                    exhaust_grid_dir: grid_unit(&n.rot, [0, 1, 0]),
                    pitch_grid_axis: grid_unit(&n.rot, [1, 0, 0]),
                    yaw_grid_axis: grid_unit(&n.rot, [0, 0, 1]),
                });
            }
            PartKind::NozzleTvc => {
                let style = m.tvc_style.clamp_for_size(s.size);
                let vec_mode = if style.is_2d() {
                    JetVectorMode::Pitch2D
                } else {
                    let vm = m.vec_mode.unwrap_or_else(|| style.default_vec_mode());
                    if !style.allow_vtol() && vm == JetVectorMode::Vtol90 {
                        style.default_vec_mode()
                    } else {
                        vm
                    }
                };
                let off = m.nozzle_offset_m();
                let width_voxels = s.size.nozzle_width_voxels(m.nozzle_size_extra);
                nozzles.push(NozzleInfo {
                    node_index: n.index,
                    comp_ptr: n.comp_ptr,
                    body: n.body,
                    label: style.label(),
                    size: s.size,
                    width_voxels,
                    is_tvc: true,
                    tvc_style: Some(style),
                    is_2d_tvc: style.is_2d(),
                    allow_vtol: style.allow_vtol(),
                    mode: JetNozzleMode::VariableCd,
                    vec_mode,
                    max_angle_deg: m.max_angle_deg() as f64,
                    exit_offset_y: SizeClass::nozzle_exit_y_for_width(width_voxels),
                    offset_m: [off[0] as f64, off[1] as f64, off[2] as f64],
                    cant_pitch_rad: (m.nozzle_cant_pitch_deg() as f64).to_radians(),
                    cant_yaw_rad: (m.nozzle_cant_yaw_deg() as f64).to_radians(),
                    mirror: n.mirror,
                    pos: n.pos,
                    rot: n.rot,
                    exhaust_grid_dir: grid_unit(&n.rot, [0, 1, 0]),
                    pitch_grid_axis: grid_unit(&n.rot, [1, 0, 0]),
                    yaw_grid_axis: grid_unit(&n.rot, [0, 0, 1]),
                });
            }
            PartKind::Duct => duct_count += 1,
            PartKind::Bend => bend_count += 1,
            PartKind::Splitter => splitter_count += 1,
            PartKind::Adapter | PartKind::FlexDuct => {}
        }
    }

    let exhaust_pos = nozzles
        .first()
        .map(|z| z.pos)
        .unwrap_or_else(|| nodes[*members.last().unwrap()].pos);
    if intake_count == 0 {
        if let Some(nz) = nozzles.first() {
            forward_grid_dir = -nz.exhaust_grid_dir;
        }
    }

    // Per-size turbine work capacity normalized to core gas flow.
    let mut hp_turb_cap = 0.0f64;
    let mut lp_turb_cap = 0.0f64;
    for (t_size, spool, st) in turbs {
        let unit = (t_size.thrust_scale() / core_size.thrust_scale()).clamp(0.02, 1.25);
        match spool {
            JetSpool::Hp => hp_turb_cap += st as f64 * unit,
            JetSpool::Lp => lp_turb_cap += st as f64 * unit,
        }
    }
    let comp_order_inverted =
        matches!((max_lp_comp_dist, min_hp_comp_dist), (Some(lp_d), Some(hp_d)) if lp_d > hp_d);
    let turb_order_inverted =
        matches!((max_hp_turb_dist, min_lp_turb_dist), (Some(hp_d), Some(lp_d)) if hp_d > lp_d);

    // Topology validation and clear diagnostic messages.
    let mut diagnostics = extra_diags;
    let total_comp = hp_comp + lp_comp;
    let total_turb = hp_turb + lp_turb;

    if members.len() == 1 {
        let s = specs[members[0]].unwrap();
        diagnostics.push(Diagnostic {
            fatal: true,
            message: format!("Unconnected {}", s.kind.display_name()),
        });
    } else {
        if intake_count == 0 {
            diagnostics.push(Diagnostic { fatal: true, message: "No intake".into() });
        }
        if total_comp == 0 {
            diagnostics.push(Diagnostic { fatal: true, message: "No compressor".into() });
        }
        if comb_count == 0 {
            diagnostics.push(Diagnostic { fatal: true, message: "No combustor".into() });
        }
        if total_turb == 0 {
            diagnostics.push(Diagnostic { fatal: true, message: "No turbine".into() });
        }
        if nozzles.is_empty() && pto_count == 0 {
            diagnostics.push(Diagnostic { fatal: true, message: "No exhaust nozzle or PTO".into() });
        }
        if hp_comp > 16 {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "Over 16 High Pressure compressor stages (diminishing returns)".into(),
            });
        }
        if comp_order_inverted {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "Low Pressure compressor must be in front of High Pressure compressor (severe surge & efficiency loss)".into(),
            });
        }
        if turb_order_inverted {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "Core Shaft turbine should be in front of Fan Shaft turbine (heavy efficiency loss)".into(),
            });
        }
        if hp_comp > 0 && hp_turb == 0 && lp_turb > 0 {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "No Core Shaft turbine; switch a turbine to Core Shaft".into(),
            });
        }
        if (fan_count > 0 || lp_comp > 0) && lp_turb == 0 && hp_turb > 0 {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "Add a Fan Shaft turbine to drive the fan/LP spool".into(),
            });
        }
        if ab_count > 0 && nozzles.is_empty() {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: "Afterburner has no downstream nozzle".into(),
            });
        }
    }

    let valid = !diagnostics.iter().any(|d| d.fatal);
    let primary_nozzle = nozzles.first();
    let base_duct_loss = (duct_count as f64 * 0.004
        + bend_count as f64 * 0.015
        + splitter_count as f64 * 0.025)
        .min(0.25);
    let flex_loss: f64 = flex_links.iter().map(|l| l.bench_loss).sum();
    let duct_loss = (base_duct_loss + flex_loss).min(0.30);

    let spec = EngineSpec {
        core_size,
        intake_size: if intake_count > 0 { intake_size } else { core_size },
        intake_type,
        has_fan: fan_count > 0,
        fan_size: if fan_count > 0 { fan_size } else { core_size },
        bpr: if fan_count > 0 { bpr_sum / fan_count as f64 } else { 0.0 },
        hp_comp_stages: hp_comp,
        lp_comp_stages: lp_comp,
        hp_avg_stage_pr: if hp_comp > 0 { hp_pr_sum / hp_comp as f64 } else { 1.26 },
        lp_avg_stage_pr: if lp_comp > 0 { lp_pr_sum / lp_comp as f64 } else { 1.26 },
        hp_high_pr: hp_hi_pr,
        lp_high_pr: lp_hi_pr,
        hp_turb_stages: hp_turb,
        lp_turb_stages: lp_turb,
        hp_turb_cap,
        lp_turb_cap,
        comp_order_inverted,
        turb_order_inverted,
        fuel_trim: if comb_count > 0 { fuel_trim_sum / comb_count as f64 } else { 1.0 },
        spool_rate: if comb_count > 0 { spool_rate_sum / comb_count as f64 } else { 1.0 },
        has_pto: pto_count > 0,
        pto_gear_ratio: if pto_count > 0 { pto_gear_sum / pto_count as f64 } else { 1.0 },
        pto_gov_rps: if pto_count > 0 { pto_gov_sum / pto_count as f64 } else { 20.0 },
        has_ab: ab_count > 0,
        ab_boost: if ab_count > 0 { ab_boost_sum / ab_count as f64 } else { 1.6 },
        plume_style,
        plume_scale,
        nozzle_count: nozzles.len() as u32,
        nozzle_mode: primary_nozzle.map_or(JetNozzleMode::VariableCd, |n| n.mode),
        is_tvc: primary_nozzle.is_some_and(|n| n.is_tvc),
        vec_mode: primary_nozzle.map_or(JetVectorMode::Pitch2D, |n| n.vec_mode),
        max_angle_deg: primary_nozzle.map_or(20.0, |n| n.max_angle_deg),
        duct_loss,
        valid,
    };

    if members.len() > 1 && total_turb > 0 {
        let (hp_c, hp_n) = spec.hp_turb_load();
        if hp_n > 0.0 && hp_turb > 0 && hp_c < hp_n * 0.92 {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: format!(
                    "Core Shaft turbine undersized ({hp_c:.1} / {hp_n:.1} stages needed; low N2 & high EGT)"
                ),
            });
        }
        let (lp_c, lp_n) = spec.lp_turb_load();
        if lp_n > 0.0 && lp_turb > 0 && lp_c < lp_n * 0.92 {
            diagnostics.push(Diagnostic {
                fatal: false,
                message: format!(
                    "Fan Shaft turbine undersized ({lp_c:.1} / {lp_n:.1} stages needed; low N1 & high EGT)"
                ),
            });
        }
    }

    let static_spec = spec.predict_static();
    let node_indices: Vec<usize> = members.iter().map(|&i| nodes[i].index).collect();

    let body = core_body;
    EngineAssembly {
        engine_key: key,
        body,
        core_body,
        node_indices,
        comp_ptrs,
        part_specs,
        part_voxels,
        nozzles,
        base_duct_loss,
        flex_links,
        intake_label,
        intake_pos,
        exhaust_pos,
        forward_grid_dir,
        spec,
        static_spec,
        diagnostics,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::IDENTITY;

    fn node(index: usize, def: &str, pos: [i32; 3], rot: [i32; 9], mark: JetMark) -> NodeInput {
        NodeInput { index, comp_ptr: index + 1000, def: def.into(), pos, rot, body: 0, mirror: 0, mark }
    }

    #[test]
    fn straight_3x3_afterburning_turbojet_with_ramp_and_f119_assembles() {
        use crate::marks::JetTvcStyle;
        let ramp = JetMark { intake: Some(JetIntakeType::VariableRamp), ..Default::default() };
        let comp = JetMark { comp_stages: 4, stage_pr_x100: 136, ..Default::default() };
        let comb = JetMark { spool_rate_x100: 140, ..Default::default() };
        let ab = JetMark { plume: crate::marks::JetPlumeStyle::WhiteBlue, plume_scale_x100: 125, ..Default::default() };
        let f119 = JetMark { tvc_style: JetTvcStyle::F119, ..Default::default() };
        // 3x3 lengths: intake=2, comp=2, comp=2, comb=2, turb=2, ab=4, nozzle=3.
        let nodes = vec![
            node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, ramp),
            node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, JetMark::default()),
            node(2, "aj_compressor_3x3", [0, 4, 0], IDENTITY, comp),
            node(3, "aj_combustor_3x3", [0, 6, 0], IDENTITY, comb),
            node(4, "aj_turbine_3x3", [0, 8, 0], IDENTITY, JetMark::default()),
            node(5, "aj_afterburner_3x3", [0, 10, 0], IDENTITY, ab),
            node(6, "aj_nozzle_tvc_3x3", [0, 14, 0], IDENTITY, f119),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 1);
        let a = &asms[0];
        assert!(a.spec.valid, "diagnostics: {:?}", a.diagnostics);
        assert_eq!(a.spec.intake_type, JetIntakeType::VariableRamp);
        assert_eq!(a.intake_label, "Variable Ramp");
        assert_eq!(a.spec.hp_comp_stages, 8);
        assert!((a.spec.hp_avg_stage_pr - 1.31).abs() < 1e-9);
        assert_eq!(a.spec.hp_high_pr, 4);
        assert_eq!(a.spec.spool_rate, 1.4);
        assert_eq!((a.spec.plume_style, a.spec.plume_scale), (3, 1.25));
        assert!(a.spec.has_ab);
        assert!(a.spec.is_tvc);
        assert_eq!(a.spec.vec_mode, JetVectorMode::Pitch2D);
        assert_eq!(a.nozzles[0].label, "P&W F119 (2D)");
        assert_eq!(a.nozzles[0].exit_offset_y, 0.625);
        assert!(a.static_spec.wet_thrust_kn > a.static_spec.dry_thrust_kn * 1.3);
    }

    #[test]
    fn small_parts_resolve_unsupported_styles_before_simulation() {
        let mark = JetMark {
            intake: Some(JetIntakeType::ShockCone),
            nozzle_style: crate::marks::JetNozzleStyle::F100,
            tvc_style: JetTvcStyle::F119,
            ..Default::default()
        };
        let build = |nozzle: &str| {
            let nodes = [
                node(0, "aj_intake_1x1", [0, 0, 0], IDENTITY, mark),
                node(1, "aj_compressor_1x1", [0, 1, 0], IDENTITY, mark),
                node(2, "aj_combustor_1x1", [0, 2, 0], IDENTITY, mark),
                node(3, "aj_turbine_1x1", [0, 3, 0], IDENTITY, mark),
                node(4, nozzle, [0, 4, 0], IDENTITY, mark),
            ];
            analyze_nodes(&nodes).pop().unwrap()
        };
        let jet = build("aj_nozzle_var_1x1");
        assert_eq!(jet.spec.intake_type, JetIntakeType::Pitot);
        assert_eq!(jet.spec.nozzle_mode, JetNozzleMode::Convergent);
        let tvc = build("aj_nozzle_tvc_1x1");
        assert_eq!(tvc.nozzles[0].tvc_style, Some(JetTvcStyle::Gimbal));
        assert_eq!(tvc.spec.vec_mode, JetVectorMode::Vtol90);
    }

    #[test]
    fn nozzle_styles_determine_operating_modes() {
        use crate::marks::{JetNozzleStyle, JetTvcStyle};
        let build = |nozzle: &str, nm: JetMark| {
            let dsi = JetMark { intake: Some(JetIntakeType::Dsi), ..Default::default() };
            let nodes = vec![
                node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, dsi),
                node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, JetMark::default()),
                node(2, "aj_combustor_3x3", [0, 4, 0], IDENTITY, JetMark::default()),
                node(3, "aj_turbine_3x3", [0, 6, 0], IDENTITY, JetMark::default()),
                node(4, nozzle, [0, 8, 0], IDENTITY, nm),
            ];
            analyze_nodes(&nodes).pop().unwrap()
        };
        let al31 = build("aj_nozzle_tvc_3x3", JetMark { tvc_style: JetTvcStyle::Al31, ..Default::default() });
        assert_eq!(al31.spec.intake_type, JetIntakeType::Dsi);
        assert_eq!(al31.spec.nozzle_mode, JetNozzleMode::VariableCd);
        assert_eq!(al31.spec.vec_mode, JetVectorMode::Full3D);

        let f135 = build("aj_nozzle_tvc_3x3", JetMark { tvc_style: JetTvcStyle::F135, ..Default::default() });
        assert_eq!(f135.spec.nozzle_mode, JetNozzleMode::VariableCd);
        assert_eq!(f135.spec.vec_mode, JetVectorMode::Vtol90);

        let plain = build("aj_nozzle_var_3x3", JetMark::default());
        assert_eq!(plain.spec.nozzle_mode, JetNozzleMode::Convergent);
        let shaft = build("aj_nozzle_var_3x3", JetMark { nozzle_style: JetNozzleStyle::Industrial, ..Default::default() });
        assert_eq!(shaft.spec.nozzle_mode, JetNozzleMode::Turboshaft);

        let f100 = build("aj_nozzle_var_3x3", JetMark { nozzle_style: JetNozzleStyle::F100, ..Default::default() });
        assert_eq!(f100.spec.nozzle_mode, JetNozzleMode::VariableCd);
        assert!(!f100.spec.is_tvc);
    }

    #[test]
    fn high_bypass_5x5_to_3x3_turbofan_connects_directly_without_adapter() {
        let lp_turb_m = JetMark { spool: JetSpool::Lp, turb_stages: 3, ..Default::default() };
        // 5x5 intake=2 (0..1), 5x5 fan=2 (2..3), directly bolted to 3x3 core (2 vox each).
        let nodes = vec![
            node(0, "aj_intake_5x5", [0, 0, 0], IDENTITY, JetMark::default()),
            node(1, "aj_fan_5x5", [0, 2, 0], IDENTITY, JetMark::default()),
            node(2, "aj_compressor_3x3", [0, 4, 0], IDENTITY, JetMark::default()),
            node(3, "aj_compressor_3x3", [0, 6, 0], IDENTITY, JetMark::default()),
            node(4, "aj_combustor_3x3", [0, 8, 0], IDENTITY, JetMark::default()),
            node(5, "aj_turbine_3x3", [0, 10, 0], IDENTITY, JetMark::default()),
            node(6, "aj_turbine_3x3", [0, 12, 0], IDENTITY, lp_turb_m),
            node(7, "aj_nozzle_var_3x3", [0, 14, 0], IDENTITY, JetMark::default()),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 1);
        let a = &asms[0];
        assert!(a.spec.valid, "diagnostics: {:?}", a.diagnostics);
        assert!(a.spec.has_fan);
        assert_eq!(a.spec.fan_size, SizeClass::Large);
        assert_eq!(a.spec.core_size, SizeClass::Medium);
        let d = SizeClass::Large.bore_diameter_m() / SizeClass::Medium.bore_diameter_m();
        let expected_bpr = 1.23 * d * d - 1.0;
        assert!((a.spec.effective_bpr() - expected_bpr).abs() < 1e-6);
        assert!(a.diagnostics.is_empty(), "expected clean dual-spool turbofan: {:?}", a.diagnostics);
    }

    fn check_widebody_turbofan(front: SizeClass, core: SizeClass, block: bool) {
        let fl = front.label();
        let (intake_id, fan_id, intake) = if block {
            // A saved style must not override the block intake's fixed recovery.
            let mark = JetMark { intake: Some(JetIntakeType::Pitot), ..Default::default() };
            (format!("aj_intake_block_{fl}"), format!("aj_fan_block_{fl}"), mark)
        } else {
            (format!("aj_intake_{fl}"), format!("aj_fan_{fl}"), JetMark::default())
        };
        let hp_turb = JetMark { spool: JetSpool::Hp, turb_stages: 3, ..Default::default() };
        let lp_turb = JetMark { spool: JetSpool::Lp, turb_stages: 6, ..Default::default() };
        let comp_lp = JetMark { spool: JetSpool::Lp, comp_stages: 3, stage_pr_x100: 132, ..Default::default() };
        let comp_hp = JetMark { spool: JetSpool::Hp, comp_stages: 10, stage_pr_x100: 132, ..Default::default() };
        let fan_y = lookup(&intake_id).unwrap().ports[0].offset[1] + 1;
        let comp_y = fan_y + lookup(&fan_id).unwrap().ports[1].offset[1] + 1;
        let suffix = core.label();
        // Fan bolts directly to the smaller core with LP compressor in front of HP compressor.
        let nodes = [
            node(0, &intake_id, [0, 0, 0], IDENTITY, intake),
            node(1, &fan_id, [0, fan_y, 0], IDENTITY, JetMark::default()),
            node(2, &format!("aj_compressor_{suffix}"), [0, comp_y, 0], IDENTITY, comp_lp),
            node(3, &format!("aj_compressor_{suffix}"), [0, comp_y + 2, 0], IDENTITY, comp_hp),
            node(4, &format!("aj_combustor_{suffix}"), [0, comp_y + 4, 0], IDENTITY, JetMark::default()),
            node(5, &format!("aj_turbine_{suffix}"), [0, comp_y + 6, 0], IDENTITY, hp_turb),
            node(6, &format!("aj_turbine_{suffix}"), [0, comp_y + 8, 0], IDENTITY, lp_turb),
            node(7, &format!("aj_nozzle_var_{suffix}"), [0, comp_y + 10, 0], IDENTITY, JetMark::default()),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 1, "{fl}->{suffix}");
        let a = &asms[0];
        assert!(a.spec.valid && a.diagnostics.is_empty(), "{fl}->{suffix}: {:?}", a.diagnostics);
        assert_eq!(a.spec.intake_type, JetIntakeType::Airliner);
        assert_eq!(a.spec.intake_size, front);
        assert!(a.spec.has_fan);
        assert_eq!(a.spec.fan_size, front);
        assert_eq!(a.spec.core_size, core);
        assert_eq!((a.spec.hp_comp_stages, a.spec.lp_comp_stages), (10, 3));
        let d = front.bore_diameter_m() / core.bore_diameter_m();
        let expected_bpr = (1.23 * d * d - 1.0).clamp(0.3, 18.0);
        assert!((a.spec.effective_bpr() - expected_bpr).abs() < 1e-6);
    }

    #[test]
    fn widebody_7x7_to_5x5_turbofan_assembles() {
        check_widebody_turbofan(SizeClass::Huge, SizeClass::Large, false);
    }

    #[test]
    fn block_7x7_to_5x5_turbofan_assembles_with_airliner_recovery() {
        check_widebody_turbofan(SizeClass::Huge, SizeClass::Large, true);
    }

    #[test]
    fn widebody_7x7_to_3x3_turbofan_assembles() {
        check_widebody_turbofan(SizeClass::Huge, SizeClass::Medium, false);
    }

    #[test]
    fn widebody_9x9_11x11_13x13_turbofans_assemble() {
        check_widebody_turbofan(SizeClass::Wide, SizeClass::Large, false);
        check_widebody_turbofan(SizeClass::Wide, SizeClass::Medium, true);
        check_widebody_turbofan(SizeClass::Jumbo, SizeClass::Large, false);
        check_widebody_turbofan(SizeClass::Jumbo, SizeClass::Large, true);
        check_widebody_turbofan(SizeClass::Mega, SizeClass::Large, false);
        check_widebody_turbofan(SizeClass::Mega, SizeClass::Large, true);
    }

    #[test]
    fn inverted_spool_order_and_undersized_turbines_report_warnings() {
        let lp_comp = JetMark { spool: JetSpool::Lp, comp_stages: 3, ..Default::default() };
        let hp_comp = JetMark { spool: JetSpool::Hp, comp_stages: 6, ..Default::default() };
        let hp_turb = JetMark { spool: JetSpool::Hp, turb_stages: 2, ..Default::default() };
        let lp_turb = JetMark { spool: JetSpool::Lp, turb_stages: 2, ..Default::default() };
        // HP compressor in front of LP compressor + LP turbine in front of HP turbine.
        let inverted = vec![
            node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, JetMark::default()),
            node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, hp_comp),
            node(2, "aj_compressor_3x3", [0, 4, 0], IDENTITY, lp_comp),
            node(3, "aj_combustor_3x3", [0, 6, 0], IDENTITY, JetMark::default()),
            node(4, "aj_turbine_3x3", [0, 8, 0], IDENTITY, lp_turb),
            node(5, "aj_turbine_3x3", [0, 10, 0], IDENTITY, hp_turb),
            node(6, "aj_nozzle_var_3x3", [0, 12, 0], IDENTITY, JetMark::default()),
        ];
        let a = analyze_nodes(&inverted).pop().unwrap();
        assert!(a.spec.valid, "inverted spool order should warn rather than block ignition");
        assert!(a.spec.comp_order_inverted);
        assert!(a.spec.turb_order_inverted);
        assert!(a.diagnostics.iter().any(|d| !d.fatal && d.message.contains("Low Pressure compressor")));
        assert!(a.diagnostics.iter().any(|d| !d.fatal && d.message.contains("Core Shaft turbine")));

        // 13x13 fan bolted to a 1x1 core with a 1x1 LP turbine must flag severely undersized LP turbine.
        let giant_on_tiny = vec![
            node(0, "aj_intake_13x13", [0, 0, 0], IDENTITY, JetMark::default()),
            node(1, "aj_fan_13x13", [0, 3, 0], IDENTITY, JetMark::default()),
            node(2, "aj_compressor_1x1", [0, 6, 0], IDENTITY, JetMark::default()),
            node(3, "aj_combustor_1x1", [0, 7, 0], IDENTITY, JetMark::default()),
            node(4, "aj_turbine_1x1", [0, 8, 0], IDENTITY, hp_turb),
            node(5, "aj_turbine_1x1", [0, 9, 0], IDENTITY, JetMark { spool: JetSpool::Lp, turb_stages: 6, ..Default::default() }),
            node(6, "aj_nozzle_var_1x1", [0, 10, 0], IDENTITY, JetMark::default()),
        ];
        let b = analyze_nodes(&giant_on_tiny).pop().unwrap();
        assert!(b.spec.valid);
        assert!(b.diagnostics.iter().any(|d| !d.fatal && d.message.contains("Fan Shaft turbine undersized")));
        assert!(b.static_spec.max_egt_c > 1020.0, "overloaded tiny core should overheat EGT: {}", b.static_spec.max_egt_c);
    }

    #[test]
    fn size_mismatch_does_not_connect_without_adapter() {
        let nodes = vec![
            node(0, "aj_intake_5x5", [0, 0, 0], IDENTITY, JetMark::default()),
            node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, JetMark::default()),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 2, "5x5 and 3x3 should not connect without an adapter");
        assert!(asms.iter().all(|a| !a.spec.valid));
    }

    #[test]
    fn bend_and_splitter_connect_correctly() {
        let rot_y_to_z = [1, 0, 0, 0, 0, 1, 0, -1, 0];
        let cone = JetMark { intake: Some(JetIntakeType::ShockCone), ..Default::default() };
        // 3x3 intake (0..1) -> bend centered at (0,3,0) has inlet (0,2,0) & outlet (0,3,1) -> +Z parts len=2.
        let nodes = vec![
            node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, cone),
            node(1, "aj_bend_3x3", [0, 3, 0], IDENTITY, JetMark::default()),
            node(2, "aj_compressor_3x3", [0, 3, 2], rot_y_to_z, JetMark::default()),
            node(3, "aj_combustor_3x3", [0, 3, 4], rot_y_to_z, JetMark::default()),
            node(4, "aj_turbine_3x3", [0, 3, 6], rot_y_to_z, JetMark::default()),
            node(5, "aj_nozzle_var_3x3", [0, 3, 8], rot_y_to_z, JetMark::default()),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 1);
        assert!(asms[0].spec.valid, "bent duct engine should assemble: {:?}", asms[0].diagnostics);
        assert_eq!(asms[0].spec.intake_type, JetIntakeType::ShockCone);
    }

    #[test]
    fn missing_parts_report_clear_diagnostics() {
        let nodes = vec![
            node(0, "aj_compressor_3x3", [0, 0, 0], IDENTITY, JetMark::default()),
            node(1, "aj_turbine_3x3", [0, 2, 0], IDENTITY, JetMark::default()),
        ];
        let asms = analyze_nodes(&nodes);
        assert_eq!(asms.len(), 1);
        assert!(!asms[0].spec.valid);
        let msgs: Vec<&str> = asms[0].diagnostics.iter().map(|d| d.message.as_str()).collect();
        assert!(msgs.contains(&"No intake"));
        assert!(msgs.contains(&"No combustor"));
        assert!(msgs.contains(&"No exhaust nozzle or PTO"));
    }

    #[test]
    fn flex_duct_bridges_subgrid_nozzle_and_enforces_size_and_1to1() {
        let flip_y = [1, 0, 0, 0, -1, 0, 0, 0, -1];
        let mut noz_mark = JetMark::default();
        noz_mark.set_nozzle_off_x(0.125);
        noz_mark.set_nozzle_cant_pitch(-5.0);
        let nodes = vec![
            // Core on body 0: intake (0..1), comp (2..3), comb (4..5), turb (6..7), flex A at (0,8,0) facing +Y.
            NodeInput { body: 0, ..node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(2, "aj_combustor_3x3", [0, 4, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(3, "aj_turbine_3x3", [0, 6, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(4, "aj_flex_duct_3x3", [0, 8, 0], IDENTITY, JetMark::default()) },
            // Subgrid nozzle on body 1: flex B at (2,11,0) facing -Y (flipped so -Y port faces +Y onto nozzle inlet at (2,12,0)).
            NodeInput { body: 1, ..node(5, "aj_flex_duct_3x3", [2, 11, 0], flip_y, JetMark::default()) },
            NodeInput { body: 1, ..node(6, "aj_nozzle_var_3x3", [2, 12, 0], IDENTITY, noz_mark) },
            // Extra unlinked 1x1 flex duct (size mismatch test) and second 3x3 nozzle (1-to-1 test).
            NodeInput { body: 2, ..node(7, "aj_flex_duct_1x1", [6, 11, 0], flip_y, JetMark::default()) },
            NodeInput { body: 3, ..node(8, "aj_flex_duct_3x3", [-2, 11, 0], flip_y, JetMark::default()) },
            NodeInput { body: 3, ..node(9, "aj_nozzle_var_3x3", [-2, 12, 0], IDENTITY, JetMark::default()) },
        ];
        let links = [
            ([0, 8, 0], [2, 11, 0]),  // valid 3x3 <-> 3x3 across bodies 0 and 1
            ([0, 8, 0], [6, 11, 0]),  // size mismatch 3x3 <-> 1x1
            ([0, 8, 0], [-2, 11, 0]), // second link on already-used flex A (rejected by 1-to-1)
        ];
        let asms = analyze_nodes_with_links(&nodes, &links);
        let main = asms.iter().find(|a| a.spec.valid).expect("bridged engine should be valid");
        assert_eq!(main.core_body, 0);
        assert_eq!(main.nozzles.len(), 1, "1-to-1 rule must block second nozzle without a splitter");
        assert_eq!(main.nozzles[0].body, 1);
        assert!((main.nozzles[0].offset_m[0] - 0.125).abs() < 1e-6);
        assert!((main.nozzles[0].cant_pitch_rad.to_degrees() + 5.0).abs() < 1e-4);
        assert_eq!(main.flex_links.len(), 1);
        assert!(main.spec.duct_loss > 0.01);
        assert!(main.diagnostics.iter().any(|d| d.message.contains("size mismatch")));
        assert!(main.diagnostics.iter().any(|d| d.message.contains("only 1 Rope link")));

        // Same-direction collars (both IDENTITY, aligned with airflow) must also connect cleanly
        // with identical low bend loss.
        let aligned = vec![
            NodeInput { body: 0, ..node(0, "aj_intake_3x3", [0, 0, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(1, "aj_compressor_3x3", [0, 2, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(2, "aj_combustor_3x3", [0, 4, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(3, "aj_turbine_3x3", [0, 6, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 0, ..node(4, "aj_flex_duct_3x3", [0, 8, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 1, ..node(5, "aj_flex_duct_3x3", [2, 11, 0], IDENTITY, JetMark::default()) },
            NodeInput { body: 1, ..node(6, "aj_nozzle_var_3x3", [2, 12, 0], IDENTITY, noz_mark) },
        ];
        let asms_aligned = analyze_nodes_with_links(&aligned, &[([0, 8, 0], [2, 11, 0])]);
        assert_eq!(asms_aligned.len(), 1);
        assert!(asms_aligned[0].spec.valid);
        assert!((asms_aligned[0].spec.duct_loss - main.spec.duct_loss).abs() < 1e-6);
    }
}
