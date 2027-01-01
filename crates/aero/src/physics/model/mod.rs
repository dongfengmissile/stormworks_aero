//! The analysed vehicle: voxels + body sections + wing panels + mass, and the
//! editor simulations built on it (FAR `InstantConditionSim`, `SweepSim`,
//! `StabilityDerivCalculator`, `StabilityDerivApproxSim`; GPLv3).

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use crate::physics::body::{aero_pos, BodyAero};
use crate::defs::Library;
use crate::math::{v3, V3};
use crate::vehicle::Comp;
pub use crate::joints::{all_joint_links, joint_links, track_travel, turned_round, JointLink};

/// The workbench joint settings the mechanisms plugin holds, by the joint's parent half position.
#[derive(Clone, Debug, Default)]
pub struct JointSettings {
    /// Turning joints, degrees.
    pub angles: HashMap<[i32; 3], f64>,
    /// Sliding joints, metres.
    pub offsets: HashMap<[i32; 3], f64>,
    /// Parts whose sub-grid stays put.
    pub fixed: HashSet<[i32; 3]>,
}
use crate::voxel::{Grid, EMPTY, INTERIOR, VOXEL_M};
use crate::physics::wing::{build_panels, panel_forces, FoilKind, Key, Panel, Role, WingFlow, FIN_DEFAULT, MAX_DEFLECT};


mod atmo;
mod detect;
mod flex;
mod slipstream;
mod stability;
#[cfg(test)]
mod tests;

pub use atmo::{atmosphere, fan_thrust_lapse, ground_effect, jet_thrust_lapse, measure_step, turboshaft_flow_lapse, Atmo, G, SEA_LEVEL_RHO};
pub use flex::{FlexFollower, FlexRide};
pub use detect::{bare_role_blocks, drop_bare_roles, part_kind, wing_hues, PartKind, NUMBERED_HUES, PLAIN_HUES};
pub use slipstream::{blade_pitch, blade_pitch_for, drawn_pitch, drawn_pitch_for, stops_implicit, PropLive, PropOut, PropUnit, Slipstream, BLADE_PITCH_RAD, CYCLIC_RAD, ROTOR_PITCH_DOWN, ROTOR_PITCH_UP, TAIL_ROTOR_PITCH};
pub use stability::Stability;

use atmo::{body_flow, reynolds_per_m};
use detect::wing_groups;

/// A vehicle's own on/off settings (None: the global one).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Switches {
    /// Plugin flight model.
    pub fly: Option<bool>,
    /// Vortex ring state.
    pub vrs: Option<bool>,
    /// Plugin propellers and rotors (off: the game's own thrust and shaft load).
    pub props: Option<bool>,
    /// Ground effect.
    pub ground: Option<bool>,
    /// Jet thrust follows airspeed (`flight::JET_RAM`).
    pub jet: Option<bool>,
}

impl Switches {
    /// Each switch with its saved token, in saved order. A new switch is a field and a line here.
    pub fn tokens(&mut self) -> [(&'static str, &mut Option<bool>); 5] {
        [("fm", &mut self.fly), ("vrs", &mut self.vrs), ("pm", &mut self.props), ("ge", &mut self.ground), ("js", &mut self.jet)]
    }

    /// These choices, and `other`'s where there is none.
    pub fn or(mut self, mut other: Switches) -> Switches {
        for ((_, a), (_, b)) in self.tokens().into_iter().zip(other.tokens()) {
            *a = a.or(*b);
        }
        self
    }
}

/// User choices, keyed by component position (stored per part: `marks`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Designations {
    /// Grid positions of components marked as wing blocks.
    pub wings: HashSet<[i32; 3]>,
    /// Control role by component position: a vanilla control surface, or any block of a sub-grid.
    pub roles: HashMap<[i32; 3], Role>,
    /// Aerofoil (index into `wing::AEROFOILS`) of the panel holding this component.
    pub foils: HashMap<[i32; 3], usize>,
    /// Aerofoil of every other panel.
    pub default_foil: usize,
    /// Aerofoil of every other missile fin panel (None: `wing::FIN_DEFAULT`).
    pub default_fin: Option<usize>,
    /// Wing blocks marked as a separate wing, by wing number (1, 2, ...): each number forms its
    /// own panels and wing (for another aerofoil on part of a wing). Unmarked blocks are wing 0.
    pub splits: HashMap<[i32; 3], u32>,
    pub sw: Switches,
    /// Propeller/rotor blade width by component position, x the part's own.
    pub widths: HashMap<[i32; 3], f64>,
    /// Rotor mast tilt by position, degrees: + leans the shaft toward the part's +z
    /// (`bladepose::mast_lean`).
    pub tilts: HashMap<[i32; 3], f64>,
    /// Rotor hub type by position (else auto, `prop::Prop::hub_spring`).
    pub hubs: HashMap<[i32; 3], crate::physics::prop::Hub>,
    /// Tail rotor head by position (else by blade count, `marks::TailStyle::of`).
    pub tail_styles: HashMap<[i32; 3], crate::marks::TailStyle>,
    /// Rotor blade stiffness by position, x a typical blade's.
    pub stiffness: HashMap<[i32; 3], f64>,
    /// Rotor lag damping by position, x the hub's own (`lag::Params`).
    pub lag_damping: HashMap<[i32; 3], f64>,
    /// Vehicle-wide wing stiffness, x the default (None: 1x).
    pub flex_stiffness: Option<f64>,
    /// Aircraft Propeller look and thrust line by position.
    pub prop_styles: HashMap<[i32; 3], crate::marks::PropStyle>,
    /// Modular jet part configuration by position.
    pub jet_marks: HashMap<[i32; 3], crate::marks::JetMark>,
}

impl Designations {
    pub fn default_section(&self, kind: FoilKind) -> usize {
        match kind {
            FoilKind::Wing => Some(self.default_foil).filter(|&f| kind.accepts(f)).unwrap_or(0),
            FoilKind::Fin => self.default_fin.filter(|&f| kind.accepts(f)).unwrap_or(FIN_DEFAULT),
        }
    }

    /// Wing stiffness multiplier (`marks::FLEX_STIFFNESS_RANGE`).
    pub fn flex_stiffness(&self) -> f64 {
        self.flex_stiffness.unwrap_or(1.0).clamp(0.1, 3.0)
    }
}

/// Whole wings: union of panels with face-adjacent cells (a wing and the surfaces hinged on it).

/// A vehicle body's pose and motion in the world, for `Model::live_forces`.
#[derive(Clone, Copy, Debug)]
pub struct LiveBody {
    pub origin: V3,
    pub rot: [V3; 3],
    pub trans: V3,
    /// Centre of mass, linear and angular velocity, wind: world frame.
    pub com: V3,
    pub vel: V3,
    pub omega: V3,
    pub wind: V3,
}

/// Velocity and spin of a body between two poses `dt` apart (centre of mass, body axes in world):
/// ω = ½ Σ aᵢ × ȧᵢ. For net clients, whose bodies are moved by the host's poses and carry no velocity.
pub fn pose_motion(com0: V3, rot0: &[V3; 3], com1: V3, rot1: &[V3; 3], dt: f64) -> (V3, V3) {
    let w = (0..3).fold(V3::ZERO, |a, i| a + rot0[i].cross(rot1[i] - rot0[i])) * (0.5 / dt);
    ((com1 - com0) * (1.0 / dt), w)
}

/// Aero body frame (x fwd, y right, z down) -> vehicle grid metres (x right, y up, z fwd).
fn aero_to_grid(p: V3) -> V3 {
    v3(p.y, -p.z, p.x)
}

pub(crate) fn grid_to_aero(g: V3) -> V3 {
    v3(g.z, g.x, -g.y)
}

impl LiveBody {
    /// World point of a model point: `(grid metres - origin)·rot + trans` (rows of `rot` are the
    /// images of the grid axes, as in the game's row-vector matrices).
    pub fn to_world(&self, p: V3) -> V3 {
        self.grid_dir_to_world(aero_to_grid(p) - self.origin) + self.trans
    }
    pub fn dir_to_world(&self, d: V3) -> V3 {
        self.grid_dir_to_world(aero_to_grid(d))
    }
    fn grid_dir_to_world(&self, g: V3) -> V3 {
        self.rot[0] * g.x + self.rot[1] * g.y + self.rot[2] * g.z
    }
    /// Grid metres (the vehicle file's voxel·0.25 frame) of a world point: inverse of `to_world` before the aero map.
    pub fn world_to_grid(&self, w: V3) -> V3 {
        self.world_dir_to_grid(w - self.trans) + self.origin
    }
    /// Aero-frame model point of a world point: inverse of `to_world`.
    pub fn to_aero(&self, w: V3) -> V3 {
        grid_to_aero(self.world_to_grid(w))
    }
    pub fn world_dir_to_grid(&self, w: V3) -> V3 {
        v3(self.rot[0].dot(w), self.rot[1].dot(w), self.rot[2].dot(w))
    }
    /// Inverse of `dir_to_world` (the rotation is orthonormal).
    pub fn dir_to_aero(&self, w: V3) -> V3 {
        grid_to_aero(v3(self.rot[0].dot(w), self.rot[1].dot(w), self.rot[2].dot(w)))
    }
    // The game's grid (x right, y up, z fwd) is left-handed and the aero frame right-handed:
    // the map between them is a mirror, so axial vectors (ω, torque) flip sign across it.
    pub fn axial_to_aero(&self, w: V3) -> V3 {
        -self.dir_to_aero(w)
    }
    pub fn axial_to_world(&self, a: V3) -> V3 {
        -self.dir_to_world(a)
    }
}

/// A force on body `body` at world point `at`, plus a torque (world frame).
#[derive(Clone, Copy, Debug)]
pub struct LiveForce {
    pub body: usize,
    pub force: V3,
    pub at: V3,
    pub torque: V3,
}


#[derive(Clone, Copy, Debug, Default)]
pub struct Cond {
    /// Angle of attack and sideslip, radians.
    pub alpha: f64,
    pub beta: f64,
    /// Body rates p, q, r (roll right, pitch up, yaw right), rad/s.
    pub rates: [f64; 3],
    pub mach: f64,
    pub alt: f64,
    /// Control commands −1..1 and flap 0..1.
    pub pitch: f64,
    pub roll: f64,
    pub yaw: f64,
    pub flap: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Coeffs {
    pub cl: f64,
    pub cd: f64,
    pub cm: f64,
    pub cy: f64,
    pub cn: f64,
    pub croll: f64,
    pub wing_cl: f64,
    pub wing_cd: f64,
    pub body_cl: f64,
    pub body_cd: f64,
}

/// Which live angle of the game deflects a panel (`flight::live_angle`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LiveSrc {
    /// Solid rocket fin pair A (else C).
    Rocket { a: bool },
    /// Type-18 fin / control surface (`comp+0x274`).
    Rudder,
}

/// A panel the game deflects live: component index, angle source, and the sign turning the
/// game's angle into this panel's deflection (`panel_forces`).
#[derive(Clone, Copy, Debug)]
pub struct FinLive {
    pub comp: usize,
    pub src: LiveSrc,
    pub sign: f64,
}

/// Sign of a game rotation about `axis` (part frame) as this panel's deflection: turn the chord
/// and see which way it tilts. `after_mirror`: the game turns the mesh after its mirror flags
/// (rudder_draw `v·F·R·C`) rather than before (solid_rocket_draw `v·R·F·C`). 0 = no tilt.
fn live_sign(c: &Comp, p: &Panel, axis: V3, after_mirror: bool) -> f64 {
    let lin = |v: V3| c.part_to_aero(v) - c.part_to_aero(V3::ZERO);
    let m = if after_mirror { c.mirror } else { 0 };
    let flip = |v: V3| v3(if m & 1 != 0 { -v.x } else { v.x }, if m & 2 != 0 { -v.y } else { v.y }, if m & 4 != 0 { -v.z } else { v.z });
    let e = [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)];
    let u_part = e.iter().fold(V3::ZERO, |a, &ei| a + ei * lin(ei).dot(p.u));
    let tilt = lin(flip(game_axis_angle(flip(u_part), axis, 0.01))).dot(p.n);
    if tilt.abs() < 1e-6 {
        0.0
    } else {
        -tilt.signum()
    }
}

/// A rocket fin piece (part frame; rocket axis y) that is a grid fin, its lattice face across the
/// flow: the same points with the face's sideways width turned to run along the rocket axis, a
/// planar fin of the face's area (the lattice's lift acts across the face like a planar fin's).
/// None for a planar fin, which lies along the axis already.
fn grid_face(pts: &[V3]) -> Option<Vec<V3>> {
    let n = pts.len().max(1) as f64;
    let mid = pts.iter().fold(V3::ZERO, |a, &p| a + p) * (1.0 / n);
    let y = v3(0.0, 1.0, 0.0);
    let r = v3(mid.x, 0.0, mid.z).norm();
    let w = y.cross(r);
    let span = |d: V3| pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.dot(d)), hi.max(p.dot(d))));
    let ((y0, y1), (w0, w1)) = (span(y), span(w));
    if !(r.len() > 0.5 && y1 - y0 < 0.5 * (w1 - w0)) {
        return None;
    }
    let (ym, wm) = ((y0 + y1) * 0.5, (w0 + w1) * 0.5);
    Some(pts.iter().map(|&p| r * p.dot(r) + w * wm + y * (ym + p.dot(w) - wm)).collect())
}

/// The game's `mat4_set_axis_angle_rotation` 0x179850 applied as a row vector (p·M).
fn game_axis_angle(p: V3, a: V3, t: f64) -> V3 {
    let (s, c) = t.sin_cos();
    let k = 1.0 - c;
    let r0 = v3(a.x * a.x * k + c, a.x * a.y * k + a.z * s, a.x * a.z * k - a.y * s);
    let r1 = v3(a.x * a.y * k - a.z * s, a.y * a.y * k + c, a.y * a.z * k + a.x * s);
    let r2 = v3(a.x * a.z * k + a.y * s, a.y * a.z * k - a.x * s, a.z * a.z * k + c);
    r0 * p.x + r1 * p.y + r2 * p.z
}

pub struct Model {
    pub comps: Vec<Comp>,
    pub grid: Grid,
    pub body: BodyAero,
    pub panels: Vec<Panel>,
    /// Panel index per grid cell (usize::MAX = none), for the voxel view.
    pub panel_of: Vec<usize>,
    /// Whole-wing id per panel: panels whose cells touch belong to one wing (wing + its ailerons/flaps).
    pub wing_of: Vec<usize>,
    /// Panel's wing number (`Designations::splits`; 0 unmarked).
    pub separate: Vec<u32>,
    /// Per panel: its wing's colour index (`wing_hues`): wings that touch or nearly touch
    /// never share one.
    pub wing_hue: Vec<usize>,
    /// Per panel: the rocket fin it is, deflected live by the game (`flight::live_angle`).
    pub fin_live: Vec<Option<FinLive>>,
    /// Per panel: the component of a missile fin made from its mesh (default section
    /// `Designations::default_fin`). These panels are not in `panel_of`: they share their cells
    /// with the part's body, which is not a wing.
    pub fin_comp: Vec<Option<u32>>,
    /// Component -> its first fin panel, and whether its fins are separate moving solids
    /// (`Grid::moving`; else the whole part stands for them in the views).
    pub fin_of: HashMap<u32, (usize, bool)>,
    pub mass: f64,
    pub com: V3,
    /// Ixx, Iyy, Izz, Ixy, Iyz, Ixz about the CoM, body frame, kg·m².
    pub inertia: [f64; 6],
    /// Largest horizontal planform per side, projected onto the body XY plane.
    pub main_wing_area: f64,
    /// All lifting surfaces, including tails and missile fins (zero on a bare body).
    pub lifting_area: f64,
    pub s_ref: f64,
    pub mac_ref: f64,
    pub b_ref: f64,
    /// Air propellers and rotors the plugin flies (`prop.rs`).
    pub props: Vec<PropUnit>,
    /// Bodies without lifting panels, each its own small fuselage (`bluff_forces`).
    pub bluff: Vec<Bluff>,
    /// The main body (the one with the most parts) and its head-on silhouette: per grid (x, y)
    /// column, whether its hull or a body with wings on it fills any cell along the length.
    pub main_body: usize,
    pub silhouette: Vec<bool>,
    /// Free wing tips, where the condensation trails start (`fx`).
    pub tips: Vec<crate::fx::TipSpec>,
    /// Joints carrying sub-grids, parent before child (`joint_links`).
    pub joints: Vec<JointLink>,
    /// Workbench pose per body (`posed`); empty: as built. Flight never sets it.
    pub poses: Vec<crate::pose::Pose>,
    /// Each joint's workbench setting (`pose::joint_settings`), set by `posed`.
    pub settings: Vec<f64>,
    /// Per-panel aeroelastic wing-flex structural specs (derived from voxel geometry).
    pub flex_specs: Vec<crate::physics::flex::WingFlexSpec>,
    /// Per-panel padded body-local vertex AABB `(bb_min, bb_max)` in metres for fast VBO pre-reject.
    pub flex_bb: Vec<([f32; 3], [f32; 3])>,
    /// Per-panel exact voxel set in grid coordinates (prevents swept wings pulling fuselage blocks).
    pub flex_voxels: Vec<Arc<HashSet<[i32; 3]>>>,
    /// Sub-grids (folding wingtips, pylons, pods) that ride rigidly on a flexing parent wing.
    pub flex_rides: Vec<FlexRide>,
    /// Control surfaces (flaps, ailerons, slats) that deform continuously along their parent wing's curve.
    pub flex_followers: Vec<FlexFollower>,
    /// Wing stiffness multiplier (`Designations::flex_stiffness`).
    pub flex_stiffness: f64,
    /// Per body: dry mass (kg) and centroid (aero frame as built), for wing-flex carried loads.
    pub flex_body_dry: Vec<(f64, V3)>,
}

/// A body without lifting panels (a landing gear leg, a door, anything on a pivot) as its own
/// small fuselage: the main body's section model (`BodyAero`), sliced along its longest side.
pub struct Bluff {
    pub body: usize,
    /// Its cells in the vehicle grid.
    pub cells: Vec<usize>,
    /// Grid axis the slices run along.
    axis: usize,
    aero: BodyAero,
    /// Middle of its cells in the slicing frame, m.
    mid: V3,
    /// Solid volume, m³: a body too short to slice drags as a lump of this size.
    volume: f64,
    /// A body one cell thick (an airbrake, a door): its grid normal axis, face area m² and aspect
    /// ratio. Across it, it drags as a flat plate, not as the slices of a fuselage.
    plate: Option<(usize, f64, f64)>,
}

/// Grid vector or cell turned so that axis `a` becomes the grid's forward axis (a rotation: `unturn` undoes it).
fn turn<T: Copy>(c: [T; 3], a: usize) -> [T; 3] {
    [c[(a + 1) % 3], c[(a + 2) % 3], c[a]]
}
fn unturn<T: Copy>(c: [T; 3], a: usize) -> [T; 3] {
    turn(turn(c, a), a)
}



impl Model {
    pub fn build(comps: Vec<Comp>, lib: &mut Library, des: &Designations) -> Model {
        let grid = Grid::build(&comps, lib);
        let (mass, com, inertia) = mass_properties(&comps, &grid, lib, &|_, p| p);

        let mut body_role: HashMap<u32, Role> = HashMap::new();
        let mut comp_role: HashMap<u32, Role> = HashMap::new();
        let index: HashMap<[i32; 3], u32> = comps.iter().enumerate().map(|(i, c)| (c.pos, i as u32)).collect();
        let mut is_cs = vec![false; comps.len()];
        let mut is_wing = vec![false; comps.len()];
        let mut hinge: Vec<Option<V3>> = vec![None; comps.len()];
        // Only rocket fins need independent sub-voxel mesh panels. Ordinary marked plates
        // share voxel occupancy, planform area and interference with the wing they touch.
        let mut plates: Vec<(usize, Arc<crate::defs::Def>)> = Vec::new();
        let bare: HashSet<[i32; 3]> = bare_role_blocks(&comps, des, &mut |d| part_kind(lib, d)).into_iter().collect();
        for (i, c) in comps.iter().enumerate() {
            if let Some(d) = lib.get(&c.def) {
                is_cs[i] = d.is_control_surface();
                let h = c.part_to_aero(d.hinge) - c.part_to_aero(V3::ZERO);
                hinge[i] = (is_cs[i] && h.len() > 1e-9).then(|| h.norm());
                is_wing[i] = d.is_wing();
                if d.fins && !d.plates.is_empty() {
                    plates.push((i, d.clone()));
                    continue;
                }
            }
            is_wing[i] |= des.wings.contains(&c.pos) || bare.contains(&c.pos);
        }
        for (pos, role) in &des.roles {
            if let Some(&i) = index.get(pos) {
                if is_cs[i as usize] {
                    comp_role.insert(i, *role);
                } else if *role != Role::None {
                    body_role.insert(comps[i as usize].body, *role);
                }
            }
        }
        let key_of = |o: u32| -> Option<(Key, Role)> {
            let c = &comps[o as usize];
            if is_cs[o as usize] {
                return Some((Key::Comp(o), comp_role.get(&o).copied().unwrap_or_default()));
            }
            // A role turns the body's wing blocks into one control surface; the rest do not lift.
            if !is_wing[o as usize] {
                return None;
            }
            if let Some(r) = body_role.get(&c.body) {
                return Some((Key::Body(c.body), *r));
            }
            Some((des.splits.get(&c.pos).map_or(Key::Wing(c.body), |&g| Key::Split(c.body, g)), Role::None))
        };
        let mut panels = build_panels(&grid, &key_of, &|o| hinge[o as usize], com);
        // Section per panel: the aerofoil set on any of its components, else its wing's (below),
        // else the default.
        let mut marked_foil = vec![false; panels.len()];
        for (p, marked) in panels.iter_mut().zip(&mut marked_foil) {
            let mark = p.cells.iter().filter_map(|&c| comps.get(grid.owner[c] as usize))
                .filter_map(|c| des.foils.get(&c.pos).copied()).find(|&f| FoilKind::Wing.accepts(f));
            *marked = mark.is_some();
            p.foil = mark.unwrap_or_else(|| des.default_section(FoilKind::Wing));
        }
        // Voxel panels replace the skin of their cells; plate panels share cells with the body.
        let mut no_skin = vec![false; grid.fill.len()];
        for p in &panels {
            for &c in &p.cells {
                no_skin[c] = true;
            }
        }
        // Vanilla fins and control surfaces: one panel set per component (`Key::Comp`).
        let mut fin_live: Vec<Option<FinLive>> = panels
            .iter()
            .map(|p| {
                let o = *grid.owner.get(*p.cells.first()?)? as usize;
                let d = lib.get(&comps.get(o)?.def).filter(|_| is_cs[o])?;
                let sign = live_sign(&comps[o], p, d.hinge, true);
                (sign != 0.0).then_some(FinLive { comp: o, src: LiveSrc::Rudder, sign })
            })
            .collect();
        let mut fin_comp: Vec<Option<u32>> = vec![None; panels.len()];
        for (i, d) in &plates {
            let c = &comps[*i];
            for (piece, ctrl) in &d.plates {
                let raw: Vec<V3> = piece.iter().flat_map(|t| t.0).collect();
                let grid_fin = ctrl.is_some() && grid_face(&raw).is_some();
                let pts: Vec<V3> = grid_face(&raw).filter(|_| grid_fin).unwrap_or(raw).into_iter().map(|p| c.part_to_aero(p)).collect();
                // Cells the fin reaches, its part's own cell first (its body for live forces).
                let mut cells: Vec<usize> = std::iter::once(c.pos)
                    .chain(pts.iter().map(|p| [(p.y / VOXEL_M).round() as i32, (-p.z / VOXEL_M).round() as i32, (p.x / VOXEL_M).round() as i32]))
                    .filter_map(|g| grid.index(g))
                    .collect();
                let mut seen = std::collections::HashSet::new();
                cells.retain(|x| seen.insert(*x));
                let tris: Vec<[V3; 3]> = piece.iter().map(|t| t.0.map(|q| c.part_to_aero(q))).collect();
                if let Some(mut p) = crate::physics::wing::plate_panel(&pts, &tris, cells, Role::None, com) {
                    p.foil = des.foils.get(&c.pos).copied().filter(|&f| FoilKind::Fin.accepts(f)).unwrap_or_else(|| des.default_section(FoilKind::Fin));
                    let live = ctrl.map(|f| FinLive { comp: *i, src: LiveSrc::Rocket { a: f.a }, sign: live_sign(c, &p, f.axis, false) });
                    panels.push(p);
                    fin_live.push(live);
                    fin_comp.resize(panels.len() - 1, None);
                    fin_comp.push(Some(*i as u32));
                }
            }
        }
        fin_comp.resize(panels.len(), None);
        let mut panel_of = vec![usize::MAX; grid.fill.len()];
        for (i, p) in panels.iter().enumerate().filter(|(i, _)| fin_comp[*i].is_none()) {
            for &c in &p.cells {
                if panel_of[c] == usize::MAX {
                    panel_of[c] = i;
                }
            }
        }
        let body_of: Vec<usize> = panels
            .iter()
            .map(|p| p.cells.iter().map(|&c| grid.owner[c]).find(|&o| (o as usize) < comps.len()).map_or(0, |o| comps[o as usize].body as usize))
            .collect();
        // Same rule as the flight loop's main body: most parts, lowest index on a tie.
        let mut count: HashMap<usize, usize> = HashMap::new();
        comps.iter().for_each(|c| *count.entry(c.body as usize).or_default() += 1);
        let main_body = count.into_iter().max_by_key(|&(b, n)| (n, std::cmp::Reverse(b))).map_or(0, |(b, _)| b);
        let column = grid.dims[0] * grid.dims[1];
        let mut silhouette = vec![false; column];
        for (c, &o) in grid.owner.iter().enumerate() {
            if o == INTERIOR || comps.get(o as usize).is_some_and(|k| k.body as usize == main_body) {
                silhouette[c % column] = true;
            }
        }
        // Bodies with no lifting panel get their own model. Their cells that stick out of the main
        // body's outline as built leave the main fuselage, so they are not counted twice.
        let mut by_body: HashMap<usize, Vec<usize>> = HashMap::new();
        for (c, &o) in grid.owner.iter().enumerate().filter(|(c, &o)| (o as usize) < comps.len() && grid.fill[*c] > 0.0) {
            by_body.entry(comps[o as usize].body as usize).or_default().push(c);
        }
        let lifting: std::collections::HashSet<usize> = body_of.iter().copied().collect();
        let mut skip = vec![false; grid.fill.len()];
        let mut bluff: Vec<Bluff> = by_body
            .into_iter()
            .filter(|(b, _)| *b != main_body && !lifting.contains(b))
            .map(|(body, cells)| {
                let at: Vec<[i32; 3]> = cells.iter().map(|&c| grid.cell(c)).collect();
                let extent = |a: usize| at.iter().map(|p| p[a]).max().unwrap_or(0) - at.iter().map(|p| p[a]).min().unwrap_or(0);
                // Longest side; on a tie the one nearest the vehicle's own axis.
                let axis = [0, 1, 2].into_iter().max_by_key(|&a| (extent(a), a)).unwrap_or(2);
                let local: Vec<([i32; 3], f32, u32)> = cells.iter().zip(&at).map(|(&c, &p)| (turn(p, axis), grid.fill[c], 0)).collect();
                let aero = BodyAero::build(&Grid::from_cells(&local), &[], &[]);
                let mid = local.iter().fold(V3::ZERO, |a, l| a + aero_pos(l.0)) * (1.0 / local.len() as f64);
                let volume = cells.iter().map(|&c| grid.fill[c] as f64).sum::<f64>() * VOXEL_M.powi(3);
                for &c in &cells {
                    skip[c] = !silhouette[c % column];
                }
                // shortcut: only one-cell-thick bodies count as plates; thicker slabs keep the slice model.
                let thin: Vec<usize> = (0..3).filter(|&a| extent(a) == 0).collect();
                let plate = match thin[..] {
                    [n] if extent((n + 1) % 3) > 0 && extent((n + 2) % 3) > 0 => {
                        let area = at.iter().map(|p| (p[(n + 1) % 3], p[(n + 2) % 3])).collect::<HashSet<_>>().len() as f64 * VOXEL_M * VOXEL_M;
                        Some((n, area, (extent((n + 1) % 3) + 1) as f64 / (extent((n + 2) % 3) + 1) as f64))
                    }
                    _ => None,
                };
                Bluff { body, cells, axis, aero, mid, volume, plate }
            })
            .collect();
        bluff.sort_by_key(|b| b.body);
        // Wings on their own bodies (on pivots) also hide gear stowed in them from the flow.
        // shortcut: their cells as built in the main body's frame, wrong for a wing that swings in flight.
        for (c, &o) in grid.owner.iter().enumerate() {
            if comps.get(o as usize).is_some_and(|k| lifting.contains(&(k.body as usize))) {
                silhouette[c % column] = true;
            }
        }
        // Wing panel cells are the wing model's alone: as fuselage volume too, a wing of square
        // blocks dragged as a blunt slab whatever its aerofoil, and twice when broadside.
        for (s, &w) in skip.iter_mut().zip(&no_skin) {
            *s |= w;
        }
        let body = BodyAero::build(&grid, &no_skin, &skip);

        let mut projected = vec![0.0; panels.len()];
        for p in panels.iter().filter(|p| p.planform != usize::MAX && p.n.z.abs() >= 0.5) {
            projected[p.planform] += p.area * p.n.z.abs();
        }
        let mut halves = [0.0_f64; 2];
        for (p, area) in panels.iter().zip(projected) {
            let side = usize::from(p.centroid.y >= com.y);
            halves[side] = halves[side].max(area);
        }
        let main_wing_area = halves.iter().sum();
        let s: f64 = panels.iter().map(|p| p.area).sum();
        let (s_ref, mac_ref, b_ref) = if s > 1e-6 {
            let mac = panels.iter().map(|p| p.section_mac * p.area).sum::<f64>() / s;
            // Tip-to-tip extent of the lifting surfaces across the flow.
            let ys = panels.iter().flat_map(|p| p.cells.iter().map(|&c| aero_pos(grid.cell(c)).y));
            let (lo, hi) = ys.fold((f64::MAX, f64::MIN), |(a, b), y| (a.min(y), b.max(y)));
            (s, mac, (hi - lo + 0.25).max(0.25))
        } else {
            (body.max_area.max(0.0625), body.length.max(0.25), 1.0)
        };
        // Separate-wing marks: a panel joins only panels of the same wing number.
        let separate: Vec<u32> = panels
            .iter()
            .map(|p| p.cells.iter().map(|&c| grid.owner[c]).filter(|&o| (o as usize) < comps.len()).find_map(|o| des.splits.get(&comps[o as usize].pos).copied()).unwrap_or(0))
            .collect();
        let joins =
            |a: usize, b: usize| separate[a] == separate[b] && (body_of[a] == body_of[b] || separate[a] != 0 || panels[a].role != Role::None || panels[b].role != Role::None);
        let mut wing_of = wing_groups(&grid, &panel_of, panels.len(), &joins);
        // One part's fins are one wing (one click sets them all).
        let mut fin_of: HashMap<u32, (usize, bool)> = HashMap::new();
        for (j, c) in fin_comp.iter().enumerate() {
            if let Some(c) = *c {
                let first = fin_of.entry(c).or_insert((j, false)).0;
                wing_of[j] = wing_of[first];
            }
        }
        // A wing's panels without an aerofoil mark take the one set on the wing (a panel painted
        // onto a wing later gets the wing's aerofoil).
        let mut wing_foil: HashMap<usize, usize> = HashMap::new();
        for (j, p) in panels.iter().enumerate() {
            if fin_comp[j].is_none() && marked_foil[j] {
                wing_foil.entry(wing_of[j]).or_insert(p.foil);
            }
        }
        for (j, p) in panels.iter_mut().enumerate() {
            if fin_comp[j].is_none() && !marked_foil[j] {
                p.foil = wing_foil.get(&wing_of[j]).copied().unwrap_or(p.foil);
            }
        }
        for &k in &grid.moving {
            if let Some(f) = fin_of.get_mut(&grid.solids[k].0) {
                f.1 = true;
            }
        }
        let props = comps
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let def = lib.get(&c.def)?.prop.clone()?;
                let r = c.rot.map(|v| v as f64);
                // Part frame -> grid: p·R (+ voxel position), as `voxel::place`.
                let dir = |p: V3| v3(p.x * r[0] + p.y * r[3] + p.z * r[6], p.x * r[1] + p.y * r[4] + p.z * r[7], p.x * r[2] + p.y * r[5] + p.z * r[8]);
                let pos = v3(c.pos[0] as f64, c.pos[1] as f64, c.pos[2] as f64) * VOXEL_M;
                let det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
                // A tilted mast turns the shaft and the cyclic axes with it, about its base.
                // A tail rotor's cant is the same lean over a wider range.
                let is_tail = crate::marks::tail_rotor(&c.def);
                let range = if def.rotor() { Some(crate::marks::MAST_TILT_RANGE) } else if is_tail { Some(crate::marks::TAIL_CANT_RANGE) } else { None };
                let tilt = range.and_then(|(lo, hi)| des.tilts.get(&c.pos).map(|&d| d.clamp(lo as f64, hi as f64))).unwrap_or(0.0);
                // An Aircraft Propeller's thrust line offset turns it the same way about its base;
                // the vehicle's up and right in the part frame are columns of `r` (orthogonal).
                let turn = des.prop_styles.get(&c.pos).filter(|s| (s.side, s.down) != (0, 0) && crate::marks::aircraft_propeller(&c.def)).map(|s| {
                    let (up, right) = (v3(r[1], r[4], r[7]).norm(), v3(r[0], r[3], r[6]).norm());
                    crate::rotor::bladepose::thrust_turn(up, right, s.side as f64 / 10.0, s.down as f64 / 10.0)
                });
                let lean = |p: V3| match turn {
                    Some(e) => e[0] * p.x + e[1] * p.y + e[2] * p.z,
                    None => crate::rotor::bladepose::mast_lean(p, tilt),
                };
                let hub = v3(0.0, def.mast_base, 0.0) + lean(v3(0.0, def.blade_height - def.mast_base, 0.0));
                Some(PropUnit {
                    comp: i,
                    body: c.body,
                    hub: grid_to_aero(pos + dir(hub)),
                    axis: grid_to_aero(dir(lean(def.axis))),
                    ex: grid_to_aero(dir(lean(v3(1.0, 0.0, 0.0)))),
                    ez: grid_to_aero(dir(lean(v3(0.0, 0.0, 1.0)))),
                    spin: if det < 0.0 { -1.0 } else { 1.0 },
                    width: des.widths.get(&c.pos).map_or(1.0, |&w| w.clamp(0.25, 2.0)),
                    airscrew: def.airscrew && !is_tail,
                    tail_rotor: is_tail,
                    tail_style: des.tail_styles.get(&c.pos).copied(),
                    hub_type: des.hubs.get(&c.pos).copied(),
                    stiffness: des.stiffness.get(&c.pos).map_or(1.0, |&s| s.clamp(crate::marks::BLADE_STIFFNESS_RANGE.0 as f64, crate::marks::BLADE_STIFFNESS_RANGE.1 as f64)),
                    lag_damping: des.lag_damping.get(&c.pos).map_or(1.0, |&d| d.clamp(crate::marks::LAG_DAMPING_RANGE.0 as f64, crate::marks::LAG_DAMPING_RANGE.1 as f64)),
                    def,
                })
            })
            .collect();
        let wing_hue = wing_hues(&grid, &panels, &panel_of, &wing_of, &separate);
        let panel_body = |i: usize| panels[i].cells.iter().map(|&c| grid.owner[c]).find(|&o| (o as usize) < comps.len()).map_or(0, |o| comps[o as usize].body as usize);
        let tips = crate::fx::free_tips(&panels, &wing_of, &panel_body);
        let joints = joint_links(&comps, lib);
        let fb = flex::build_flex(&comps, &grid, lib, des, &panels, &wing_of, &joints, mass, s_ref, &panel_body);
        Model {
            comps,
            grid,
            body,
            panels,
            panel_of,
            wing_of,
            separate,
            wing_hue,
            fin_live,
            fin_comp,
            fin_of,
            mass,
            com,
            inertia,
            main_wing_area,
            lifting_area: s,
            s_ref,
            mac_ref,
            b_ref,
            props,
            bluff,
            main_body,
            silhouette,
            tips,
            joints,
            poses: Vec::new(),
            settings: Vec::new(),
            flex_specs: fb.specs,
            flex_bb: fb.bb,
            flex_voxels: fb.voxels,
            flex_rides: fb.rides,
            flex_followers: fb.followers,
            flex_stiffness: des.flex_stiffness(),
            flex_body_dry: fb.body_dry,
        }
    }

    /// The workbench's vehicle with its joints at their workbench angles (`pose::vehicle_poses`),
    /// grown out from the sub-grids chosen to stay put as the mechanisms plugin does (`Report::new`):
    /// panels, centre of mass and inertia move with their bodies, and `eval` places the bluff
    /// bodies the same way. Workbench only: in flight the game poses the bodies.
    /// shortcut: interactions between panels, wing roots on the fuselage and the fuselage's
    /// sections stay as built (flight does the same with a swung wing).
    pub fn posed(mut self, js: &JointSettings, lib: &mut Library) -> Model {
        let all = all_joint_links(&self.comps, lib);
        let mut chosen: Vec<usize> = self.comps.iter().filter(|c| js.fixed.contains(&c.pos)).map(|c| c.body as usize).collect();
        chosen.sort_unstable();
        chosen.dedup();
        if !chosen.is_empty() {
            self.joints = crate::joints::tree_links(all.clone(), &self.comps, &chosen);
        }
        let links: Vec<JointLink> = all.into_iter().chain(crate::joints::welds(&self.joints, &chosen)).collect();
        self.settings = crate::pose::joint_settings(&self.joints, &self.comps, &js.angles, &js.offsets);
        let n = crate::pose::body_count(&self.comps);
        self.settings = crate::pose::workbench_settings(&self.joints, &links, n, &self.settings).0;
        let poses = crate::pose::body_poses(&self.joints, n, &|i, _| self.settings[i]);
        if poses.iter().all(|p| *p == crate::pose::Pose::IDENTITY) {
            return self;
        }
        let bodies: Vec<usize> = self.panels.iter().map(|p| self.panel_body(p)).collect();
        for (p, b) in self.panels.iter_mut().zip(bodies) {
            let Some(t) = poses.get(b) else { continue };
            (p.centroid, p.n, p.u, p.s) = (t.apply(p.centroid), t.dir(p.n), t.dir(p.u), t.dir(p.s));
        }
        let place = |i: usize, p: V3| poses.get(self.comps[i].body as usize).map_or(p, |t| t.apply(p));
        (self.mass, self.com, self.inertia) = mass_properties(&self.comps, &self.grid, lib, &place);
        self.poses = poses;
        self
    }

    /// One flight condition (FAR `GetClCdCmSteady`), coefficients on S, MAC and span.
    pub fn eval(&self, c: &Cond, stall: &mut [f64]) -> Coeffs {
        let at = atmosphere(c.alt);
        if at.rho <= 0.0 {
            stall.fill(0.0);
            return Coeffs::default();
        }
        let mach = c.mach.max(0.001);
        let speed = mach * at.a;
        let q = 0.5 * at.rho * speed * speed;
        let (sa, ca) = c.alpha.sin_cos();
        let (sb, cb) = c.beta.sin_cos();
        let xw = v3(ca * cb, sb, sa * cb);
        let yw = v3(-ca * sb, cb, -sa * sb);
        let zw = v3(-sa, 0.0, ca);
        let vel = xw * speed;
        let omega = v3(c.rates[0], c.rates[1], c.rates[2]);
        let re_m = reynolds_per_m(&at, mach);

        let flow = body_flow(mach, re_m, self.body.length.max(0.25));
        let (mut fb, mut mb) = self.body.forces(&flow, -vel, omega, self.com, at.rho);
        // Bodies without wings (landing gear) as built: counted with the fuselage.
        let frame = LiveBody { origin: V3::ZERO, rot: [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)], trans: V3::ZERO, com: V3::ZERO, vel: V3::ZERO, omega: V3::ZERO, wind: V3::ZERO };
        let frame = LiveBody { com: frame.to_world(self.com), vel: frame.dir_to_world(vel), omega: frame.axial_to_world(omega), ..frame };
        let nb = self.comps.iter().map(|k| k.body as usize).max().map_or(1, |b| b + 1);
        // A posed body: grid axes and origin moved by its pose (taken in the aero frame).
        let frames: Vec<LiveBody> = (0..nb)
            .map(|b| match self.poses.get(b) {
                Some(t) => LiveBody { rot: [0, 1, 2].map(|i| frame.dir_to_world(t.dir(grid_to_aero([v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)][i])))), trans: frame.dir_to_world(t.trans), ..frame },
                None => frame,
            })
            .collect();
        for (_, f, p) in self.bluff_forces(&frames, self.main_body, &at) {
            let f = frame.dir_to_aero(f);
            fb += f;
            mb += (grid_to_aero(frame.world_to_grid(p)) - self.com).cross(f);
        }

        let deflect: Vec<f64> = self
            .panels
            .iter()
            .map(|p| {
                let cmd = match p.role {
                    Role::None => 0.0,
                    Role::Pitch => c.pitch,
                    Role::Roll => c.roll,
                    Role::Yaw => c.yaw,
                    Role::Flap => c.flap,
                };
                p.ctrl_sign * cmd.clamp(-1.0, 1.0) * MAX_DEFLECT
            })
            .collect();
        let wf = WingFlow { mach, rho: at.rho, re_per_m: re_m };
        let com = self.com;
        let pf = panel_forces(&self.panels, &wf, &|_, p| vel + omega.cross(p - com), &deflect, stall);
        let mut fw = V3::ZERO;
        let mut mw = V3::ZERO;
        for f in &pf {
            fw += f.force;
            mw += (f.at - com).cross(f.force) + f.torque;
        }
        let qs = q * self.s_ref;
        let f = fw + fb;
        let m = mw + mb;
        Coeffs {
            cl: -f.dot(zw) / qs,
            cd: -f.dot(xw) / qs,
            cy: f.dot(yw) / qs,
            croll: m.x / (qs * self.b_ref),
            cm: m.y / (qs * self.mac_ref),
            cn: m.z / (qs * self.b_ref),
            wing_cl: -fw.dot(zw) / qs,
            wing_cd: -fw.dot(xw) / qs,
            body_cl: -fb.dot(zw) / qs,
            body_cd: -fb.dot(xw) / qs,
        }
    }

    /// Forces for one physics tick of the vehicle flying in the world (the plugin's
    /// replacement for the game's air forces). `bodies[b]` is the live pose and motion of
    /// body `b` (the `Comp::body` index); `main` carries the fuselage forces. World frame:
    /// metres, y up. Returns forces at world points and torques, per body.
    /// `ground[i]`: ground-effect factor φ of panel i (1 = none, see `ground_effect`); empty = no ground effect.
    /// `deflect`: live control deflection per panel, radians (empty = none).
    /// `slips`: propeller and rotor slipstreams. A panel's cells inside one meet its faster air (strip
    /// theory by the share of cells inside), so a tail in the propwash steers before the aeroplane moves.
    pub fn live_forces(&self, bodies: &[LiveBody], main: usize, stall: &mut [f64], ground: &[f64], deflect: &[f64], slips: &[Slipstream]) -> Vec<LiveForce> {
        let Some(mb) = bodies.get(main) else {
            return Vec::new();
        };
        let com_w = mb.to_world(self.com);
        let air = |b: &LiveBody, p: V3| b.vel + b.omega.cross(p - b.com) - b.wind;
        let alt = com_w.y;
        let at = atmosphere(alt);
        let v_main = air(mb, com_w);
        let speed = v_main.len();
        let owner: Vec<usize> = self.panels.iter().map(|p| self.panel_body(p).min(bodies.len().saturating_sub(1))).collect();
        // Per panel: the extra speed along each disc's axis that gives its mix of free and
        // slipstream air the right dynamic pressure, q = (1 − φ)·q_free + φ·q_slip. Only the axial
        // part: the in-plane flow of a skewed rotor wake is already in the panel's own air.
        let mut wash = vec![V3::ZERO; self.panels.len()];
        for sl in slips {
            for ((p, &b), w) in self.panels.iter().zip(&owner).zip(&mut wash).filter(|((p, _), _)| !p.cells.is_empty()) {
                let lb = &bodies[b];
                let (mut n, mut q) = (0usize, 0.0);
                for &c in &p.cells {
                    if let Some((v, _)) = sl.at(lb.to_world(crate::physics::body::aero_pos(self.grid.cell(c)))) {
                        n += 1;
                        q += v * v;
                    }
                }
                if n > 0 {
                    let phi = n as f64 / p.cells.len() as f64;
                    let free = air(lb, lb.to_world(p.centroid)).dot(sl.axis).max(0.0);
                    *w += sl.axis * ((((1.0 - phi) * free * free + q / p.cells.len() as f64).sqrt() - free).max(0.0));
                }
            }
        }
        let washed = wash.iter().map(|w| w.len()).fold(0.0, f64::max);
        let spinning = bodies.iter().any(|b| b.omega.dot(b.omega) > 1e-12);
        if at.rho <= 0.0 || (speed.max(washed) < 1.0 && !spinning) || !speed.is_finite() {
            stall.iter_mut().for_each(|s| *s = 0.0);
            return Vec::new();
        }
        // Standing still in the propwash: the panels' Mach and Reynolds numbers come from the wash.
        let mut speed = speed.max(washed);
        if spinning && speed < 1.0 {
            for (p, &b) in self.panels.iter().zip(&owner) {
                let lb = &bodies[b];
                let arm = lb.to_world(p.centroid) - lb.com;
                speed = speed.max(lb.omega.cross(arm).len() + 0.5 * p.b * lb.omega.cross(lb.dir_to_world(p.s)).len());
            }
        }
        let mach = (speed / at.a).max(0.001);
        let re_m = reynolds_per_m(&at, mach);
        let mut out = Vec::new();

        // Fuselage (slender body) in the main body's frame.
        let flow = body_flow(mach, re_m, self.body.length.max(0.25));
        let (fb, mbm) = if v_main.len() >= 1.0 || spinning {
            self.body.forces(&flow, -mb.dir_to_aero(v_main), mb.axial_to_aero(mb.omega), self.com, at.rho)
        } else {
            (V3::ZERO, V3::ZERO)
        };
        out.push(LiveForce { body: main, force: mb.dir_to_world(fb), at: com_w, torque: mb.axial_to_world(mbm) });

        // Lifting panels where their body is now: a deflected sub-grid is a tilted panel.
        let world: Vec<Panel> = self
            .panels
            .iter()
            .zip(&owner)
            .enumerate()
            .map(|(i, (p, &b))| {
                let lb = &bodies[b];
                // Skip cloning `cells` (unused by `panel_forces`) on every physics tick.
                let mut w = Panel { cells: Vec::new(), fwd: p.fwd.clone(), aft: p.aft.clone(), wake: p.wake.clone(), ..*p };
                w.ground = ground.get(i).copied().unwrap_or(1.0).clamp(0.0, 1.0);
                w.centroid = lb.to_world(p.centroid);
                w.n = lb.dir_to_world(p.n);
                w.u = lb.dir_to_world(p.u);
                w.s = lb.dir_to_world(p.s);
                w
            })
            .collect();
        let wf = WingFlow { mach, rho: at.rho, re_per_m: re_m };
        let zero = vec![0.0; world.len()];
        let deflect = if deflect.len() == world.len() { deflect } else { &zero };
        let pf = panel_forces(&world, &wf, &|i, p| air(&bodies[owner[i]], p) + wash[i], deflect, stall);
        for (f, &b) in pf.iter().zip(&owner) {
            out.push(LiveForce { body: b, force: f.force, at: f.at, torque: f.torque });
        }
        // After the panels (the flight data reads force 1 + i as panel i): each gets its own drag arrow.
        for (b, force, point) in self.bluff_forces(bodies, main, &at) {
            out.push(LiveForce { body: b, force, at: point, torque: V3::ZERO });
        }
        out
    }

    /// Air forces on the bodies without lifting panels, where they are now (a retracting leg
    /// swings with its pivot). Each is its own small fuselage in its own flow: skin friction with
    /// the form factor of its fineness along it, crossflow drag across it (FAR's section model).
    /// Only the share of its cells outside the main body's head-on outline counts: inside it a
    /// cell is part of the streamlined shape (a leg in its well, a body continuing the fuselage).
    /// Returns (body, force, point), world frame.
    pub fn bluff_forces(&self, bodies: &[LiveBody], main: usize, at: &Atmo) -> Vec<(usize, V3, V3)> {
        let Some(mb) = bodies.get(main).filter(|_| main == self.main_body) else { return Vec::new() };
        let shielded = |w: V3| {
            let g = mb.world_to_grid(w);
            let (x, y) = ((g.x / VOXEL_M).round() as i32 - self.grid.min[0], (g.y / VOXEL_M).round() as i32 - self.grid.min[1]);
            x >= 0 && y >= 0 && (x as usize) < self.grid.dims[0] && (y as usize) < self.grid.dims[1] && self.silhouette[y as usize * self.grid.dims[0] + x as usize]
        };
        let mut out = Vec::new();
        for bl in &self.bluff {
            let Some(lb) = bodies.get(bl.body) else { continue };
            let open: Vec<(V3, f64)> = bl.cells.iter().map(|&c| (lb.to_world(aero_pos(self.grid.cell(c))), self.grid.fill[c] as f64)).filter(|&(w, _)| !shielded(w)).collect();
            // By filled volume, not cell count: a thin plate left flush outside the outline is nearly no drag.
            let open_fill: f64 = open.iter().map(|o| o.1).sum();
            if !(open_fill > 0.0) {
                continue;
            }
            let point = open.iter().fold(V3::ZERO, |a, &(w, f)| a + w * f) * (1.0 / open_fill);
            let v = lb.vel + lb.omega.cross(point - lb.com) - lb.wind;
            let speed = v.len();
            if !(speed >= 1.0) || !speed.is_finite() {
                continue;
            }
            let mach = (speed / at.a).max(0.001);
            let re_m = reynolds_per_m(at, mach);
            let force = if bl.aero.sections.is_empty() {
                // One or two cells long: a lump, drag across it on a face of its size.
                let size = bl.volume.cbrt();
                v * (-0.5 * at.rho * speed * crate::physics::body::crossflow_drag(mach, re_m * size) * size * size)
            } else {
                let g = lb.world_dir_to_grid(v);
                let [x, y, z] = turn([g.x, g.y, g.z], bl.axis);
                let flow = body_flow(mach, re_m, bl.aero.length.max(VOXEL_M));
                let f = aero_to_grid(bl.aero.forces(&flow, -grid_to_aero(v3(x, y, z)), V3::ZERO, bl.mid, at.rho).0);
                let [x, y, z] = unturn([f.x, f.y, f.z], bl.axis);
                lb.dir_to_world(grid_to_aero(v3(x, y, z)))
            };
            let force = match bl.plate {
                // Keep the slice model's force along the face (friction), swap the one across it for a
                // flat plate's normal force, Cn = Cd90·sin α (Hoerner's post-stall plate).
                Some((axis, area, ar)) => {
                    let mut e = [0.0; 3];
                    e[axis] = 1.0;
                    let n = lb.grid_dir_to_world(v3(e[0], e[1], e[2]));
                    let along = force - n * force.dot(n);
                    along - n * (0.5 * at.rho * speed * v.dot(n) * area * crate::physics::wing::flat_plate_cd(mach, ar))
                }
                None => force,
            };
            out.push((bl.body, force * (open_fill / bl.cells.iter().map(|&c| self.grid.fill[c] as f64).sum::<f64>()), point));
        }
        out
    }

    /// Body (`Comp::body`) a panel's cells belong to.
    pub fn panel_body(&self, p: &Panel) -> usize {
        p.cells.iter().map(|&c| self.grid.owner[c]).find(|&o| (o as usize) < self.comps.len()).map_or(0, |o| self.comps[o as usize].body as usize)
    }

    pub fn fresh_stall(&self) -> Vec<f64> {
        vec![0.0; self.panels.len()]
    }

}

/// Mass, CoM and inertia from definition masses spread over each part's voxels.
/// `place(component, point)`: where a point of that component is (identity as built).
fn mass_properties(comps: &[Comp], grid: &Grid, lib: &mut Library, place: &dyn Fn(usize, V3) -> V3) -> (f64, V3, [f64; 6]) {
    let mut cells: Vec<Vec<V3>> = vec![Vec::new(); comps.len()];
    for i in 0..grid.owner.len() {
        let o = grid.owner[i];
        if o != EMPTY && o != INTERIOR {
            cells[o as usize].push(place(o as usize, aero_pos(grid.cell(i))));
        }
    }
    let mut pts: Vec<(V3, f64)> = Vec::new();
    for (i, c) in comps.iter().enumerate() {
        // A microcontroller weighs its width x length (the game's one mass override).
        let m = c.size.map(|s| (s[0] * s[1]) as f64).or_else(|| lib.get(&c.def).map(|d| d.mass as f64)).unwrap_or(1.0);
        if cells[i].is_empty() {
            pts.push((place(i, aero_pos(c.pos)), m));
        } else {
            let k = m / cells[i].len() as f64;
            pts.extend(cells[i].iter().map(|p| (*p, k)));
        }
    }
    let mass: f64 = pts.iter().map(|p| p.1).sum();
    if mass <= 0.0 {
        return (0.0, V3::ZERO, [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
    }
    let com = pts.iter().fold(V3::ZERO, |a, (p, m)| a + *p * *m) * (1.0 / mass);
    let own = 0.25 * 0.25 / 6.0; // a cube's own inertia per unit mass about any axis
    let mut i = [0.0; 6];
    for (p, m) in &pts {
        let d = *p - com;
        i[0] += m * (d.y * d.y + d.z * d.z + own);
        i[1] += m * (d.x * d.x + d.z * d.z + own);
        i[2] += m * (d.x * d.x + d.y * d.y + own);
        i[3] -= m * d.x * d.y;
        i[4] -= m * d.y * d.z;
        i[5] -= m * d.x * d.z;
    }
    (mass, com, i)
}

