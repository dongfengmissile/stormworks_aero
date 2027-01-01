//! In-game flight: replaces the game's air forces on every vehicle with the plugin's model.
//!
//! Runs on the update thread after `physics_scene_post_step_sync`, while physics is idle:
//! - zeroes the six vanilla air-force constants (water forces use other fields);
//! - per vehicle, builds the analysis model off-thread (cached by bodies + component counts);
//! - each physics step, puts the model's forces on each body's btRigidBody, where that body
//!   is now (a deflected hinged sub-grid is just a tilted panel).
//! The Bullet velocity damping the game sets per body is zeroed by the `set_damping` hook.

use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, LazyLock, Mutex, OnceLock};

use crate::defs::Library;
use crate::game::editor::{body_comp_count, ptr_ok, ring, vehicle_bodies, vehicle_comps};
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at, RegionCacheScope};
use crate::physics::model::{Designations, LiveBody, LiveSrc, Model};
use crate::offsets::*;
use crate::rotor::audio;
use crate::state::MODULE_BASE;
use crate::vehicle::Comp;

/// Plugin flight model on (set by the overlay). Off: the game's own air forces.
pub(crate) static ENABLED: AtomicBool = AtomicBool::new(true);
/// The flight hooks are installed (the overlay only offers the switch then).
pub(crate) static HOOKED: AtomicBool = AtomicBool::new(false);
/// Game folder and %APPDATA%/Stormworks, set at bootstrap.
pub(crate) static PATHS: OnceLock<(PathBuf, PathBuf)> = OnceLock::new();
/// `btRigidBody::applyForce`, resolved when the hooks are installed.
pub(crate) static APPLY_FORCE: OnceLock<unsafe extern "system" fn(usize, *const f64, *const f64)> = OnceLock::new();

mod debug;
mod env;
mod flex;
mod jets;
mod net;
mod props;
mod render_sync;

pub(crate) use debug::{PropDebug, VehicleDebug, DEBUG, DEBUG_WANTED};
pub(crate) use env::{Raycast, WaterHeight, WeatherSample, RAYCAST, WATER_HEIGHT, WEATHER_SAMPLE};
pub(crate) use flex::{WING_FLEX, WING_FLEX_AERO};
pub(crate) use jets::{fan_scale, jet_sample, note_engine_force, note_flex_force, turboshaft_air};
pub(crate) use net::{
    g_force_intensity, net_client, poll_host_link, props_on_by_default, setting, ADDON_VEHICLES, GROUND, G_FORCE, G_FORCE_INTENSITY, JET_RAM, PROPS, S_ADDONS,
    S_FLEX_AERO, S_FLY, S_GFORCE, S_GROUND, S_JET, S_PROPS, S_VRS,
};
pub(crate) use props::{any_prop_modeled, prop_after_tick, prop_modeled, prop_shaft_speed, rotor_pose, PROPS_HOOKED, VRS};
pub(crate) use render_sync::{
    body_built_matrix, body_render_matrix, debug_focus, frame_build_ts, frame_snap, main_viewproj, note_sim_frame, note_sim_state, render_frame, sim_state,
    BUILT_HISTORY, FrameSnap, MATRIX_INTERP, MatrixInterp,
};

use debug::{flight_data, DEBUG_HYSTERESIS, DEBUG_RADIUS};
#[cfg(feature = "logging")]
use debug::watch_log;
use env::{ground_factors, weather_at};
use flex::CraftFlex;
use jets::{fill_jets, ENGINE_FORCES, FLEX_LOCAL_FORCES, JETS};
use net::{
    drain_motion, from_body, on, sent_motion, stream_sample, to_body, NetBody, MOTION_CHANNEL, MOTION_MS, MOTION_REST_MS, MOTION_TO, NET_MOTION_USED, NET_STREAM,
};
use props::{note_wash, prop_live_state, prop_loads, rotor_poses, update_prop_load, PropLoad, STEP};
use render_sync::record_builds;

pub(crate) static TICKS: AtomicU64 = AtomicU64::new(0);
pub(crate) static APPLIED: AtomicU64 = AtomicU64::new(0);
pub(crate) static VEHICLES: AtomicU64 = AtomicU64::new(0);
pub(crate) static MODELS: AtomicU64 = AtomicU64::new(0);

/// Current physics step counter (incremented once per `on_post_step_sync`).
pub(crate) fn current_step() -> u64 {
    STEP.load(Ordering::Relaxed)
}
/// A model build is running (one at a time: a world can hold many vehicles).
static BUILDING: AtomicBool = AtomicBool::new(false);

type Built = Arc<Mutex<Option<(u64, Arc<Model>, usize, String)>>>;


struct Craft {
    key: u64,
    #[cfg(feature = "logging")]
    touched: u8,
    bodies: Vec<usize>,
    /// Component pointers in `Model::comps` order (live fin angles).
    comp_ptrs: Vec<usize>,
    built: Built,
    designations: String,
    stall: Vec<f64>,
    flex: CraftFlex,
    /// Thrust estimate: vehicle CoM velocity and our applied air force last tick, filtered thrust.
    prev_vel: Option<V3>,
    prev_aero: V3,
    thrust: f64,
    /// Inside the F9 radius (see `DEBUG_HYSTERESIS`).
    in_debug_range: bool,
    /// Main body CoM last tick and the measured physics step, s.
    prev_com: Option<V3>,
    /// Host: when its motion last went to clients (`editor::now_ms`).
    stream_ms: u64,
    dt: f64,
    /// Main body's centre of mass when forces were last applied: unchanged = no step since.
    last_com: [f64; 3],
    warned: bool,
    /// Per `Model::props`: mean inflow state (m/s) as the momentum baseline (fast) and the vortex
    /// ring increment (slow), and the peak power held for the F9 label (W, step it was set).
    prop_v: Vec<f64>,
    prop_ring: Vec<f64>,
    prop_peak: Vec<(f64, u64)>,
    /// Per `Model::props`: the blades' cyclic lag (`lag`), the stabilizer bar (`stabbar`).
    prop_lag: Vec<crate::rotor::lag::State>,
    prop_bar: Vec<crate::rotor::stabbar::Bar>,
    /// Per `Model::props`: the tip-path plane's tilt (`PropOut::flap`, the part's body frame), and
    /// the blade speed last tick (rad/s) with its filtered rate of change (rad/s²).
    prop_flap: Vec<V3>,
    prop_omega: Vec<Option<f64>>,
    prop_domega: Vec<f64>,
    /// Propeller and rotor slipstreams of the last tick in the model frame (hub, axis and wake
    /// through the main body's pose then), for the air sensors.
    washes: Vec<crate::physics::model::Slipstream>,
    /// Vehicle key whose marks `sw` was read from (they gate the build).
    read_key: u64,
    /// Wingtip condensation trails (`fx`).
    trails: crate::fx::Trails,
    mist: crate::fx::wing::Mist,
    mach: crate::fx::mach::MachState,
    /// Rotor wash dust and spray (`fx::dust`).
    dust: crate::fx::dust::DustState,
    /// When its dust last stepped (`editor::now_ms`): a sleeping body has no physics step to pace it.
    sleep_dust_ms: u64,
    /// The vehicle's own settings (None: the global `ENABLED` / `VRS` / `PROPS` / ...).
    sw: crate::physics::model::Switches,
    /// A player spawned it, or it carries aero designations: `ADDON_VEHICLES` does not apply.
    players: bool,
}

/// Physics object (`body + OFF_BODY_PHYS_OBJ`) -> the plugin flies its vehicle, from the last
/// tick. The force hooks drop the game's air forces only for these.
/// Read from the game's worker threads (hull air), so a read-write lock.
/// Value: (the plugin flies it, with the plugin's propellers and rotors, jet thrust follows airspeed).
pub(super) static FLOWN: LazyLock<std::sync::RwLock<HashMap<usize, (bool, bool, bool)>>> = LazyLock::new(Default::default);
/// The game's hull air forces are skipped per body (`fluid_air_node_forces` hook), so the
/// settings air constants stay vanilla.
pub(crate) static AIR_PER_BODY: AtomicBool = AtomicBool::new(false);

/// Diagnosis: physics objects / rigid bodies the plugin acted on since the last tick, by what it did
/// (1 our force, 2 damping zeroed, 4 hull air skipped, 8 fin/rudder force dropped, 16 prop thrust
/// dropped, 32 rotor couple dropped, 64 jet reshaped). Checked against vehicles the model is off for.
#[cfg(feature = "logging")]
static TOUCHED: LazyLock<Mutex<HashMap<usize, u8>>> = LazyLock::new(Default::default);
pub(crate) fn touch(_ptr: usize, _bit: u8) {
    #[cfg(feature = "logging")]
    {
        *TOUCHED.lock().unwrap_or_else(|p| p.into_inner()).entry(_ptr).or_insert(0) |= _bit;
    }
}

/// The plugin flies this physics object's vehicle (unknown objects: the global setting).
pub(crate) fn flies_obj(obj: usize) -> bool {
    FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&obj).map_or_else(|| ENABLED.load(Ordering::Relaxed), |f| f.0)
}

/// This physics object's vehicle uses the plugin's propellers and rotors (unknown objects: the global settings).
pub(crate) fn props_obj(obj: usize) -> bool {
    FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&obj).map_or_else(|| ENABLED.load(Ordering::Relaxed) && PROPS.load(Ordering::Relaxed), |f| f.1)
}

/// This physics object's vehicle has jet thrust follow airspeed (unknown objects: the global setting).
pub(super) fn jet_ram_obj(obj: usize) -> bool {
    FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&obj).map_or_else(|| JET_RAM.load(Ordering::Relaxed), |f| f.2)
}


struct State {
    crafts: HashMap<u32, Craft>,
    /// Vanilla air constants, saved while ours replace them.
    saved: Option<[f32; 6]>,
    scene: usize,
    lib: Option<Arc<Mutex<Library>>>,
    /// Net client, per body: the poses the host sent (`sent_motion`).
    net: HashMap<usize, NetBody>,
}


static STATE: std::sync::LazyLock<Mutex<State>> = std::sync::LazyLock::new(|| Mutex::new(State { crafts: HashMap::new(), saved: None, scene: 0, lib: None, net: HashMap::new() }));

pub(super) unsafe fn f64_at(a: usize) -> f64 {
    f64::from_bits(read_usize_at(a) as u64)
}
pub(crate) unsafe fn f32_at(a: usize) -> f32 {
    f32::from_bits(read_u32_at(a))
}
pub(crate) unsafe fn v3_f64(a: usize) -> V3 {
    v3(f64_at(a), f64_at(a + 8), f64_at(a + 16))
}
pub(super) unsafe fn v3_f32(a: usize) -> V3 {
    v3(f32_at(a) as f64, f32_at(a + 4) as f64, f32_at(a + 8) as f64)
}

/// Current game angle of a live panel, radians. Rudder: `comp+0x274` about the hinge. Rocket fin
/// pair A (else C) about its `FinCtrl` axis (`solid_rocket_draw` 0x43ECC0: α_A = −(s13 + s11)/√2,
/// α_C = (s13 − s11)/√2, the two channel angles signed by the inversion bytes).
unsafe fn live_angle(comp: usize, src: LiveSrc) -> Option<f64> {
    let a = match src {
        LiveSrc::Rudder => {
            let t = if ptr_ok(comp, OFF_RUDDER_ANGLE + 4) {
                f32_at(comp + OFF_RUDDER_ANGLE) as f64
            } else {
                return None;
            };
            return (t.is_finite() && t.abs() < 1.6).then_some(t);
        }
        LiveSrc::Rocket { a } => a,
    };
    let a_addrs = stormworks_core::addrs::get();
    let off_ang = a_addrs.off_rocket_fin_angle.unwrap_or(OFF_ROCKET_FIN_ANGLE);
    let off_inv = a_addrs.off_rocket_fin_invert.unwrap_or(OFF_ROCKET_FIN_INVERT);
    if !ptr_ok(comp, off_ang + 8) {
        return None;
    }
    let ang = |o: usize| f32_at(comp + off_ang + o) as f64;
    let inv = |o: usize| *((comp + off_inv + o) as *const u8) != 0;
    let s11 = if inv(0) { 1.0 } else { -1.0 } * ang(0);
    let s13 = if inv(1) { -1.0 } else { 1.0 } * ang(4);
    let alpha = if a { -(s13 + s11) } else { s13 - s11 } * std::f64::consts::FRAC_1_SQRT_2;
    (alpha.is_finite() && alpha.abs() < 1.6).then_some(alpha)
}

/// Write the vanilla air constants: zeros while enabled, the saved values when switched off.
unsafe fn air_constants(st: &mut State, enabled: bool) {
    let Some(rva_settings) = stormworks_core::addrs::get().game_settings else {
        return;
    };
    let base = MODULE_BASE.load(Ordering::Relaxed) + rva_settings;
    if !ptr_ok(base, 0xF0) {
        return;
    }
    let rho0 = ((base + OFF_SETTINGS_AIR_DENSITY) as *const f32).read() as f64;
    if rho0.is_finite() && (0.1..10.0).contains(&rho0) {
        crate::physics::model::SEA_LEVEL_RHO.store(rho0.to_bits(), Ordering::Relaxed);
    }
    let at = |i: usize| (base + AIR_CONSTANTS[i]) as *mut f32;
    match (enabled, st.saved) {
        (true, None) => {
            let v: [f32; 6] = std::array::from_fn(|i| at(i).read());
            let rho_ok = rho0.is_finite() && (0.1..10.0).contains(&rho0);
            let vals_ok = v.iter().all(|&x| x.is_finite() && (0.0..100.0).contains(&x)) && v.iter().any(|&x| x > 0.0);
            if !rho_ok || !vals_ok {
                static WARNED: AtomicBool = AtomicBool::new(false);
                if !WARNED.swap(true, Ordering::Relaxed) {
                    log_line(&format!("flight: game_settings air constants failed sanity check (rho={rho0:.3}, vals={v:?}); skipping patch"));
                }
                return;
            }
            log_line(&format!("flight: vanilla air constants {v:?} replaced"));
            st.saved = Some(v);
        }
        (false, Some(v)) => {
            (0..6).for_each(|i| at(i).write(v[i]));
            st.saved = None;
            log_line("flight: vanilla air constants restored");
            return;
        }
        _ => {}
    }
    if enabled && st.saved.is_some() {
        (0..6).for_each(|i| at(i).write(0.0));
    }
}

/// Unload, no hook running any more: the game's own air constants back if they were replaced.
/// shortcut: a vehicle kept active for the watch camera stays so until the world reloads; clear
/// its keep-active byte here if that matters.
#[cfg(feature = "standalone")]
pub(crate) fn restore_air_constants() {
    let mut st = STATE.lock().unwrap_or_else(|p| p.into_inner());
    unsafe { air_constants(&mut st, false) };
}

/// Mass the game's gravity adds for the fluid in a body's tanks (`body_fluid_force_compute`
/// 0x48D5B0: a downward force, not body mass), kg. Every liquid weighs as water; gas only past
/// the tank's capacity. shortcut: the game settings' defaults (water density 1000, factors 1,
/// buoyancy mass 10..20 over 2000..25000 kg); read them from settings if a mod changes them.
/// Also each compartment over 10 g: its box centre (body grid metres, as `LiveBody::world_to_grid`) and mass.
unsafe fn body_fluid_compartments(body: usize, body_mass: f64) -> (f64, Vec<(V3, f64)>) {
    const LIQUIDS: [usize; 7] = [0, 1, 2, 5, 6, 8, 9];
    const GASES: [usize; 6] = [3, 4, 7, 10, 11, 12];
    let Some(items) = crate::game::editor::ring(body + OFF_BODY_COMPARTMENTS, 1 << 16) else {
        return (0.0, Vec::new());
    };
    let v14 = 10.0 + ((body_mass - 2000.0) / 23000.0).clamp(0.0, 1.0) * 10.0;
    let mut sum = 0.0;
    let mut at_mass = Vec::new();
    for item in items {
        if !ptr_ok(item, OFF_COMPARTMENT_AMOUNTS + 13 * 4) {
            continue;
        }
        let at = |t: usize| f32_at(item + OFF_COMPARTMENT_AMOUNTS + 4 * t) as f64;
        let liq: f64 = LIQUIDS.iter().map(|&t| at(t)).sum();
        let gas = (GASES.iter().map(|&t| at(t)).sum::<f64>() - f32_at(item + OFF_COMPARTMENT_CAPACITY) as f64 / 60.0).max(0.0);
        let m = 0.02 * 1000.0 * (liq + gas) / v14;
        if m.is_finite() && m > 0.0 {
            sum += m;
        }
        let box_at = |o: usize| [0, 1, 2].map(|k| read_u32_at(item + o + 4 * k) as i32);
        let (lo, hi) = (box_at(OFF_COMPARTMENT_MIN), box_at(OFF_COMPARTMENT_MAX));
        let sane = (0..3).all(|k| lo[k].abs() < 4096 && hi[k].abs() < 4096 && hi[k] >= lo[k]);
        if sane && m.is_finite() && m > 0.01 {
            let c = |k: usize| 0.5 * (lo[k] + hi[k]) as f64 * 0.25;
            at_mass.push((v3(c(0), c(1), c(2)), m));
        }
    }
    (sum, at_mass)
}

/// Every loaded vehicle by body pointer: (vehicle id, weight mass with tank fluid, CoM), for
/// vehicles docked on a flexing wing's hardpoint or connector.
unsafe fn vehicles_by_body(records: &[usize]) -> HashMap<usize, (u32, f64, V3)> {
    let mut out = HashMap::new();
    for &rec in records {
        if !ptr_ok(rec, 0x18) || *(rec as *const u8) != 0 || read_u32_at(rec + 0x10) != 5 {
            continue;
        }
        let id = read_u32_at(rec + 4);
        let Some(bodies) = vehicle_bodies(read_usize_at(rec + 8)) else {
            continue;
        };
        let (mut mass, mut moment) = (0.0, V3::ZERO);
        for &b in &bodies {
            let obj = if ptr_ok(b + OFF_BODY_PHYS_OBJ, 8) { read_usize_at(b + OFF_BODY_PHYS_OBJ) } else { 0 };
            if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) {
                continue;
            }
            let (m, rb) = (f32_at(obj + OFF_OBJ_MASS) as f64, read_usize_at(obj + OFF_OBJ_RIGID_BODY));
            if !(m.is_finite() && m > 0.0) || !ptr_ok(rb + OFF_RB_COM, 24) {
                continue;
            }
            let com = v3_f64(rb + OFF_RB_COM);
            if com.len().is_finite() {
                // shortcut: tank fluid at the body's CoM; place it per compartment if docked tanks matter.
                let m = m + body_fluid_compartments(b, m).0;
                (mass, moment) = (mass + m, moment + com * m);
            }
        }
        if mass > 0.0 {
            let com = moment * (1.0 / mass);
            out.extend(bodies.iter().map(|&b| (b, (id, mass, com))));
        }
    }
    out
}

/// Live pose and motion of one body; None if it is not a simulated, movable body.
unsafe fn live_body(body: usize, client: bool) -> Option<(LiveBody, usize, f64)> {
    let obj = read_usize_at(body + OFF_BODY_PHYS_OBJ);
    if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) || *((body + OFF_BODY_NO_FORCE) as *const u8) != 0 {
        return None;
    }
    let mass = f32_at(obj + OFF_OBJ_MASS) as f64;
    let rb = read_usize_at(obj + OFF_OBJ_RIGID_BODY);
    if !(mass > 0.0) || !ptr_ok(rb, OFF_RB_ANGULAR_FACTOR + 24) || (!client && read_u32_at(rb + OFF_RB_FLAGS) & 0x800 != 0) {
        return None;
    }
    if read_u32_at(rb + OFF_RB_ACTIVATION) == 2 {
        return None; // asleep: not moving, nothing to do
    }
    Some((body_pose(body)?, rb, mass))
}

/// Pose and motion of any body with a rigid body, asleep or fixed too (the air sensors).
unsafe fn body_pose(body: usize) -> Option<LiveBody> {
    if !ptr_ok(body, OFF_BODY_WIND + 12) {
        return None;
    }
    let obj = read_usize_at(body + OFF_BODY_PHYS_OBJ);
    if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) {
        return None;
    }
    let rb = read_usize_at(obj + OFF_OBJ_RIGID_BODY);
    if !ptr_ok(rb, OFF_RB_ANGULAR_FACTOR + 24) {
        return None;
    }
    let m: [f64; 16] = std::array::from_fn(|k| f64_at(obj + OFF_OBJ_WORLD + 8 * k));
    let lb = LiveBody {
        origin: v3_f32(body + OFF_BODY_ORIGIN),
        rot: [v3(m[0], m[1], m[2]), v3(m[4], m[5], m[6]), v3(m[8], m[9], m[10])],
        trans: v3(m[12], m[13], m[14]),
        com: v3_f64(rb + OFF_RB_COM),
        vel: v3_f64(rb + OFF_RB_LIN_VEL),
        omega: v3_f64(rb + OFF_RB_ANG_VEL),
        wind: v3_f32(body + OFF_BODY_WIND),
    };
    let finite = [lb.trans, lb.com, lb.vel, lb.omega, lb.wind, lb.origin].iter().all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite());
    finite.then_some(lb)
}

/// The air an air-data sensor at `world_pos` on `body` meets.
pub(crate) struct SensorAir {
    /// The sensor's velocity through the air (body motion, wind and propeller slipstream), world.
    pub rel_vel: V3,
    pub rho: f64,
    /// Static pressure, Pa.
    pub pressure: f64,
    pub temp_c: f64,
    pub speed_of_sound: f64,
    /// Relative humidity (`0..=fx::MAX_RH`), respecting `fx::ANY_WEATHER`.
    pub humidity: f64,
}

/// Air data at a point on `body`. Game memory is read with `STATE` unlocked.
/// shortcut: on a net client Bullet's velocity is zero (`sent_motion`), so it reads still air there;
/// component Lua runs on the host.
pub(crate) unsafe fn sample_sensor_air(body: usize, world_pos: V3) -> Option<SensorAir> {
    let lb = body_pose(body)?;
    let mut rel_vel = lb.vel + lb.omega.cross(world_pos - lb.com) - lb.wind;
    let (wash, scene) = {
        let st = STATE.lock().unwrap_or_else(|p| p.into_inner());
        let wash = st.crafts.values().find(|c| c.bodies.contains(&body)).and_then(|c| {
            let main = c.built.lock().unwrap_or_else(|p| p.into_inner()).as_ref()?.2;
            Some((c.washes.clone(), *c.bodies.get(main)?))
        });
        (wash, st.scene)
    };
    // Air flowing aft through a propeller adds to the speed into a forward-facing sensor. The
    // washes are in the main body's model frame: its pose now carries them along with the vehicle.
    if let Some(mb) = wash.as_ref().and_then(|&(_, main)| body_pose(main)) {
        let at = mb.to_aero(world_pos);
        for sl in wash.iter().flat_map(|w| &w.0) {
            if let Some((speed, _)) = sl.at(at) {
                rel_vel += mb.dir_to_world(sl.axis) * (speed - sl.v0).max(0.0);
            }
        }
    }
    let atmo = crate::physics::model::atmosphere(world_pos.y);
    let humidity = if crate::fx::ANY_WEATHER.load(Ordering::Relaxed) {
        crate::fx::MAX_RH
    } else if scene != 0 && ptr_ok(scene + OFF_SCENE_WEATHER, 8) {
        let (fog, rain) = weather_at(scene, world_pos);
        crate::fx::humidity(fog, rain)
    } else {
        0.0
    };
    let ok = rel_vel.len().is_finite() && atmo.rho.is_finite();
    ok.then(|| SensorAir { rel_vel, rho: atmo.rho, pressure: atmo.rho * 287.058 * atmo.temp, temp_c: atmo.temp - 273.15, speed_of_sound: atmo.a, humidity })
}

/// The sensor's velocity on `body` at `world_pos` (body motion only, no wind), world.
pub(crate) unsafe fn sample_sensor_vel(body: usize, world_pos: V3) -> Option<V3> {
    let lb = body_pose(body)?;
    Some(lb.vel + lb.omega.cross(world_pos - lb.com))
}

/// Live flex of a wing panel.
#[derive(Debug, Default)]
pub(crate) struct WingStrain {
    /// Tip bending deflection, m.
    pub bend_m: f64,
    /// Tip elastic twist, turns.
    pub twist_turns: f64,
    /// Tip bending rate, m/s.
    pub bend_rate: f64,
    /// Structural strain, 1 at design yield.
    pub ratio: f64,
}

/// Stall (0..1) of the wing panel of `body`'s vehicle nearest `world_pos`, if one lies within
/// `max_dist_m`: on any of its bodies, so a sensor beside a wing on another sub-grid sees it too.
pub(crate) unsafe fn sample_wing_stall(body: usize, world_pos: V3, max_dist_m: f64) -> Option<f64> {
    nearest_wing_panel(body, world_pos, max_dist_m, |c, _| c.stall.clone())
}

/// Live flex of the wing panel nearest `world_pos`, found as in `sample_wing_stall`; zeros while
/// wing flex is off or the panel does not flex.
pub(crate) unsafe fn sample_wing_strain(body: usize, world_pos: V3, max_dist_m: f64) -> Option<WingStrain> {
    nearest_wing_panel(body, world_pos, max_dist_m, |c, m| {
        let states = &c.flex.states;
        let live = WING_FLEX.load(Ordering::Relaxed) && states.len() == m.panels.len();
        let strain = |i: usize| {
            let [bend_m, twist_turns, bend_rate, ratio] = crate::game::lua::strain_readings(&states[i]);
            WingStrain { bend_m, twist_turns, bend_rate, ratio }
        };
        (0..m.panels.len()).map(|i| if live { strain(i) } else { WingStrain::default() }).collect()
    })
}

/// `per_panel`'s entry for the wing panel of `body`'s vehicle nearest `world_pos` within `max_dist_m`.
unsafe fn nearest_wing_panel<T>(body: usize, world_pos: V3, max_dist_m: f64, per_panel: impl FnOnce(&Craft, &Model) -> Vec<T>) -> Option<T> {
    let (model, mut values, bodies) = {
        let st = STATE.lock().unwrap_or_else(|p| p.into_inner());
        let c = st.crafts.values().find(|c| c.bodies.contains(&body))?;
        let model = c.built.lock().unwrap_or_else(|p| p.into_inner()).as_ref()?.1.clone();
        let values = per_panel(c, &model);
        (model, values, c.bodies.clone())
    };
    if values.len() != model.panels.len() {
        return None;
    }
    // The sensor in each body's model frame (game memory read with `STATE` unlocked).
    let at: Vec<Option<V3>> = bodies.iter().map(|&b| body_pose(b).map(|lb| lb.to_aero(world_pos))).collect();
    let cell_pos = |c: usize| crate::physics::body::aero_pos(model.grid.cell(c));
    let nearest = model
        .panels
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let b = model.panel_body(p);
            let d = p.distance(at.get(b).copied().flatten()?, cell_pos);
            // On a tie the sensor's own body wins.
            Some((d, bodies[b] != body, i))
        })
        .filter(|&(d, _, _)| d <= max_dist_m)
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))?
        .2;
    Some(values.swap_remove(nearest))
}

fn spawn_build(lib: Arc<Mutex<Library>>, comps: Vec<Comp>, marked: Option<Designations>, key: u64, out: Built, id: u32) {
    let main = {
        let mut count: HashMap<u32, usize> = HashMap::new();
        comps.iter().for_each(|c| *count.entry(c.body).or_default() += 1);
        count.into_iter().max_by_key(|&(b, n)| (n, std::cmp::Reverse(b))).map_or(0, |(b, _)| b as usize)
    };
    BUILDING.store(true, Ordering::SeqCst);
    let spawned = std::thread::Builder::new().name("aero-flight-model".into()).spawn(move || {
        let _done = Done;
        let (des, name) = match marked {
            Some(d) => (d, "on the parts".to_string()),
            None => Default::default(),
        };
        let n = comps.len();
        let built = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut lib = lib.lock().unwrap_or_else(|p| p.into_inner());
            Model::build(comps, &mut lib, &des)
        }));
        match built {
            Ok(m) => {
                log_line(&format!(
                    "flight: vehicle {id}: model of {n} parts, {} panels, mass {:.0} kg, designations {}",
                    m.panels.len(),
                    m.mass,
                    if name.is_empty() { "none (vanilla wings only)".into() } else { name.clone() }
                ));
                flex::log_model_flex(id, &m);
                MODELS.fetch_add(1, Ordering::Relaxed);
                *out.lock().unwrap_or_else(|p| p.into_inner()) = Some((key, Arc::new(m), main, name));
            }
            Err(_) => log_line(&format!("flight: vehicle {id}: model build panicked")),
        }
    });
    if spawned.is_err() {
        BUILDING.store(false, Ordering::SeqCst);
    }
}

/// Clears `BUILDING` when the build thread ends, however it ends.
struct Done;
impl Drop for Done {
    fn drop(&mut self) {
        BUILDING.store(false, Ordering::SeqCst);
    }
}

/// After the game synced physics state, before it computes this tick's vehicle forces.
pub(crate) unsafe fn on_post_step_sync(physics_scene: usize) {
    let step = STEP.fetch_add(1, Ordering::Relaxed) + 1;
    prop_loads().retain(|_, l| l.step + 30 >= step);
    rotor_poses().retain(|_, p| p.1 + 30 >= step);
    let mut st = STATE.lock().unwrap_or_else(|p| p.into_inner());
    air_constants(&mut st, ENABLED.load(Ordering::Relaxed) && !AIR_PER_BODY.load(Ordering::Relaxed));
    let mut flown: HashMap<usize, (bool, bool, bool)> = HashMap::new();
    #[cfg(feature = "logging")]
    let touched = std::mem::take(&mut *TOUCHED.lock().unwrap_or_else(|p| p.into_inner()));
    TICKS.fetch_add(1, Ordering::Relaxed);
    let _fault = crate::fault::enter(crate::fault::stage::FLIGHT);
    let _cache = RegionCacheScope::new();
    let scene = physics_scene.wrapping_sub(OFF_SCENE_PHYSICS);
    if scene != st.scene {
        // World load / respawn swaps the scene: every cached pointer is stale.
        st.crafts.clear();
        st.net.clear();
        st.scene = scene;
        JETS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        FLEX_LOCAL_FORCES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        FLOWN.write().unwrap_or_else(|p| p.into_inner()).clear();
        prop_loads().clear();
        rotor_poses().clear();
        BUILT_HISTORY.lock().unwrap_or_else(|p| p.into_inner()).clear();
        NET_STREAM.lock().unwrap_or_else(|p| p.into_inner()).clear();
        DEBUG.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::fx::SNAPSHOT.lock().unwrap_or_else(|p| p.into_inner()).clear();
        flex::on_world_reset();
        FORCED_WATCH.store(0, Ordering::Relaxed);
        audio::reset();
        crate::modjet::bridge::clear();
        crate::modjet::audio::reset();
        crate::modjet::draw::on_world_reset();
        crate::modjet::particles::on_world_reset();
        crate::rotor::blur::on_world_reset();
        crate::rotor::hubdraw::on_world_reset();
    }
    let Some(records) = ring(scene + OFF_SCENE_VEHICLES, 1 << 16) else {
        crate::pilot::gload::set_exhaust_damage(HashMap::new());
        audio::reset();
        crate::modjet::bridge::clear();
        crate::modjet::audio::reset();
        crate::modjet::particles::on_world_reset();
        FLOWN.write().unwrap_or_else(|p| p.into_inner()).clear();
        ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        FLEX_LOCAL_FORCES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        DEBUG.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::fx::SNAPSHOT.lock().unwrap_or_else(|p| p.into_inner()).clear();
        flex::clear_visual();
        return;
    };
    let lib = st
        .lib
        .get_or_insert_with(|| {
            let (game, appdata) = PATHS.get().cloned().unwrap_or_default();
            Arc::new(Mutex::new(Library::new(&game, &appdata)))
        })
        .clone();
    let Some(apply_force) = APPLY_FORCE.get().copied() else {
        return;
    };
    let mut seen = HashSet::new();
    let mut live_bodies: HashMap<usize, u32> = HashMap::new();
    let client = net_client();
    static WAS_CLIENT: AtomicBool = AtomicBool::new(false);
    if WAS_CLIENT.swap(client, Ordering::Relaxed) != client {
        log_line(if client { "flight: multiplayer client: flight data from the host's poses, no forces applied" } else { "flight: host or single player: forces applied" });
    }
    let mut net = std::mem::take(&mut st.net);
    if client {
        drain_motion(step);
        flex::drain_flex(step);
    }
    let streams = NET_STREAM.lock().unwrap_or_else(|p| p.into_inner());
    let flex_streams = flex::NET_FLEX.lock().unwrap_or_else(|p| p.into_inner());
    // Host: clients to stream vehicle motion and live wing flex to, those with an active session.
    let motion_to: Vec<u64> = if client {
        Vec::new()
    } else {
        let to = MOTION_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
        to.into_iter().filter(|&c| stormworks_core::steamnet::connected(c)).collect()
    };
    let flex_to = flex::connected_flex_clients(client);
    let now_ms = crate::game::editor::now_ms();
    let want_debug = DEBUG_WANTED.load(Ordering::Relaxed);
    // Effects only while the simulation draws, for vehicles near its camera.
    let fx_eye = if crate::fx::ENABLED.load(Ordering::Relaxed) { main_viewproj().and_then(|vp| crate::math::camera_eye(&vp)) } else { None };
    #[cfg(feature = "logging")]
    {
        static HAD_EYE: AtomicBool = AtomicBool::new(false);
        if HAD_EYE.swap(fx_eye.is_some(), Ordering::Relaxed) != fx_eye.is_some() {
            log_line(&format!("effects: camera {} (effects {})", if fx_eye.is_some() { "found" } else { "lost" }, if crate::fx::ENABLED.load(Ordering::Relaxed) { "on" } else { "off" }));
        }
    }
    let mut fx_out: Vec<crate::fx::Snapshot> = Vec::new();
    let focus = if want_debug { debug_focus() } else { None };
    // The game's forces of the last step (applied after our previous tick, before the step).
    let engine_forces = std::mem::take(&mut *ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner()));
    let flex_local_forces = std::mem::take(&mut *FLEX_LOCAL_FORCES.lock().unwrap_or_else(|p| p.into_inner()));
    // Vehicles docked on a wing's hardpoint or connector, by body: (vehicle id, weight mass, CoM).
    let ext_vehicles = if st.crafts.values().any(|c| !c.flex.wing_connectors.is_empty()) { vehicles_by_body(&records) } else { HashMap::new() };
    let mut debug = Vec::new();
    let mut stalled: HashMap<usize, HashSet<[i32; 3]>> = HashMap::new();
    // Stalled moving meshes (missile fins, vanilla control surfaces): component pointer -> red.
    let mut stalled_parts: HashMap<usize, u32> = HashMap::new();
    // Live wing-flex descriptors per body pointer (shadow VBO wings + child sub-grid ride matrices).
    let mut flex_visual: HashMap<usize, crate::flex::FlexBody> = HashMap::new();
    let flex_visual_on = WING_FLEX.load(Ordering::Relaxed);
    let flex_aero_on = flex_visual_on && on(S_FLEX_AERO);
    crate::flex::set_visual(flex_visual_on);
    crate::flex::set_wheel_dynamic(flex_aero_on);
    let mut stepped = false;
    let audio_on = audio::enabled();
    let mut sounds = Vec::new();
    let mut repeated = Vec::new();
    // Sleeping vehicles' dust (no physics step): stepped this call, or kept from the last one.
    let (mut sleep_fresh, mut sleep_keep): (Vec<u32>, Vec<u32>) = Default::default();
    for &rec in &records {
        if !ptr_ok(rec, 0x18) || *(rec as *const u8) != 0 || read_u32_at(rec + 0x10) != 5 {
            continue;
        }
        let id = read_u32_at(rec + 4);
        let Some(bodies) = vehicle_bodies(read_usize_at(rec + 8)) else {
            continue;
        };
        if bodies.is_empty() {
            continue;
        }
        seen.insert(id);
        for &b in &bodies {
            live_bodies.insert(b, id);
        }
        // Change test: bodies and their component counts.
        let mut key: u64 = 0xcbf29ce484222325;
        for &b in &bodies {
            for v in [b as u64, body_comp_count(b) as u64] {
                key = (key ^ v).wrapping_mul(0x100000001b3);
            }
        }
        let craft = st.crafts.entry(id).or_insert_with(|| Craft {
            key: 0,
            bodies: Vec::new(),
            comp_ptrs: Vec::new(),
            built: Arc::default(),
            designations: String::new(),
            stall: Vec::new(),
            flex: CraftFlex::default(),
            prev_vel: None,
            prev_aero: V3::ZERO,
            thrust: 0.0,
            in_debug_range: false,
            prev_com: None,
            stream_ms: 0,
            dt: 1.0 / 60.0,
            last_com: [f64::NAN; 3],
            warned: false,
            prop_v: Vec::new(),
            prop_ring: Vec::new(),
            prop_peak: Vec::new(),
            prop_lag: Vec::new(),
            prop_bar: Vec::new(),
            prop_flap: Vec::new(),
            prop_omega: Vec::new(),
            prop_domega: Vec::new(),
            washes: Vec::new(),
            read_key: 0,
            trails: crate::fx::Trails::default(),
            mist: crate::fx::wing::Mist::default(),
            mach: Default::default(),
            dust: Default::default(),
            sleep_dust_ms: 0,
            sw: Default::default(),
            players: false,
            #[cfg(feature = "logging")]
            touched: 0,
        });
        // The vehicle's own settings ride on its parts' marks.
        if craft.read_key != key {
            if let Some((comps, _, ptrs)) = vehicle_comps(read_usize_at(rec + 8)) {
                craft.read_key = key;
                let d = crate::marks::designations(&comps, &ptrs);
                craft.sw = d.as_ref().map(|d| d.sw).unwrap_or_default();
                let player = crate::marks::spawned_by_player(&ptrs);
                craft.players = player || d.is_some();
                let (enabled, addons) = (on(S_FLY), on(S_ADDONS));
                log_line(&format!(
                    "flight: vehicle {id}: {} parts, {} bodies, spawned by {}; plugin flight model {} ({})",
                    comps.len(),
                    bodies.len(),
                    if player { "a player" } else { "an addon or mission (or before the player tag)" },
                    if craft.sw.fly.unwrap_or(enabled && (addons || craft.players)) { "ON" } else { "off" },
                    match (craft.sw.fly, d.is_some()) {
                        (Some(_), _) => "its own saved setting",
                        (None, true) => "global setting; it has aero marks but no saved switch",
                        (None, false) if !player && !addons => "global setting, off for addon and mission vehicles; no aero marks",
                        (None, false) => "global setting; no aero marks",
                    }
                ));
            }
        }
        let fly = craft.sw.fly.unwrap_or(on(S_FLY) && (craft.players || on(S_ADDONS)));
        let props_on = PROPS_HOOKED.load(Ordering::Relaxed) && craft.sw.props.unwrap_or_else(|| on(S_PROPS));
        let jet = craft.sw.jet.unwrap_or_else(|| on(S_JET));
        for &b in &bodies {
            if ptr_ok(b + OFF_BODY_PHYS_OBJ, 8) {
                flown.insert(read_usize_at(b + OFF_BODY_PHYS_OBJ), (fly, fly && props_on, jet));
            }
        }
        if !fly {
            craft.washes.clear();
            #[cfg(feature = "logging")]
            {
                let bits = bodies.iter().fold(0u8, |a, &b| {
                    let obj = if ptr_ok(b + OFF_BODY_PHYS_OBJ, 8) { read_usize_at(b + OFF_BODY_PHYS_OBJ) } else { 0 };
                    let rb = if ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) { read_usize_at(obj + OFF_OBJ_RIGID_BODY) } else { 0 };
                    a | touched.get(&obj).copied().unwrap_or(0) | touched.get(&rb).copied().unwrap_or(0)
                });
                if bits & !craft.touched != 0 {
                    craft.touched |= bits;
                    log_line(&format!("flight: vehicle {id} has the plugin model OFF but the plugin acted on it: bits {bits:#04x} (1 force, 2 damping, 4 hull air, 8 fin force, 16 prop thrust, 32 couple, 64 jet)"));
                }
            }
            continue;
        }
        // (Re)build when the vehicle changed and can move; one build at a time, so a vehicle
        // waiting its turn keeps its old key and retries next tick.
        if craft.key != key && !BUILDING.load(Ordering::SeqCst) && bodies.iter().any(|&b| live_body(b, client).is_some()) {
            if let Some((comps, _, ptrs)) = vehicle_comps(read_usize_at(rec + 8)) {
                craft.key = key;
                craft.bodies = bodies.clone();
                let marked = crate::marks::designations(&comps, &ptrs);
                craft.comp_ptrs = ptrs;
                craft.built = Arc::default();
                craft.stall.clear();
                craft.prop_flap.clear();
                craft.prop_omega.clear();
                craft.prop_domega.clear();
                craft.flex.reset_for_rebuild();
                // Its cones' points are in the old bodies' grids.
                craft.mach = Default::default();
                craft.warned = false;
                spawn_build(lib.clone(), comps, marked, key, craft.built.clone(), id);
            }
        }
        let Some((bkey, model, main, des_name)) = craft.built.lock().unwrap_or_else(|p| p.into_inner()).clone() else {
            continue;
        };
        craft.designations = des_name;
        if bkey != key {
            continue;
        }
        // Live state of every body; a body that is not simulated keeps its index but no forces.
        let mut live: Vec<Option<(LiveBody, usize, f64)>> = bodies.iter().map(|&b| live_body(b, client)).collect();
        let client_delay = if client {
            // The drawn pose glides toward the last pose the host sent and Bullet's velocity is
            // zero: the host's own motion (its stream, from when the drawn pose shows), else the
            // motion between the last two poses it sent.
            for (&b, l) in bodies.iter().zip(&mut live) {
                if let Some((lb, _, _)) = l {
                    (lb.vel, lb.omega) = sent_motion(&mut net, b, lb, step);
                }
            }
            let delay = bodies.get(main).and_then(|b| net.get(b)).map_or(5, |e| e.interval.clamp(1, 720)) as u64;
            let sent = stream_sample(&streams, id, step, delay, bodies.len());
            for (k, l) in live.iter_mut().enumerate() {
                let Some((lb, _, _)) = l else { continue };
                let m = sent.and_then(|s| s.get(k)).filter(|m| m.iter().all(|x| x.is_finite()));
                NET_MOTION_USED[m.is_none() as usize].fetch_add(1, Ordering::Relaxed);
                if let Some(m) = m {
                    (lb.vel, lb.omega) = (from_body(&m[..3], &lb.rot), from_body(&m[3..], &lb.rot));
                }
            }
            delay
        } else {
            if !motion_to.is_empty() {
                // Host: this vehicle's motion to the clients that take it (`stream_sample`).
                let moving = live.iter().flatten().any(|(lb, _, _)| lb.vel.len() > 0.3 || lb.omega.len() > 0.05);
                if now_ms.saturating_sub(craft.stream_ms) >= if moving { MOTION_MS } else { MOTION_REST_MS } {
                    craft.stream_ms = now_ms;
                    let per_body: Vec<[f32; 6]> = live
                        .iter()
                        .map(|l| match l {
                            Some((lb, _, _)) => {
                                let (v, w) = (to_body(lb.vel, &lb.rot), to_body(lb.omega, &lb.rot));
                                [v[0], v[1], v[2], w[0], w[1], w[2]]
                            }
                            None => [f32::NAN; 6],
                        })
                        .collect();
                    let msg = stormworks_core::hostsync::motion_frame(id, &per_body);
                    for &c in &motion_to {
                        let r = stormworks_core::steamnet::Channel(MOTION_CHANNEL).send_unreliable(c, &msg);
                        static FAILS: AtomicU64 = AtomicU64::new(0);
                        if r != 1 && FAILS.fetch_add(1, Ordering::Relaxed) % 500 == 0 {
                            log_line(&format!("host motion: send to {c} failed (EResult {r}; logged every 500th)"));
                        }
                    }
                }
            }
            0
        };
        // A sleeping body (parked and left alone) steps no physics, but its rotors are still drawn
        // flown: their last pose kept, or a stopped rotor's, so the mast tilt and the blades' bend
        // stay when the player walks off. Before (2026-12) both ended 30 ticks after it fell asleep.
        if props_on {
            let step = STEP.load(Ordering::Relaxed);
            for (k, u) in model.props.iter().enumerate() {
                let Some(&ptr) = craft.comp_ptrs.get(u.comp) else { continue };
                if u.airscrew || live.get(u.body as usize).is_some_and(|l| l.is_some()) {
                    continue;
                }
                if audio_on && audio::main_rotor(u.def.flags, u.airscrew, u.tail_rotor) {
                    if let Some((s, _, _, _)) = prop_live_state(ptr, true).filter(|(s, _, _, _)| s.w.abs() * u.def.rotation_speed > 0.15) {
                        if let Some(lb) = bodies.get(u.body as usize).and_then(|&b| body_pose(b)) {
                            let inflow = craft.prop_v.get(k).copied().unwrap_or_default();
                            let out = model.prop_live(k, &lb, &s, inflow, false);
                            sounds.extend(audio::Rotor::sample(ptr, id, u, &lb, &s, &out));
                        }
                    }
                }
                let mut poses = rotor_poses();
                if let Some(p) = poses.get_mut(&ptr) {
                    p.1 = step;
                } else if let Some((s, _, _, _)) = prop_live_state(ptr, u.def.rotor()) {
                    let (cone, bend) = model.prop_rest(k, &s);
                    poses.insert(ptr, (crate::rotor::bladepose::RotorPose { disc: [0.0, 1.0, 0.0], cone, bend, ..Default::default() }, step));
                }
            }
        }
        let Some((mb, _, _)) = live.get(main).copied().flatten() else {
            // Asleep (landed, the player walked off) with its rotor idling: the dust keeps rising,
            // paced by the clock as no physics steps (a repeat sync call within 15 ms keeps its last puffs).
            let near = fx_eye.zip(bodies.get(main).and_then(|&b| body_pose(b))).filter(|(eye, mb)| (mb.to_world(model.com) - *eye).len() < crate::fx::RANGE);
            match near {
                Some(_) if !crate::fx::DUST.load(Ordering::Relaxed) || physics_scene == 0 => craft.dust.clear(),
                None => craft.dust.clear(),
                Some(_) if now_ms.saturating_sub(craft.sleep_dust_ms) < 15 => sleep_keep.push(id),
                Some((_, mb)) => {
                    let lbs: Vec<LiveBody> = bodies.iter().map(|&b| body_pose(b).unwrap_or(mb)).collect();
                    let own_cell = std::cell::OnceCell::new();
                    let own = || own_cell.get_or_init(|| env::own_filter(&model, &lbs, main, &bodies));
                    let mut impacts = Vec::new();
                    for (k, u) in model.props.iter().enumerate() {
                        if !props_on || u.airscrew || u.tail_rotor {
                            continue;
                        }
                        let Some(lb) = lbs.get(u.body as usize) else { continue };
                        let Some((s, linked, _, _)) = craft.comp_ptrs.get(u.comp).and_then(|&p| prop_live_state(p, u.def.rotor())) else { continue };
                        let hub = lb.to_world(u.hub);
                        let omega = std::f64::consts::TAU * s.w.abs() * u.def.rotation_speed;
                        let radius = model.prop_geom(k, s.blades, s.length).radius;
                        if !(linked && hub.y > 0.0 && omega > 2.0 && radius > 0.0) {
                            continue;
                        }
                        let coll = if s.w < 0.0 { -s.pitch } else { s.pitch };
                        let v_idle = (0.075 * omega * radius).clamp(0.0, 10.5);
                        let axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
                        if coll < -0.15 || v_idle <= 4.2 || (-axis).y >= -0.35 {
                            continue;
                        }
                        let hit = env::wash_impact(physics_scene, scene, hub, axis, -axis, radius, (3.0 * radius).clamp(6.0, 20.0), own());
                        if let Some(hit) = hit.filter(|h| h.dist / (2.0 * radius) < 1.5) {
                            let (_, rain) = weather_at(scene, hub);
                            impacts.push(crate::fx::dust::WashImpact { pos: hit.pos, radius, speed: v_idle, height_ratio: hit.dist / (2.0 * radius), water: hit.water, rain, spin: s.w.signum(), drift: V3::ZERO });
                        }
                    }
                    let dt = if craft.sleep_dust_ms == 0 { 1.0 / 60.0 } else { ((now_ms - craft.sleep_dust_ms) as f64 * 1e-3).clamp(1.0 / 120.0, 0.05) };
                    craft.sleep_dust_ms = now_ms;
                    let dust = craft.dust.step(&impacts, mb.wind, dt);
                    sleep_fresh.push(id);
                    if !dust.is_empty() {
                        let pace = Some((bodies[main], mb.world_to_grid(mb.com), mb.com, V3::ZERO));
                        fx_out.push(crate::fx::Snapshot { id, now: craft.trails.now, dt, trails: Vec::new(), clouds: Vec::new(), lerx: Vec::new(), cones: Vec::new(), dust, pace });
                    }
                }
            }
            continue;
        };
        let com = [mb.com.x, mb.com.y, mb.com.z];
        if com == craft.last_com && !client {
            if props_on && audio_on {
                for u in model.props.iter().filter(|u| audio::main_rotor(u.def.flags, u.airscrew, u.tail_rotor)) {
                    let Some(&ptr) = craft.comp_ptrs.get(u.comp) else { continue };
                    if prop_live_state(ptr, true).is_some_and(|(s, _, _, _)| s.w.abs() * u.def.rotation_speed > 0.15) {
                        repeated.push(ptr);
                    }
                }
            }
            sleep_keep.push(id);
            continue; // physics has not stepped since our last forces (second sync call)
        }
        // Frame check: the model's centre of mass must land near Bullet's.
        let off = (mb.to_world(model.com) - mb.com).len();
        if off > 5.0 {
            if !craft.warned {
                craft.warned = true;
                log_line(&format!("flight: vehicle {id}: model CoM lands {off:.1} m from the physics CoM; forces not applied (frame mismatch)"));
            }
            continue;
        }
        #[cfg(feature = "logging")]
        if !craft.warned {
            // Once per model: where each body's parts land vs its physics CoM (frame check).
            craft.warned = true;
            let mut lines = Vec::new();
            for (bi, l) in live.iter().enumerate() {
                let Some((lb, _, mass)) = l else { continue };
                let pts: Vec<V3> = model.comps.iter().filter(|c| c.body as usize == bi).map(|c| crate::physics::body::aero_pos(c.pos)).collect();
                if pts.is_empty() {
                    continue;
                }
                let c = pts.iter().fold(V3::ZERO, |a, p| a + *p) * (1.0 / pts.len() as f64);
                lines.push(format!("b{bi} {} parts {mass:.0} kg: parts centre {:.2} m from CoM", pts.len(), (lb.to_world(c) - lb.com).len()));
            }
            log_line(&format!("flight: vehicle {id}: main body {main}, model CoM {off:.2} m from physics CoM; {}", lines.join("; ")));
            // Arrow frame check: the body render matrix must place the model CoM where physics does.
            let r = body_render_matrix(bodies[main]).unwrap_or([0.0; 16]);
            let g = mb.world_to_grid(mb.to_world(model.com));
            let p = crate::math::xf_point(&r, g);
            log_line(&format!(
                "flight: vehicle {id}: render matrix places the CoM {:.2} m from physics (arrows fall back to tick positions above 20 m)",
                (p - mb.to_world(model.com)).len()
            ));
        }
        craft.last_com = com;
        craft.sleep_dust_ms = now_ms;
        stepped = true;
        if craft.stall.len() != model.panels.len() {
            craft.stall = model.fresh_stall();
        }
        let filler = mb;
        let lbs: Vec<LiveBody> = live.iter().map(|l| l.map_or(filler, |x| x.0)).collect();
        let total_mass: f64 = live.iter().flatten().map(|l| l.2).sum();
        // Tank fluid adds weight but not inertia: the game applies it as a force.
        let fluid: Vec<(f64, Vec<(V3, f64)>)> = bodies.iter().zip(&live).map(|(&b, l)| l.map_or_else(Default::default, |l| body_fluid_compartments(b, l.2))).collect();
        let weight_mass = total_mass + fluid.iter().map(|f| f.0).sum::<f64>();
        // Safety net against a blow-up: no single force above 60 g of the whole vehicle.
        let fmax = 60.0 * 9.81 * total_mass.max(1.0);
        let rbs: HashSet<usize> = live.iter().flatten().map(|l| l.1).collect();
        let mut jet_fill = fill_jets(&rbs, apply_force);
        if !client {
            let mj = crate::modjet::bridge::take_forces(&rbs, apply_force);
            if mj.1 > 0 {
                jet_fill = (jet_fill.0 + mj.0, jet_fill.1 + mj.1, jet_fill.2 + mj.2, jet_fill.3 + mj.3);
            }
        }
        let (ground, wing_height) = if craft.sw.ground.unwrap_or_else(|| on(S_GROUND)) {
            ground_factors(physics_scene, scene, &model, &lbs, main, &bodies)
        } else {
            (Vec::new(), None)
        };
        let mut deflect: Vec<f64> =
            model.fin_live.iter().map(|f| f.and_then(|f| Some(f.sign * live_angle(*craft.comp_ptrs.get(f.comp)?, f.src)?)).unwrap_or(0.0)).collect();
        craft.flex.step(
            id,
            craft.key,
            &model,
            &bodies,
            &lbs,
            main,
            &mb,
            craft.dt,
            &craft.stall,
            &mut deflect,
            &craft.comp_ptrs,
            &live,
            &fluid,
            &flex_local_forces,
            &ext_vehicles,
            fmax,
            client,
            step,
            client_delay,
            now_ms,
            flex_visual_on,
            flex_aero_on,
            &flex_to,
            &flex_streams,
            &mut flex_visual,
        );
        // Propeller slipstreams, from each one's inflow as of the last tick.
        craft.prop_v.resize(model.props.len(), 0.0);
        craft.prop_ring.resize(model.props.len(), 0.0);
        craft.prop_peak.resize(model.props.len(), (0.0, 0));
        craft.prop_lag.resize(model.props.len(), crate::rotor::lag::State::default());
        craft.prop_bar.resize(model.props.len(), crate::rotor::stabbar::Bar::default());
        craft.prop_flap.resize(model.props.len(), V3::ZERO);
        craft.prop_omega.resize(model.props.len(), None);
        craft.prop_domega.resize(model.props.len(), 0.0);
        let slips: Vec<Option<crate::physics::model::Slipstream>> = (0..model.props.len())
            .map(|k| {
                let u = &model.props[k];
                let lb = live.get(u.body as usize).copied().flatten()?.0;
                let (s, linked, _, _) = prop_live_state(*craft.comp_ptrs.get(u.comp)?, u.def.rotor())?;
                let below = lb.to_world(u.hub).y <= 0.0;
                let slip = (props_on && linked && !below).then(|| model.slipstream(k, &lb, &s, craft.prop_v[k] + craft.prop_ring[k], (!u.airscrew).then(|| lb.dir_to_world(craft.prop_flap[k])))).flatten();
                if want_debug && craft.in_debug_range {
                    let why = if slip.is_some() {
                        "has a slipstream"
                    } else if !props_on {
                        "no slipstream: the plugin's propeller model is off for it"
                    } else if !linked {
                        "no slipstream: not driven by a shaft"
                    } else if below {
                        "no slipstream: below sea level"
                    } else {
                        "no slipstream: inflow under 0.5 m/s"
                    };
                    note_wash(craft.comp_ptrs[u.comp], &model.comps[u.comp].def, why);
                }
                slip
            })
            .collect();
        let washes: Vec<crate::physics::model::Slipstream> = slips.iter().flatten().copied().collect();
        craft.washes = washes.iter().map(|sl| crate::physics::model::Slipstream { hub: mb.to_aero(sl.hub), axis: mb.dir_to_aero(sl.axis), wake: mb.dir_to_aero(sl.wake), ..*sl }).collect();
        let mut forces = model.live_forces(&lbs, main, &mut craft.stall, &ground, &deflect, &washes);
        // Wings and fuselage only: the flight data's lift, drag and coefficients leave out rotor thrust.
        let n_aero = forces.len();
        // Propellers and rotors: blade-element forces at each one's live speed and pitch.
        let step = STEP.load(Ordering::Relaxed);
        let vrs = craft.sw.vrs.unwrap_or_else(|| on(S_VRS));
        let mut prop_out: Vec<(usize, crate::physics::model::PropOut, f64, f64)> = Vec::new();
        if !props_on {
            // Switched off: hand thrust and shaft load back to the game this tick, not when the entries age out.
            let mut loads = prop_loads();
            model.props.iter().filter_map(|u| craft.comp_ptrs.get(u.comp)).for_each(|p| {
                loads.remove(p);
            });
        }
        for (k, u) in model.props.iter().enumerate().filter(|_| props_on) {
            let Some(&ptr) = craft.comp_ptrs.get(u.comp) else {
                continue;
            };
            let Some(lb) = live.get(u.body as usize).copied().flatten().map(|l| l.0) else {
                continue;
            };
            let state = prop_live_state(ptr, u.def.rotor()).map(|(s, linked, coupling, hinged)| {
                let load = model.prop_load(k, s.blades, s.length, s.w);
                (s, linked, coupling, hinged, load)
            });
            // Under water (air props only push in air) or folded: the game's own behaviour.
            let Some((s, linked, coupling, _, (mass, per_nm, i_phys, i_slot))) = state.filter(|_| lb.to_world(u.hub).y > 0.0) else {
                prop_loads().remove(&ptr);
                craft.prop_omega[k] = None;
                continue;
            };
            // Teetering heads' stabilizer bar (`stabbar`): its tilt from the shaft adds cyclic.
            let (ex, ey, ez) = (lb.dir_to_world(u.ex).norm(), lb.dir_to_world(u.axis).norm(), lb.dir_to_world(u.ez).norm());
            let bar = (u.def.rotor() && !u.airscrew && !u.tail_rotor && crate::physics::prop::Hub::of(u.hub_type) == crate::physics::prop::Hub::Teetering).then(|| {
                let omega = 2.0 * std::f64::consts::PI * s.w.abs() * u.def.rotation_speed;
                crate::rotor::stabbar::cyclic(craft.prop_bar[k].step(ey, omega, craft.dt), ex, ez)
            });
            if bar.is_none() {
                craft.prop_bar[k] = crate::rotor::stabbar::Bar::default();
            }
            let bar_cyc = bar.unwrap_or([0.0; 2]);
            let flown = crate::physics::model::PropLive { cyclic: [s.cyclic[0] + bar_cyc[0], s.cyclic[1] + bar_cyc[1]], ..s };
            let mut out = model.prop_live_step(k, &lb, &flown, craft.prop_v[k] + craft.prop_ring[k], vrs, Some(lb.dir_to_world(craft.prop_flap[k])), craft.dt);
            if !(out.force.len().is_finite() && out.moment.len().is_finite() && out.v_target.is_finite() && out.flap.len().is_finite()) {
                continue;
            }
            if audio_on && audio::main_rotor(u.def.flags, u.airscrew, u.tail_rotor) {
                sounds.extend(audio::Rotor::sample(ptr, id, u, &lb, &flown, &out));
            }
            craft.prop_flap[k] = lb.dir_to_aero(out.flap);
            // The blades' angular acceleration, filtered over 0.05 s (the shaft speed moves in steps).
            if let Some(prev_w) = craft.prop_omega[k] {
                let raw = (out.omega - prev_w) / craft.dt.max(1e-4);
                craft.prop_domega[k] += (craft.dt / 0.05).min(1.0) * (raw - craft.prop_domega[k]);
            }
            craft.prop_omega[k] = Some(out.omega);
            // Flap stops: their stiff gyroscopic moment taken implicitly (`model::stops_implicit`).
            let stop = crate::physics::model::stops_implicit(out.stop, out.gyro, model.inertia, |m| mb.axial_to_aero(m), craft.dt);
            out.moment += stop - out.stop;
            out.stop = stop;
            craft.prop_v[k] += (craft.dt / out.tau).min(1.0) * (out.v_base - craft.prop_v[k]);
            craft.prop_ring[k] += (craft.dt / out.tau_ring).min(1.0) * (out.v_ring - craft.prop_ring[k]);
            // Peak power over the last 2 s (F9 label).
            let power = out.torque * out.omega;
            if power >= craft.prop_peak[k].0 || step > craft.prop_peak[k].1 + 120 {
                craft.prop_peak[k] = (power, step);
            }
            if cfg!(feature = "logging") && step % 60 == 0 {
                let at = lb.to_world(u.hub);
                let axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
                let fwd = (lb.vel + lb.omega.cross(at - lb.com) - lb.wind).dot(axis);
                log_line(&format!(
                    "prop {k}: shaft {:.2} blade {:.2} rev/s, input {:.2} angle {:.1} deg, axial speed {fwd:.1} m/s, inflow {:.1}/{:.1} m/s, thrust {:.0} N (along nose {:.0}), torque {:.0} Nm, power {:.0} kW, stalled {:.2}, shaft drop {:.3}/tick, rev {} flip {} linked {linked} coupled {coupling:.2}",
                    s.w,
                    out.omega / (2.0 * std::f64::consts::PI),
                    s.pitch,
                    out.blade_angle.to_degrees(),
                    craft.prop_v[k] + craft.prop_ring[k],
                    out.v_target,
                    out.thrust,
                    out.force.dot(mb.dir_to_world(v3(1.0, 0.0, 0.0))),
                    out.torque,
                    out.torque * out.omega / 1000.0,
                    out.stalled,
                    per_nm * out.torque,
                    s.reversed,
                    s.flip
                ));
                if u.def.rotor() {
                    // Helicopter state for diagnosis: inputs, where the disc leans, and how the craft moves.
                    let d = out.force.norm();
                    let (nose, right) = (mb.dir_to_world(v3(1.0, 0.0, 0.0)), mb.dir_to_world(v3(0.0, 1.0, 0.0)));
                    let (vb, wb) = (mb.dir_to_aero(mb.vel - mb.wind), mb.axial_to_aero(mb.omega));
                    let deg = |x: f64| x.clamp(-1.0, 1.0).asin().to_degrees();
                    log_line(&format!(
                        "rotor {k}: cyclic [{:.2}, {:.2}], stabilizer bar adds [{:.2}, {:.2}], thrust leans {:.1} deg forward {:.1} deg right; craft fwd {:.1} right {:.1} up {:.1} m/s, pitch {:.1} roll {:.1} deg, rates roll {:.0} pitch {:.0} yaw {:.0} deg/s",
                        s.cyclic[0],
                        s.cyclic[1],
                        bar_cyc[0],
                        bar_cyc[1],
                        deg(d.dot(nose)),
                        deg(d.dot(right)),
                        vb.x,
                        vb.y,
                        -vb.z,
                        deg(nose.y),
                        deg(-right.y),
                        wb.x.to_degrees(),
                        wb.y.to_degrees(),
                        wb.z.to_degrees()
                    ));
                }
            }
            update_prop_load(ptr, PropLoad { torque: out.torque, sign: if s.w < 0.0 { -1.0 } else { 1.0 }, per_nm, step, mass, i_phys, i_slot, coupled: coupling > 0.0, prev_next: None });
            // Lead-lag (`lag`): every blade's steady lag under the torque, and the cyclic lag,
            // which the hub's sway drives and which pushes the hub back (ground resonance).
            let lag = match model.prop_lag(k, s.blades, s.length).filter(|_| !u.airscrew) {
                Some(p) => {
                    let lag0 = p.steady(out.torque, out.omega);
                    let turn = if s.reversed { -1.0 } else { 1.0 };
                    let axis = lb.dir_to_world(u.axis).norm() * turn;
                    let spin = axis * out.spin;
                    let up = out.disc.dot(axis);
                    let flap = if up > 0.1 { out.disc.reject(axis) * (-1.0 / up) } else { V3::ZERO };
                    let f = p.forcing(out.lag_harm, spin, out.omega, out.cone * turn, flap);
                    let v_hub = lb.vel + lb.omega.cross(out.at - lb.com);
                    let inv_m = crate::rotor::lag::hub_inv_mass(total_mass.max(model.mass), model.inertia, out.at - mb.com, |v| mb.axial_to_aero(v));
                    let push = craft.prop_lag[k].step(&p, spin, out.omega, v_hub, f, lag0, craft.dt, inv_m);
                    out.force += push;
                    if cfg!(feature = "logging") && step % 60 == 0 && p.whirls() {
                        log_line(&format!(
                            "rotor {k} lag: steady {:.2} deg, cyclic {:.2} deg, hub push {:.0} N, hub sway {:.3} m/s (ν {:.2}, damping {:.2}, whirl {:.2} Hz)",
                            lag0.to_degrees(),
                            craft.prop_lag[k].z.len().to_degrees(),
                            push.len(),
                            v_hub.reject(axis).len(),
                            p.nu2.sqrt(),
                            p.zeta,
                            (1.0 - p.nu2.sqrt()) * out.omega / std::f64::consts::TAU
                        ));
                    }
                    lag0
                }
                None => {
                    craft.prop_lag[k] = crate::rotor::lag::State::default();
                    0.0
                }
            };
            if !u.airscrew {
                // How the drawn blades ride: the tip-path plane in the part's mesh frame, and the coning.
                let n = if out.disc.dot(ey) < 0.0 { -out.disc } else { out.disc };
                let z = craft.prop_lag[k].z;
                let b = craft.prop_bar[k].normal;
                let pose = crate::rotor::bladepose::RotorPose {
                    disc: [n.dot(ex), n.dot(ey), n.dot(ez)],
                    cone: out.cone,
                    bend: out.bend,
                    lag,
                    lag_cyc: [z.dot(ex), z.dot(ey), z.dot(ez)],
                    bar: [b.dot(ex), b.dot(ey), b.dot(ez)],
                };
                rotor_poses().insert(ptr, (pose, step));
            }
            // The air's torque on the spin axis reaches the airframe only through an actually
            // coupled shaft (`coupling > 0`, i.e. an engine/motor/turbine/other shaft mass behind
            // an engaged clutch); a free rotor or one behind a disengaged clutch just changes speed.
            // A driven propeller's slipstream swirl hands part of that torque back through the wing and tail.
            // A driven mast also carries what speeds the blades up: Q_aero + I·dΩ/dt, so its reaction
            // on the airframe is −spin·I·dΩ/dt about the axis on top of the air's (out.moment · axis
            // = −spin·Q_aero). A free rotor's (I·dΩ/dt = −Q_aero) is nothing, as above.
            let torque = if coupling > 0.0 {
                let axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
                let swirl = slips[k].filter(|_| u.airscrew).map_or(V3::ZERO, |sl| model.swirl_recovery(&sl, &lbs, &out));
                let axial_reaction = out.axial + swirl - axis * (i_phys * craft.prop_domega[k] * out.spin);
                (out.moment - out.axial) + axial_reaction * coupling
            } else {
                out.moment - out.axial
            };
            forces.push(crate::physics::model::LiveForce { body: u.body as usize, force: out.force, at: out.at, torque });
            prop_out.push((k, out, s.w, craft.prop_peak[k].0));
        }
        craft.flex.prev_prop_forces = prop_out.iter().map(|(k, o, _, _)| (model.props[*k].body as usize, o.force, o.at)).collect();
        // Thrust = what accelerates the vehicle besides our air forces and gravity (engines, props;
        // also ground contact while rolling), along the nose.
        if let Some(pc) = craft.prev_com.filter(|_| !client) {
            craft.dt = crate::physics::model::measure_step(craft.dt, mb.com - pc, mb.vel);
        }
        craft.prev_com = Some(mb.com);
        crate::game::watch::note(id, mb.com, bodies.get(main).copied().unwrap_or(0), mb.world_to_grid(mb.com));
        // The vehicle's own CoM: a payload on a hardpoint reports its carrier's rigid-body CoM.
        let own_com = mb.to_world(model.com);
        crate::game::watch::add_row(crate::game::watch::Row { id, com: own_com, vel: mb.vel, mass: total_mass, parts: model.comps.len(), modelled: true, loaded: true, fixed: false });
        #[cfg(feature = "logging")]
        if crate::game::watch::watched() == Some(id) && !client {
            watch_log(id, &mb, live.get(main).copied().flatten().map_or(0, |l| l.1), &model, &forces, craft.dt, fmax, &deflect);
        }
        let vcom = live.iter().flatten().fold(V3::ZERO, |a, l| a + l.0.vel * l.2) * (1.0 / total_mass.max(1e-9));
        if let Some(pv) = craft.prev_vel {
            let other = (vcom - pv) * (total_mass / craft.dt) - craft.prev_aero - v3(0.0, -9.81 * weight_mass, 0.0);
            let raw = other.dot(mb.dir_to_world(v3(1.0, 0.0, 0.0)));
            if raw.is_finite() {
                craft.thrust += (raw - craft.thrust) * 0.05;
            }
        }
        craft.prev_vel = Some(vcom);
        craft.prev_aero = forces.iter().map(|f| if f.force.len() > fmax { f.force * (fmax / f.force.len()) } else { f.force }).fold(V3::ZERO, |a, f| a + f);
        if fx_eye.is_some_and(|e| (own_com - e).len() < crate::fx::RANGE) {
            let (fog, rain) = weather_at(scene, own_com);
            let rh = crate::fx::humidity(fog, rain);
            let vortices = crate::fx::tip_vortices(&model, &lbs, &forces[..n_aero], rh);
            craft.trails.step(craft.dt, &vortices, model.tips.len());
            let mut clouds = crate::fx::wing::wing_clouds(&model, &lbs, &forces[..n_aero], rh, craft.dt, &mut craft.mist);
            for c in &mut clouds {
                c.body = bodies.get(c.body).copied().unwrap_or(0);
            }
            let mut lerx = crate::fx::lerx::vortices(&model, &lbs, rh, craft.dt, &mut craft.mist);
            for c in &mut lerx {
                c.body = bodies.get(c.body).copied().unwrap_or(0);
            }
            let mut cones = if crate::fx::MACH_CLOUDS.load(Ordering::Relaxed) {
                crate::fx::mach::mach_cones(&model, &lbs, &forces[..n_aero], rh, craft.dt, &mut craft.mach)
            } else {
                craft.mach = Default::default();
                Vec::new()
            };
            for c in &mut cones {
                c.body = bodies.get(c.body).copied().unwrap_or(0);
            }
            // Rotor wash that reaches the ground raises dust, or spray off water.
            let dust = if crate::fx::DUST.load(Ordering::Relaxed) && physics_scene != 0 {
                let own_cell = std::cell::OnceCell::new();
                let own = || own_cell.get_or_init(|| env::own_filter(&model, &lbs, main, &bodies));
                let mut impacts = Vec::new();
                for (k, u) in model.props.iter().enumerate() {
                    // A spinning main rotor's blades stir the ground even at flat pitch, with little downwash:
                    // (hub, axis, radius, stirred air speed), world.
                    let idle = (props_on && !u.airscrew && !u.tail_rotor)
                        .then(|| {
                            let lb = live.get(u.body as usize).copied().flatten()?.0;
                            let (s, linked, _, _) = prop_live_state(*craft.comp_ptrs.get(u.comp)?, u.def.rotor())?;
                            let hub = lb.to_world(u.hub);
                            let omega = craft.prop_omega[k].unwrap_or(0.0).abs();
                            let radius = model.prop_geom(k, s.blades, s.length).radius;
                            let axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
                            let axis = (axis - lb.dir_to_world(craft.prop_flap[k])).norm();
                            (linked && hub.y > 0.0 && omega > 2.0 && radius > 0.0).then(|| (hub, axis, radius, (0.075 * omega * radius).clamp(0.0, 10.5)))
                        })
                        .flatten();
                    // The blades' stir is only felt hovering or taxiing, not in forward flight or when
                    // negative collective is actively blowing air upward away from the ground.
                    let upwash = slips[k].map_or(0.0, |sl| (sl.vi * (-sl.wake).y).max(0.0));
                    let idle_fade = (1.0 - mb.vel.len() / 15.0).clamp(0.0, 1.0) * (1.0 - upwash / 3.0).clamp(0.0, 1.0);
                    let idle = idle.map(|(hub, axis, radius, v)| (hub, axis, radius, v * idle_fade));
                    let v_idle = idle.map_or(0.0, |i| i.3);
                    if let Some(sl) = slips[k].filter(|sl| (-sl.wake).y < -0.35 && sl.vi > 3.0) {
                        if let Some(hit) = env::wash_impact(physics_scene, scene, sl.hub, sl.axis, -sl.wake, sl.radius, (7.0 * sl.radius).clamp(15.0, 50.0), own()) {
                            impacts.push(crate::fx::dust::WashImpact {
                                pos: hit.pos,
                                radius: sl.section(hit.dist).1,
                                // The induced flow only: the airspeed through the disc never reaches the ground.
                                speed: sl.induced_at(hit.dist).max(v_idle),
                                height_ratio: hit.dist / (2.0 * sl.radius),
                                water: hit.water,
                                rain,
                                spin: craft.prop_omega[k].map_or(0.0, |w| w.signum()),
                                drift: v3(mb.vel.x, 0.0, mb.vel.z),
                            });
                        }
                    } else if let Some((hub, axis, radius, v_idle)) = idle.filter(|i| i.3 > 4.2) {
                        let hit = env::wash_impact(physics_scene, scene, hub, axis, -axis, radius, (3.0 * radius).clamp(6.0, 20.0), own());
                        if let Some(hit) = hit.filter(|h| h.dist / (2.0 * radius) < 1.5) {
                            impacts.push(crate::fx::dust::WashImpact { pos: hit.pos, radius, speed: v_idle, height_ratio: hit.dist / (2.0 * radius), water: hit.water, rain, spin: craft.prop_omega[k].map_or(0.0, |w| w.signum()), drift: v3(mb.vel.x, 0.0, mb.vel.z) });
                        }
                    }
                }
                craft.dust.step(&impacts, mb.wind, craft.dt)
            } else {
                craft.dust.clear();
                Vec::new()
            };
            // Every 5 s while a tip condenses: the weather and how big the trails are. Logging
            // builds, every 15 s for a vehicle in flight that does not: why not (host vs client).
            static FX_LOG_MS: AtomicU64 = AtomicU64::new(0);
            let ms = crate::game::editor::now_ms();
            let condensing = vortices.iter().any(|v| crate::fx::condensed_radius(v.gamma, v.core, v.rho, v.dp_sat) > 0.0);
            let busy = condensing || !clouds.is_empty() || !lerx.is_empty() || !cones.is_empty();
            let status = cfg!(feature = "logging") && vcom.len() > 30.0;
            if (busy || status) && ms.saturating_sub(FX_LOG_MS.load(Ordering::Relaxed)) > if busy { 5000 } else { 15000 } {
                FX_LOG_MS.store(ms, Ordering::Relaxed);
                let g = forces[..n_aero].iter().fold(V3::ZERO, |a, f| a + f.force).len() / (total_mass.max(1.0) * 9.81);
                let [sent, guessed] = [0, 1].map(|i| NET_MOTION_USED[i].swap(0, Ordering::Relaxed));
                let interval = bodies.get(main).and_then(|b| net.get(b)).map_or(0, |e| e.interval);
                log_line(&format!(
                    "effects ({}): vehicle {id}: aero load {g:.1} g, {:.0} m/s, condensing {busy}, condensation in any weather {}{}",
                    if client { "client" } else { "host" },
                    vcom.len(),
                    crate::fx::ANY_WEATHER.load(Ordering::Relaxed),
                    if client {
                        format!("; body ticks with the host's motion {sent}, estimated from its poses {guessed}; poses every {interval} ticks")
                    } else {
                        String::new()
                    }
                ));
                let tips: Vec<String> = vortices
                    .iter()
                    .map(|v| format!("G{:.0} core {:.2} R {:.2}", v.gamma, v.core, crate::fx::condensed_radius(v.gamma, v.core, v.rho, v.dp_sat)))
                    .collect();
                log_line(&format!("effects: vehicle {id}: fog {fog:.2} rain {rain:.2} humidity {rh:.2} at {:.0} m, {:.0} m/s; tips {tips:?}; {} wing panels and {} strake vortices condensing; {} Mach cones", own_com.y, vcom.len(), clouds.len(), lerx.len(), cones.len()));
            }
            if !craft.trails.is_empty() || !clouds.is_empty() || !lerx.is_empty() || !cones.is_empty() || !dust.is_empty() {
                let trails = craft
                    .trails
                    .tips
                    .iter()
                    .enumerate()
                    .map(|(k, tr)| {
                        let head = vortices.iter().find(|v| v.tip == k).map(|v| {
                            let b = model.tips[k].body.min(lbs.len() - 1);
                            crate::fx::Head { body: bodies.get(b).copied().unwrap_or(0), local: lbs[b].world_to_grid(v.at), at: v.at }
                        });
                        (tr.iter().copied().collect(), head)
                    })
                    .collect();
                let mb = model.main_body.min(lbs.len() - 1);
                let pace = bodies.get(mb).map(|&b| (b, lbs[mb].world_to_grid(lbs[mb].com), lbs[mb].com, lbs[mb].vel));
                fx_out.push(crate::fx::Snapshot { id, now: craft.trails.now, dt: craft.dt, trails, clouds, lerx, cones, dust, pace });
            }
        } else {
            craft.trails = crate::fx::Trails::default();
            craft.mach = Default::default();
            craft.dust.clear();
        }
        // Only vehicles near the camera's focus; without a camera (none drawn yet) all of them.
        let size = model.grid.dims.iter().map(|&n| n as f64 * 0.25).fold(0.0, f64::max);
        let reach = DEBUG_RADIUS + size + if craft.in_debug_range { DEBUG_HYSTERESIS } else { 0.0 };
        craft.in_debug_range = focus.is_none_or(|e| (own_com - e).len() <= reach);
        if want_debug && craft.in_debug_range {
            // Missile fins: their own mesh, not their cells (that would paint the body).
            for (j, _) in craft.stall.iter().enumerate().filter(|(_, &st)| st > 0.5) {
                let part = model
                    .fin_comp
                    .get(j)
                    .copied()
                    .flatten()
                    .map(|c| c as usize)
                    .or_else(|| model.fin_live.get(j).copied().flatten().filter(|f| f.src == LiveSrc::Rudder).map(|f| f.comp));
                if let Some(&ptr) = part.and_then(|c| craft.comp_ptrs.get(c)) {
                    stalled_parts.insert(ptr, crate::paint::rgba(crate::paint::RED));
                }
            }
            for (p, _) in model.panels.iter().zip(&craft.stall).zip(&model.fin_comp).filter(|((_, &st), f)| st > 0.5 && f.is_none()).map(|(x, _)| x) {
                let body = bodies.get(model.panel_body(p).min(bodies.len().saturating_sub(1))).copied().unwrap_or(0);
                stalled.entry(body).or_default().extend(p.cells.iter().map(|&c| model.grid.cell(c)));
            }
            let mut d = flight_data(id, &craft.designations, &model, &lbs, &bodies, main, &forces[..n_aero], &craft.stall, weight_mass);
            craft.flex.fill_debug(&model, &mut d);
            let nose = mb.dir_to_world(v3(1.0, 0.0, 0.0));
            let (mut ef, mut ecalls, mut bits, mut wp, mut w) = live
                .iter()
                .flatten()
                .filter_map(|l| engine_forces.get(&l.1))
                .fold((V3::ZERO, 0, 0u8, V3::ZERO, 0.0), |a, e| (a.0 + e.0, a.1 + e.1, a.2 | e.2, a.3 + e.3, a.4 + e.4));
            if jet_fill.1 > 0 {
                // Jets the plugin kept pushing this tick.
                (ef, ecalls, bits, wp, w) = (ef + jet_fill.0, ecalls + jet_fill.1, bits | 1, wp + jet_fill.2, w + jet_fill.3);
            }
            for (k, o, shaft, peak) in &prop_out {
                let along = o.force.len();
                (ef, ecalls, bits, wp, w) = (ef + o.force, ecalls + 1, bits | 4, wp + o.at * along, w + along);
                let pb = (model.props[*k].body as usize).min(lbs.len() - 1);
                let plb = &lbs[pb];
                d.props.push(PropDebug {
                    name: model.comps[model.props[*k].comp].def.clone(),
                    rps: o.omega / (2.0 * std::f64::consts::PI),
                    shaft: *shaft,
                    thrust: o.thrust,
                    power: o.torque * o.omega,
                    torque: o.torque,
                    peak_power: *peak,
                    vrs: o.vrs,
                    blade_deg: o.blade_angle.to_degrees(),
                    stalled: o.stalled,
                    body: bodies.get(pb).copied().unwrap_or(0),
                    hub: (o.at, plb.world_to_grid(o.at)),
                    force: (o.force, plb.world_dir_to_grid(o.force)),
                    wash: slips[*k].map(|sl| {
                        let flux = crate::physics::model::atmosphere(o.at.y).rho * (sl.v0 + sl.vi) * std::f64::consts::PI * sl.radius * sl.radius;
                        let spin = if sl.axis.dot(o.disc) < 0.0 { -o.spin } else { o.spin };
                        (sl, [plb.world_dir_to_grid(sl.axis), plb.world_dir_to_grid(sl.wake)], spin * o.torque.max(0.0) / flux)
                    }),
                });
            }
            if w > 1.0 {
                let at = wp * (1.0 / w);
                d.thrust_at = Some(((at, mb.world_to_grid(at)), ef));
            }
            // Thrust sources exactly; else the acceleration estimate.
            (d.thrust_exact, d.thrust_source) = if ecalls > 0 {
                let names: Vec<&str> = THRUST_SOURCE_NAMES.iter().enumerate().filter(|(i, _)| bits & (1 << i) != 0).map(|(_, n)| *n).collect();
                (Some(ef.dot(nose)), names.join(", "))
            } else {
                (None, "est. from acceleration".into())
            };
            #[cfg(feature = "logging")]
            {
                static LAST_LOG: AtomicU64 = AtomicU64::new(0);
                let now = crate::game::editor::now_ms();
                if now.saturating_sub(LAST_LOG.load(Ordering::Relaxed)) > 10_000 {
                    LAST_LOG.store(now, Ordering::Relaxed);
                    log_line(&format!(
                        "thrust: vehicle {id}: {ecalls} engine force calls last step ({}), {:.0} N along nose; weight {:.0} N (tank fluid {:.0} kg), estimate {:.0} N",
                        d.thrust_source,
                        ef.dot(nose),
                        weight_mass * 9.81,
                        weight_mass - total_mass,
                        craft.thrust
                    ));
                }
            }
            d.thrust = craft.thrust;
            // Live CG (the game's own centre of mass; tank fluid is not in it, the game hangs its weight on
            // the tanks as a force) and centre of lift (neutral
            // point at this Mach), with their main-body grid positions so the overlay can place them smoothly.
            let cg = live.iter().flatten().fold(V3::ZERO, |a, l| a + l.0.com * l.2) * (1.0 / total_mass.max(1e-9));
            d.main_body = bodies[main];
            d.cg = Some((cg, mb.world_to_grid(cg)));
            if let Some(np) = model.neutral_point(d.mach.min(0.95), d.alt) {
                let w = mb.to_world(np);
                d.col = Some((w, mb.world_to_grid(w)));
                d.margin = Some((cg - w).dot(nose));
            }
            d.mac = model.mac_ref;
            d.ground = wing_height.map(|h| (h, ground.iter().copied().fold(1.0, f64::min)));
            d.step = craft.dt;
            debug.push(d);
        }
        // Every air load goes to the main body at its true point: same net force and moment on the
        // vehicle, but hinges and pivots no longer carry it, so sub-grid surfaces don't bend.
        // shortcut: assumes the vehicle's bodies are rigidly joined; per-body forces if loose parts matter.
        let Some((lb, rb, _)) = live.get(main).copied().flatten().filter(|_| !client) else {
            continue; // a client only shows the flight data: the host applies the forces
        };
        for f in forces {
            let scale = if f.force.len() > fmax { fmax / f.force.len() } else { 1.0 };
            let force = f.force * scale;
            let rel = f.at - lb.com;
            if !(force.len().is_finite() && rel.len().is_finite() && f.torque.len().is_finite()) {
                continue;
            }
            let fv = [force.x, force.y, force.z, 0.0];
            let rv = [rel.x, rel.y, rel.z, 0.0];
            apply_force(rb, fv.as_ptr(), rv.as_ptr());
            touch(rb, 1);
            if f.torque != V3::ZERO {
                let t = f.torque * scale;
                for (k, c) in [t.x, t.y, t.z].into_iter().enumerate() {
                    let at = (rb + OFF_RB_TOTAL_TORQUE + 8 * k) as *mut f64;
                    at.write_unaligned(at.read_unaligned() + c * f64_at(rb + OFF_RB_ANGULAR_FACTOR + 8 * k));
                }
            }
        }
        APPLIED.fetch_add(1, Ordering::Relaxed);
    }
    if stepped {
        crate::modjet::snap::note_sim_tick();
    }
    crate::modjet::bridge::prune_dead_bodies(&live_bodies);
    if !client {
        crate::modjet::bridge::flush_remaining_forces(physics_scene, apply_force);
        if crate::modjet::snap::sim_active() {
            crate::modjet::blast::apply_world(&live_bodies, scene, physics_scene, apply_force);
        } else {
            crate::pilot::gload::set_exhaust_damage(HashMap::new());
        }
        let explosions = crate::modjet::bridge::drain_explosions();
        if !explosions.is_empty() {
            type ExplosionPush = unsafe extern "system" fn(usize, *const [f64; 3], f32, f32, u32);
            let registry = scene + OFF_SCENE_PARTICLES;
            if let Some(rva) = stormworks_core::addrs::get().explosion_push.filter(|_| ptr_ok(registry, 0x20)) {
                let push: ExplosionPush = std::mem::transmute(MODULE_BASE.load(Ordering::Relaxed) + rva);
                for (pos, magnitude) in explosions {
                    push(registry, &pos, magnitude, 0.0, 0);
                }
            }
        }
    }
    crate::modjet::particles::tick(scene);
    audio::sweep(step, &mut sounds, &repeated);
    *FLOWN.write().unwrap_or_else(|p| p.into_inner()) = flown;
    if net.len() > 4096 {
        net.clear(); // bodies of despawned vehicles
    }
    st.net = net;
    st.crafts.retain(|id, _| {
        seen.contains(id)
    });
    VEHICLES.store(st.crafts.len() as u64, Ordering::Relaxed);
    // Empty while F9 is closed, so the render thread stops painting; kept on a repeat sync call.
    if stepped || !want_debug || st.crafts.is_empty() {
        crate::paint::publish(stalled);
        crate::paint::publish_flight_tint(std::mem::take(&mut stalled_parts));
    }
    if stepped || st.crafts.is_empty() {
        crate::flex::publish(flex_visual);
    }
    spawned_rows(scene);
    crate::game::watch::publish_rows();
    // A repeat sync call (physics has not stepped) gathers nothing: the last data stays, bar vehicles
    // that are gone (nothing steps once the last flown one despawns, so they would stay drawn).
    if want_debug {
        let mut d = DEBUG.lock().unwrap_or_else(|p| p.into_inner());
        if stepped || client || !debug.is_empty() || st.crafts.is_empty() {
            *d = debug;
        } else {
            d.retain(|v| st.crafts.contains_key(&v.id));
        }
    } else {
        DEBUG.lock().unwrap_or_else(|p| p.into_inner()).clear();
    }
    let mut snap = crate::fx::SNAPSHOT.lock().unwrap_or_else(|p| p.into_inner());
    if stepped || fx_eye.is_none() || st.crafts.is_empty() {
        snap.retain(|s| sleep_keep.contains(&s.id));
    } else {
        snap.retain(|s| st.crafts.contains_key(&s.id) && !sleep_fresh.contains(&s.id));
    }
    snap.extend(fx_out);
    drop(snap);
    // Built poses: the arrows, the watch camera and the trails place things exactly as the game draws them.
    if want_debug || crate::game::watch::watched().is_some() || fx_eye.is_some() {
        record_builds(st.crafts.values().flat_map(|c| c.bodies.iter().copied()));
    } else {
        BUILT_HISTORY.lock().unwrap_or_else(|p| p.into_inner()).clear();
    }
}

/// Vehicle id whose keep-active byte we forced on for the watch camera (reset on scene swap).
static FORCED_WATCH: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Every spawned vehicle from the game's own list (what Lua's getVehiclePos reads; empty on a
/// multiplayer client): rows for the ones the tick did not fly, and the watched one is kept loaded
/// through its keep-active byte, as a Keep Active block does (the game loads it within a second).
/// shortcut: a world saved while watching keeps that vehicle active after a game restart; restore
/// on save if that ever matters.
unsafe fn spawned_rows(scene: usize) {
    let watched = crate::game::watch::watched();
    for rec in ring(scene + OFF_SCENE_SPAWNED, 1 << 16).unwrap_or_default() {
        if !ptr_ok(rec, 0xE8) || *(rec as *const u8) != 0 {
            continue;
        }
        let id = read_u32_at(rec + 4);
        let pos = v3_f64(rec + 0x70);
        let row = crate::game::watch::Row { id, com: pos, vel: V3::ZERO, mass: 0.0, parts: 0, modelled: false, loaded: read_usize_at(rec + 0xE0) != 0, fixed: *((rec + 0xD2) as *const u8) != 0 };
        if crate::game::watch::add_row_if_new(row) {
            crate::game::watch::note(id, pos, 0, V3::ZERO);
        }
        let keep = (rec + 0xD5) as *mut u8;
        if watched == Some(id) {
            if *keep == 0 {
                *keep = 1;
                FORCED_WATCH.store(id, Ordering::Relaxed);
            }
        } else if FORCED_WATCH.load(Ordering::Relaxed) == id {
            // A real Keep Active block sets it again on the next tick.
            *keep = 0;
            FORCED_WATCH.store(0, Ordering::Relaxed);
        }
    }
}

