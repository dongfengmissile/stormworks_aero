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
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock, Mutex, OnceLock};

use crate::defs::Library;
use crate::game::editor::{body_comp_count, ptr_ok, ring, vehicle_bodies, vehicle_comps};
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at, RegionCacheScope};
use crate::physics::model::{Designations, LiveBody, LiveSrc, Model};
use crate::offsets::*;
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
pub(crate) type Raycast = unsafe extern "system" fn(usize, *const f64, *mut f64, *mut usize, i32, i32) -> u8;
pub(crate) type WaterHeight = unsafe extern "system" fn(usize, *const f64) -> f32;
pub(crate) static RAYCAST: OnceLock<Raycast> = OnceLock::new();
pub(crate) static WATER_HEIGHT: OnceLock<WaterHeight> = OnceLock::new();
pub(crate) type WeatherSample = unsafe extern "system" fn(usize, *mut f32, *const f64, u8);
pub(crate) static WEATHER_SAMPLE: OnceLock<WeatherSample> = OnceLock::new();

/// Fog and rain (0..1) at `p`, as the game's humidity and rain sensors read them.
unsafe fn weather_at(c_scene: usize, p: V3) -> (f64, f64) {
    let grid = c_scene + OFF_SCENE_WEATHER;
    let Some(sample) = WEATHER_SAMPLE.get() else { return (0.0, 0.0) };
    if read_u32_at(grid + 4) >> 16 < 2 {
        return (0.0, 0.0); // grid not built yet
    }
    let mut out = [0f32; 8];
    sample(grid, out.as_mut_ptr(), [p.x, p.y, p.z].as_ptr(), 1);
    let ok = |v: f32| if v.is_finite() { v as f64 } else { 0.0 };
    (ok(out[2]), ok(out[1]))
}

/// Height of world point `p` above whatever is below it (ground, buildings, water) within `max` metres,
/// ignoring the vehicle's own bodies (`own` physics objects). None = nothing that close.
unsafe fn height_above_surface(physics_scene: usize, c_scene: usize, p: V3, max: f64, own: &dyn Fn(usize, V3) -> bool) -> Option<f64> {
    let mut top: Option<f64> = None;
    if let Some(ray) = RAYCAST.get() {
        let mut from = p;
        for _ in 0..8 {
            let r = [from.x, from.y, from.z, from.x, p.y - max, from.z];
            let (mut hit, mut obj) = ([0f64; 3], 0usize);
            if from.y <= p.y - max || ray(physics_scene, r.as_ptr(), hit.as_mut_ptr(), &mut obj, 0x7F, 0xFF) == 0 {
                break;
            }
            if own(obj, v3(hit[0], hit[1], hit[2])) {
                from = v3(hit[0], hit[1] - 0.05, hit[2]); // our own landing gear or fuselage: look past it
                continue;
            }
            top = Some(hit[1]);
            break;
        }
    }
    if let Some(water) = WATER_HEIGHT.get() {
        let w = water(c_scene + OFF_SCENE_WATER_FIELD, [p.x, p.y, p.z].as_ptr()) as f64;
        if w.is_finite() && p.y - w < max {
            top = Some(top.map_or(w, |t| t.max(w)));
        }
    }
    top.map(|t| (p.y - t).max(0.0))
}

/// Ground-effect factor φ per panel (vertical surfaces get none); empty when the vehicle is well clear.
unsafe fn ground_factors(physics_scene: usize, c_scene: usize, m: &Model, lbs: &[LiveBody], main: usize, bodies: &[usize]) -> (Vec<f64>, Option<f64>) {
    let span = m.b_ref;
    if span <= 0.0 || RAYCAST.get().is_none() {
        return (Vec::new(), None);
    }
    // Our own bodies, and anything inside our voxel box (wheels and other parts with their own colliders).
    let objs: HashSet<usize> = bodies.iter().map(|&b| read_usize_at(b + OFF_BODY_PHYS_OBJ)).collect();
    // Box in grid metres (cell c spans c ± 0.5; one empty padding cell all round). Its floor is the bottom
    // face of the lowest block, so a runway touching the wheels is ground, not us.
    let (lo, hi) = (
        v3(m.grid.min[0] as f64, (m.grid.min[1] + 1) as f64 - 0.5, m.grid.min[2] as f64) * 0.25 + v3(0.0, 0.02, 0.0),
        v3((m.grid.min[0] + m.grid.dims[0] as i32) as f64, (m.grid.min[1] + m.grid.dims[1] as i32) as f64, (m.grid.min[2] + m.grid.dims[2] as i32) as f64)
            * 0.25,
    );
    let mb = &lbs[main];
    let own = |obj: usize, hit: V3| {
        let g = mb.world_to_grid(hit);
        objs.contains(&obj) || (g.x > lo.x && g.x < hi.x && g.y > lo.y && g.y < hi.y && g.z > lo.z && g.z < hi.z)
    };
    let max = 1.5 * span; // φ > 0.99 above
    if height_above_surface(physics_scene, c_scene, lbs[main].to_world(m.com), max + 5.0, &own).is_none() {
        return (Vec::new(), None);
    }
    let mut lowest: Option<f64> = None;
    let phis: Vec<f64> = m
        .panels
        .iter()
        .map(|p| {
            let lb = &lbs[m.panel_body(p).min(lbs.len() - 1)];
            let Some(h) = height_above_surface(physics_scene, c_scene, lb.to_world(p.centroid), max, &own) else {
                return 1.0;
            };
            let level = lb.dir_to_world(p.n).y.abs(); // a fin standing upright feels none
            if level > 0.7 {
                lowest = Some(lowest.map_or(h, |l: f64| l.min(h)));
            }
            1.0 - (1.0 - crate::physics::model::ground_effect(h, span)) * level
        })
        .collect();
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        let now = crate::game::editor::now_ms();
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            let min_phi = phis.iter().copied().fold(1.0, f64::min);
            log_line(&format!(
                "ground effect: lowest level panel {:?} m above the surface (span {span:.1} m), strongest induced-drag factor {min_phi:.2}",
                lowest.map(|h| (h * 100.0).round() / 100.0)
            ));
        }
    }
    (phis, lowest)
}

/// A jet nozzle's spool model and where its thrust acts (last game call), keyed by nozzle definition and
/// grid position so it survives respawning the vehicle.
struct Jet {
    spool: crate::physics::spool::Spool,
    rb: usize,
    rel: [f64; 3],
    dir: [f64; 3],
    called: bool,
    seen_ms: u64,
}
static JETS: LazyLock<Mutex<HashMap<usize, Jet>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

/// A nozzle queued thrust `f` (world axes) at `rel` (from the centre of mass) on `phys_obj`'s rigid body:
/// feed its spool model and return the thrust to queue instead. None = not a nozzle we can read.
pub(crate) unsafe fn jet_sample(this: usize, phys_obj: usize, f: [f32; 3], rel: *const f32) -> Option<[f32; 3]> {
    use crate::game::editor::{ptr_ok, ring};
    let def_type = |c: usize| -> Option<u32> {
        let def = ptr_ok(c, 0x60).then(|| read_usize_at(c + 0x58))?;
        ptr_ok(def, OFF_JET_DEF_TYPE + 4).then(|| read_u32_at(def + OFF_JET_DEF_TYPE))
    };
    if def_type(this)? != 4 || !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    // Shaft RPS from the spooling parts upstream (compressor / combustor / turbine share it).
    let rps = ring(this + OFF_JET_UPSTREAM, 64)?
        .into_iter()
        .filter(|&n| matches!(def_type(n), Some(1..=3)) && ptr_ok(n, OFF_JET_RPS + 4))
        .map(|n| f32::from_bits(read_u32_at(n + OFF_JET_RPS)) as f64)
        .fold(f64::NAN, f64::max);
    if !rps.is_finite() {
        return None;
    }
    // The game scales jet thrust by its own linear altitude factor; use its air density curve instead
    // (what its propellers, rotors and the plugin's aerodynamics use): thrust ∝ air mass flow. A chain that
    // also turns a shaft already had its combustor's air scaled (`turboshaft_air`): only the game's factor goes.
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let (lapse, linear) = jet_air(phys_obj)?;
    let lapse = if drives_shaft(this) { 1.0 } else { lapse };
    let k = if linear > 0.01 { lapse / linear } else { 0.0 };
    let f = f.map(|x| (x as f64 * k) as f32);
    let n = f.iter().map(|&x| (x as f64).powi(2)).sum::<f64>().sqrt();
    let key = this;
    let now = crate::game::editor::now_ms();
    let mut jets = JETS.lock().unwrap_or_else(|p| p.into_inner());
    if jets.len() > 512 {
        jets.retain(|_, j| now.saturating_sub(j.seen_ms) <= 2000);
        if jets.len() > 512 {
            jets.clear();
        }
    }
    let j = jets.entry(key).or_insert(Jet { spool: Default::default(), rb: 0, rel: [0.0; 3], dir: [0.0; 3], called: false, seen_ms: 0 });
    j.spool.sample(rps, n);
    if n > 1e-6 {
        j.dir = f.map(|x| x as f64 / n);
    }
    j.rb = rb;
    if !rel.is_null() {
        j.rel = [0, 1, 2].map(|k| rel.add(k).read_unaligned() as f64);
    }
    j.called = true;
    j.seen_ms = now;
    let out = j.spool.output();
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            log_line(&format!("jet spool: nozzle {this:#x} shaft {rps:.1} RPS, game thrust {n:.0} N, applied {out:.0} N"));
        }
    }
    Some(j.dir.map(|d| (d * out) as f32))
}

/// A jet on `phys_obj`: the air it takes against sea level standing still (density, and with the
/// ram air setting `jet_thrust_lapse`'s speed term too), and the game's own linear altitude factor.
unsafe fn jet_air(phys_obj: usize) -> Option<(f64, f64)> {
    use crate::game::editor::ptr_ok;
    if !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let h = if ptr_ok(rb + OFF_RB_COM, 24) { f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64) } else { 0.0 };
    let linear = (1.0 - h * 1.5 / 40_000.0).clamp(0.0, 1.0);
    let density = crate::physics::model::atmosphere(h).rho / f64::from_bits(crate::physics::model::SEA_LEVEL_RHO.load(Ordering::Relaxed)).max(1e-6);
    let lapse = if jet_ram_obj(phys_obj) && ptr_ok(rb + OFF_RB_LIN_VEL, 24) {
        crate::physics::model::jet_thrust_lapse(v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a, h)
    } else {
        density
    };
    lapse.is_finite().then_some((lapse, linear))
}

/// A turboshaft on `phys_obj`: its air mass flow against sea level standing still
/// (`turboshaft_flow_lapse`; at rest without the ram air setting).
unsafe fn turboshaft_lapse(phys_obj: usize) -> Option<f64> {
    use crate::game::editor::ptr_ok;
    if !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let h = if ptr_ok(rb + OFF_RB_COM, 24) { f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64) } else { 0.0 };
    let mach = if jet_ram_obj(phys_obj) && ptr_ok(rb + OFF_RB_LIN_VEL, 24) { v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a } else { 0.0 };
    let lapse = crate::physics::model::turboshaft_flow_lapse(mach, h);
    lapse.is_finite().then_some(lapse)
}

/// Jet stage `comp`'s chain (neighbours both ways) holds a turbine linked to a shaft network.
unsafe fn drives_shaft(comp: usize) -> bool {
    use crate::game::editor::{ptr_ok, ring};
    let def_type = |c: usize| -> Option<u32> {
        let def = ptr_ok(c, 0x60).then(|| read_usize_at(c + 0x58))?;
        ptr_ok(def, OFF_JET_DEF_TYPE + 4).then(|| read_u32_at(def + OFF_JET_DEF_TYPE))
    };
    let (mut todo, mut seen) = (vec![comp], Vec::new());
    while let Some(c) = todo.pop() {
        if seen.contains(&c) || seen.len() >= 32 {
            continue;
        }
        seen.push(c);
        if def_type(c) == Some(3) && ptr_ok(c, OFF_JET_SHAFT_NET + 8) && read_usize_at(c + OFF_JET_SHAFT_NET) != 0 {
            return true;
        }
        for at in [OFF_JET_UPSTREAM, OFF_JET_DOWNSTREAM] {
            todo.extend(ring(c + at, 64).unwrap_or_default());
        }
    }
    false
}

/// Throttle factor for combustor `comp` this tick (`phys_obj` from the tick's fifth argument), when its
/// chain turns a shaft on a vehicle the plugin flies: the game's compressor, combustor and turbine have no
/// altitude or airspeed term, so without an exhaust the jets' air correction never reached them. Their
/// factor is the air mass flow (`turboshaft_lapse`), not a jet's net thrust lapse. Scaling
/// the throttle the combustor reads scales its added air and its fuel alike (`air += thr·spool·1600`).
pub(crate) unsafe fn turboshaft_air(comp: usize, phys_obj: usize) -> Option<f64> {
    use crate::game::editor::ptr_ok;
    let def = ptr_ok(comp, 0x60).then(|| read_usize_at(comp + 0x58))?;
    if !ptr_ok(def, OFF_JET_DEF_TYPE + 4) || read_u32_at(def + OFF_JET_DEF_TYPE) != 2 {
        return None;
    }
    // Only a physics object this tick knows: guards the argument's meaning, and the per-vehicle switch.
    let known = FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&phys_obj).map(|f| f.0);
    #[cfg(feature = "logging")]
    {
        static NOTED: AtomicBool = AtomicBool::new(false);
        if known.is_none() && drives_shaft(comp) && !NOTED.swap(true, Ordering::Relaxed) {
            log_line(&format!("turboshaft: combustor {comp:#x} tick argument 5 ({phys_obj:#x}) is not a flown physics object: no air correction"));
        }
    }
    if known != Some(true) || !drives_shaft(comp) {
        return None;
    }
    let lapse = turboshaft_lapse(phys_obj)?;
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        let now = crate::game::editor::now_ms();
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            log_line(&format!("turboshaft: combustor {comp:#x} throttle x{lapse:.3}"));
        }
    }
    Some(lapse.clamp(0.0, 2.0))
}

/// What to multiply a large intake's fan thrust on `phys_obj` by: the fan's lapse with speed and
/// altitude in place of the game's linear altitude factor.
pub(crate) unsafe fn fan_scale(phys_obj: usize) -> f64 {
    use crate::game::editor::ptr_ok;
    if !jet_ram_obj(phys_obj) || !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return 1.0;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    if !ptr_ok(rb + OFF_RB_COM, 24) || !ptr_ok(rb + OFF_RB_LIN_VEL, 24) {
        return 1.0;
    }
    let h = f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64);
    let linear = (1.0 - h * 1.5 / 40_000.0).clamp(0.0, 1.0);
    let mach = v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a;
    if linear > 0.01 { crate::physics::model::fan_thrust_lapse(mach, h) / linear } else { 0.0 }
}

/// Once per physics step for a vehicle's rigid bodies `rbs`: nozzles whose combustion queued nothing since
/// the last step get their smoothed thrust applied here (else a PID chopping throttle drops thrust to 0 for
/// those ticks). Returns the thrust filled in (world, summed).
unsafe fn fill_jets(rbs: &HashSet<usize>, apply: unsafe extern "system" fn(usize, *const f64, *const f64)) -> (V3, u32, V3, f64) {
    let now = crate::game::editor::now_ms();
    let mut sum = (V3::ZERO, 0, V3::ZERO, 0.0);
    for j in JETS.lock().unwrap_or_else(|p| p.into_inner()).values_mut().filter(|j| rbs.contains(&j.rb)) {
        if std::mem::replace(&mut j.called, false) || now.saturating_sub(j.seen_ms) > 2000 {
            continue;
        }
        j.spool.idle();
        let out = j.spool.output();
        if out < 1.0 {
            continue;
        }
        let f = [j.dir[0] * out, j.dir[1] * out, j.dir[2] * out, 0.0];
        let r = [j.rel[0], j.rel[1], j.rel[2], 0.0];
        apply(j.rb, f.as_ptr(), r.as_ptr());
        touch(j.rb, 1);
        let at = if crate::game::editor::ptr_ok(j.rb + OFF_RB_COM, 24) { v3_f64(j.rb + OFF_RB_COM) } else { V3::ZERO } + v3(r[0], r[1], r[2]);
        sum = (sum.0 + v3(f[0], f[1], f[2]), sum.1 + 1, sum.2 + at * out, sum.3 + out);
    }
    sum
}

/// Engine thrust queued per rigid body since our last tick: (sum, calls, source bits).
/// Value: (force sum, calls, source bits, Σ|F|·point, Σ|F|) — the last two give the centre of thrust.
static ENGINE_FORCES: LazyLock<Mutex<HashMap<usize, (V3, u32, u8, V3, f64)>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

pub(crate) fn note_engine_force(rb: usize, f: [f64; 3], source: u8, rel: Option<[f64; 3]>, max: f32, scale: f32) {
    if !f.iter().all(|x| x.is_finite()) {
        return;
    }
    // The wrapper clamps |F|/scale to max: log the first time a capture would exceed it (then ours reads high).
    static WARNED: AtomicBool = AtomicBool::new(false);
    let n = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
    if scale.abs() > 1e-9 && n / scale.abs() as f64 > max as f64 && !WARNED.swap(true, Ordering::Relaxed) {
        log_line(&format!("thrust: engine force {n:.0} N over the wrapper cap ({max} × {scale}); the reading may be high"));
    }
    let mut m = ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner());
    let com = unsafe {
        if crate::game::editor::ptr_ok(rb + OFF_RB_COM, 24) {
            v3_f64(rb + OFF_RB_COM)
        } else {
            V3::ZERO
        }
    };
    let at = com + rel.map_or(V3::ZERO, |r| v3(r[0], r[1], r[2]));
    let e = m.entry(rb).or_insert((V3::ZERO, 0, 0, V3::ZERO, 0.0));
    e.0 += v3(f[0], f[1], f[2]);
    e.1 += 1;
    e.2 |= source;
    e.3 += at * n;
    e.4 += n;
}

pub(crate) static TICKS: AtomicU64 = AtomicU64::new(0);
pub(crate) static APPLIED: AtomicU64 = AtomicU64::new(0);
pub(crate) static VEHICLES: AtomicU64 = AtomicU64::new(0);
pub(crate) static MODELS: AtomicU64 = AtomicU64::new(0);
/// A model build is running (one at a time: a world can hold many vehicles).
static BUILDING: AtomicBool = AtomicBool::new(false);

type Built = Arc<Mutex<Option<(u64, Arc<Model>, usize, String)>>>;

/// One force for the debug arrows: world point, lift part (across the airflow), drag part.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Arrow {
    pub at: V3,
    pub lift: V3,
    pub drag: V3,
    /// Body pointer and the same arrow in its grid frame (voxel·0.25 m), so the overlay can
    /// place it with the body's render matrix every frame instead of at physics-tick positions.
    pub body: usize,
    pub local_at: V3,
    pub local_lift: V3,
    pub local_drag: V3,
    /// Panel (true) or fuselage (false).
    pub wing: bool,
}

/// Flight data of one vehicle this tick (FAR's flight data readout).
#[derive(Clone, Debug, Default)]
pub(crate) struct VehicleDebug {
    pub id: u32,
    pub designations: String,
    pub airspeed: f64,
    pub mach: f64,
    pub alt: f64,
    pub q: f64,
    /// Air density at the vehicle, kg/m³.
    pub rho: f64,
    pub aoa: f64,
    pub beta: f64,
    pub cl: f64,
    pub cd: f64,
    pub lift: f64,
    pub drag: f64,
    pub weight: f64,
    /// Vehicle mass gravity acts on, kg: the physics bodies plus the fluid in their tanks (`fluid_mass`).
    pub mass: f64,
    /// Estimated thrust along the nose, N.
    pub thrust: f64,
    /// Game-applied force along the nose last step (engines, propellers), N, if the game applied any.
    pub thrust_exact: Option<f64>,
    pub thrust_source: String,
    /// Measured physics step, s (game time per step).
    pub step: f64,
    /// Lowest wing panel's height above the surface, m, and its induced-drag factor φ (ground effect).
    pub ground: Option<(f64, f64)>,
    /// Main body pointer, and the CG / centre of lift as (world point, main-body grid position).
    pub main_body: usize,
    pub cg: Option<(V3, V3)>,
    pub col: Option<(V3, V3)>,
    /// Static margin: CG ahead of the centre of lift, m (positive = stable), and the reference chord.
    pub margin: Option<f64>,
    pub mac: f64,
    /// Centre of thrust (world, main-body grid) and the total thrust vector (world, N).
    pub thrust_at: Option<((V3, V3), V3)>,
    /// Live centre of lift (world, main-body grid).
    pub lift_at: Option<(V3, V3)>,
    pub com: V3,
    pub arrows: Vec<Arrow>,
    pub stalled: usize,
    pub panels: usize,
    pub flex_tip_m: f64,
    pub flex_twist_deg: f64,
    pub flex_flutter: f64,
    pub flex_strain: f64,
    pub props: Vec<PropDebug>,
}

/// One propeller or rotor in the flight data.
#[derive(Clone, Debug, Default)]
pub(crate) struct PropDebug {
    pub name: String,
    /// Blade speed, RPS.
    pub rps: f64,
    /// Shaft speed, RPS (the game's unit).
    pub shaft: f64,
    pub thrust: f64,
    /// Power the air takes from the shaft, W (negative: the air drives it), the air's torque
    /// against the spin (N·m), and the most power taken in the last 2 s.
    pub power: f64,
    pub torque: f64,
    pub peak_power: f64,
    pub vrs: f64,
    /// Blade angle at 0.75 R, degrees, and the stalled share of the blades (0..1).
    pub blade_deg: f64,
    pub stalled: f64,
    /// Body pointer, then hub and net force as (world, the body's grid frame): the overlay places
    /// them with the body's render matrix every frame.
    pub body: usize,
    pub hub: (V3, V3),
    pub force: (V3, V3),
    /// Slipstream of a propeller under power: thrust axis (world, grid) and
    /// [disc radius m, flight speed, induced speed m/s, swirl r·vθ m²/s signed by the spin].
    pub wash: Option<((V3, V3), [f64; 4])>,
}

/// Set by the overlay while the flight data window or the arrows are shown.
pub(crate) static DEBUG_WANTED: AtomicBool = AtomicBool::new(false);
static SIM_STATE: AtomicUsize = AtomicUsize::new(0);
static SIM_STATE_MS: AtomicU64 = AtomicU64::new(0);

/// The simulation game state the render thread last drew (`G`), or 0.
pub(crate) fn sim_state() -> usize {
    SIM_STATE.load(Ordering::Relaxed)
}

pub(crate) fn note_sim_state(g: usize) {
    SIM_STATE.store(g, Ordering::Relaxed);
    SIM_STATE_MS.store(crate::game::editor::now_ms(), Ordering::Relaxed);
}

/// Flight data, arrows and stall paint only for vehicles whose CoM is within this of `debug_focus`,
/// plus the vehicle's own size (a long aircraft's seat is far from its CoM).
const DEBUG_RADIUS: f64 = 20.0;
/// Once shown, a vehicle stays until this much further out, so one hovering at the edge does not flicker.
const DEBUG_HYSTERESIS: f64 = 5.0;

/// Where F9 measures from: the point the camera orbits (seat body or player in third person, the
/// watched vehicle, the eye in first person), so zooming out never drops the vehicle. Free cam: the eye.
pub(crate) fn debug_focus() -> Option<V3> {
    let vp = main_viewproj()?;
    let c = SIM_STATE.load(Ordering::Relaxed) + crate::game::watch::OFF_SIM_CAMERA_CTRL;
    unsafe {
        // Camera controller (knowledge/camera.md): A pose row 3 at +0x60, free cam flags +0x1A4/+0x1A5.
        if ptr_ok(c, 0x1A8) && *((c + 0x1A4) as *const u8) == 0 && *((c + 0x1A5) as *const u8) == 0 {
            let p: [f64; 3] = std::array::from_fn(|k| f64::from_bits(read_usize_at(c + 0x60 + 8 * k) as u64));
            if p.iter().all(|v| v.is_finite()) {
                return Some(v3(p[0], p[1], p[2]));
            }
        }
    }
    crate::math::camera_eye(&vp)
}

/// Main in-game camera viewproj (world f64, row vectors p·M), if the simulation drew this moment.
pub(crate) fn main_viewproj() -> Option<[f64; 16]> {
    if crate::game::editor::now_ms().saturating_sub(SIM_STATE_MS.load(Ordering::Relaxed)) > 250 {
        return None; // menu or workbench: the simulation is not drawing
    }
    let g = SIM_STATE.load(Ordering::Relaxed);
    let base = crate::state::MODULE_BASE.load(Ordering::Relaxed);
    let m = g + OFF_SIM_MAIN_CAMERA + OFF_CAM_VIEWPROJ_F64;
    unsafe {
        if !crate::game::editor::ptr_ok(g, 8) || read_usize_at(g) != base + RVA_SIM_STATE_VTABLE || !crate::game::editor::ptr_ok(m, 128) {
            return None;
        }
        let vp: [f64; 16] = std::array::from_fn(|k| f64::from_bits(read_usize_at(m + 8 * k) as u64));
        // w comes from column 3: all zero means an unset camera.
        (vp.iter().all(|v| v.is_finite()) && [vp[3], vp[7], vp[11], vp[15]].iter().any(|&w| w != 0.0)).then_some(vp)
    }
}

/// What the game drew this render frame with: alpha, the build it interpolated toward, the camera.
#[derive(Clone, Copy)]
pub(crate) struct FrameSnap {
    pub alpha: f32,
    pub ts: u64,
    pub vp: [f64; 16],
}
static FRAME_SNAP: Mutex<Option<(FrameSnap, u64)>> = Mutex::new(None);

/// Build time of the frame the game is about to draw (call before the original slot 7).
pub(crate) fn frame_build_ts(g: usize) -> Option<u64> {
    unsafe {
        let frame = read_usize_at(g + OFF_SIM_FRAME);
        crate::game::editor::ptr_ok(frame, OFF_FRAME_BUILD_NS + 8).then(|| read_usize_at(frame + OFF_FRAME_BUILD_NS) as u64)
    }
}

/// After the game drew the frame (slot 7 returned): keep its alpha, build time and camera. All read
/// now: slot 7 swaps in a newly arrived build before drawing, so a build time read before it went
/// with the wrong alpha in those frames (arrows a tick behind the vehicle).
pub(crate) fn note_sim_frame() {
    let (Some((alpha, ts)), Some(vp)) = (render_frame(), main_viewproj()) else {
        return;
    };
    *FRAME_SNAP.lock().unwrap_or_else(|p| p.into_inner()) = Some((FrameSnap { alpha, ts, vp }, crate::game::editor::now_ms()));
}

/// The last drawn frame's snapshot, if the simulation is drawing.
pub(crate) fn frame_snap() -> Option<FrameSnap> {
    let g = FRAME_SNAP.lock().unwrap_or_else(|p| p.into_inner());
    g.filter(|(_, ms)| crate::game::editor::now_ms().saturating_sub(*ms) < 250).map(|(f, _)| f)
}

/// Per body: the last few frame builds (build time, built pose), recorded on the update thread where
/// the game's build runs, so time and pose always belong together.
pub(crate) static BUILT_HISTORY: LazyLock<Mutex<HashMap<usize, Vec<(u64, [f64; 16])>>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

pub(crate) type MatrixInterp = crate::game::drawcap::MatrixInterp;
/// The game's own per-frame draw interpolation (rotation blend + linear translation).
pub(crate) static MATRIX_INTERP: OnceLock<MatrixInterp> = OnceLock::new();

/// This render frame's interpolation alpha and the time of the last frame build.
pub(crate) fn render_frame() -> Option<(f32, u64)> {
    let g = SIM_STATE.load(Ordering::Relaxed);
    unsafe {
        let frame = read_usize_at(g + OFF_SIM_FRAME);
        // ptr_ok wants 8-byte alignment: check the frame base over the whole 0xEE0-byte struct.
        if !crate::game::editor::ptr_ok(frame, OFF_FRAME_BUILD_NS + 8) {
            return None;
        }
        let alpha = f32::from_bits(read_u32_at(frame + OFF_FRAME_ALPHA));
        alpha.is_finite().then_some((alpha.clamp(0.0, 1.0), read_usize_at(frame + OFF_FRAME_BUILD_NS) as u64))
    }
}

/// Body render transform in world space at the last physics tick: `body+0x2C8` (f32, body -> vehicle) · `vehicle+0x190`
/// (f64, vehicle -> world), as in the workbench view. Row vectors: world = grid_m·M.
pub(crate) fn body_render_matrix(body: usize) -> Option<[f64; 16]> {
    body_matrix(body, OFF_BODY_RENDER, OFF_VEHICLE_WORLD)
}

/// The same pose as of the last frame build (`body+0x308` · `vehicle+0x210`): what the renderer interpolates toward.
pub(crate) fn body_built_matrix(body: usize) -> Option<[f64; 16]> {
    body_matrix(body, OFF_BODY_RENDER_BUILT, OFF_VEHICLE_WORLD_BUILT)
}

fn body_matrix(body: usize, off_body: usize, off_vehicle: usize) -> Option<[f64; 16]> {
    use crate::game::editor::ptr_ok;
    unsafe {
        if !ptr_ok(body + OFF_BODY_VEHICLE, 8) || !ptr_ok(body + off_body, 64) {
            return None;
        }
        let vehicle = read_usize_at(body + OFF_BODY_VEHICLE);
        if !ptr_ok(vehicle + off_vehicle, 128) {
            return None;
        }
        let b: [f64; 16] = std::array::from_fn(|k| f32::from_bits(read_u32_at(body + off_body + 4 * k)) as f64);
        let v: [f64; 16] = std::array::from_fn(|k| f64::from_bits(read_usize_at(vehicle + off_vehicle + 8 * k) as u64));
        let m: [f64; 16] = std::array::from_fn(|k| (0..4).map(|j| b[k / 4 * 4 + j] * v[j * 4 + k % 4]).sum());
        m.iter().all(|x| x.is_finite()).then_some(m)
    }
}

/// Latest flight data of every vehicle the plugin flies (update thread -> overlay).
pub(crate) static DEBUG: Mutex<Vec<VehicleDebug>> = Mutex::new(Vec::new());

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
    flex: Vec<crate::physics::flex::WingFlexState>,
    /// Low-pass filtered world acceleration for wing-flex inertial G-load (removes 60 Hz solver jitter).
    flex_accel: V3,
    /// True once static pre-bend collision deformation has been applied to Bullet compound shapes on spawn.
    flex_prebend_coll: bool,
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
    /// Host: when its live wing flex last went to clients (`editor::now_ms`).
    flex_stream_ms: u64,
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
    /// Vehicle key whose marks `sw` was read from (they gate the build).
    read_key: u64,
    /// Wingtip condensation trails (`fx`).
    trails: crate::fx::Trails,
    mist: crate::fx::wing::Mist,
    /// The vehicle's own settings (None: the global `ENABLED` / `VRS` / `PROPS` / ...).
    sw: crate::physics::model::Switches,
    /// A player spawned it, or it carries aero designations: `ADDON_VEHICLES` does not apply.
    players: bool,
}

/// Physics object (`body + OFF_BODY_PHYS_OBJ`) -> the plugin flies its vehicle, from the last
/// tick. The force hooks drop the game's air forces only for these.
/// Read from the game's worker threads (hull air), so a read-write lock.
/// Value: (the plugin flies it, with the plugin's propellers and rotors, jet thrust follows airspeed).
static FLOWN: LazyLock<std::sync::RwLock<HashMap<usize, (bool, bool, bool)>>> = LazyLock::new(Default::default);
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
fn jet_ram_obj(obj: usize) -> bool {
    FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&obj).map_or_else(|| JET_RAM.load(Ordering::Relaxed), |f| f.2)
}

/// Propellers and rotors blade by blade. Off: the game's own thrust and shaft load, with the
/// plugin's wings and fuselage (no propwash on them: the game's propellers have none).
pub(crate) static PROPS: AtomicBool = AtomicBool::new(true);
/// Ground effect on the wings. Off: the same lift and induced drag at any height.
pub(crate) static GROUND: AtomicBool = AtomicBool::new(true);
/// Jet thrust follows speed and altitude as a real engine's (off: thinner air only).
pub(crate) static JET_RAM: AtomicBool = AtomicBool::new(true);
/// The plugin flies vehicles that addons and missions spawn (NPC vehicles). Off: only vehicles a
/// player spawned, or that carry aero designations, unless a vehicle has its own setting.
pub(crate) static ADDON_VEHICLES: AtomicBool = AtomicBool::new(true);
/// G-force effects on seated players: vision, G-LOC, g damage (`gload`).
pub(crate) static G_FORCE: AtomicBool = AtomicBool::new(true);
/// G-force intensity multiplier stored as f32 bits (default 1.0, range 0.25..3.0).
pub(crate) static G_FORCE_INTENSITY: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);
/// Multiplayer client: the host's G-force intensity multiplier, as it last sent it.
static HOST_GFORCE_INTENSITY: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);

pub(crate) fn g_force_intensity() -> f32 {
    let slot = if HOST_KNOWN.load(Ordering::Relaxed) && net_client() { &HOST_GFORCE_INTENSITY } else { &G_FORCE_INTENSITY };
    f32::from_bits(slot.load(Ordering::Relaxed)).clamp(0.25, 3.0)
}
/// Visual wing flexibility and aeroelastic flutter (local Display toggle; never changes physics).
pub(crate) static WING_FLEX: AtomicBool = AtomicBool::new(true);
/// Feed wing elastic twist, plunge damping, sweep washout, and flutter back into aerodynamics (host-authoritative).
pub(crate) static WING_FLEX_AERO: AtomicBool = AtomicBool::new(true);
/// Global wing stiffness multiplier stored as f32 bits (default 1.0, range 0.1..10.0; host-authoritative).
pub(crate) static WING_FLEX_STIFFNESS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);
/// Multiplayer client: the host's wing stiffness multiplier, as it last sent it.
static HOST_FLEX_STIFFNESS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);

pub(crate) fn wing_flex_stiffness() -> f64 {
    let slot = if HOST_KNOWN.load(Ordering::Relaxed) && net_client() { &HOST_FLEX_STIFFNESS } else { &WING_FLEX_STIFFNESS };
    f32::from_bits(slot.load(Ordering::Relaxed)).clamp(0.1, 10.0) as f64
}

/// Flight settings a host sends its clients: flight model, addon vehicles, propellers, vortex ring
/// state, ground effect, jet tweaks, g-force effects, aeroelastic force feedback (indices below),
/// plus g-force intensity and wing stiffness multipliers.
const HOST_SETTINGS: usize = 8;
/// Settings an older host sends; the rest read as off from it.
const HOST_SETTINGS_V1: usize = 6;
pub(crate) const S_FLY: usize = 0;
pub(crate) const S_ADDONS: usize = 1;
pub(crate) const S_PROPS: usize = 2;
pub(crate) const S_VRS: usize = 3;
pub(crate) const S_GROUND: usize = 4;
pub(crate) const S_JET: usize = 5;
pub(crate) const S_GFORCE: usize = 6;
pub(crate) const S_FLEX_AERO: usize = 7;
/// Multiplayer client: the host's flight settings, as it last sent them.
static HOST: [AtomicBool; HOST_SETTINGS] = [const { AtomicBool::new(false) }; HOST_SETTINGS];
static HOST_KNOWN: AtomicBool = AtomicBool::new(false);

fn own_setting(i: usize) -> &'static AtomicBool {
    [&ENABLED, &ADDON_VEHICLES, &PROPS, &VRS, &GROUND, &JET_RAM, &G_FORCE, &WING_FLEX_AERO][i]
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct HostSettings {
    flags: [bool; HOST_SETTINGS],
    g_force_intensity: f32,
    wing_flex_stiffness: f32,
}

/// This game's own flight settings as a host sends them: `0`/`1` per boolean setting, plus
/// `;g=<f32>;k=<f32>` when G-force intensity or wing stiffness differs from 1.0x (keeping the
/// default payload purely `0`/`1` for backwards compatibility with older clients).
fn host_state() -> Vec<u8> {
    let mut out: Vec<u8> = (0..HOST_SETTINGS).map(|i| if own_setting(i).load(Ordering::Relaxed) { b'1' } else { b'0' }).collect();
    let g = f32::from_bits(G_FORCE_INTENSITY.load(Ordering::Relaxed)).clamp(0.25, 3.0);
    let k = f32::from_bits(WING_FLEX_STIFFNESS.load(Ordering::Relaxed)).clamp(0.1, 10.0);
    if (g - 1.0).abs() >= 1e-3 || (k - 1.0).abs() >= 1e-3 {
        out.extend_from_slice(format!(";g={g:.3};k={k:.3}").as_bytes());
    }
    out
}

/// The host's settings from its message; a newer host may send more flags or `;key=val` fields,
/// the known ones come first and unknown keys are ignored.
fn parse_host_state(s: &[u8]) -> Option<HostSettings> {
    let (bits, rest) = match s.iter().position(|&b| b == b';') {
        Some(i) => (&s[..i], &s[i + 1..]),
        None => (s, &[][..]),
    };
    if bits.len() < HOST_SETTINGS_V1 || !bits.iter().all(|&b| b == b'0' || b == b'1') {
        return None;
    }
    let flags = std::array::from_fn(|i| bits.get(i) == Some(&b'1'));
    let (mut g_force_intensity, mut wing_flex_stiffness) = (1.0f32, 1.0f32);
    if !rest.is_empty() {
        let text = std::str::from_utf8(rest).ok()?;
        for part in text.split(';') {
            let (k, v) = part.split_once('=')?;
            match k {
                "g" => g_force_intensity = v.parse::<f32>().ok().filter(|x| x.is_finite())?.clamp(0.25, 3.0),
                "k" => wing_flex_stiffness = v.parse::<f32>().ok().filter(|x| x.is_finite())?.clamp(0.1, 10.0),
                _ => {}
            }
        }
    }
    Some(HostSettings { flags, g_force_intensity, wing_flex_stiffness })
}

/// The flight setting in force: on a multiplayer client the host's (once it sent them; a host
/// without the plugin sends none), else this game's own.
pub(crate) fn setting(i: usize) -> &'static AtomicBool {
    if HOST_KNOWN.load(Ordering::Relaxed) && net_client() {
        &HOST[i]
    } else {
        own_setting(i)
    }
}

fn on(i: usize) -> bool {
    setting(i).load(Ordering::Relaxed)
}

/// Whether the plugin flies propellers by default (the workbench draws their blades at its angle).
pub(crate) fn props_on_by_default() -> bool {
    PROPS_HOOKED.load(Ordering::Relaxed) && on(S_PROPS)
}

/// Client: the host's settings arrived.
fn note_host_settings(h: HostSettings) {
    let mut changed = !HOST_KNOWN.swap(true, Ordering::Relaxed);
    changed |= HOST.iter().zip(h.flags).fold(false, |c, (a, v)| c | (a.swap(v, Ordering::Relaxed) != v));
    changed |= HOST_GFORCE_INTENSITY.swap(h.g_force_intensity.to_bits(), Ordering::Relaxed) != h.g_force_intensity.to_bits();
    changed |= HOST_FLEX_STIFFNESS.swap(h.wing_flex_stiffness.to_bits(), Ordering::Relaxed) != h.wing_flex_stiffness.to_bits();
    if changed {
        let names = ["flight model", "addon and mission vehicles", "propellers", "vortex ring state", "ground effect", "jet tweaks", "g-force effects", "aeroelastic feedback"];
        let mut list: Vec<String> = names.iter().zip(h.flags).map(|(n, v)| format!("{n} {}", if v { "on" } else { "off" })).collect();
        list.push(format!("g-force intensity {:.2}x", h.g_force_intensity));
        list.push(format!("wing stiffness {:.2}x", h.wing_flex_stiffness));
        log_line(&format!("flight: the host's settings: {}", list.join(", ")));
    }
}

/// The plugin's own Steam channel ("SWAE"; the game uses 0..=7 and 15).
const SYNC_CHANNEL: i32 = 0x5357_4145;

struct HostLink {
    sync: stormworks_core::hostsync::HostSync,
    role: stormworks_core::hostsync::Role,
    hellos: u32,
}

static LINK: Mutex<HostLink> = Mutex::new(HostLink { sync: stormworks_core::hostsync::HostSync::new(), role: stormworks_core::hostsync::Role::Off, hellos: 0 });
static LINK_MS: AtomicU64 = AtomicU64::new(0);

/// Keeps a multiplayer client's flight settings equal to the host's, over the plugin's own Steam
/// channel: a host sends them to each client with the plugin when it joins and whenever they
/// change. Call from the game's frame and tick hooks; runs at most every 50 ms.
pub(crate) fn poll_host_link() {
    use stormworks_core::hostsync::Role;
    let now = crate::game::editor::now_ms();
    let last = LINK_MS.load(Ordering::Relaxed);
    if now.saturating_sub(last) < 50 || LINK_MS.compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed).is_err() {
        return;
    }
    let Ok(mut link) = LINK.try_lock() else { return };
    let role = stormworks_core::steamnet::role();
    // Single player and menus: Steam networking is left alone.
    if role == Role::Off && link.role == Role::Off {
        return;
    }
    if link.role != role {
        HOST_KNOWN.store(false, Ordering::Relaxed);
        if !matches!(role, Role::Client(_)) {
            NET_STREAM.lock().unwrap_or_else(|p| p.into_inner()).clear();
            NET_FLEX.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        link.hellos = 0;
        log_line(&match role {
            Role::Off => "host link: off (left the session)".to_string(),
            Role::Host => "host link: hosting; flight settings go to clients that have the plugin".to_string(),
            Role::Client(h) => format!("host link: client of {h}; asking the host for its flight settings"),
        });
        link.role = role;
    }
    let state = host_state();
    let p = link.sync.poll(&mut stormworks_core::steamnet::Channel(SYNC_CHANNEL), role, now, &state, &[CAP_MOTION, crate::pilot::gload::CAP_GLOAD, CAP_FLEX]);
    let motion = if role == Role::Host { link.sync.clients_with(CAP_MOTION) } else { Vec::new() };
    let flex_clients = if role == Role::Host { link.sync.clients_with(CAP_FLEX) } else { Vec::new() };
    for c in &p.new_clients {
        log_line(&format!(
            "host link: client {c} has the plugin; flight settings sent{}",
            if motion.contains(c) { ", vehicle motion streamed to it" } else { " (an older version: no motion stream)" }
        ));
    }
    *MOTION_TO.lock().unwrap_or_else(|p| p.into_inner()) = motion;
    *FLEX_TO.lock().unwrap_or_else(|p| p.into_inner()) = flex_clients;
    *crate::pilot::gload::SEND_TO.lock().unwrap_or_else(|p| p.into_inner()) = if role == Role::Host { link.sync.clients_with(crate::pilot::gload::CAP_GLOAD) } else { Vec::new() };
    if p.broadcast > 0 {
        log_line(&format!("host link: flight settings changed, sent to {} clients", p.broadcast));
    }
    if p.hello {
        link.hellos += 1;
        if link.hellos == 1 || link.hellos == 30 {
            log_line(&format!(
                "host link: hello {} sent to the host{}",
                link.hellos,
                if HOST_KNOWN.load(Ordering::Relaxed) { "" } else if link.hellos == 30 { "; no answer yet (the host lacks this plugin version?), own settings in use" } else { "" }
            ));
        }
    }
    if let Some(s) = p.state {
        match parse_host_state(&s) {
            Some(h) => note_host_settings(h),
            None => log_line(&format!("host link: unreadable flight settings from the host: {:?}", String::from_utf8_lossy(&s))),
        }
    }
    #[cfg(feature = "logging")]
    if p.ignored > 0 {
        log_line(&format!("host link: {} messages ignored (not from the host, or another version)", p.ignored));
    }
}

/// The propeller tick hook is in: the plugin may take over propellers (else the game's stay).
pub(crate) static PROPS_HOOKED: AtomicBool = AtomicBool::new(false);
/// Vortex ring state on (F7 Settings tab; a vehicle may override it): rotors sinking into their own wake lose lift.
pub(crate) static VRS: AtomicBool = AtomicBool::new(false);
/// Physics steps seen (prop load freshness).
static STEP: AtomicU64 = AtomicU64::new(0);

/// A propeller the plugin flies, by component pointer: the air's torque against the spin (N·m),
/// the shaft-speed direction it opposes (±1), the speed drop per N·m and tick, and the step.
#[derive(Clone, Copy)]
struct PropLoad {
    torque: f64,
    sign: f64,
    per_nm: f64,
    step: u64,
}
static PROP_LOADS: std::sync::LazyLock<Mutex<HashMap<usize, PropLoad>>> = std::sync::LazyLock::new(Default::default);

fn prop_loads() -> std::sync::MutexGuard<'static, HashMap<usize, PropLoad>> {
    PROP_LOADS.lock().unwrap_or_else(|p| p.into_inner())
}

/// Flapping rotors the plugin flies, by component pointer: how their blades ride (`blur`), and
/// the step it was taken.
static ROTOR_POSES: std::sync::LazyLock<Mutex<HashMap<usize, (crate::rotor::bladepose::RotorPose, u64)>>> = std::sync::LazyLock::new(Default::default);

fn rotor_poses() -> std::sync::MutexGuard<'static, HashMap<usize, (crate::rotor::bladepose::RotorPose, u64)>> {
    ROTOR_POSES.lock().unwrap_or_else(|p| p.into_inner())
}

/// A rotor's blade pose from the last half second of flight, if the plugin flies it.
pub(crate) fn rotor_pose(comp: usize) -> Option<crate::rotor::bladepose::RotorPose> {
    let step = STEP.load(Ordering::Relaxed);
    rotor_poses().get(&comp).filter(|p| p.1 + 30 >= step).map(|p| p.0)
}

/// The plugin flies this propeller now: the game's own thrust for it is dropped.
pub(crate) fn prop_modeled(comp: usize) -> bool {
    prop_loads().get(&comp).is_some_and(|l| l.step + 30 >= STEP.load(Ordering::Relaxed))
}
pub(crate) fn any_prop_modeled() -> bool {
    !prop_loads().is_empty()
}

/// After the game's propeller tick: the shaft speed loses what our blades' torque takes (or gains
/// what the air gives a windmilling rotor), instead of the game's own speed drop.
/// `w_in`: the speed the tick started from (shaft network speed when linked).
pub(crate) unsafe fn prop_after_tick(comp: usize, w_in: f32) {
    let Some(l) = prop_loads().get(&comp).copied() else {
        return;
    };
    if l.step + 30 < STEP.load(Ordering::Relaxed) || !w_in.is_finite() {
        return;
    }
    let w = w_in as f64 * 0.9999;
    let mut next = w - l.per_nm * l.torque * l.sign;
    // Drag stops a shaft, it does not reverse it.
    if l.torque > 0.0 && next * l.sign < 0.0 {
        next = 0.0;
    }
    ((comp + OFF_PROP_SPEED) as *mut f32).write_unaligned(next as f32);
}

/// F9 open: log when a propeller's slipstream state changes (shown or why not).
fn note_wash(comp: usize, def: &str, why: &'static str) {
    static SEEN: LazyLock<Mutex<HashMap<usize, &'static str>>> = LazyLock::new(Default::default);
    let mut seen = SEEN.lock().unwrap_or_else(|p| p.into_inner());
    if seen.len() > 4096 {
        seen.clear();
    }
    if seen.insert(comp, why) != Some(why) {
        log_line(&format!("propwash: {def} {comp:#x} {why}"));
    }
}

/// A propeller part's shaft speed (game units, signed). Linked, comp+0x150 is the speed handed back
/// to the network (after our load), not the shaft's.
pub(crate) unsafe fn prop_shaft_speed(comp: usize) -> f64 {
    let linked = read_usize_at(comp + OFF_PROP_LINK) != 0;
    f32::from_bits(read_u32_at(comp + if linked { OFF_PROP_SHAFT } else { OFF_PROP_SPEED })) as f64
}

/// Live state of a propeller part.
unsafe fn prop_live_state(comp: usize, rotor: bool) -> Option<(crate::physics::model::PropLive, bool, bool)> {
    if !ptr_ok(comp, OFF_PROP_FORCE_ACC) {
        return None;
    }
    let f = |o: usize| f32::from_bits(read_u32_at(comp + o)) as f64;
    if *((comp + OFF_PROP_FOLDED) as *const u8) != 0 {
        return None;
    }
    let count = read_u32_at(comp + OFF_PROP_BLADES).clamp(2, 8);
    let active = (read_u32_at(comp + OFF_PROP_ACTIVE) & ((1u32 << count) - 1)).count_ones();
    let pitch = (read_u32_at(comp + OFF_PROP_PITCH) as i32 as f64 + f(OFF_PROP_COLLECTIVE)).clamp(-1.0, 1.0);
    let linked = read_usize_at(comp + OFF_PROP_LINK) != 0;
    let live = crate::physics::model::PropLive {
        w: prop_shaft_speed(comp),
        pitch,
        cyclic: if rotor { [f(OFF_PROP_CYCLIC), f(OFF_PROP_CYCLIC + 4)] } else { [0.0; 2] },
        blades: active,
        length: f(OFF_PROP_LENGTH),
        reversed: *((comp + OFF_PROP_REVERSE) as *const u8) != 0,
        flip: crate::rotor::blur::hinge_against(comp),
    };
    let ok = [live.w, live.pitch, live.cyclic[0], live.cyclic[1], live.length].iter().all(|v| v.is_finite()) && active > 0;
    ok.then_some((live, linked, read_usize_at(comp + OFF_PROP_HINGE) != 0))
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

/// Net client, per body: the last pose the host sent and the motion between the last two.
struct NetBody {
    /// `body + OFF_BODY_NET_STAMP` of that pose; when it arrived (`STEP`).
    stamp: u32,
    arrived: u64,
    /// Ticks between the last two poses: also how far the drawn pose lags the host.
    interval: u32,
    com: V3,
    rot: [V3; 3],
    vel: V3,
    omega: V3,
}

/// Net client: the last pose the host sent for `body` (CoM and axes), from `OFF_BODY_NET_POSE`.
/// The drawn pose `lb` places the CoM in the body's frame.
unsafe fn sent_pose(body: usize, lb: &LiveBody) -> Option<(V3, [V3; 3])> {
    let at = body + OFF_BODY_NET_POSE;
    if !ptr_ok(at, 128) {
        return None;
    }
    let m: [f64; 16] = std::array::from_fn(|k| f64_at(at + 8 * k));
    if !m.iter().all(|x| x.is_finite()) {
        return None;
    }
    let rot = [v3(m[0], m[1], m[2]), v3(m[4], m[5], m[6]), v3(m[8], m[9], m[10])];
    let d = lb.com - lb.trans;
    let com = v3(m[12], m[13], m[14]) + rot[0] * d.dot(lb.rot[0]) + rot[1] * d.dot(lb.rot[1]) + rot[2] * d.dot(lb.rot[2]);
    Some((com, rot))
}

/// Net client: velocity and spin of `body` from the poses the host sent. The drawn pose glides
/// from one sent pose to the next over the interval between their stamps, so the change between
/// the last two, over that interval, is how the drawn body moves now.
unsafe fn sent_motion(net: &mut HashMap<usize, NetBody>, body: usize, lb: &LiveBody, step: u64) -> (V3, V3) {
    let stamp = read_u32_at(body + OFF_BODY_NET_STAMP);
    let Some((com, rot)) = sent_pose(body, lb) else { return (V3::ZERO, V3::ZERO) };
    let e = net.entry(body).or_insert(NetBody { stamp, arrived: step, interval: 0, com, rot, vel: V3::ZERO, omega: V3::ZERO });
    if stamp != e.stamp {
        let ticks = stamp.wrapping_sub(e.stamp);
        (e.vel, e.omega) = (V3::ZERO, V3::ZERO);
        if (1..=720).contains(&ticks) {
            let (v, w) = crate::physics::model::pose_motion(e.com, &e.rot, com, &rot, ticks as f64 / 60.0);
            // A jump (respawn, teleport) is not motion.
            if v.len() < 2000.0 && w.len() < 60.0 {
                (e.vel, e.omega) = (v, w);
            }
            e.interval = ticks;
        }
        (e.stamp, e.arrived, e.com, e.rot) = (stamp, step, com, rot);
    }
    // The drawn pose stops at the last sent one, and the host sends none while a body rests.
    if step > e.arrived + 2 * e.interval.max(5) as u64 + 10 {
        return (V3::ZERO, V3::ZERO);
    }
    (e.vel, e.omega)
}

/// The host's motion stream (`hostsync::motion_frame`) on its own channel: unreliable, so a lost
/// message is simply replaced by the next ("SWAF"; the game uses 0..=7 and 15).
const MOTION_CHANNEL: i32 = 0x5357_4146;
/// Hello capability: this client takes the motion stream.
const CAP_MOTION: u8 = b'M';
/// Host: clients that take the motion stream (from `poll_host_link`).
static MOTION_TO: Mutex<Vec<u64>> = Mutex::new(Vec::new());
/// Host: moving vehicles are sent this often, resting ones every `MOTION_REST_MS`.
const MOTION_MS: u64 = 50;
const MOTION_REST_MS: u64 = 500;
/// Net client, per vehicle id: the host's motion as it arrived (`STEP`, per body velocity and spin
/// in the body's frame), oldest first, kept `MOTION_KEEP` steps (the drawn pose lags up to 720).
static NET_STREAM: LazyLock<Mutex<HashMap<u32, std::collections::VecDeque<(u64, Vec<[f32; 6]>)>>>> = LazyLock::new(Default::default);
const MOTION_KEEP: u64 = 800;
/// Net client, for the log: body ticks with the host's motion, and with the sent-pose estimate.
static NET_MOTION_USED: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];

/// Net client: takes the host's motion messages that arrived (each step, so that when one came
/// matches the game's poses).
fn drain_motion(step: u64) {
    use stormworks_core::hostsync::{parse_motion, Role, Transport};
    let mut streams = NET_STREAM.lock().unwrap_or_else(|p| p.into_inner());
    let Role::Client(host) = stormworks_core::steamnet::role() else {
        streams.clear();
        return;
    };
    let msgs = stormworks_core::steamnet::Channel(MOTION_CHANNEL).receive();
    #[cfg(feature = "logging")]
    {
        static FIRST: AtomicBool = AtomicBool::new(true);
        static COUNT: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];
        static LAST_MS: AtomicU64 = AtomicU64::new(0);
        let bad = msgs.iter().filter(|(from, m)| *from != host || parse_motion(m).is_none()).count();
        COUNT[0].fetch_add((msgs.len() - bad) as u64, Ordering::Relaxed);
        COUNT[1].fetch_add(bad as u64, Ordering::Relaxed);
        if let Some((id, b)) = msgs.iter().find_map(|(from, m)| (*from == host).then(|| parse_motion(m)).flatten()) {
            if FIRST.swap(false, Ordering::Relaxed) {
                log_line(&format!("host motion: first message: vehicle {id}, {} bodies", b.len()));
            }
        }
        let ms = crate::game::editor::now_ms();
        if ms.saturating_sub(LAST_MS.load(Ordering::Relaxed)) > 15_000 && COUNT[0].load(Ordering::Relaxed) + COUNT[1].load(Ordering::Relaxed) > 0 {
            LAST_MS.store(ms, Ordering::Relaxed);
            let [ok, bad] = [0, 1].map(|i| COUNT[i].swap(0, Ordering::Relaxed));
            log_line(&format!("host motion: {ok} messages for {} vehicles, {bad} ignored", streams.len()));
        }
    }
    for (from, m) in msgs {
        if from != host {
            continue;
        }
        if let Some((id, bodies)) = parse_motion(&m) {
            let q = streams.entry(id).or_default();
            q.push_back((step, bodies));
            if q.len() > 400 {
                q.pop_front();
            }
        }
    }
    streams.retain(|_, q| {
        while q.front().is_some_and(|s| s.0 + MOTION_KEEP < step) {
            q.pop_front();
        }
        !q.is_empty()
    });
}

/// Net client: the host's motion of vehicle `id` at the moment its drawn pose shows: the one that
/// arrived `delay` steps ago, when the game's pose for it did. None if there is none near then, or
/// it is for another body count.
fn stream_sample(streams: &HashMap<u32, std::collections::VecDeque<(u64, Vec<[f32; 6]>)>>, id: u32, step: u64, delay: u64, bodies: usize) -> Option<&Vec<[f32; 6]>> {
    let q = streams.get(&id)?;
    let want = step.saturating_sub(delay);
    let s = q.iter().rev().find(|s| s.0 <= want).or(q.front())?;
    (s.0.abs_diff(want) <= 20 && s.1.len() == bodies).then_some(&s.1)
}

/// A world vector in a body's frame (`rot`: the images of its axes), as the host sends it.
fn to_body(v: V3, rot: &[V3; 3]) -> [f32; 3] {
    [v.dot(rot[0]) as f32, v.dot(rot[1]) as f32, v.dot(rot[2]) as f32]
}

fn from_body(v: &[f32], rot: &[V3; 3]) -> V3 {
    rot[0] * v[0] as f64 + rot[1] * v[1] as f64 + rot[2] * v[2] as f64
}

/// The host's live wing-flex stream (`hostsync::flex_frame`) on its own unreliable channel ("SWAH").
const FLEX_CHANNEL: i32 = 0x5357_4148;
/// Hello capability: this client takes the live wing-flex stream.
const CAP_FLEX: u8 = b'F';
/// Host: clients that take the live wing-flex stream (from `poll_host_link`).
static FLEX_TO: Mutex<Vec<u64>> = Mutex::new(Vec::new());
/// Host: flexing wings are sent at ~30 Hz (33 ms); flat/resting wings every 500 ms.
const FLEX_MS: u64 = 33;
const FLEX_REST_MS: u64 = 500;
/// Net client, per vehicle id: the host's active wing-flex states as they arrived (`STEP`).
static NET_FLEX: LazyLock<Mutex<HashMap<u32, std::collections::VecDeque<(u64, Vec<stormworks_core::hostsync::FlexSample>)>>>> = LazyLock::new(Default::default);

/// Net client: drain wing-flex messages from the host.
fn drain_flex(step: u64) {
    use stormworks_core::hostsync::{parse_flex, Role, Transport};
    let mut streams = NET_FLEX.lock().unwrap_or_else(|p| p.into_inner());
    let Role::Client(host) = stormworks_core::steamnet::role() else {
        streams.clear();
        return;
    };
    for (from, m) in stormworks_core::steamnet::Channel(FLEX_CHANNEL).receive() {
        if from != host {
            continue;
        }
        if let Some((id, wings)) = parse_flex(&m) {
            let q = streams.entry(id).or_default();
            q.push_back((step, wings));
            if q.len() > 400 {
                q.pop_front();
            }
        }
    }
    streams.retain(|_, q| {
        while q.front().is_some_and(|s| s.0 + MOTION_KEEP < step) {
            q.pop_front();
        }
        !q.is_empty()
    });
}

/// Net client: time-aligned host wing-flex states for vehicle `id` at `step - delay`, linearly
/// interpolated between bracketing arrival frames for smooth 60 Hz playback.
fn flex_stream_sample(
    streams: &HashMap<u32, std::collections::VecDeque<(u64, Vec<stormworks_core::hostsync::FlexSample>)>>,
    id: u32,
    step: u64,
    delay: u64,
    n_active: usize,
) -> Option<Vec<stormworks_core::hostsync::FlexSample>> {
    let q = streams.get(&id)?;
    let want = step.saturating_sub(delay);
    let idx = q.iter().rposition(|s| s.0 <= want);
    match idx {
        Some(i) => {
            let a = &q[i];
            // Host sends resting wings every FLEX_REST_MS (500 ms = ~30 ticks); tolerate 60 ticks
            // (1.0 s) so resting wings never fall back to local simulation between rest heartbeats.
            if a.0.abs_diff(want) > 60 || a.1.len() != n_active {
                return None;
            }
            if let Some(b) = q.get(i + 1).filter(|b| b.1.len() == n_active && b.0 > a.0 && b.0 - a.0 <= 45) {
                let t = (want - a.0) as f32 / (b.0 - a.0) as f32;
                let out = a
                    .1
                    .iter()
                    .zip(&b.1)
                    .map(|(x, y)| stormworks_core::hostsync::FlexSample {
                        tip_h: x.tip_h + (y.tip_h - x.tip_h) * t,
                        tip_alpha: x.tip_alpha + (y.tip_alpha - x.tip_alpha) * t,
                        flutter: x.flutter.max(y.flutter),
                        strain: x.strain.max(y.strain),
                    })
                    .collect();
                Some(out)
            } else {
                Some(a.1.clone())
            }
        }
        None => {
            let first = q.front()?;
            (first.0.abs_diff(want) <= 60 && first.1.len() == n_active).then(|| first.1.clone())
        }
    }
}

/// This game is a multiplayer client: the host flies the vehicles, bodies here only follow its poses.
pub(crate) fn net_client() -> bool {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if base == 0 || !ptr_ok(base + RVA_NET_IS_MULTIPLAYER, 2) {
        return false;
    }
    unsafe { *((base + RVA_NET_IS_MULTIPLAYER) as *const u8) != 0 && *((base + RVA_NET_IS_AUTHORITATIVE) as *const u8) == 0 }
}

static STATE: std::sync::LazyLock<Mutex<State>> = std::sync::LazyLock::new(|| Mutex::new(State { crafts: HashMap::new(), saved: None, scene: 0, lib: None, net: HashMap::new() }));

unsafe fn f64_at(a: usize) -> f64 {
    f64::from_bits(read_usize_at(a) as u64)
}
unsafe fn f32_at(a: usize) -> f32 {
    f32::from_bits(read_u32_at(a))
}
unsafe fn v3_f64(a: usize) -> V3 {
    v3(f64_at(a), f64_at(a + 8), f64_at(a + 16))
}
unsafe fn v3_f32(a: usize) -> V3 {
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
    if !ptr_ok(comp, OFF_ROCKET_FIN_ANGLE + 8) {
        return None;
    }
    let ang = |o: usize| f32_at(comp + OFF_ROCKET_FIN_ANGLE + o) as f64;
    let inv = |o: usize| *((comp + OFF_ROCKET_FIN_INVERT + o) as *const u8) != 0;
    let s11 = if inv(0) { 1.0 } else { -1.0 } * ang(0);
    let s13 = if inv(1) { -1.0 } else { 1.0 } * ang(4);
    let alpha = if a { -(s13 + s11) } else { s13 - s11 } * std::f64::consts::FRAC_1_SQRT_2;
    (alpha.is_finite() && alpha.abs() < 1.6).then_some(alpha)
}

/// Write the vanilla air constants: zeros while enabled, the saved values when switched off.
unsafe fn air_constants(st: &mut State, enabled: bool) {
    let base = MODULE_BASE.load(Ordering::Relaxed) + RVA_GAME_SETTINGS;
    if !ptr_ok(base, 0xF0) {
        return;
    }
    let rho0 = ((base + OFF_SETTINGS_AIR_DENSITY) as *const f32).read() as f64;
    if rho0.is_finite() && rho0 > 0.0 {
        crate::physics::model::SEA_LEVEL_RHO.store(rho0.to_bits(), Ordering::Relaxed);
    }
    let at = |i: usize| (base + AIR_CONSTANTS[i]) as *mut f32;
    match (enabled, st.saved) {
        (true, None) => {
            let v: [f32; 6] = std::array::from_fn(|i| at(i).read());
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
    if enabled {
        (0..6).for_each(|i| at(i).write(0.0));
    }
}

/// Unload, no hook running any more: the game's own air constants back if they were replaced.
/// shortcut: a vehicle kept active for the watch camera stays so until the world reloads; clear
/// its keep-active byte here if that matters.
pub(crate) fn restore_air_constants() {
    let mut st = STATE.lock().unwrap_or_else(|p| p.into_inner());
    unsafe { air_constants(&mut st, false) };
}

/// Mass the game's gravity adds for the fluid in a body's tanks (`body_fluid_force_compute`
/// 0x48D5B0: a downward force, not body mass), kg. Every liquid weighs as water; gas only past
/// the tank's capacity. shortcut: the game settings' defaults (water density 1000, factors 1,
/// buoyancy mass 10..20 over 2000..25000 kg); read them from settings if a mod changes them.
unsafe fn fluid_mass(body: usize, body_mass: f64) -> f64 {
    const LIQUIDS: [usize; 7] = [0, 1, 2, 5, 6, 8, 9];
    const GASES: [usize; 6] = [3, 4, 7, 10, 11, 12];
    let Some(items) = crate::game::editor::ring(body + OFF_BODY_COMPARTMENTS, 1 << 16) else {
        return 0.0;
    };
    let v14 = 10.0 + ((body_mass - 2000.0) / 23000.0).clamp(0.0, 1.0) * 10.0;
    let mut sum = 0.0;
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
    }
    sum
}

/// Watched vehicle, 5 lines a second: attitude, rates and our air moment in its own frame, and the
/// game's rotational inertia beside the model's (a tumble diagnosis).
#[cfg(feature = "logging")]
fn watch_log(id: u32, mb: &LiveBody, rb: usize, model: &Model, forces: &[crate::physics::model::LiveForce], dt: f64, fmax: f64, deflect: &[f64]) {
    // Step lag check: Bullet should turn the moment we apply now into the next spin change,
    // dω = I⁻¹·M·dt. Compare the measured dω with this tick's and the previous tick's moment.
    // (id, ω, moments applied 1 and 2 ticks ago, sums: |dω|², |dω − pred(M₋₁)|², |dω − pred(M₋₂)|²)
    static LAG: Mutex<(u32, V3, V3, V3, [f64; 3])> = Mutex::new((0, V3::ZERO, V3::ZERO, V3::ZERO, [0.0; 3]));
    // Spin change our moment does not explain, summed over the window (aero frame, rad/s), and ticks.
    static RESID: Mutex<(V3, f64)> = Mutex::new((V3::ZERO, 0.0));
    let applied = forces.iter().fold(V3::ZERO, |a, f| {
        let k = if f.force.len() > fmax { fmax / f.force.len() } else { 1.0 };
        a + (f.at - mb.com).cross(f.force * k) + f.torque * k
    });
    let row = |r: usize| if ptr_ok(rb, 0x330 + 96) { unsafe { v3_f64(rb + 0x330 + 32 * r) } } else { V3::ZERO };
    let iinv = [row(0), row(1), row(2)]; // btRigidBody::m_invInertiaTensorWorld, rows
    let pred = |m: V3| v3(iinv[0].dot(m), iinv[1].dot(m), iinv[2].dot(m)) * dt;
    let lag_line = {
        let mut g = LAG.lock().unwrap_or_else(|p| p.into_inner());
        if g.0 != id {
            *g = (id, mb.omega, applied, applied, [0.0; 3]);
        }
        let dw = mb.omega - g.1;
        {
            let mut r = RESID.lock().unwrap_or_else(|p| p.into_inner());
            *r = (r.0 + mb.axial_to_aero(dw - pred(g.2)), r.1 + 1.0);
        }
        g.4[0] += dw.dot(dw);
        g.4[1] += (dw - pred(g.2)).dot(dw - pred(g.2));
        g.4[2] += (dw - pred(g.3)).dot(dw - pred(g.3));
        (g.1, g.3, g.2) = (mb.omega, g.2, applied);
        g.4
    };
    static LAST: AtomicU64 = AtomicU64::new(0);
    let now = crate::game::editor::now_ms();
    if now.saturating_sub(LAST.load(Ordering::Relaxed)) < 200 {
        return;
    }
    LAST.store(now, Ordering::Relaxed);
    LAG.lock().unwrap_or_else(|p| p.into_inner()).4 = [0.0; 3];
    let rel = |x: f64| if lag_line[0] > 1e-12 { (x / lag_line[0]).sqrt() } else { 0.0 };
    let (rs, n) = std::mem::replace(&mut *RESID.lock().unwrap_or_else(|p| p.into_inner()), (V3::ZERO, 0.0));
    let racc = rs * (1.0 / (n.max(1.0) * dt.max(1e-4))); // mean angular acceleration from everything but our air moment
    let fins: Vec<String> = deflect.iter().filter(|d| **d != 0.0).map(|d| format!("{:.1}", d.to_degrees())).collect();
    log_line(&format!(
        "watch {id}: spin change unexplained by our moment of the last tick {:.2}, of the tick before {:.2} (0 = exact); other angular accel roll/pitch/yaw {:.1} {:.1} {:.1} rad/s²; live fin angles deg [{}]",
        rel(lag_line[1]), rel(lag_line[2]), racc.x, racc.y, racc.z, fins.join(" ")
    ));
    let va = mb.dir_to_aero(mb.vel - mb.wind);
    let speed = va.len().max(1e-6);
    let w = mb.axial_to_aero(mb.omega);
    let mo = mb.axial_to_aero(forces.iter().fold(V3::ZERO, |a, f| a + (f.at - mb.com).cross(f.force) + f.torque));
    // btRigidBody::m_invInertiaLocal (rb+0x440, f64x3, principal axes): from the layout around +976 / +1056 / +1152.
    let inv = if ptr_ok(rb, 0x440 + 24) { unsafe { v3_f64(rb + 0x440) } } else { V3::ZERO };
    let gi = |x: f64| if x > 0.0 { 1.0 / x } else { 0.0 };
    log_line(&format!(
        "watch {id}: M {:.2} alpha {:.1} beta {:.1} deg | p q r {:.1} {:.1} {:.1} rad/s | air moment {:.0} {:.0} {:.0} N·m | dt {:.4} | I game {:.2} {:.2} {:.2} model {:.2} {:.2} {:.2}",
        speed / crate::physics::model::atmosphere(mb.com.y).a,
        va.z.atan2(va.x).to_degrees(),
        (va.y / speed).asin().to_degrees(),
        w.x, w.y, w.z, mo.x, mo.y, mo.z, dt,
        gi(inv.x), gi(inv.y), gi(inv.z),
        model.inertia[0], model.inertia[1], model.inertia[2]
    ));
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
    finite.then_some((lb, rb, mass))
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
                #[cfg(feature = "logging")]
                {
                    let flex_info: Vec<String> = m
                        .panels
                        .iter()
                        .zip(&m.flex_specs)
                        .enumerate()
                        .filter(|(_, (_, s))| s.active)
                        .map(|(i, (p, s))| {
                            format!(
                                "P{i}(b={},span={:.1}/{:.1}m,ar={:.1},k_h={:.0},k_a={:.0})",
                                m.panel_body(p),
                                s.span,
                                s.visual_span,
                                p.ar,
                                s.k_hh,
                                s.k_aa
                            )
                        })
                        .collect();
                    if !flex_info.is_empty() {
                        log_line(&format!(
                            "flight: vehicle {id}: flex {} active, {} followers, {} rides: {}",
                            flex_info.len(),
                            m.flex_followers.len(),
                            m.flex_rides.len(),
                            flex_info.join(" ")
                        ));
                    }
                }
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
        FLOWN.write().unwrap_or_else(|p| p.into_inner()).clear();
        PROP_LOADS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        ROTOR_POSES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        BUILT_HISTORY.lock().unwrap_or_else(|p| p.into_inner()).clear();
        NET_STREAM.lock().unwrap_or_else(|p| p.into_inner()).clear();
        NET_FLEX.lock().unwrap_or_else(|p| p.into_inner()).clear();
        DEBUG.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::fx::SNAPSHOT.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::paint::publish_flex(HashMap::new());
        crate::paint::on_world_reset();
        FORCED_WATCH.store(0, Ordering::Relaxed);
        crate::rotor::blur::on_world_reset();
        crate::rotor::hubdraw::on_world_reset();
    }
    let Some(records) = ring(scene + OFF_SCENE_VEHICLES, 1 << 16) else {
        FLOWN.write().unwrap_or_else(|p| p.into_inner()).clear();
        ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        DEBUG.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::fx::SNAPSHOT.lock().unwrap_or_else(|p| p.into_inner()).clear();
        crate::paint::publish_flex(HashMap::new());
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
    let client = net_client();
    static WAS_CLIENT: AtomicBool = AtomicBool::new(false);
    if WAS_CLIENT.swap(client, Ordering::Relaxed) != client {
        log_line(if client { "flight: multiplayer client: flight data from the host's poses, no forces applied" } else { "flight: host or single player: forces applied" });
    }
    let mut net = std::mem::take(&mut st.net);
    if client {
        drain_motion(step);
        drain_flex(step);
    }
    let streams = NET_STREAM.lock().unwrap_or_else(|p| p.into_inner());
    let flex_streams = NET_FLEX.lock().unwrap_or_else(|p| p.into_inner());
    // Host: clients to stream vehicle motion and live wing flex to, those with an active session.
    let motion_to: Vec<u64> = if client {
        Vec::new()
    } else {
        let to = MOTION_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
        to.into_iter().filter(|&c| stormworks_core::steamnet::connected(c)).collect()
    };
    let flex_to: Vec<u64> = if client {
        Vec::new()
    } else {
        let to = FLEX_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
        to.into_iter().filter(|&c| stormworks_core::steamnet::connected(c)).collect()
    };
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
    let mut debug = Vec::new();
    let mut stalled: HashMap<usize, HashSet<[i32; 3]>> = HashMap::new();
    // Stalled moving meshes (missile fins, vanilla control surfaces): component pointer -> red.
    let mut stalled_parts: HashMap<usize, u32> = HashMap::new();
    // Live wing-flex descriptors per body pointer (shadow VBO wings + child sub-grid ride matrices).
    let mut flex_visual: HashMap<usize, stormworks_core::paint::FlexBody> = HashMap::new();
    let flex_visual_on = WING_FLEX.load(Ordering::Relaxed);
    let flex_aero_on = on(S_FLEX_AERO);
    let flex_stiff = wing_flex_stiffness();
    crate::paint::set_flex_visual(flex_visual_on);
    crate::paint::set_flex_wheel_dynamic(flex_aero_on);
    let mut stepped = false;
    for rec in records {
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
            flex: Vec::new(),
            flex_accel: V3::ZERO,
            flex_prebend_coll: false,
            prev_vel: None,
            prev_aero: V3::ZERO,
            thrust: 0.0,
            in_debug_range: false,
            prev_com: None,
            stream_ms: 0,
            flex_stream_ms: 0,
            dt: 1.0 / 60.0,
            last_com: [f64::NAN; 3],
            warned: false,
            prop_v: Vec::new(),
            prop_ring: Vec::new(),
            prop_peak: Vec::new(),
            prop_lag: Vec::new(),
            prop_bar: Vec::new(),
            read_key: 0,
            trails: crate::fx::Trails::default(),
            mist: crate::fx::wing::Mist::default(),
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
                craft.flex.clear();
                craft.flex_prebend_coll = false;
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
                let mut poses = rotor_poses();
                if let Some(p) = poses.get_mut(&ptr) {
                    p.1 = step;
                } else if let Some((s, _, _)) = prop_live_state(ptr, u.def.rotor()) {
                    let (cone, bend) = model.prop_rest(k, &s);
                    poses.insert(ptr, (crate::rotor::bladepose::RotorPose { disc: [0.0, 1.0, 0.0], cone, bend, ..Default::default() }, step));
                }
            }
        }
        let Some((mb, _, _)) = live.get(main).copied().flatten() else {
            continue;
        };
        let com = [mb.com.x, mb.com.y, mb.com.z];
        if com == craft.last_com && !client {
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
        stepped = true;
        if craft.stall.len() != model.panels.len() {
            craft.stall = model.fresh_stall();
        }
        if craft.flex.len() != model.panels.len() {
            craft.flex = model.fresh_flex();
        }
        let filler = mb;
        let lbs: Vec<LiveBody> = live.iter().map(|l| l.map_or(filler, |x| x.0)).collect();
        let total_mass: f64 = live.iter().flatten().map(|l| l.2).sum();
        // Tank fluid adds weight but not inertia: the game applies it as a force.
        let weight_mass = total_mass + bodies.iter().zip(&live).filter_map(|(&b, l)| l.map(|l| fluid_mass(b, l.2))).sum::<f64>();
        // Safety net against a blow-up: no single force above 60 g of the whole vehicle.
        let fmax = 60.0 * 9.81 * total_mass.max(1.0);
        let rbs: HashSet<usize> = live.iter().flatten().map(|l| l.1).collect();
        let jet_fill = fill_jets(&rbs, apply_force);
        let (ground, wing_height) = if craft.sw.ground.unwrap_or_else(|| on(S_GROUND)) {
            ground_factors(physics_scene, scene, &model, &lbs, main, &bodies)
        } else {
            (Vec::new(), None)
        };
        let mut deflect: Vec<f64> =
            model.fin_live.iter().map(|f| f.and_then(|f| Some(f.sign * live_angle(*craft.comp_ptrs.get(f.comp)?, f.src)?)).unwrap_or(0.0)).collect();
        // Apply static per-vehicle wing pre-bend ONCE to each body's Bullet compound collision
        // shape on spawn (independent of the local Display flex toggle so physics stays consistent).
        let n_active_wings = model.flex_specs.iter().filter(|s| s.active).count();
        let has_prebend = model.flex_specs.iter().any(|s| s.active && s.prebend_h.abs() > 1e-4);
        if !craft.flex_prebend_coll {
            craft.flex_prebend_coll = true;
            if has_prebend {
                let rest_flex = model.fresh_flex();
                let prebend_map: HashMap<usize, stormworks_core::paint::FlexBody> = model
                    .flex_visual_bodies(&lbs, &rest_flex, craft.key)
                    .into_iter()
                    .filter_map(|(b_idx, fb)| bodies.get(b_idx).map(|&b_ptr| (b_ptr, fb)))
                    .collect();
                let _moved = crate::paint::apply_static_prebend_collision(&prebend_map);
                #[cfg(feature = "logging")]
                if _moved > 0 {
                    log_line(&format!("flight: vehicle {id}: pre-bent {_moved} Bullet collision shapes"));
                }
            }
        }
        let run_flex_sim = n_active_wings > 0 && (flex_aero_on || flex_visual_on || (!client && !flex_to.is_empty()));
        if run_flex_sim {
            let synced_client = if client {
                flex_stream_sample(&flex_streams, id, step, client_delay, n_active_wings).map(|samples| {
                    let mut si = 0usize;
                    for (spec, st) in model.flex_specs.iter().zip(&mut craft.flex) {
                        if !spec.active {
                            continue;
                        }
                        let s = samples[si];
                        si += 1;
                        st.prev_q = st.q;
                        st.q[0] = s.tip_h as f64;
                        st.q[1] = s.tip_alpha as f64;
                        st.flutter = s.flutter as f64 * 0.01;
                        st.strain = s.strain as f64 * 0.01;
                    }
                }).is_some()
            } else {
                false
            };
            if !synced_client {
                let dt_flex = craft.dt.clamp(1.0 / 240.0, 0.05);
                let raw_acc = craft.prev_vel.map_or(V3::ZERO, |pv| (mb.vel - pv) * (1.0 / dt_flex));
                let acc_len = raw_acc.len();
                let clamped_acc = if acc_len.is_finite() && acc_len > 150.0 {
                    raw_acc * (150.0 / acc_len)
                } else if acc_len.is_finite() {
                    raw_acc
                } else {
                    V3::ZERO
                };
                // Low-pass filter (tau = 0.06 s) so 60 Hz rigid-body solver jitter never drives high-Hz buzz.
                let acc_alpha = (dt_flex / 0.06).clamp(0.05, 1.0);
                craft.flex_accel = craft.flex_accel + (clamped_acc - craft.flex_accel) * acc_alpha;
                let accel_world = craft.flex_accel;
                let flex_defl = model.step_flex(&lbs, main, dt_flex, accel_world, &craft.stall, &deflect, &mut craft.flex, flex_stiff);
                if flex_aero_on {
                    for (d, fd) in deflect.iter_mut().zip(flex_defl) {
                        *d += fd;
                    }
                }
            }
            if !client && !flex_to.is_empty() {
                let active_motion = model
                    .flex_specs
                    .iter()
                    .zip(&craft.flex)
                    .filter(|(sp, _)| sp.active)
                    .any(|(_, st)| st.q[0].abs() > 5e-4 || st.q[1].abs() > 5e-4 || (st.q[0] - st.prev_q[0]).abs() > 2e-4);
                if now_ms.saturating_sub(craft.flex_stream_ms) >= if active_motion { FLEX_MS } else { FLEX_REST_MS } {
                    craft.flex_stream_ms = now_ms;
                    let samples: Vec<stormworks_core::hostsync::FlexSample> = model
                        .flex_specs
                        .iter()
                        .zip(&craft.flex)
                        .filter(|(sp, _)| sp.active)
                        .map(|(_, st)| stormworks_core::hostsync::FlexSample {
                            tip_h: st.q[0] as f32,
                            tip_alpha: st.q[1] as f32,
                            flutter: (st.flutter.clamp(0.0, 2.55) * 100.0).round() as u8,
                            strain: (st.strain.clamp(0.0, 2.55) * 100.0).round() as u8,
                        })
                        .collect();
                    let msg = stormworks_core::hostsync::flex_frame(id, &samples);
                    for &c in &flex_to {
                        let _ = stormworks_core::steamnet::Channel(FLEX_CHANNEL).send_unreliable(c, &msg);
                    }
                }
            }
        } else if craft.flex.iter().any(|f| f.q[0].abs() > 1e-6 || f.q[1].abs() > 1e-6) {
            craft.flex.iter_mut().for_each(|f| f.reset());
        }
        if n_active_wings > 0 && (flex_visual_on || flex_aero_on || has_prebend) {
            for (b_idx, fb) in model.flex_visual_bodies(&lbs, &craft.flex, craft.key) {
                if let Some(&b_ptr) = bodies.get(b_idx) {
                    flex_visual.insert(b_ptr, fb);
                }
            }
        }
        // Propeller slipstreams, from each one's inflow as of the last tick.
        craft.prop_v.resize(model.props.len(), 0.0);
        craft.prop_ring.resize(model.props.len(), 0.0);
        craft.prop_peak.resize(model.props.len(), (0.0, 0));
        craft.prop_lag.resize(model.props.len(), crate::rotor::lag::State::default());
        craft.prop_bar.resize(model.props.len(), crate::rotor::stabbar::Bar::default());
        let slips: Vec<Option<crate::physics::model::Slipstream>> = (0..model.props.len())
            .map(|k| {
                let u = &model.props[k];
                let lb = live.get(u.body as usize).copied().flatten()?.0;
                let (s, linked, _) = prop_live_state(*craft.comp_ptrs.get(u.comp)?, u.def.rotor())?;
                let below = lb.to_world(u.hub).y <= 0.0;
                let slip = (props_on && linked && !below).then(|| model.slipstream(k, &lb, &s, craft.prop_v[k] + craft.prop_ring[k])).flatten();
                if want_debug && craft.in_debug_range {
                    let why = if slip.is_some() {
                        "has a slipstream"
                    } else if !props_on {
                        "no slipstream: the plugin's propeller model is off for it"
                    } else if !linked {
                        "no slipstream: not driven by a shaft"
                    } else if below {
                        "no slipstream: below sea level"
                    } else if !u.airscrew {
                        "no slipstream: rotor blades (only propellers have one)"
                    } else {
                        "no slipstream: inflow under 0.5 m/s"
                    };
                    note_wash(craft.comp_ptrs[u.comp], &model.comps[u.comp].def, why);
                }
                slip
            })
            .collect();
        let washes: Vec<crate::physics::model::Slipstream> = slips.iter().flatten().copied().collect();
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
            let state = prop_live_state(ptr, u.def.rotor()).map(|(s, linked, hinged)| {
                let per_nm = model.prop_load(k, s.blades);
                (s, linked, hinged, per_nm)
            });
            // Under water (air props only push in air) or folded: the game's own behaviour.
            let Some((s, linked, _, per_nm)) = state.filter(|_| lb.to_world(u.hub).y > 0.0) else {
                prop_loads().remove(&ptr);
                continue;
            };
            // Teetering heads' stabilizer bar (`stabbar`): its tilt from the shaft adds cyclic.
            let (ex, ey, ez) = (lb.dir_to_world(u.ex).norm(), lb.dir_to_world(u.axis).norm(), lb.dir_to_world(u.ez).norm());
            let bar = (u.def.rotor() && !u.airscrew && crate::physics::prop::Hub::of(u.hub_type) == crate::physics::prop::Hub::Teetering).then(|| {
                let omega = 2.0 * std::f64::consts::PI * s.w.abs() * u.def.rotation_speed;
                crate::rotor::stabbar::cyclic(craft.prop_bar[k].step(ey, omega, craft.dt), ex, ez)
            });
            if bar.is_none() {
                craft.prop_bar[k] = crate::rotor::stabbar::Bar::default();
            }
            let bar_cyc = bar.unwrap_or([0.0; 2]);
            let flown = crate::physics::model::PropLive { cyclic: [s.cyclic[0] + bar_cyc[0], s.cyclic[1] + bar_cyc[1]], ..s };
            let mut out = model.prop_live(k, &lb, &flown, craft.prop_v[k] + craft.prop_ring[k], vrs);
            if !(out.force.len().is_finite() && out.moment.len().is_finite() && out.v_target.is_finite()) {
                continue;
            }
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
                    "prop {k}: shaft {:.2} blade {:.2} rev/s, input {:.2} angle {:.1} deg, axial speed {fwd:.1} m/s, inflow {:.1}/{:.1} m/s, thrust {:.0} N (along nose {:.0}), torque {:.0} Nm, power {:.0} kW, stalled {:.2}, shaft drop {:.3}/tick, rev {} flip {} linked {linked}",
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
            prop_loads().insert(ptr, PropLoad { torque: out.torque, sign: if s.w < 0.0 { -1.0 } else { 1.0 }, per_nm, step });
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
                    let push = craft.prop_lag[k].step(&p, spin, out.omega, v_hub, f, lag0, craft.dt);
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
            // The air's torque on the spin axis reaches the airframe through a driven shaft (the
            // engine or hinge motor holds it); a free rotor just changes speed. A hinge motor only
            // holds the hub's speed: the air never loads the hub, so it reacts with nothing itself.
            // A driven propeller's slipstream swirl hands part of that torque back through the wing and tail.
            let torque = if linked { out.moment + slips[k].map_or(V3::ZERO, |sl| model.swirl_recovery(&sl, &lbs, &out)) } else { out.moment - out.axial };
            forces.push(crate::physics::model::LiveForce { body: u.body as usize, force: out.force, at: out.at, torque });
            prop_out.push((k, out, s.w, craft.prop_peak[k].0));
        }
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
            // Every 5 s while a tip condenses: the weather and how big the trails are. Logging
            // builds, every 15 s for a vehicle in flight that does not: why not (host vs client).
            static FX_LOG_MS: AtomicU64 = AtomicU64::new(0);
            let ms = crate::game::editor::now_ms();
            let condensing = vortices.iter().any(|v| crate::fx::condensed_radius(v.gamma, v.core, v.rho, v.dp_sat) > 0.0);
            let busy = condensing || !clouds.is_empty();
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
                log_line(&format!("effects: vehicle {id}: fog {fog:.2} rain {rain:.2} humidity {rh:.2} at {:.0} m, {:.0} m/s; tips {tips:?}; {} wing panels condensing", own_com.y, vcom.len(), clouds.len()));
            }
            if !craft.trails.is_empty() || !clouds.is_empty() {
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
                fx_out.push(crate::fx::Snapshot { id, now: craft.trails.now, dt: craft.dt, trails, clouds, pace });
            }
        } else {
            craft.trails = crate::fx::Trails::default();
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
            for (spec, st) in model.flex_specs.iter().zip(&craft.flex) {
                if spec.active {
                    if st.q[0].abs() > d.flex_tip_m.abs() {
                        d.flex_tip_m = st.q[0];
                    }
                    let tw = st.q[1].to_degrees();
                    if tw.abs() > d.flex_twist_deg.abs() {
                        d.flex_twist_deg = tw;
                    }
                    d.flex_flutter = d.flex_flutter.max(st.flutter);
                    d.flex_strain = d.flex_strain.max(st.strain);
                }
            }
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
                        ((sl.axis, plb.world_dir_to_grid(sl.axis)), [sl.radius, sl.v0, sl.vi, o.spin * o.torque.max(0.0) / flux])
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
            d.ground = wing_height.map(|h| (h, crate::physics::model::ground_effect(h, model.b_ref)));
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
        crate::paint::publish_flex(flex_visual);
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
        *snap = fx_out;
    } else {
        snap.retain(|s| st.crafts.contains_key(&s.id));
    }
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

/// Same thread as the game's frame build, so `frame+0xED0` and `body+0x308` are from one build.
fn record_builds(bodies: impl Iterator<Item = usize>) {
    let Some(ts) = frame_build_ts(SIM_STATE.load(Ordering::Relaxed)) else {
        return;
    };
    let mut map = BUILT_HISTORY.lock().unwrap_or_else(|p| p.into_inner());
    let mut keep = HashSet::new();
    for b in bodies {
        keep.insert(b);
        let h = map.entry(b).or_default();
        if h.last().is_some_and(|(t, _)| *t == ts) {
            continue;
        }
        let Some(m) = body_built_matrix(b) else {
            continue;
        };
        h.push((ts, m));
        if h.len() > 4 {
            h.remove(0);
        }
    }
    map.retain(|b, _| keep.contains(b));
}

/// Airflow, coefficients and lift/drag arrows (fuselage + one per whole wing) from this tick's forces.
#[allow(clippy::too_many_arguments)]
fn flight_data(
    id: u32,
    des: &str,
    m: &Model,
    lbs: &[LiveBody],
    bodies: &[usize],
    main: usize,
    forces: &[crate::physics::model::LiveForce],
    stall: &[f64],
    mass: f64,
) -> VehicleDebug {
    let mb = &lbs[main];
    let com = mb.to_world(m.com);
    let v = mb.vel + mb.omega.cross(com - mb.com) - mb.wind;
    let speed = v.len();
    let at = crate::physics::model::atmosphere(com.y);
    let q = 0.5 * at.rho * speed * speed;
    let va = mb.dir_to_aero(v);
    let d = if speed > 1e-6 { v * (1.0 / speed) } else { V3::ZERO };
    let split = |f: V3| {
        let drag = d * f.dot(d);
        (f - drag, drag)
    };
    // Group: 0 = fuselage, 1 + wing id per panel (forces[1 + i] is panel i).
    let mut groups: HashMap<usize, (V3, V3, f64, usize, f64)> = HashMap::new(); // force, Σ|F|·at, Σ|F|, body, best area
    let (mut lift, mut drag) = (V3::ZERO, V3::ZERO);
    for (i, f) in forces.iter().enumerate() {
        let (l, dr) = split(f.force);
        lift += l;
        drag += dr;
        let (key, area) =
            if i == 0 { (0, f64::MAX) } else { (1 + m.wing_of.get(i - 1).copied().unwrap_or(i - 1), m.panels.get(i - 1).map_or(0.0, |p| p.area)) };
        let g = groups.entry(key).or_insert((V3::ZERO, V3::ZERO, 0.0, f.body, -1.0));
        let w = f.force.len().max(1e-6);
        g.0 += f.force;
        g.1 += f.at * w;
        g.2 += w;
        if area > g.4 {
            (g.3, g.4) = (f.body, area); // the surface rides on its biggest panel's body
        }
    }
    let mut arrows: Vec<Arrow> = groups
        .into_iter()
        .map(|(key, (force, sum_at, w, b, _))| {
            let at = sum_at * (1.0 / w);
            let (l, dr) = split(force);
            let lb = &lbs[b.min(lbs.len() - 1)];
            Arrow {
                at,
                lift: l,
                drag: dr,
                body: bodies.get(b).copied().unwrap_or(0),
                local_at: lb.world_to_grid(at),
                local_lift: lb.world_dir_to_grid(l),
                local_drag: lb.world_dir_to_grid(dr),
                wing: key > 0,
            }
        })
        .collect();
    arrows.sort_by_key(|a| a.wing);
    // Lift is positive toward the vehicle's up (aero −z).
    let up = mb.dir_to_world(v3(0.0, 0.0, -1.0));
    let qs = (q * m.s_ref).max(1e-9);
    // Centre of lift (KSP's CoL): where the live lift acts, so it moves with flaps, AoA and stall.
    let (wl, wlp) = forces.iter().fold((0.0, V3::ZERO), |a, f| {
        let l = split(f.force).0.dot(up);
        (a.0 + l, a.1 + f.at * l)
    });
    let lift_at = (wl.abs() > 0.02 * mass * 9.81).then(|| {
        let p = wlp * (1.0 / wl);
        (p, mb.world_to_grid(p))
    });
    VehicleDebug {
        lift_at,
        id,
        designations: des.to_string(),
        airspeed: speed,
        mach: speed / at.a,
        alt: com.y,
        q,
        rho: at.rho,
        aoa: va.z.atan2(va.x),
        beta: (va.y / speed.max(1e-9)).clamp(-1.0, 1.0).asin(),
        cl: lift.dot(up).signum() * lift.len() / qs,
        cd: -drag.dot(d) / qs,
        lift: lift.len(),
        drag: drag.len(),
        weight: mass * 9.81,
        mass,
        thrust: 0.0,
        thrust_exact: None,
        thrust_source: String::new(),
        ground: None,
        main_body: 0,
        cg: None,
        col: None,
        margin: None,
        mac: 0.0,
        thrust_at: None,
        step: 0.0,
        com,
        arrows,
        stalled: stall.iter().filter(|&&s| s > 0.5).count(),
        panels: m.panels.len(),
        flex_tip_m: 0.0,
        flex_twist_deg: 0.0,
        flex_flutter: 0.0,
        flex_strain: 0.0,
        props: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_state_parses_legacy_and_extended_floats() {
        // Legacy v1 (6 flags) and v2 (7 flags): missing flags default false, floats default 1.0.
        let v1 = parse_host_state(b"101011").unwrap();
        assert_eq!(v1.flags, [true, false, true, false, true, true, false, false]);
        assert_eq!((v1.g_force_intensity, v1.wing_flex_stiffness), (1.0, 1.0));

        let v2 = parse_host_state(b"1110111").unwrap();
        assert_eq!(v2.flags, [true, true, true, false, true, true, true, false]);
        assert_eq!((v2.g_force_intensity, v2.wing_flex_stiffness), (1.0, 1.0));

        // Current 8-flag default payload (no float suffix when both are 1.0).
        let v3_def = parse_host_state(b"11101111").unwrap();
        assert!(v3_def.flags[S_FLEX_AERO]);
        assert_eq!((v3_def.g_force_intensity, v3_def.wing_flex_stiffness), (1.0, 1.0));

        // Extended float payload + forward-compatible unknown key + clamping.
        let ext = parse_host_state(b"11111110;g=1.750;k=0.350;future=99").unwrap();
        assert!(!ext.flags[S_FLEX_AERO]);
        assert!((ext.g_force_intensity - 1.75).abs() < 1e-6);
        assert!((ext.wing_flex_stiffness - 0.35).abs() < 1e-6);

        let clamped = parse_host_state(b"11111111;g=99.0;k=0.01").unwrap();
        assert_eq!(clamped.g_force_intensity, 3.0);
        assert_eq!(clamped.wing_flex_stiffness, 0.1);

        // Malformed inputs are rejected.
        assert!(parse_host_state(b"10101").is_none());
        assert!(parse_host_state(b"101012").is_none());
        assert!(parse_host_state(b"11111111;g=nan").is_none());
        assert!(parse_host_state(b"11111111;bad").is_none());
    }

    #[test]
    fn flex_stream_sample_interpolates_between_host_packets() {
        use stormworks_core::hostsync::FlexSample;
        let mut streams = HashMap::new();
        let mut q = std::collections::VecDeque::new();
        q.push_back((100, vec![FlexSample { tip_h: 0.10, tip_alpha: 0.02, flutter: 20, strain: 40 }]));
        q.push_back((104, vec![FlexSample { tip_h: 0.30, tip_alpha: 0.06, flutter: 80, strain: 60 }]));
        streams.insert(7u32, q);

        // Midpoint want = 107 - 5 = 102 -> t = 0.5 between step 100 and 104.
        let mid = flex_stream_sample(&streams, 7, 107, 5, 1).unwrap();
        assert!((mid[0].tip_h - 0.20).abs() < 1e-6);
        assert!((mid[0].tip_alpha - 0.04).abs() < 1e-6);
        assert_eq!((mid[0].flutter, mid[0].strain), (80, 60));

        // Wrong active-wing count or stale stream returns None.
        assert!(flex_stream_sample(&streams, 7, 107, 5, 2).is_none());
        assert!(flex_stream_sample(&streams, 7, 200, 5, 1).is_none());
    }
}

