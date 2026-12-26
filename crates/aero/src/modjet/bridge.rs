//! Runtime simulation bridge between component-mod Lua (`aero.jet_step` / `aero.jet_render`),
//! the physics force loop (`game::flight`), and the VFX/audio snapshot store (`modjet::snap`).

#![cfg(windows)]

use std::collections::{HashMap, HashSet};
use std::sync::atomic::Ordering;
use std::sync::{LazyLock, Mutex};

use crate::game::editor::{body_comp_count, def_name, ptr_ok, ring};
use crate::game::flight::{note_flex_force, touch};
use crate::marks::{JetIntakeType, JetTvcStyle};
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::modjet::catalog::{lookup, PartKind, PartSpec};
use crate::modjet::graph::{analyze_nodes, EngineAssembly, NodeInput};
use crate::modjet::sim::{intake_recovery, EngineInputs, EngineOutput, EngineState, FLAG_STARTING};
use crate::modjet::snap::{
    self, upsert_local_audio, upsert_local_visual, EngineAudioSnap, NozzleVisual,
};
use crate::offsets::*;
use crate::state::MODULE_BASE;

/// Per-component latest Lua inputs and world transform.
#[derive(Clone, Copy, Debug)]
struct PartInput {
    spec: &'static PartSpec,
    in0: f64,
    in1: f64,
    in2: f64,
    in3: f64,
    fuel_avail: f64,
    elec_frac: f64,
    shaft_rps: f64,
    submerged: f64,
    world_mat: [f64; 16],
    has_mat: bool,
    /// Per-tick one-shot deltas waiting to be returned to this part's Lua script.
    pending_fuel_burn: f64,
    pending_elec_delta: f64,
}

impl PartInput {
    fn new(spec: &'static PartSpec) -> Self {
        Self {
            spec,
            in0: 0.0,
            in1: 0.0,
            in2: 0.0,
            in3: 0.0,
            fuel_avail: 0.0,
            elec_frac: 0.0,
            shaft_rps: 0.0,
            submerged: 0.0,
            world_mat: [0.0; 16],
            has_mat: false,
            pending_fuel_burn: 0.0,
            pending_elec_delta: 0.0,
        }
    }
}

/// Offsets of `infinite_batteries` and `infinite_fuel` bytes inside `game_settings`.
const OFF_GS_INF_BATTERIES: usize = 0x33;
const OFF_GS_INF_FUEL: usize = 0x34;

/// Read Stormworks' live `(infinite_batteries, infinite_fuel)` game settings flags.
unsafe fn game_cheats() -> (bool, bool) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let Some(rva) = stormworks_core::addrs::get().game_settings else {
        return (false, false);
    };
    let gs = base + rva;
    if !ptr_ok(gs, OFF_GS_INF_FUEL + 1) {
        return (false, false);
    }
    let inf_e = *((gs + OFF_GS_INF_BATTERIES) as *const u8) != 0;
    let inf_f = *((gs + OFF_GS_INF_FUEL) as *const u8) != 0;
    (inf_e, inf_f)
}

/// Live runtime state of one discovered modular jet engine.
struct LiveEngine {
    assembly: EngineAssembly,
    state: EngineState,
    light_event: u16,
    ab_light_event: u16,
    ab_armed: bool,
    last_out: EngineOutput,
    last_mach: f64,
    parts: HashMap<usize, PartInput>,
    seen_this_tick: HashSet<usize>,
    last_step: u64,
    seen_ms: u64,
    #[cfg(feature = "logging")]
    diag_last_ms: u64,
    #[cfg(feature = "logging")]
    diag_count: u8,
    #[cfg(feature = "logging")]
    diag_last_sig: (bool, bool),
}

/// Cached topology for one live vehicle body.
struct BodyCache {
    comp_count: u32,
    marks_gen: u64,
    rb: usize,
    vehicle_id: u32,
    /// Map component pointer -> engine key on this body.
    comp_to_engine: HashMap<usize, u64>,
    seen_ms: u64,
}

fn audio_key_for(body: usize, ekey: u64) -> u64 {
    ekey ^ ((body as u64).wrapping_mul(0x9e3779b97f4a7c15))
}

/// Queued nozzle thrust vector waiting to be applied in `on_post_step_sync`.
#[derive(Clone, Copy)]
struct QueuedForce {
    rb: usize,
    phys_obj: usize,
    force: V3,
    world_at: V3,
    seen_ms: u64,
}

/// Cached animation outputs per component for fast render-rate `aero.jet_render()`.
#[derive(Clone, Copy, Default)]
struct RenderAnim {
    vals: [f64; 4],
    seen_ms: u64,
}

#[derive(Default)]
struct Runtime {
    bodies: HashMap<usize, BodyCache>,
    body_vehicle_ids: HashMap<usize, u32>,
    engines: HashMap<(usize, u64), LiveEngine>,
    queued_forces: HashMap<usize, QueuedForce>,
    render_anims: HashMap<usize, RenderAnim>,
    telem_cache: HashMap<usize, ([f64; 9], u64)>,
}

static RUNTIME: LazyLock<Mutex<Runtime>> = LazyLock::new(Default::default);

/// Clear all live modular jet caches (called on world unload / scene swap).
pub fn clear() {
    let mut rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
    rt.bodies.clear();
    rt.body_vehicle_ids.clear();
    rt.engines.clear();
    rt.queued_forces.clear();
    rt.render_anims.clear();
    rt.telem_cache.clear();
    snap::clear();
}

/// Drop state for vehicles that despawned or respawned at a recycled body address.
pub fn prune_dead_bodies(live_bodies: &HashMap<usize, u32>) {
    let mut dead_bodies = HashSet::new();
    let mut dead_body_keys = HashSet::new();
    let mut dead_audio_keys = HashSet::new();
    let mut dead_comps = HashSet::new();

    {
        let mut rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
        rt.body_vehicle_ids.clear();
        rt.body_vehicle_ids.extend(live_bodies.iter().map(|(&b, &id)| (b, id)));

        for (&body, bc) in &mut rt.bodies {
            match live_bodies.get(&body).copied() {
                None => {
                    dead_bodies.insert(body);
                }
                Some(live_id) if bc.vehicle_id != 0 && bc.vehicle_id != live_id => {
                    dead_bodies.insert(body);
                }
                Some(live_id) if bc.vehicle_id == 0 => {
                    bc.vehicle_id = live_id;
                }
                Some(_) => {}
            }
        }

        if !dead_bodies.is_empty() {
            for &body in &dead_bodies {
                dead_body_keys.insert(body as u64);
                if let Some(bc) = rt.bodies.remove(&body) {
                    dead_comps.extend(bc.comp_to_engine.keys().copied());
                }
            }
            rt.engines.retain(|&(b, ekey), eng| {
                if dead_bodies.contains(&b) {
                    dead_audio_keys.insert(audio_key_for(b, ekey));
                    dead_comps.extend(eng.assembly.comp_ptrs.iter().copied());
                    dead_comps.extend(eng.parts.keys().copied());
                    false
                } else {
                    true
                }
            });
            for c in &dead_comps {
                rt.queued_forces.remove(c);
                rt.render_anims.remove(c);
                rt.telem_cache.remove(c);
            }
        }
    }

    if !dead_body_keys.is_empty() || !dead_audio_keys.is_empty() {
        snap::remove_local(&dead_body_keys, &dead_audio_keys);
    }
}

/// Read all `aj_*` components currently belonging to `body` and assemble engine graphs.
unsafe fn discover_body(body: usize) -> Vec<EngineAssembly> {
    let Some(comps) = ring(body + OFF_BODY_COMPONENTS, 1 << 20) else {
        return Vec::new();
    };
    let mut def_names: HashMap<usize, Option<String>> = HashMap::new();
    let mut nodes = Vec::new();
    for (idx, comp) in comps.into_iter().enumerate() {
        if !ptr_ok(comp, OFF_COMP_DEF + 8) {
            continue;
        }
        let def = read_usize_at(comp + OFF_COMP_DEF);
        let name = def_names.entry(def).or_insert_with(|| def_name(def));
        let Some(name_str) = name.as_deref() else {
            continue;
        };
        if lookup(name_str).is_none() {
            continue;
        }
        let p = |o: usize| read_u32_at(comp + o) as i32;
        let pos = [p(OFF_COMP_POS), p(OFF_COMP_POS + 4), p(OFF_COMP_POS + 8)];
        let rot: [i32; 9] = std::array::from_fn(|k| p(OFF_COMP_ROT + k * 4));
        let rot = if crate::vehicle::transform_ok(&rot) { rot } else { crate::vehicle::IDENTITY };
        let mirror = if ptr_ok(def, OFF_DEF_MIRROR + 4) {
            read_u32_at(def + OFF_DEF_MIRROR) as i32 & 7
        } else {
            0
        };
        let mark = crate::marks::get(comp).and_then(|m| m.jet).unwrap_or_default();
        nodes.push(NodeInput {
            index: idx,
            comp_ptr: comp,
            def: name_str.to_string(),
            pos,
            rot: crate::vehicle::flipped(rot, mirror),
            body: 0,
            mark,
        });
    }
    analyze_nodes(&nodes)
}

fn col(m: &[f64; 16], c: usize) -> V3 {
    v3(m[4 * c], m[4 * c + 1], m[4 * c + 2])
}

/// Resolve the rigid body and physics object pointers for `body`.
unsafe fn body_rb_obj(body: usize) -> Option<(usize, usize)> {
    if !ptr_ok(body, OFF_BODY_PHYS_OBJ + 8) {
        return None;
    }
    let obj = read_usize_at(body + OFF_BODY_PHYS_OBJ);
    if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) {
        return None;
    }
    let rb = read_usize_at(obj + OFF_OBJ_RIGID_BODY);
    if !ptr_ok(rb, OFF_RB_COM + 24) {
        return None;
    }
    Some((rb, obj))
}

/// Read world-space airflow conditions at `world_pos` on `body`.
unsafe fn sample_air_cond(body: usize, world_pos: V3, forward_world: V3) -> (f64, f64, f64) {
    if let Some(air) = crate::game::flight::sample_sensor_air(body, world_pos) {
        let speed = air.rel_vel.len();
        let mach = if air.speed_of_sound > 1.0 { speed / air.speed_of_sound } else { 0.0 };
        let aoa = if speed > 2.0 && forward_world.len() > 0.5 {
            let cos_a = (air.rel_vel.dot(forward_world) / speed).clamp(-1.0, 1.0);
            cos_a.acos()
        } else {
            0.0
        };
        (mach, world_pos.y, aoa)
    } else {
        (0.0, world_pos.y, 0.0)
    }
}

/// Compute local part animation channels `(anim0, anim1, anim2, anim3)` for `spec`.
fn part_anim(
    spec: &'static PartSpec,
    eng: &crate::modjet::sim::EngineSpec,
    st: &EngineState,
    mach: f64,
) -> [f64; 4] {
    match spec.kind {
        PartKind::Intake => match eng.intake_type {
            JetIntakeType::Pitot => [st.angle_lp, st.n2, st.ab_frac, st.surge_flash],
            JetIntakeType::ShockCone => {
                // Supersonic Mach-driven shock cone spike travel (0 subsonic -> 1 at M 2.4).
                let travel = ((mach - 0.85) / 1.55).clamp(0.0, 1.0);
                [travel, st.n2, st.ab_frac, st.surge_flash]
            }
            JetIntakeType::VariableRamp => {
                // Supersonic Mach-driven variable compression ramp deflection (0 -> 1 at M 2.4).
                let ramp = ((mach - 0.90) / 1.50).clamp(0.0, 1.0);
                [ramp, st.n2, st.ab_frac, st.surge_flash]
            }
            JetIntakeType::Dsi => [0.0, st.n2, st.ab_frac, st.surge_flash],
        },
        PartKind::Fan => [st.angle_lp, st.n2, st.ab_frac, st.surge_flash],
        PartKind::Compressor | PartKind::Turbine | PartKind::Pto => {
            [st.angle_hp, st.n2, st.ab_frac, st.surge_flash]
        }
        PartKind::NozzleVar => {
            let rev = if eng.has_reverser { st.reverser } else { 0.0 };
            [st.nozzle_open, rev, st.ab_frac, st.surge_flash]
        }
        PartKind::NozzleTvc => [st.tvc_pitch_rad, st.tvc_yaw_rad, st.nozzle_open, st.surge_flash],
        _ => [st.n1, st.n2, st.ab_frac, st.surge_flash],
    }
}

/// Main Lua entry point for `aero.jet_step(...)`.
/// Returns 8 values (`fuel_burn, elec_delta, pto_mass, pto_rps, heater_temp, a0, a1, a2`)
/// so the Lua stack stays well inside `LUA_MINSTACK` (20) on all callers.
pub unsafe fn lua_jet_step(
    comp: usize,
    body: usize,
    world_mat: [f64; 16],
    args: [f64; 8],
) -> [f64; 8] {
    if comp == 0 || body == 0 || !ptr_ok(body, OFF_BODY_COMPONENTS + 0x18) {
        return [0.0; 8];
    }
    let now = snap::now_ms();
    let count = body_comp_count(body);
    let marks_gen = crate::marks::GEN.load(Ordering::Relaxed);
    let step = crate::game::flight::current_step();

    // Sample air, cheats, and rigid body outside the lock so we never hold RUNTIME across game reads.
    let (inf_elec, inf_fuel) = game_cheats();
    let rb_obj = body_rb_obj(body);
    let rb = rb_obj.map_or(0, |x| x.0);
    let comp_pos = col(&world_mat, 3);
    let comp_fwd = (-col(&world_mat, 1)).norm();
    let (mach, alt_m, aoa_rad) = sample_air_cond(body, comp_pos, comp_fwd);

    let needs_discover = {
        let rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
        let live_vid = rt.body_vehicle_ids.get(&body).copied().unwrap_or(0);
        rt.bodies.get(&body).is_none_or(|b| {
            b.comp_count != count
                || b.marks_gen != marks_gen
                || (rb != 0 && b.rb != rb)
                || (live_vid != 0 && b.vehicle_id != 0 && b.vehicle_id != live_vid)
                || !b.comp_to_engine.contains_key(&comp)
        })
    };
    let discovered = if needs_discover {
        Some(discover_body(body))
    } else {
        None
    };

    let mut dead_body_keys = HashSet::new();
    let mut dead_audio_keys = HashSet::new();
    let mut rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());

    if rt.bodies.len() > 256 {
        rt.bodies.retain(|_, b| now.saturating_sub(b.seen_ms) <= 5000);
        rt.engines.retain(|_, e| now.saturating_sub(e.seen_ms) <= 5000);
        rt.queued_forces.retain(|_, f| now.saturating_sub(f.seen_ms) <= 1000);
        rt.render_anims.retain(|_, a| now.saturating_sub(a.seen_ms) <= 2000);
        rt.telem_cache.retain(|_, t| now.saturating_sub(t.1) <= 2000);
    }

    if let Some(asms) = discovered {
        let live_vid = rt.body_vehicle_ids.get(&body).copied().unwrap_or(0);
        let body_replaced = rt.bodies.get(&body).is_some_and(|b| {
            (rb != 0 && b.rb != rb)
                || (live_vid != 0 && b.vehicle_id != 0 && b.vehicle_id != live_vid)
        });
        let mut stale_comps: Vec<usize> = Vec::new();
        if body_replaced {
            dead_body_keys.insert(body as u64);
            if let Some(old_bc) = rt.bodies.remove(&body) {
                stale_comps.extend(old_bc.comp_to_engine.keys().copied());
            }
            rt.engines.retain(|&(b, ekey), eng| {
                if b == body {
                    dead_audio_keys.insert(audio_key_for(b, ekey));
                    stale_comps.extend(eng.assembly.comp_ptrs.iter().copied());
                    stale_comps.extend(eng.parts.keys().copied());
                    false
                } else {
                    true
                }
            });
        }

        let mut map = HashMap::new();
        let mut live_keys = HashSet::new();
        for asm in asms {
            let ekey = asm.engine_key;
            live_keys.insert(ekey);
            for &c in &asm.comp_ptrs {
                map.insert(c, ekey);
            }
            let new_ptrs: HashSet<usize> = asm.part_specs.iter().map(|&(c, _)| c).collect();
            let same_instance = rt
                .engines
                .get(&(body, ekey))
                .is_some_and(|e| e.assembly.comp_ptrs.iter().any(|c| new_ptrs.contains(c)));
            if !same_instance {
                if let Some(old) = rt.engines.remove(&(body, ekey)) {
                    dead_audio_keys.insert(audio_key_for(body, ekey));
                    stale_comps.extend(old.assembly.comp_ptrs);
                    stale_comps.extend(old.parts.into_keys());
                }
            }
            let entry = rt.engines.entry((body, ekey)).or_insert_with(|| LiveEngine {
                assembly: asm.clone(),
                state: EngineState::default(),
                light_event: 0,
                ab_light_event: 0,
                ab_armed: true,
                last_out: EngineOutput::default(),
                last_mach: 0.0,
                parts: HashMap::new(),
                seen_this_tick: HashSet::new(),
                last_step: u64::MAX,
                seen_ms: now,
                #[cfg(feature = "logging")]
                diag_last_ms: 0,
                #[cfg(feature = "logging")]
                diag_count: 0,
                #[cfg(feature = "logging")]
                diag_last_sig: (false, false),
            });
            entry.assembly = asm;
            entry.seen_ms = now;
            entry.parts.retain(|c, _| {
                if new_ptrs.contains(c) {
                    true
                } else {
                    stale_comps.push(*c);
                    false
                }
            });
            for &(c, spec) in &entry.assembly.part_specs {
                entry.parts.entry(c).or_insert_with(|| PartInput::new(spec));
            }
        }
        rt.engines.retain(|&(b, k), eng| {
            if b != body || live_keys.contains(&k) {
                true
            } else {
                dead_audio_keys.insert(audio_key_for(b, k));
                stale_comps.extend(eng.assembly.comp_ptrs.iter().copied());
                stale_comps.extend(eng.parts.keys().copied());
                false
            }
        });
        for c in stale_comps {
            if !map.contains_key(&c) {
                rt.queued_forces.remove(&c);
                rt.render_anims.remove(&c);
                rt.telem_cache.remove(&c);
            }
        }
        rt.bodies.insert(
            body,
            BodyCache {
                comp_count: count,
                marks_gen,
                rb,
                vehicle_id: live_vid,
                comp_to_engine: map,
                seen_ms: now,
            },
        );
    } else if let Some(bc) = rt.bodies.get_mut(&body) {
        bc.seen_ms = now;
    }

    let Some(&ekey) = rt.bodies.get(&body).and_then(|b| b.comp_to_engine.get(&comp)) else {
        return [0.0; 8];
    };
    let Some(eng) = rt.engines.get_mut(&(body, ekey)) else {
        return [0.0; 8];
    };
    eng.seen_ms = now;

    let Some(part_spec) = eng
        .assembly
        .part_specs
        .iter()
        .find(|&&(c, _)| c == comp)
        .map(|&(_, s)| s)
    else {
        return [0.0; 8];
    };

    // Record this component's latest inputs and live world matrix.
    let pi = eng.parts.entry(comp).or_insert_with(|| PartInput::new(part_spec));
    pi.spec = part_spec;
    pi.in0 = args[0];
    pi.in1 = args[1];
    pi.in2 = args[2];
    pi.in3 = args[3];
    pi.fuel_avail = args[4];
    pi.elec_frac = args[5];
    pi.shaft_rps = args[6];
    pi.submerged = args[7];
    pi.world_mat = world_mat;
    pi.has_mat = true;

    let should_step = eng.last_step != step || eng.seen_this_tick.contains(&comp);
    let mut visual_updates: Vec<NozzleVisual> = Vec::new();
    let mut audio_update: Option<EngineAudioSnap> = None;
    let mut force_updates: Vec<(usize, QueuedForce)> = Vec::new();

    if should_step {
        eng.last_step = step;
        eng.last_mach = mach;
        eng.seen_this_tick.clear();

        let mut throttle = 0.0f64;
        let mut ignition = false;
        let mut starter = false;
        let mut ab_throttle = 0.0f64;
        let mut fuel_core_avail = 0.0f64;
        let mut fuel_ab_avail = 0.0f64;
        let mut elec_frac = 0.0f64;
        let mut pto_gov_throttle = 0.0f64;
        let mut pto_shaft_rps = 0.0f64;
        let mut nozzle_area_cmd = 0.0f64;
        let mut has_nozzle_area = false;
        let mut reverser_cmd = 0.0f64;
        let mut tvc_pitch = 0.0f64;
        let mut tvc_yaw = 0.0f64;
        let mut tvc_vtol = 0.0f64;
        let mut submerged = 0.0f64;
        let mut has_comb_inputs = false;
        let mut has_pto_inputs = false;
        let mut comb_count = 0usize;
        let mut ab_count = 0usize;
        let mut comp_count_n = 0usize;
        let mut turb_count = 0usize;

        for p in eng.parts.values() {
            submerged = submerged.max(p.submerged);
            match p.spec.kind {
                PartKind::Compressor => {
                    comp_count_n += 1;
                    if p.in0 > 0.5 {
                        starter = true;
                    }
                    elec_frac = elec_frac.max(p.elec_frac);
                }
                PartKind::Combustor => {
                    comb_count += 1;
                    has_comb_inputs = true;
                    throttle = throttle.max(p.in0.clamp(0.0, 1.0));
                    if p.in1 > 0.5 {
                        ignition = true;
                    }
                    fuel_core_avail += p.fuel_avail.max(0.0);
                    elec_frac = elec_frac.max(p.elec_frac);
                }
                PartKind::Turbine => {
                    turb_count += 1;
                    elec_frac = elec_frac.max(p.elec_frac);
                }
                PartKind::Pto => {
                    has_pto_inputs = true;
                    pto_gov_throttle = pto_gov_throttle.max(p.in0.clamp(0.0, 1.0));
                    pto_shaft_rps = pto_shaft_rps.max(p.shaft_rps.abs());
                }
                PartKind::Afterburner => {
                    ab_count += 1;
                    ab_throttle = ab_throttle.max(p.in0.clamp(0.0, 1.0));
                    fuel_ab_avail += p.fuel_avail.max(0.0);
                }
                PartKind::NozzleVar => {
                    // Exhaust nozzle: in0 = Nozzle Area (0..1), in1 = Reverser (0/1).
                    nozzle_area_cmd = nozzle_area_cmd.max(p.in0.clamp(0.0, 1.0));
                    has_nozzle_area = true;
                    if eng.assembly.spec.has_reverser {
                        reverser_cmd = reverser_cmd.max(p.in1.clamp(0.0, 1.0));
                    }
                }
                PartKind::NozzleTvc => {
                    // Vectoring nozzle: in0 = Pitch (-1..1), in1 = Yaw (-1..1), in2 = Area (0..1), in3 = VTOL (0..1).
                    tvc_pitch = p.in0.clamp(-1.0, 1.0);
                    tvc_yaw = p.in1.clamp(-1.0, 1.0);
                    nozzle_area_cmd = nozzle_area_cmd.max(p.in2.clamp(0.0, 1.0));
                    has_nozzle_area = true;
                    tvc_vtol = tvc_vtol.max(p.in3.clamp(0.0, 1.0));
                }
                _ => {}
            }
        }
        if !has_comb_inputs {
            fuel_core_avail = 0.0;
        }
        if inf_elec {
            elec_frac = 1.0;
        }
        if inf_fuel {
            fuel_core_avail = fuel_core_avail.max(100.0);
            fuel_ab_avail = fuel_ab_avail.max(100.0);
        }
        if !has_pto_inputs {
            pto_gov_throttle = 1.0;
        }
        if !has_nozzle_area {
            nozzle_area_cmd = 0.58;
        }

        let inp = EngineInputs {
            dt: 1.0 / 60.0,
            mach,
            alt_m,
            aoa_rad,
            submerged,
            throttle,
            ignition,
            starter,
            ab_throttle,
            fuel_core_avail,
            fuel_ab_avail,
            elec_frac,
            pto_gov_throttle,
            pto_shaft_rps,
            nozzle_area_cmd,
            reverser_cmd,
            tvc_pitch,
            tvc_yaw,
            tvc_vtol,
        };
        let was_lit = eng.state.lit;
        let spec = &eng.assembly.spec;
        let out = eng.state.step(spec, &inp);
        if !was_lit && eng.state.lit {
            eng.light_event = eng.light_event.wrapping_add(1);
        }
        if eng.state.ab_frac < 0.01 {
            eng.ab_armed = true;
        } else if eng.ab_armed && eng.state.ab_frac >= 0.035 {
            eng.ab_light_event = eng.ab_light_event.wrapping_add(1);
            eng.ab_armed = false;
        }
        eng.last_out = out;

        #[cfg(feature = "logging")]
        {
            let sig = (eng.state.lit, starter);
            if eng.diag_count < 20
                && (sig != eng.diag_last_sig || now.saturating_sub(eng.diag_last_ms) >= 3000)
            {
                eng.diag_last_sig = sig;
                eng.diag_last_ms = now;
                eng.diag_count += 1;
                crate::logging::log_line(&format!(
                    "modjet step: valid={} lit={} n1={:.2} n2={:.2} thr={:.2} ign={} start={} ab={:.2} area={:.2} fuel={:.1}/{:.1} elec={:.2} inf={}/{} thrust={:.1}kN",
                    eng.assembly.spec.valid,
                    eng.state.lit,
                    eng.state.n1,
                    eng.state.n2,
                    throttle,
                    ignition as u8,
                    starter as u8,
                    ab_throttle,
                    nozzle_area_cmd,
                    fuel_core_avail,
                    fuel_ab_avail,
                    elec_frac,
                    inf_elec as u8,
                    inf_fuel as u8,
                    out.thrust_n / 1000.0,
                ));
            }
        }

        let core_share = if !inf_fuel && comb_count > 0 { out.fuel_core_burn_l / comb_count as f64 } else { 0.0 };
        let ab_share = if !inf_fuel && ab_count > 0 { out.fuel_ab_burn_l / ab_count as f64 } else { 0.0 };
        let start_share = if !inf_elec && comp_count_n > 0 { out.starter_elec_delta / comp_count_n as f64 } else { 0.0 };
        let gen_share = if turb_count > 0 { out.gen_elec_delta / turb_count as f64 } else { 0.0 };
        for p in eng.parts.values_mut() {
            p.pending_fuel_burn = match p.spec.kind {
                PartKind::Combustor => core_share,
                PartKind::Afterburner => ab_share,
                _ => 0.0,
            };
            p.pending_elec_delta = match p.spec.kind {
                PartKind::Compressor => start_share,
                PartKind::Turbine => gen_share,
                _ => 0.0,
            };
        }

        let n_nozzles = eng.assembly.nozzles.len().max(1);
        let per_nozzle_thrust = out.thrust_n / n_nozzles as f64;
        let mut intake_world = comp_pos;
        let mut forward_world = comp_fwd;
        if let Some((_, p)) = eng.parts.iter()
            .filter(|(_, p)| p.spec.kind == PartKind::Intake && p.has_mat)
            .min_by_key(|&(&id, _)| id)
        {
            intake_world = col(&p.world_mat, 3);
            forward_world = (-col(&p.world_mat, 1)).norm();
        }
        let mut exit_sum = V3::ZERO;
        let mut direction_sum = V3::ZERO;
        let mut exits = 0;
        let (sp, cp) = eng.state.tvc_pitch_rad.sin_cos();
        let (sy, cy) = eng.state.tvc_yaw_rad.sin_cos();
        let local_ex = v3(sy * cp, cy * cp, sp);

        for nz in &eng.assembly.nozzles {
            let Some(np) = eng.parts.get(&nz.comp_ptr).filter(|p| p.has_mat) else {
                continue;
            };
            let ax_x = col(&np.world_mat, 0).norm();
            let ax_y = col(&np.world_mat, 1).norm();
            let ax_z = col(&np.world_mat, 2).norm();
            let base_pos = col(&np.world_mat, 3);
            let exit_pos = if nz.tvc_style == Some(JetTvcStyle::F135) {
                let [x, y, z] = super::draw::f135_exit(nz.size, eng.state.tvc_pitch_rad, eng.state.tvc_yaw_rad);
                base_pos + ax_x * x + ax_y * y + ax_z * z
            } else {
                base_pos + ax_y * nz.exit_offset_y
            };
            let ex_dir = if nz.is_tvc {
                (ax_x * local_ex.x + ax_y * local_ex.y + ax_z * local_ex.z).norm()
            } else {
                ax_y
            };
            if exit_pos.len().is_finite() && ex_dir.len().is_finite() {
                exit_sum += exit_pos;
                direction_sum += ex_dir;
                exits += 1;
            }
            if let Some((rb, phys_obj)) = rb_obj {
                let force = -ex_dir * per_nozzle_thrust;
                if force.len().is_finite() && exit_pos.len().is_finite() {
                    force_updates.push((
                        nz.comp_ptr,
                        QueuedForce { rb, phys_obj, force, world_at: exit_pos, seen_ms: now },
                    ));
                }
            }
            visual_updates.push(NozzleVisual {
                comp: nz.comp_ptr,
                vehicle_key: body as u64,
                rb: rb_obj.map_or(0, |x| x.0),
                world_pos: exit_pos,
                exhaust_dir: ex_dir,
                radius_m: nz.size.nozzle_radius_m(),
                n1: eng.state.n1 as f32,
                n2: eng.state.n2 as f32,
                thrust_n: per_nozzle_thrust as f32,
                dry_frac: out.dry_frac as f32,
                ab_frac: out.ab_frac as f32,
                egt_c: eng.state.egt_c as f32,
                surge_flash: eng.state.surge_flash as f32,
                reverser: eng.state.reverser as f32,
                nozzle_open: eng.state.nozzle_open as f32,
                plume_style: spec.plume_style,
                plume_scale: spec.plume_scale,
                mach: mach as f32,
                seen_ms: now,
            });
        }

        let audio_key = audio_key_for(body, ekey);
        let bpr = spec.effective_bpr();
        let size = spec.core_size.thrust_scale();
        let airflow_ref = 42.0 * size * (1.0 + 0.45 * bpr);
        let power_ref = 1800.0 * size * (spec.design_opr() / 8.0).powf(0.35);
        let speed_ref = (spec.pto_gov_rps * spec.pto_gear_ratio).max(0.01);
        let speed = if has_pto_inputs { pto_shaft_rps } else { out.pto_rps };
        audio_update = Some(EngineAudioSnap {
            engine_key: audio_key,
            rb: rb_obj.map_or(0, |x| x.0),
            intake_pos: intake_world,
            exhaust_pos: if exits > 0 { exit_sum * (1.0 / exits as f64) } else { comp_pos },
            exhaust_dir: if direction_sum.len() > 1e-4 { direction_sum.norm() } else { -forward_world },
            forward_dir: forward_world,
            size_scale: spec.core_size.audio_scale(),
            bpr: bpr as f32,
            intake_size: spec.intake_size,
            fan_size: spec.fan_size,
            intake_type: spec.intake_type,
            has_fan: spec.has_fan,
            has_pto: spec.has_pto,
            has_ab: spec.has_ab,
            has_reverser: spec.has_reverser,
            is_tvc: spec.is_tvc,
            hp_comp_stages: spec.hp_comp_stages,
            lp_comp_stages: spec.lp_comp_stages,
            hp_high_pr: spec.hp_high_pr,
            lp_high_pr: spec.lp_high_pr,
            hp_turb_stages: spec.hp_turb_stages,
            lp_turb_stages: spec.lp_turb_stages,
            duct_loss: spec.duct_loss as f32,
            ab_boost: spec.ab_boost as f32,
            nozzle_count: spec.nozzle_count,
            nozzle_mode: spec.nozzle_mode,
            lit: eng.state.lit,
            starter_active: out.flags & FLAG_STARTING != 0,
            fuel_valve: eng.state.fuel_valve as f32,
            ab_prime: eng.state.ab_prime as f32,
            egt_c: eng.state.egt_c as f32,
            nozzle_open: eng.state.nozzle_open as f32,
            mach: mach as f32,
            distortion: intake_recovery(spec.intake_type, mach, aoa_rad).1 as f32,
            surge_state: eng.state.surge_state as f32,
            airflow_norm: (out.airflow_kg_s / airflow_ref).clamp(0.0, 1.5) as f32,
            pto_power: (out.pto_kw / power_ref).clamp(0.0, 1.0) as f32,
            pto_speed: (speed / speed_ref).clamp(0.0, 1.5) as f32,
            light_event: eng.light_event,
            ab_light_event: eng.ab_light_event,
            n1: eng.state.n1 as f32,
            n2: eng.state.n2 as f32,
            thrust_frac: out.dry_frac.clamp(0.0, 1.2) as f32,
            ab_frac: out.ab_frac as f32,
            reverser: eng.state.reverser as f32,
            surge_event: eng.state.surge_event,
            running: eng.state.n2 > 0.05 || eng.state.n1 > 0.05,
            igniter: ignition && elec_frac > 0.1 && (!eng.state.lit || eng.state.n2 < 0.45),
            seen_ms: now,
        });
    }

    eng.seen_this_tick.insert(comp);

    let (fuel_burn, elec_delta) = eng
        .parts
        .get_mut(&comp)
        .map(|p| {
            let f = std::mem::take(&mut p.pending_fuel_burn);
            let e = std::mem::take(&mut p.pending_elec_delta);
            (f, e)
        })
        .unwrap_or((0.0, 0.0));
    let out = eng.last_out;
    let anim = part_anim(part_spec, &eng.assembly.spec, &eng.state, eng.last_mach);
    let n1 = eng.state.n1;
    let n2 = eng.state.n2;
    // The combustor uses the first animation return for its numeric shaft output.
    let a0 = if part_spec.kind == PartKind::Combustor {
        n2 * eng.assembly.spec.core_size.max_core_rps()
    } else {
        anim[0]
    };
    let egt = eng.state.egt_c;
    let n_nozzles = eng.assembly.nozzles.len().max(1) as f64;
    let thrust_kn = if part_spec.kind.is_nozzle() {
        (out.thrust_n / n_nozzles) / 1000.0
    } else {
        out.thrust_n / 1000.0
    };
    let (pto_mass, pto_rps) = if part_spec.kind == PartKind::Pto {
        (out.pto_mass, out.pto_rps)
    } else {
        (0.0, 0.0)
    };

    let telem = [
        n1,
        n2,
        egt,
        out.opr,
        thrust_kn,
        out.fuel_lps,
        out.airflow_kg_s,
        out.surge_margin,
        out.flags as f64,
    ];

    for (nc, qf) in force_updates {
        rt.queued_forces.insert(nc, qf);
    }
    rt.render_anims.insert(comp, RenderAnim { vals: anim, seen_ms: now });
    rt.telem_cache.insert(comp, (telem, now));
    drop(rt);

    if !dead_body_keys.is_empty() || !dead_audio_keys.is_empty() {
        snap::remove_local(&dead_body_keys, &dead_audio_keys);
    }
    for v in visual_updates {
        upsert_local_visual(v);
    }
    if let Some(a) = audio_update {
        upsert_local_audio(a);
    }

    [
        fuel_burn,
        elec_delta,
        pto_mass,
        pto_rps,
        out.heater_temp_c,
        a0,
        anim[1],
        anim[2],
    ]
}

/// Telemetry query for `aero.jet_telem()` (0 args -> 9 returns, well inside Lua's minimum stack).
pub fn lua_jet_telem(comp: usize) -> [f64; 9] {
    let rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
    rt.telem_cache.get(&comp).map_or([0.0; 9], |t| t.0)
}

/// Fast render-rate lookup for `aero.jet_render()`.
pub fn lua_jet_render(comp: usize) -> [f64; 4] {
    let rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
    rt.render_anims.get(&comp).map_or([0.0; 4], |a| a.vals)
}

/// Live animation channels for `comp` if it was stepped in flight recently (`None` in workbench editor).
pub fn part_anim_live(comp: usize) -> Option<[f64; 4]> {
    let now = snap::now_ms();
    let rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
    rt.render_anims
        .get(&comp)
        .filter(|a| now.saturating_sub(a.seen_ms) <= 500)
        .map(|a| a.vals)
}

/// Apply all queued modular jet thrust forces for rigid bodies in `rbs`.
/// Returns `(force_sum, calls, weighted_pos_sum, weight_sum)` matching `fill_jets`.
pub unsafe fn take_forces(
    rbs: &HashSet<usize>,
    apply: unsafe extern "system" fn(usize, *const f64, *const f64),
) -> (V3, u32, V3, f64) {
    let now = snap::now_ms();
    let drained: Vec<QueuedForce> = {
        let mut rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
        let mut out = Vec::new();
        rt.queued_forces.retain(|_, q| {
            if now.saturating_sub(q.seen_ms) > 500 {
                return false;
            }
            if rbs.contains(&q.rb) {
                out.push(*q);
                false
            } else {
                true
            }
        });
        out
    };
    apply_list(&drained, 0, apply)
}

/// Apply any remaining queued modular jet forces (for sleeping vehicles or vehicles
/// with the Aero flight model disabled) and wake sleeping rigid bodies when thrusting.
pub unsafe fn flush_remaining_forces(
    physics_scene: usize,
    apply: unsafe extern "system" fn(usize, *const f64, *const f64),
) {
    let now = snap::now_ms();
    let drained: Vec<QueuedForce> = {
        let mut rt = RUNTIME.lock().unwrap_or_else(|p| p.into_inner());
        let mut out = Vec::new();
        rt.queued_forces.retain(|_, q| {
            if now.saturating_sub(q.seen_ms) <= 500 {
                out.push(*q);
            }
            false
        });
        out
    };
    let _ = apply_list(&drained, physics_scene, apply);
}

pub(super) unsafe fn wake_if_sleeping(physics_scene: usize, obj: usize, rb: usize) {
    if physics_scene == 0 || obj == 0 || !ptr_ok(rb, OFF_RB_ACTIVATION + 4)
        || !matches!(read_u32_at(rb + OFF_RB_ACTIVATION), 2 | 3)
    {
        return;
    }
    if let Some(rva) = stormworks_core::addrs::get().queue_activate {
        let base = MODULE_BASE.load(Ordering::Relaxed);
        let activate: unsafe extern "system" fn(usize, usize) -> usize = std::mem::transmute(base + rva);
        activate(physics_scene, obj);
    }
}

unsafe fn apply_list(
    list: &[QueuedForce],
    physics_scene: usize,
    apply: unsafe extern "system" fn(usize, *const f64, *const f64),
) -> (V3, u32, V3, f64) {
    let mut sum = (V3::ZERO, 0u32, V3::ZERO, 0.0f64);

    for q in list {
        let mag = q.force.len();
        if !mag.is_finite() || mag < 1.0 || !ptr_ok(q.rb, OFF_RB_COM + 24) {
            continue;
        }
        if mag > 50.0 {
            wake_if_sleeping(physics_scene, q.phys_obj, q.rb);
        }
        let com = v3(
            f64::from_bits(read_usize_at(q.rb + OFF_RB_COM) as u64),
            f64::from_bits(read_usize_at(q.rb + OFF_RB_COM + 8) as u64),
            f64::from_bits(read_usize_at(q.rb + OFF_RB_COM + 16) as u64),
        );
        let rel = q.world_at - com;
        if !rel.len().is_finite() {
            continue;
        }
        let f = [q.force.x, q.force.y, q.force.z, 0.0];
        let r = [rel.x, rel.y, rel.z, 0.0];
        apply(q.rb, f.as_ptr(), r.as_ptr());
        touch(q.rb, 1);
        note_flex_force(q.rb, [f[0], f[1], f[2]], [r[0], r[1], r[2]], 0.0, 0.0);
        sum = (sum.0 + q.force, sum.1 + 1, sum.2 + q.world_at * mag, sum.3 + mag);
    }
    sum
}
