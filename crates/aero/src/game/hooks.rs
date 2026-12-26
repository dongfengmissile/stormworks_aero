//! MinHook detours, each gated on its recorded prologue (skip + log on mismatch).

use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;

use crate::game::editor::ptr_ok;
use crate::hook::get_orig;
use crate::math::v3;
use crate::logging::log_line;
use crate::memory::read_usize_at;
use crate::offsets::*;
use crate::state::MODULE_BASE;
use crate::rotor::audio;
#[cfg(feature = "standalone")]
use windows_sys::Win32::System::Memory::{VirtualProtect, PAGE_READWRITE};
#[cfg(not(feature = "standalone"))]
use stormworks_core::host::win32_min::{VirtualProtect, PAGE_READWRITE};

type EditorUpdate = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_EDITOR_UPDATE: stormworks_core::hook::Original<EditorUpdate> = stormworks_core::hook::Original::new();

unsafe extern "system" fn editor_update_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    audio::reset();
    crate::modjet::audio::reset();
    if let Some(original) = get_orig(&ORIGINAL_EDITOR_UPDATE) {
        original(a1, a2, a3, a4, a5, a6);
    }
    // A panic cannot unwind out of an extern "system" fn: contain it here.
    let _ = std::panic::catch_unwind(|| crate::game::editor::on_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::gui::toolbar::panel_rows_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::rotor::coaxport::editor_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::flex::editor_tick(a1));
    let _ = std::panic::catch_unwind(|| stormworks_core::toolbar::on_tick(a1));
}

type PostStepSync = unsafe extern "system" fn(usize);
static ORIGINAL_POST_STEP_SYNC: stormworks_core::hook::Original<PostStepSync> = stormworks_core::hook::Original::new();

unsafe extern "system" fn post_step_sync_detour(physics_scene: usize) {
    if let Some(original) = get_orig(&ORIGINAL_POST_STEP_SYNC) {
        original(physics_scene);
    }
    let _ = std::panic::catch_unwind(|| crate::game::flight::on_post_step_sync(physics_scene));
    let _ = std::panic::catch_unwind(|| crate::pilot::gload::on_tick(physics_scene));
    let _ = std::panic::catch_unwind(crate::game::flight::poll_host_link);
    let _ = std::panic::catch_unwind(crate::modjet::net::tick);
    let _ = std::panic::catch_unwind(crate::modjet::audio::tick);
}

type SetDamping = unsafe extern "system" fn(usize, usize, f32, f32);
static ORIGINAL_SET_DAMPING: stormworks_core::hook::Original<SetDamping> = stormworks_core::hook::Original::new();

/// Bullet velocity damping is the game's other air loss: none while our forces fly.
unsafe extern "system" fn set_damping_detour(scene: usize, obj: usize, linear: f32, angular: f32) {
    let Some(original) = get_orig(&ORIGINAL_SET_DAMPING) else {
        return;
    };
    if crate::game::flight::flies_obj(obj) {
        crate::game::flight::touch(obj, 2);
        original(scene, obj, 0.0, 0.0);
    } else {
        original(scene, obj, linear, angular);
    }
}

type AirNodeForces = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_AIR_NODE: stormworks_core::hook::Original<AirNodeForces> = stormworks_core::hook::Original::new();

/// The game's hull-face air forces, skipped for the bodies of vehicles the plugin flies (worker threads).
unsafe extern "system" fn air_node_detour(ctx: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    let body = (ctx as *const usize).read().wrapping_sub(OFF_BODY_AIR_RECORDS);
    let obj = ((body + OFF_BODY_PHYS_OBJ) as *const usize).read();
    if obj != 0 && crate::game::flight::flies_obj(obj) {
        crate::game::flight::touch(obj, 4);
        return;
    }
    if let Some(original) = get_orig(&ORIGINAL_AIR_NODE) {
        original(ctx, a2, a3, a4, a5, a6);
    }
}

#[cfg(feature = "standalone")]
use crate::hook::install_rva;

/// Per-body switch for the game's hull air forces; without it the air constants are zeroed for all.
unsafe fn install_air_node_hook() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    #[cfg(feature = "standalone")]
    match install_rva("fluid_air_node_forces", base, stormworks_core::addrs::get().air_node_forces, air_node_detour as *mut c_void, &ORIGINAL_AIR_NODE) {
        Ok(at) => {
            crate::game::flight::AIR_PER_BODY.store(true, Ordering::Relaxed);
            log_line(&format!("hull air forces switched per vehicle at {at:#x}"));
        }
        Err(e) => log_line(&format!("{e}: vehicle settings cannot keep the game's hull air forces")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = stormworks_core::addrs::get().air_node_forces {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, air_node_detour, ORIGINAL_AIR_NODE) {
                crate::game::flight::AIR_PER_BODY.store(true, Ordering::Relaxed);
                log_line(&format!("hull air forces switched per vehicle at {at:#x}"));
                return;
            }
        }
        log_line("fluid_air_node_forces hook failed: vehicle settings cannot keep the game's hull air forces");
    }
}

type VehicleRepairEvent = unsafe extern "system" fn(usize, usize, usize, usize, u32, u32, usize, usize, i32);
static ORIGINAL_VEHICLE_REPAIR_EVENT: stormworks_core::hook::Original<VehicleRepairEvent> = stormworks_core::hook::Original::new();

unsafe extern "system" fn vehicle_repair_event_detour(
    a1: usize, a2: usize, a3: usize, a4: usize, vehicle_id: u32, body_idx: u32,
    voxel_pos: usize, world_pos: usize, amount: i32,
) {
    let Some(original) = get_orig(&ORIGINAL_VEHICLE_REPAIR_EVENT) else { return };
    original(a1, a2, a3, a4, vehicle_id, body_idx, voxel_pos, world_pos, amount);
    if !crate::modjet::bridge::any_engine_damaged() {
        return;
    }
    let _ = std::panic::catch_unwind(|| {
        if world_pos == 0 || !ptr_ok(world_pos, 24) {
            return;
        }
        let wp = (world_pos as *const [f64; 3]).read_unaligned();
        if wp.iter().all(|v| v.is_finite()) {
            let voxel = ptr_ok(voxel_pos, 12).then(|| (voxel_pos as *const [i32; 3]).read_unaligned());
            crate::modjet::bridge::on_vehicle_repair(vehicle_id, body_idx, voxel, v3(wp[0], wp[1], wp[2]), amount);
        }
    });
}

type BodyFireExtinguish = unsafe extern "system" fn(usize, usize, u32) -> usize;
static ORIGINAL_BODY_FIRE_EXTINGUISH: stormworks_core::hook::Original<BodyFireExtinguish> = stormworks_core::hook::Original::new();

unsafe extern "system" fn body_fire_extinguish_detour(fire_state: usize, coords: usize, a3: u32) -> usize {
    let Some(original) = get_orig(&ORIGINAL_BODY_FIRE_EXTINGUISH) else { return 0 };
    let r = original(fire_state, coords, a3);
    if !crate::modjet::bridge::any_engine_on_fire() {
        return r;
    }
    let _ = std::panic::catch_unwind(|| {
        if fire_state > OFF_BODY_FIRE_STATE && coords != 0 && ptr_ok(coords, 12) {
            let body = fire_state - OFF_BODY_FIRE_STATE;
            let voxel = (coords as *const [i32; 3]).read_unaligned();
            crate::modjet::bridge::on_body_extinguish(body, voxel);
        }
    });
    r
}

unsafe fn install_modjet_damage_hooks(base: usize) {
    let a = stormworks_core::addrs::get();
    macro_rules! install {
        ($field:ident, $detour:ident, $original:ident) => {{
            let name = stringify!($field);
            #[cfg(feature = "standalone")]
            let result = install_rva(name, base, a.$field, $detour as *mut c_void, &$original);
            #[cfg(not(feature = "standalone"))]
            let result = match a.$field.map(|rva| base + rva) {
                Some(at) if crate::hook::verify(at, &[]) && swml::hook_address!(at, $detour, $original) => Ok(at),
                Some(at) => Err(format!("{name} hook failed at {at:#x}")),
                None => Err(format!("{name}: address not resolved")),
            };
            match result {
                Ok(at) => log_line(&format!("{name} hook installed ({at:#x})")),
                Err(e) => log_line(&format!("{e}; modular jets will not receive {name}")),
            }
        }};
    }
    install!(vehicle_repair_event, vehicle_repair_event_detour, ORIGINAL_VEHICLE_REPAIR_EVENT);
    install!(body_fire_extinguish, body_fire_extinguish_detour, ORIGINAL_BODY_FIRE_EXTINGUISH);
}

type SimRender = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_SIM_RENDER: stormworks_core::hook::Original<SimRender> = stormworks_core::hook::Original::new();

/// Records the simulation state (owner of the main camera) for the force arrows.
unsafe extern "system" fn sim_render_detour(g: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) -> usize {
    crate::game::flight::note_sim_state(g);
    crate::game::drawcap::begin(g);
    crate::paint::main_view(true);
    stormworks_core::ui_pass::note_sim_begin(g);
    let r = match get_orig(&ORIGINAL_SIM_RENDER) {
        Some(original) => original(g, a2, a3, a4, a5, a6),
        None => 0,
    };
    stormworks_core::ui_pass::note_sim_end();
    crate::paint::main_view(false);
    crate::game::drawcap::end();
    crate::game::flight::note_sim_frame();
    let _ = std::panic::catch_unwind(crate::game::flight::poll_host_link);
    r
}

/// Main-camera hook for the in-flight force arrows, plus the independent render/editor/visual hooks
/// (watch camera, cursor, jet smoke, paint, rotor blur, coaxport, fx), each failing on its own.
pub(crate) unsafe fn install_camera_hook() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    match install_rva("sim render slot 7", base, a.sim_render_slot7, sim_render_detour as *mut c_void, &ORIGINAL_SIM_RENDER) {
        Ok(at) => log_line(&format!("camera hook installed ({at:#x})")),
        Err(e) => log_line(&format!("{e}; in-flight force arrows disabled")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = a.sim_render_slot7 {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, sim_render_detour, ORIGINAL_SIM_RENDER) {
                log_line(&format!("camera hook installed ({at:#x})"));
            } else {
                log_line(&format!("sim render slot 7 hook failed at {at:#x}; in-flight force arrows disabled"));
            }
        } else {
            log_line("sim render slot 7: address not resolved; in-flight force arrows disabled");
        }
    }
    if let Some(rva_interp) = a.matrix_interp {
        let interp = base + rva_interp;
        // Detour it to capture the exact per-body draw matrices; our own calls go to the trampoline.
        if let Err(e) = crate::game::drawcap::install(base, rva_interp) {
            log_line(&format!("{e}; arrows use our interpolation"));
            let _ = crate::game::flight::MATRIX_INTERP.set(std::mem::transmute::<usize, crate::game::flight::MatrixInterp>(interp));
        }
    } else {
        log_line("matrix_interp_prev_cur not resolved; arrows use a linear blend");
    }
    crate::game::watch::install_watch_hooks(base);
    crate::game::watch::install_lod_hook(base);
    crate::game::watch::install_cursor_hook(base);
    install_jet_smoke_hook();
    install_paint_hook();
    if !crate::plugin::paint_disabled() {
        crate::paint::install_tint_hooks(base);
    }
    crate::rotor::blur::install_blur_hooks(base);
    crate::rotor::coaxport::install(base);
    crate::rotor::paintpick::install(base);
    crate::rotor::propport::hooks::install(base);
    crate::modjet::inventory::install(base);
    crate::modjet::draw::install(base);
    if let Err(e) = crate::fx::draw::install(base) {
        log_line(&e);
    }
    Ok(())
}

/// Display setting: jet engines make their exhaust smoke (the game's default).
pub(crate) static JET_SMOKE: AtomicBool = AtomicBool::new(true);
type JetTick = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_JET_TICK: OnceLock<JetTick> = OnceLock::new();
/// The part's own "Spawn Particles" option: gates only the tick's smoke, strip and splash emitters.
const OFF_JET_SPAWN_PARTICLES: usize = 0x4b8;

/// `jet_engine_tick` (every jet part, sim thread; all register arguments are integers): with the
/// smoke off, the part's particle option reads 0 for this call only. It is saved with the vehicle,
/// so it is put back.
/// A combustor whose chain turns a shaft reads its throttle times the air factor (`flight::turboshaft_air`),
/// put back after the call too.
unsafe extern "system" fn jet_tick_detour(comp: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize, a10: usize, a11: usize, a12: usize, a13: usize, a14: usize, a15: usize, a16: usize, a17: usize, a18: usize, a19: usize, a20: usize, a21: usize, a22: usize, a23: usize, a24: usize, a25: usize) -> usize {
    let Some(&orig) = ORIGINAL_JET_TICK.get() else { return 0 };
    let flag = (comp + OFF_JET_SPAWN_PARTICLES) as *mut u8;
    let old_flag = (!JET_SMOKE.load(Ordering::Relaxed) && crate::memory::readable(flag as usize, 1)).then(|| flag.replace(0));
    let thr = (comp + OFF_JET_THROTTLE) as *mut f32;
    let old_thr = crate::game::flight::turboshaft_air(comp, a5).filter(|_| crate::memory::readable(thr as usize, 4)).map(|k| {
        let t = thr.read_unaligned();
        thr.write_unaligned((t as f64 * k) as f32);
        t
    });
    let r = orig(comp, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25);
    if let Some(t) = old_thr {
        thr.write_unaligned(t);
    }
    if let Some(f) = old_flag {
        flag.write(f);
    }
    r
}

/// Jet smoke switch; failure only leaves the smoke on. The class's vtable slot is swapped instead of
/// detouring the function: the infrared plugin detours it, and refuses to load on a changed prologue.
unsafe fn install_jet_smoke_hook() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    let (Some(rva_slot), Some(rva_tick)) = (a.jet_tick_slot, a.jet_tick) else {
        log_line("jet engine vtable slot not resolved; jet exhaust smoke stays on");
        return;
    };
    let slot = (base + rva_slot) as *mut usize;
    if !crate::memory::readable(slot as usize, 8) || *slot != base + rva_tick {
        log_line(&format!("jet engine vtable slot at {slot:p} is not jet_engine_tick; jet exhaust smoke stays on"));
        return;
    }
    let _ = ORIGINAL_JET_TICK.set(std::mem::transmute::<usize, JetTick>(base + rva_tick));
    let mut old = 0u32;
    if VirtualProtect(slot as *const c_void, 8, PAGE_READWRITE, &mut old) == 0 {
        log_line("jet engine vtable could not be made writable; jet exhaust smoke stays on");
        return;
    }
    slot.write(jet_tick_detour as *const () as usize);
    VirtualProtect(slot as *const c_void, 8, old, &mut old);
    log_line("jet tick hook installed (smoke switch, turboshaft air)");
}

/// Unload: the jet engine vtable slot back to the game's tick (if it is still ours).
#[cfg(feature = "standalone")]
pub(crate) unsafe fn restore_jet_slot() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    let (Some(rva_slot), Some(rva_tick)) = (a.jet_tick_slot, a.jet_tick) else {
        return;
    };
    let slot = (base + rva_slot) as *mut usize;
    if ORIGINAL_JET_TICK.get().is_none() || *slot != jet_tick_detour as *const () as usize {
        return;
    }
    let mut old = 0u32;
    if VirtualProtect(slot as *const c_void, 8, PAGE_READWRITE, &mut old) != 0 {
        slot.write(base + rva_tick);
        VirtualProtect(slot as *const c_void, 8, old, &mut old);
    }
}

/// Stalled-voxel paint in the game render; failure only loses the red blocks.
unsafe fn install_paint_hook() {
    if crate::plugin::paint_disabled() {
        log_line("stall paint disabled by request (aero_disable_paint)");
        return;
    }
    let _ = crate::paint::FLIGHT_SHOWN.set(|| crate::game::flight::DEBUG_WANTED.load(Ordering::Relaxed) && crate::game::flight::setting(crate::game::flight::S_FLY).load(Ordering::Relaxed));
    crate::paint::install();
    crate::flex::install();
}

#[cfg(feature = "standalone")]
type QueueForce = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize) -> usize;
#[cfg(feature = "standalone")]
static ORIGINAL_THRESHOLD: stormworks_core::hook::Original<QueueForce> = stormworks_core::hook::Original::new();
#[cfg(feature = "standalone")]
static ORIGINAL_CLAMPED: stormworks_core::hook::Original<QueueForce> = stormworks_core::hook::Original::new();
/// Caller of the current queue-force call, stored by the naked shims (update thread only, so one slot is enough).
#[cfg(feature = "standalone")]
static RET_THRESHOLD: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
#[cfg(feature = "standalone")]
static RET_CLAMPED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

// At entry [rsp] is the return address; rax is volatile and carries no argument.
#[cfg(feature = "standalone")]
#[unsafe(naked)]
unsafe extern "system" fn threshold_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym RET_THRESHOLD, detour = sym threshold_detour);
}
#[cfg(feature = "standalone")]
#[unsafe(naked)]
unsafe extern "system" fn clamped_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym RET_CLAMPED, detour = sym clamped_detour);
}

#[cfg(not(feature = "standalone"))]
extern "C" {
    fn aero_shim_install_threshold(
        live: usize,
        cb: unsafe extern "C" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize,
    ) -> bool;
    fn aero_shim_call_threshold(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize;
    fn aero_shim_install_clamped(
        live: usize,
        cb: unsafe extern "C" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize,
    ) -> bool;
    fn aero_shim_call_clamped(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize;
}

/// Forces queued from a known thrust call site (jets, rockets, propellers/rotors, RCS, water jets) are thrust (world frame) on `phys_obj`'s rigid body;
/// from a wheel call site (`wheels`) only a wing-flex local load.
#[allow(clippy::too_many_arguments)]
unsafe fn note_thrust(ret: usize, returns: &[(usize, u8)], wheels: &[usize], phys_obj: usize, force: usize, rel: usize, max: usize, scale: usize) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if force == 0 || !crate::game::flight::flies_obj(phys_obj) {
        return;
    }
    let source = returns.iter().find(|(r, _)| base + r == ret).map(|&(_, s)| s);
    if (source.is_none() && !wheels.iter().any(|r| base + r == ret)) || !crate::game::editor::ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return;
    }
    let f = (force as *const [f32; 3]).read_unaligned();
    let rb = crate::memory::read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    // Point of action, from the centre of mass (world axes); unverified for the clamped wrapper, so only if sane.
    let rel = (rel != 0 && crate::memory::readable(rel, 12))
        .then(|| (rel as *const [f32; 3]).read_unaligned().map(|x| x as f64))
        .filter(|r| r.iter().all(|x| x.is_finite() && x.abs() < 200.0));
    let (f, max, scale) = (f.map(|x| x as f64), f32::from_bits(max as u32), f32::from_bits(scale as u32));
    match source {
        Some(source) => crate::game::flight::note_engine_force(rb, f, source, rel, max, scale),
        None => crate::game::flight::note_flex_force(rb, f, rel.unwrap_or([0.0; 3]), max, scale),
    }
}

#[allow(clippy::too_many_arguments)]
unsafe fn threshold_inner(ret: usize, a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, call: impl FnOnce(usize, usize, usize, usize, usize, usize, usize) -> usize) -> usize {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let a = stormworks_core::addrs::get();
    let off_force_acc = a.off_prop_force_acc.unwrap_or(OFF_PROP_FORCE_ACC);
    // A propeller the plugin flies: its blade-element forces replace the game's thrust.
    if a.prop_thrust_return.is_some_and(|r| ret == base + r) && crate::game::flight::prop_modeled(a4.wrapping_sub(off_force_acc)) {
        crate::game::flight::touch(a2, 16);
        return 0;
    }
    // A jet nozzle's thrust follows its spool: queue a reshaped copy of the force instead.
    let mut shaped: [f32; 3];
    let mut force = a3;
    if a3 != 0 && a.jet_nozzle_return.is_some_and(|r| ret == base + r) && crate::game::flight::flies_obj(a2) {
        let f = (a3 as *const [f32; 3]).read_unaligned();
        if let Some(g) = crate::game::flight::jet_sample(a4.wrapping_sub(JET_THIS_FROM_ARG4), a2, f, a5 as *const f32) {
            crate::game::flight::touch(a2, 64);
            shaped = g;
            force = shaped.as_ptr() as usize;
        }
    }
    // A large intake's fan loses thrust with speed.
    if a3 != 0 && a.jet_fan_return.is_some_and(|r| ret == base + r) && crate::game::flight::flies_obj(a2) {
        let k = crate::game::flight::fan_scale(a2);
        shaped = (a3 as *const [f32; 3]).read_unaligned().map(|x| (x as f64 * k) as f32);
        force = shaped.as_ptr() as usize;
    }
    note_thrust(ret, &a.threshold_thrust_returns, &a.wheel_threshold_returns, a2, force, a5, a6, a7);
    call(a1, a2, force, a4, a5, a6, a7)
}

#[allow(clippy::too_many_arguments)]
unsafe fn clamped_inner(ret: usize, a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, call: impl FnOnce(usize, usize, usize, usize, usize, usize, usize) -> usize) -> usize {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let a = stormworks_core::addrs::get();
    // The game's fin / wing air force: ours replace it (callers ignore the return value).
    if a.game_air_force_returns.iter().any(|r| base + r == ret) && crate::game::flight::flies_obj(a2) {
        crate::game::flight::touch(a2, 8);
        return 0;
    }
    // Coaxial rotors' anti-torque couple: the plugin's two counter-rotating discs replace it.
    if a.prop_couple_returns.iter().any(|r| base + r == ret) && crate::game::flight::any_prop_modeled() && crate::game::flight::props_obj(a2) {
        crate::game::flight::touch(a2, 32);
        return 0;
    }
    // The clamped wrapper takes the point at a4 (a5 is a flag byte).
    note_thrust(ret, &a.clamped_thrust_returns, &a.wheel_clamped_returns, a2, a3, a4, a6, a7);
    call(a1, a2, a3, a4, a5, a6, a7)
}

#[cfg(feature = "standalone")]
unsafe extern "system" fn threshold_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    threshold_inner(RET_THRESHOLD.load(Ordering::Relaxed), a1, a2, a3, a4, a5, a6, a7, |a1, a2, f, a4, a5, a6, a7| {
        ORIGINAL_THRESHOLD.get().map_or(0, |o| o(a1, a2, f, a4, a5, a6, a7))
    })
}

#[cfg(feature = "standalone")]
unsafe extern "system" fn clamped_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    clamped_inner(RET_CLAMPED.load(Ordering::Relaxed), a1, a2, a3, a4, a5, a6, a7, |a1, a2, a3, a4, a5, a6, a7| {
        ORIGINAL_CLAMPED.get().map_or(0, |o| o(a1, a2, a3, a4, a5, a6, a7))
    })
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn threshold_swml(ret: usize, a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    threshold_inner(ret, a1, a2, a3, a4, a5, a6, a7, |a1, a2, f, a4, a5, a6, a7| {
        aero_shim_call_threshold(a1, a2, f, a4, a5, a6, a7)
    })
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn clamped_swml(ret: usize, a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    clamped_inner(ret, a1, a2, a3, a4, a5, a6, a7, |a1, a2, a3, a4, a5, a6, a7| {
        aero_shim_call_clamped(a1, a2, a3, a4, a5, a6, a7)
    })
}

type Create3d = unsafe extern "system" fn(usize, usize, usize, usize, usize, f32, f32, f32, f32, u8, u8) -> usize;
type Update3d = unsafe extern "system" fn(usize, usize, f32, f32);
static ORIGINAL_CREATE_3D: crate::hook::Original<Create3d> = crate::hook::Original::new();
static ORIGINAL_UPDATE_3D: crate::hook::Original<Update3d> = crate::hook::Original::new();

unsafe extern "system" fn detour_sfx_emitter_3d_create(
    scene: usize, out: usize, desc: usize, name: usize, pos: usize, inner: f32, outer: f32, volume: f32, pitch: f32, flag: u8, bypass: u8,
) -> usize {
    let Some(orig) = get_orig(&ORIGINAL_CREATE_3D) else { return 0 };
    orig(scene, out, desc, name, pos, inner, outer, audio::emitter_volume(pos, volume), pitch, flag, bypass)
}

unsafe extern "system" fn detour_sfx_emitter_3d_update(emitter: usize, pos: usize, volume: f32, pitch: f32) {
    if let Some(orig) = get_orig(&ORIGINAL_UPDATE_3D) {
        orig(emitter, pos, audio::emitter_volume(pos, volume), pitch);
    }
}

unsafe fn install_rotor_audio(base: usize) -> Result<(), String> {
    let a = stormworks_core::addrs::get();
    let api = audio::Api::resolve(base).ok_or("missing mm_audio function")?;
    #[cfg(feature = "standalone")]
    crate::hook::install_group(base, &[
        ("sfx_emitter_3d_create", a.sfx_emitter_3d_create, detour_sfx_emitter_3d_create as *mut c_void, ORIGINAL_CREATE_3D.slot()),
        ("sfx_emitter_3d_update", a.sfx_emitter_3d_update, detour_sfx_emitter_3d_update as *mut c_void, ORIGINAL_UPDATE_3D.slot()),
    ])?;
    #[cfg(not(feature = "standalone"))]
    {
        let (Some(r_c), Some(r_u)) = (a.sfx_emitter_3d_create, a.sfx_emitter_3d_update) else {
            return Err("sfx_emitter_3d addresses not resolved".into());
        };
        let (ac, au) = (base + r_c, base + r_u);
        if !(crate::hook::verify(ac, &[]) && crate::hook::verify(au, &[])) {
            return Err("sfx_emitter_3d invalid address".into());
        }
        if !swml::hook_address!(ac, detour_sfx_emitter_3d_create, ORIGINAL_CREATE_3D) {
            return Err("sfx_emitter_3d_create hook failed".into());
        }
        if !swml::hook_address!(au, detour_sfx_emitter_3d_update, ORIGINAL_UPDATE_3D) {
            let _ = swml::hooks::unhook(ac);
            return Err("sfx_emitter_3d_update hook failed".into());
        }
    }
    audio::install(api);
    Ok(())
}

type PropTick = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_PROP_TICK: stormworks_core::hook::Original<PropTick> = stormworks_core::hook::Original::new();

/// `force_emitter_tick_propeller_rotor`: note the speed it starts from, then let our blades'
/// torque set the speed it leaves (`flight::prop_after_tick`).
unsafe extern "system" fn prop_tick_detour(comp: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, a8: usize) -> usize {
    let Some(original) = get_orig(&ORIGINAL_PROP_TICK) else {
        return 0;
    };
    let off_force_acc = stormworks_core::addrs::get().off_prop_force_acc.unwrap_or(OFF_PROP_FORCE_ACC);
    let w_in = if crate::game::editor::ptr_ok(comp, off_force_acc) {
        let from = if read_usize_at(comp + OFF_PROP_LINK) != 0 { OFF_PROP_SHAFT } else { OFF_PROP_SPEED };
        Some(f32::from_bits(crate::memory::read_u32_at(comp + from)))
    } else {
        None
    };
    let angle = w_in.map(|_| f32::from_bits(crate::memory::read_u32_at(comp + OFF_PROP_ANGLE)));
    // Only a positively classified main rotor with working replacement voices is muted.
    // The emitter's own position is stable even when several sounds share the same coordinates.
    let main = w_in.is_some() && audio::replaces(comp) && {
        let def = read_usize_at(comp + OFF_COMP_DEF);
        crate::game::editor::ptr_ok(def, OFF_DEF_PROP_FLAGS + 4)
            && crate::memory::read_u32_at(def + OFF_DEF_PROP_FLAGS) & 6 == 0
    };
    let r = {
        let _scope = audio::RotorScope::enter(main.then_some(comp));
        original(comp, a2, a3, a4, a5, a6, a7, a8)
    };
    if let Some(w) = w_in {
        let _ = std::panic::catch_unwind(|| crate::game::flight::prop_after_tick(comp, w));
        if w.abs() > 0.01 {
            keep_hub_awake(comp, a3);
        }
    }
    if let (Some(before), Some(w)) = (angle, w_in) {
        if let Some(step) = true_spin(comp, before, w) {
            let _ = std::panic::catch_unwind(|| crate::rotor::blur::track_hinge(comp, step));
        }
    }
    r
}

/// A rotating-hub rotor's hub physics object; its btRigidBody, and there the activation state
/// (i32: 2 asleep, 3 wants to sleep, 4 never sleeps) and the time it has been still (f64).
const OFF_PROP_HUB_OBJECT: usize = 0x2F8;
const OFF_OBJECT_BODY: usize = 184;
const OFF_RB_ACTIVATION: usize = 0x1B0;
const OFF_RB_STILL_TIME: usize = 0x1B8;

/// A turning rotor's hub must not sleep: the game turns it by a hinge motor, which never wakes
/// it, so a slow rotor on a vehicle at rest stops turning on screen once Bullet puts the hub to
/// sleep (0.5 rad/s for 2 s). Waking the hub keeps its whole vehicle awake (one island).
unsafe fn keep_hub_awake(comp: usize, scene: usize) {
    use crate::memory::{readable, PTR_MIN};
    let Some(rva_activate) = stormworks_core::addrs::get().queue_activate else {
        return;
    };
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if scene < PTR_MIN || !readable(comp + OFF_PROP_HUB_OBJECT, 8) {
        return;
    }
    let hub = read_usize_at(comp + OFF_PROP_HUB_OBJECT);
    if hub < PTR_MIN || !readable(hub + OFF_OBJECT_BODY, 8) {
        return;
    }
    let rb = read_usize_at(hub + OFF_OBJECT_BODY);
    if rb < PTR_MIN || !readable(rb + OFF_RB_ACTIVATION, 16) {
        return;
    }
    let state = crate::memory::read_u32_at(rb + OFF_RB_ACTIVATION);
    let still = ((rb + OFF_RB_STILL_TIME) as *const f64).read_unaligned();
    if matches!(state, 2 | 3) || (state == 1 && still > 1.0) {
        let activate: unsafe extern "system" fn(usize, usize) -> usize = std::mem::transmute(base + rva_activate);
        activate(scene, hub);
    }
}

/// Air props and rotors drawn at their real speed (shaft RPS × rotation_speed rev/s). The game
/// turns them by `w_prev·rotation_speed·0.5/60`, 4π too slow, and `w_prev` is the speed after
/// the load, not the shaft's: use the shaft speed the tick started from.
unsafe fn true_spin(comp: usize, before: f32, w_in: f32) -> Option<f64> {
    let def = read_usize_at(comp + OFF_COMP_DEF);
    if !crate::game::editor::ptr_ok(def + OFF_DEF_PROP_FLAGS, 4) || crate::memory::read_u32_at(def + OFF_DEF_PROP_FLAGS) & 2 != 0 {
        return None;
    }
    if !crate::game::editor::ptr_ok(def, OFF_DEF_ROTATION_SPEED + 4) {
        return None;
    }
    let tau = std::f32::consts::TAU;
    let at = (comp + OFF_PROP_ANGLE) as *mut f32;
    let rot = f32::from_bits(crate::memory::read_u32_at(def + OFF_DEF_ROTATION_SPEED));
    let delta = w_in as f64 * rot as f64 * std::f64::consts::TAU / 60.0;
    let next = (before + delta as f32).rem_euclid(tau);
    if next.is_finite() {
        at.write_unaligned(next);
        Some(delta)
    } else {
        None
    }
}

unsafe fn install_prop_hook() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    #[cfg(feature = "standalone")]
    let ok = install_rva("force_emitter tick", base, stormworks_core::addrs::get().prop_tick, prop_tick_detour as *mut c_void, &ORIGINAL_PROP_TICK).map(|_| ());
    #[cfg(not(feature = "standalone"))]
    let ok = match stormworks_core::addrs::get().prop_tick {
        Some(rva) if crate::hook::verify(base + rva, &[]) && swml::hook_address!(base + rva, prop_tick_detour, ORIGINAL_PROP_TICK) => Ok(()),
        _ => Err("force_emitter tick hook failed".to_string()),
    };
    match ok {
        Ok(()) => {
            crate::game::flight::PROPS_HOOKED.store(true, Ordering::Relaxed);
            if let Err(e) = install_rotor_audio(base) {
                log_line(&format!("rotor audio disabled: {e}; keeping game sounds"));
            }
        }
        Err(e) => log_line(&format!("{e}; propellers keep the game's forces")),
    }
}

/// Engine thrust capture; failure leaves the applyForce sum / estimate in F9.
unsafe fn install_thrust_hooks() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    for (name, rva, shim, orig) in [
        ("apply_force_threshold", a.apply_force_threshold, threshold_shim as *mut c_void, &ORIGINAL_THRESHOLD),
        ("apply_force_clamped", a.apply_force_clamped, clamped_shim as *mut c_void, &ORIGINAL_CLAMPED),
    ] {
        if let Err(e) = install_rva(name, base, rva, shim, orig) {
            log_line(&format!("{e}; engine thrust not captured from it"));
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        if !a.apply_force_threshold.is_some_and(|r| crate::hook::verify(base + r, &[]) && aero_shim_install_threshold(base + r, threshold_swml)) {
            log_line("apply_force_threshold hook failed; engine thrust not captured from it");
        }
        if !a.apply_force_clamped.is_some_and(|r| crate::hook::verify(base + r, &[]) && aero_shim_install_clamped(base + r, clamped_swml)) {
            log_line("apply_force_clamped hook failed; engine thrust not captured from it");
        }
    }
}

/// In-game flight forces: post-step-sync tick and damping override, both or neither. The hull air,
/// thrust and propeller hooks after them may each fail on their own.
pub(crate) unsafe fn install_flight_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    let (Some(r_sync), Some(r_damping), Some(r_apply)) = (a.post_step_sync, a.set_damping, a.apply_force) else {
        return Err("core flight addresses not resolved; in-game flight forces disabled".to_string());
    };
    let (sync, damping, apply) = (base + r_sync, base + r_damping, base + r_apply);
    // Not detoured: its callers rely on registers it leaves untouched (rax at 0x1A1605, r9 at 0x1A171B),
    // which a detour can't guarantee. Thrust comes from the queue-force wrappers instead.
    let _ = crate::game::flight::APPLY_FORCE.set(std::mem::transmute::<usize, unsafe extern "system" fn(usize, *const f64, *const f64)>(apply));
    #[cfg(feature = "standalone")]
    crate::hook::install_group(base, &[
        ("set damping", Some(r_damping), set_damping_detour as *mut c_void, ORIGINAL_SET_DAMPING.slot()),
        ("post-step sync", Some(r_sync), post_step_sync_detour as *mut c_void, ORIGINAL_POST_STEP_SYNC.slot()),
    ])?;
    #[cfg(not(feature = "standalone"))]
    {
        if !(crate::hook::verify(damping, &[]) && crate::hook::verify(sync, &[])) {
            return Err("flight hooks: invalid address".into());
        }
        if !swml::hook_address!(damping, set_damping_detour, ORIGINAL_SET_DAMPING) {
            return Err(format!("set damping hook failed at {damping:#x}"));
        }
        if !swml::hook_address!(sync, post_step_sync_detour, ORIGINAL_POST_STEP_SYNC) {
            let _ = swml::hooks::unhook(damping);
            return Err(format!("post-step sync hook failed at {sync:#x}"));
        }
    }
    install_air_node_hook();
    install_modjet_damage_hooks(base);
    stormworks_core::steamnet::install();
    crate::pilot::gload::install();
    install_thrust_hooks();
    install_prop_hook();
    if let Err(e) = crate::modjet::audio::install(base) {
        log_line(&format!("modjet audio disabled: {e}"));
    }
    // Ground effect: the game's raycast and water height (called, not hooked).
    if let (Some(r_ray), Some(r_water)) = (a.raycast_closest, a.water_height) {
        let _ = crate::game::flight::RAYCAST.set(std::mem::transmute::<usize, crate::game::flight::Raycast>(base + r_ray));
        let _ = crate::game::flight::WATER_HEIGHT.set(std::mem::transmute::<usize, crate::game::flight::WaterHeight>(base + r_water));
    } else {
        log_line("raycast / water height not resolved: no ground effect");
    }
    if let Some(r_weather) = a.weather_sample {
        let _ = crate::game::flight::WEATHER_SAMPLE.set(std::mem::transmute::<usize, crate::game::flight::WeatherSample>(base + r_weather));
    } else {
        log_line("weather sample not resolved: condensation as in clear air");
    }
    log_line(&format!("flight hooks installed (post-step sync {sync:#x}, damping {damping:#x})"));
    Ok(())
}

pub(crate) unsafe fn install_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    let target = install_rva("editor update", base, a.editor_update, editor_update_detour as *mut c_void, &ORIGINAL_EDITOR_UPDATE)
        .map_err(|e| format!("{e}; workbench analysis disabled"))?;
    #[cfg(not(feature = "standalone"))]
    let target = {
        let Some(rva) = a.editor_update else {
            return Err("editor update: address not resolved; workbench analysis disabled".into());
        };
        let at = base + rva;
        if !(crate::hook::verify(at, &[]) && swml::hook_address!(at, editor_update_detour, ORIGINAL_EDITOR_UPDATE)) {
            return Err(format!("editor update hook failed at {at:#x}; workbench analysis disabled"));
        }
        at
    };
    log_line(&format!("editor update hooked at {target:#x}"));
    if crate::plugin::toolbar_disabled() {
        log_line("Aero wings toolbar button disabled by request (aero_disable_toolbar)");
    } else {
        crate::gui::toolbar::install();
    }
    if let Err(e) = stormworks_core::ui_pass::install(Some(crate::gui::overlay::draw_workbench_pre_ui), Some(crate::gui::overlay::draw_flight_pre_ui)) {
        log_line(&format!("ui_pass: {e}"));
    }
    Ok(())
}
