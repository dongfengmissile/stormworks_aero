//! MinHook detours, each gated on its recorded prologue (skip + log on mismatch).

use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;

use minhook::MinHook;

use crate::logging::log_line;
use crate::memory::read_usize_at;
use crate::offsets::*;
use crate::state::MODULE_BASE;
use windows_sys::Win32::System::Memory::{VirtualProtect, PAGE_READWRITE};

type EditorUpdate = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_EDITOR_UPDATE: OnceLock<EditorUpdate> = OnceLock::new();

unsafe extern "system" fn editor_update_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    if let Some(original) = ORIGINAL_EDITOR_UPDATE.get() {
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
static ORIGINAL_POST_STEP_SYNC: OnceLock<PostStepSync> = OnceLock::new();

unsafe extern "system" fn post_step_sync_detour(physics_scene: usize) {
    if let Some(original) = ORIGINAL_POST_STEP_SYNC.get() {
        original(physics_scene);
    }
    let _ = std::panic::catch_unwind(|| crate::game::flight::on_post_step_sync(physics_scene));
    let _ = std::panic::catch_unwind(|| crate::pilot::gload::on_tick(physics_scene));
    let _ = std::panic::catch_unwind(crate::game::flight::poll_host_link);
}

type SetDamping = unsafe extern "system" fn(usize, usize, f32, f32);
static ORIGINAL_SET_DAMPING: OnceLock<SetDamping> = OnceLock::new();

/// Bullet velocity damping is the game's other air loss: none while our forces fly.
unsafe extern "system" fn set_damping_detour(scene: usize, obj: usize, linear: f32, angular: f32) {
    let Some(original) = ORIGINAL_SET_DAMPING.get() else {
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
static ORIGINAL_AIR_NODE: OnceLock<AirNodeForces> = OnceLock::new();

/// The game's hull-face air forces, skipped for the bodies of vehicles the plugin flies (worker threads).
unsafe extern "system" fn air_node_detour(ctx: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    let body = (ctx as *const usize).read().wrapping_sub(OFF_BODY_AIR_RECORDS);
    let obj = ((body + OFF_BODY_PHYS_OBJ) as *const usize).read();
    if obj != 0 && crate::game::flight::flies_obj(obj) {
        crate::game::flight::touch(obj, 4);
        return;
    }
    if let Some(original) = ORIGINAL_AIR_NODE.get() {
        original(ctx, a2, a3, a4, a5, a6);
    }
}

/// Hook `at` when its bytes are the expected `prologue` (none: not checked): keep the original
/// in `slot`, then enable. `Err`: the log line for the step that failed.
use crate::hook::install;

/// Per-body switch for the game's hull air forces; without it the air constants are zeroed for all.
unsafe fn install_air_node_hook() {
    let at = MODULE_BASE.load(Ordering::SeqCst) + RVA_AIR_NODE_FORCES;
    match install("fluid_air_node_forces", at, &AIR_NODE_FORCES_PROLOGUE, air_node_detour as *mut c_void, &ORIGINAL_AIR_NODE) {
        Ok(()) => {
            crate::game::flight::AIR_PER_BODY.store(true, Ordering::Relaxed);
            log_line(&format!("hull air forces switched per vehicle at {at:#x}"));
        }
        Err(e) => log_line(&format!("{e}: vehicle settings cannot keep the game's hull air forces")),
    }
}

type SimRender = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_SIM_RENDER: OnceLock<SimRender> = OnceLock::new();

/// Records the simulation state (owner of the main camera) for the force arrows.
unsafe extern "system" fn sim_render_detour(g: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) -> usize {
    crate::game::flight::note_sim_state(g);
    crate::game::drawcap::begin(g);
    crate::paint::main_view(true);
    let r = match ORIGINAL_SIM_RENDER.get() {
        Some(original) => original(g, a2, a3, a4, a5, a6),
        None => 0,
    };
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
    let at = base + RVA_SIM_RENDER_SLOT7;
    if !crate::hook::verify(at, &SIM_RENDER_SLOT7_PROLOGUE) {
        log_line(&format!("sim render slot 7 prologue mismatch at {at:#x}; in-flight force arrows disabled"));
    } else {
        match MinHook::create_hook(at as *mut c_void, sim_render_detour as *mut c_void) {
            Ok(o) => {
                let _ = ORIGINAL_SIM_RENDER.set(std::mem::transmute::<*mut c_void, SimRender>(o));
                match MinHook::enable_hook(at as *mut c_void) {
                    Ok(()) => log_line(&format!("camera hook installed ({at:#x})")),
                    Err(e) => log_line(&format!("enable camera hook: {e:?}; in-flight force arrows disabled")),
                }
            }
            Err(e) => log_line(&format!("create camera hook: {e:?}; in-flight force arrows disabled")),
        }
    }
    let interp = base + RVA_MATRIX_INTERP;
    if crate::hook::verify(interp, &MATRIX_INTERP_PROLOGUE) {
        // Detour it to capture the exact per-body draw matrices; our own calls go to the trampoline.
        match MinHook::create_hook(interp as *mut c_void, crate::game::drawcap::interp_detour as *mut c_void) {
            Ok(o) => {
                let f = std::mem::transmute::<*mut c_void, crate::game::drawcap::MatrixInterp>(o);
                let _ = crate::game::drawcap::ORIGINAL.set(f);
                let _ = crate::game::flight::MATRIX_INTERP.set(f);
                if let Err(e) = MinHook::enable_hook(interp as *mut c_void) {
                    log_line(&format!("enable draw capture hook: {e:?}; arrows use our interpolation"));
                }
            }
            Err(e) => {
                log_line(&format!("create draw capture hook: {e:?}; arrows use our interpolation"));
                let _ = crate::game::flight::MATRIX_INTERP.set(std::mem::transmute::<usize, crate::game::flight::MatrixInterp>(interp));
            }
        }
    } else {
        log_line(&format!("matrix_interp_prev_cur prologue mismatch at {interp:#x}; arrows use a linear blend"));
    }
    install_watch_hooks();
    install_watch_lod_hook();
    install_cursor_hook();
    install_jet_smoke_hook();
    install_paint_hook();
    install_tint_hooks();
    install_blur_hooks();
    crate::rotor::coaxport::install(base);
    if let Err(e) = crate::fx::draw::install(base) {
        log_line(&e);
    }
    Ok(())
}

/// Watch camera: both hooks or neither (a skipped status without the step would freeze nothing,
/// but the step alone would turn the player with the orbit).
unsafe fn install_watch_hooks() {
    use crate::game::watch::*;
    let base = MODULE_BASE.load(Ordering::SeqCst);
    if !prologues_match(base) {
        log_line("camera controller prologue mismatch; watch camera off");
        return;
    }
    let at = |rva: usize| (base + rva) as *mut c_void;
    let (step, status, sync, look) = (at(RVA_CAMERA_STEP), at(RVA_CAMERA_STATUS), at(RVA_CAMERA_SYNC), at(RVA_MOUSE_LOOK_ALLOWED));
    let made = (|| {
        Ok::<_, minhook::MH_STATUS>((
            MinHook::create_hook(step, step_detour as *mut c_void)?,
            MinHook::create_hook(status, status_detour as *mut c_void)?,
            MinHook::create_hook(sync, sync_detour as *mut c_void)?,
            MinHook::create_hook(look, look_detour as *mut c_void)?,
        ))
    })();
    match made {
        Ok((a, b, c, d)) => {
            let _ = ORIGINAL_STEP.set(std::mem::transmute::<*mut c_void, CameraStep>(a));
            let _ = ORIGINAL_STATUS.set(std::mem::transmute::<*mut c_void, CameraStatus>(b));
            let _ = ORIGINAL_SYNC.set(std::mem::transmute::<*mut c_void, CameraSync>(c));
            let _ = ORIGINAL_LOOK.set(std::mem::transmute::<*mut c_void, MouseLookAllowed>(d));
            match MinHook::enable_hook(status).and_then(|_| MinHook::enable_hook(look)).and_then(|_| MinHook::enable_hook(sync)).and_then(|_| MinHook::enable_hook(step)) {
                Ok(()) => {
                    AVAILABLE.store(true, Ordering::Relaxed);
                    log_line("watch camera hooks installed");
                }
                Err(e) => log_line(&format!("enable watch camera hooks: {e:?}")),
            }
        }
        Err(e) => log_line(&format!("create watch camera hooks: {e:?}")),
    }
}

/// Watched vehicle keeps its part detail far from the player; failure only loses that.
unsafe fn install_watch_lod_hook() {
    use crate::game::watch::*;
    let at = MODULE_BASE.load(Ordering::SeqCst) + RVA_BUILD_FRAME;
    match install("build_frame", at, &BUILD_FRAME_PROLOGUE, build_frame_detour as *mut c_void, &ORIGINAL_BUILD_FRAME) {
        Ok(()) => log_line("watch detail hook installed"),
        Err(e) => log_line(&format!("{e}; watched vehicles lose part detail past 750 m")),
    }
}

/// Free cursor for the F8 list; failure only leaves the list unclickable in mouse-look.
unsafe fn install_cursor_hook() {
    use crate::game::watch::*;
    let at = MODULE_BASE.load(Ordering::SeqCst) + RVA_SET_CURSOR_DISABLED;
    match install("set_cursor_disabled", at, &SET_CURSOR_DISABLED_PROLOGUE, set_cursor_detour as *mut c_void, &ORIGINAL_SET_CURSOR) {
        Ok(()) => log_line("cursor hook installed"),
        Err(e) => log_line(&format!("{e}; F8 list keeps the game's cursor")),
    }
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
    let slot = (base + RVA_JET_TICK_SLOT) as *mut usize;
    if !crate::memory::readable(slot as usize, 8) || *slot != base + RVA_JET_TICK {
        log_line(&format!("jet engine vtable slot at {slot:p} is not jet_engine_tick; jet exhaust smoke stays on"));
        return;
    }
    let _ = ORIGINAL_JET_TICK.set(std::mem::transmute::<usize, JetTick>(base + RVA_JET_TICK));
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
pub(crate) unsafe fn restore_jet_slot() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let slot = (base + RVA_JET_TICK_SLOT) as *mut usize;
    if ORIGINAL_JET_TICK.get().is_none() || *slot != jet_tick_detour as *const () as usize {
        return;
    }
    let mut old = 0u32;
    if VirtualProtect(slot as *const c_void, 8, PAGE_READWRITE, &mut old) != 0 {
        slot.write(base + RVA_JET_TICK);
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

/// Rotor blur: the three pushes first (they route tagged items), the draw last, all or nothing,
/// since tagged colours reaching an unhooked push would draw wrong.
unsafe fn install_blur_hooks() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let mut push = PUSH_PROLOGUE;
    let mut ok = true;
    for (rva, frame) in [(RVA_PUSH_232, 0xF9), (RVA_PUSH_SHADOW_A, 0xF1), (RVA_PUSH_SHADOW_B, 0xE9)] {
        push[28] = frame;
        ok &= crate::hook::verify(base + rva, &push);
    }
    ok &= crate::hook::verify(base + RVA_PUSH_DITHER, &PUSH_DITHER_PROLOGUE) && crate::hook::verify(base + RVA_FORCE_EMITTER_DRAW, &FORCE_EMITTER_DRAW_PROLOGUE);
    if !ok {
        log_line("rotor blur: prologue mismatch, blades drawn sharp");
        return;
    }
    let _ = crate::rotor::blur::PUSH_DITHER.set(std::mem::transmute::<usize, _>(base + RVA_PUSH_DITHER));
    let hook = |rva: usize, detour: *mut c_void| -> Option<*mut c_void> {
        let at = (base + rva) as *mut c_void;
        let o = MinHook::create_hook(at, detour).map_err(|e| log_line(&format!("rotor blur: create hook {rva:#x}: {e:?}"))).ok()?;
        MinHook::enable_hook(at).map_err(|e| log_line(&format!("rotor blur: enable hook {rva:#x}: {e:?}"))).ok()?;
        Some(o)
    };
    // Core blur hooks (3 pushes + force_emitter_draw): create all 4 before enabling any, rolling back
    // if one fails so tagged colours never reach an unhooked push.
    let core_targets: [(usize, *mut c_void); 4] = [
        (RVA_PUSH_232, crate::rotor::blur::push232_detour as *mut c_void),
        (RVA_PUSH_SHADOW_A, crate::rotor::blur::shadow_a_detour as *mut c_void),
        (RVA_PUSH_SHADOW_B, crate::rotor::blur::shadow_b_detour as *mut c_void),
        (RVA_FORCE_EMITTER_DRAW, crate::rotor::blur::draw_detour as *mut c_void),
    ];
    let mut core_origs = [std::ptr::null_mut(); 4];
    for (i, &(rva, detour)) in core_targets.iter().enumerate() {
        match MinHook::create_hook((base + rva) as *mut c_void, detour) {
            Ok(o) => core_origs[i] = o,
            Err(e) => {
                log_line(&format!("rotor blur: create hook {rva:#x}: {e:?}"));
                for &(prev_rva, _) in &core_targets[..i] {
                    let _ = MinHook::remove_hook((base + prev_rva) as *mut c_void);
                }
                return;
            }
        }
    }
    let _ = crate::rotor::blur::ORIGINAL_232.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::Push232>(core_origs[0]));
    let _ = crate::rotor::blur::ORIGINAL_SHADOW_A.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::PushShadow>(core_origs[1]));
    let _ = crate::rotor::blur::ORIGINAL_SHADOW_B.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::PushShadow>(core_origs[2]));
    let _ = crate::rotor::blur::ORIGINAL_DRAW.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::ClassDraw>(core_origs[3]));
    for (i, &(rva, _)) in core_targets.iter().enumerate() {
        if let Err(e) = MinHook::enable_hook((base + rva) as *mut c_void) {
            log_line(&format!("rotor blur: enable hook {rva:#x}: {e:?}"));
            for &(prev_rva, _) in &core_targets[..i] {
                let _ = MinHook::disable_hook((base + prev_rva) as *mut c_void);
            }
            for &(all_rva, _) in &core_targets {
                let _ = MinHook::remove_hook((base + all_rva) as *mut c_void);
            }
            return;
        }
    }
    // Blurred blades drawn where the vehicle is drawn, not a tick ahead (`blur::dither_draw_detour`).
    if crate::hook::verify(base + RVA_DITHER_DRAW, &DITHER_DRAW_PROLOGUE) && crate::hook::verify(base + RVA_RENDER_SCENE, &RENDER_SCENE_PROLOGUE) {
        let at = (base + RVA_RENDER_SCENE) as *mut c_void;
        // The shim jumps through the trampoline slot: fill it before the hook goes live.
        match MinHook::create_hook(at, crate::rotor::blur::render_scene_shim as *mut c_void) {
            Ok(o) => {
                crate::rotor::blur::ORIGINAL_RENDER_SCENE.store(o as usize, Ordering::SeqCst);
                if let Err(e) = MinHook::enable_hook(at) {
                    log_line(&format!("rotor blur: enable render scene hook: {e:?}"));
                } else if let Some(o) = hook(RVA_DITHER_DRAW, crate::rotor::blur::dither_draw_detour as *mut c_void) {
                    let _ = crate::rotor::blur::ORIGINAL_DITHER_DRAW.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::DitherDraw>(o));
                }
            }
            Err(e) => log_line(&format!("rotor blur: create render scene hook: {e:?}")),
        }
    } else {
        log_line("rotor blur: dither draw prologue mismatch; blurred blades lead the vehicle by up to a tick");
    }
    // Blade width row in the propeller's configuration panel (the width is drawn by the hooks below).
    if crate::hook::verify(base + crate::gui::toolbar::RVA_PROP_PANEL, &crate::gui::toolbar::PROP_PANEL_PROLOGUE) {
        if let Some(o) = hook(crate::gui::toolbar::RVA_PROP_PANEL, crate::gui::toolbar::prop_panel_detour as *mut c_void) {
            let _ = crate::gui::toolbar::ORIGINAL_PROP_PANEL.set(std::mem::transmute::<*mut c_void, stormworks_core::toolbar::PartPanel>(o));
        }
    } else {
        log_line("force emitter config panel prologue mismatch: no Blade Width row");
    }
    // Blade width: only the blades, so the hub keeps its size.
    if crate::hook::verify(base + RVA_DRAW_DEF_MESH1, &DRAW_DEF_MESH1_PROLOGUE) {
        if let Some(o) = hook(RVA_DRAW_DEF_MESH1, crate::rotor::blur::mesh1_detour as *mut c_void) {
            let _ = crate::rotor::blur::ORIGINAL_MESH1.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::Mesh1Draw>(o));
            if crate::hook::verify(base + RVA_FORCE_EMITTER_EDITOR_DRAW, &FORCE_EMITTER_EDITOR_DRAW_PROLOGUE) {
                if let Some(o) = hook(RVA_FORCE_EMITTER_EDITOR_DRAW, crate::rotor::blur::editor_draw_detour as *mut c_void) {
                    let _ = crate::rotor::blur::ORIGINAL_EDITOR_DRAW.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::EditorDraw>(o));
                }
            }
        }
    } else {
        log_line("draw_def_mesh1 prologue mismatch: blades drawn at their own width");
    }
    // Bent blades: the game loads the plugin's bent copies of each blade mesh with the definitions.
    if crate::hook::verify(base + crate::rotor::bentblades::RVA_FINALIZE, &crate::rotor::bentblades::FINALIZE_PROLOGUE) {
        if let Some(o) = hook(crate::rotor::bentblades::RVA_FINALIZE, crate::rotor::bentblades::finalize_detour as *mut c_void) {
            let _ = crate::rotor::bentblades::ORIGINAL_FINALIZE.set(std::mem::transmute::<*mut c_void, crate::rotor::bentblades::Finalize>(o));
        }
    } else {
        log_line("definition_finalize_variant prologue mismatch: blades drawn straight");
    }
    // Mast tilt: the hub and mast lean with the blades.
    if crate::hook::verify(base + RVA_DRAW_DEF_MESH0, &DRAW_DEF_MESH1_PROLOGUE) {
        if let Some(o) = hook(RVA_DRAW_DEF_MESH0, crate::rotor::blur::mesh0_detour as *mut c_void) {
            let _ = crate::rotor::blur::ORIGINAL_MESH0.set(std::mem::transmute::<*mut c_void, crate::rotor::blur::Mesh1Draw>(o));
        }
    } else {
        log_line("draw_def_mesh0 prologue mismatch: a tilted mast's hub is drawn upright");
    }
    log_line("rotor blur hooks installed");
}

/// Tint hooks on the rocket / rudder class draws (missile fins, control surfaces); failure only
/// leaves those meshes unpainted.
unsafe fn install_tint_hooks() {
    if crate::plugin::paint_disabled() {
        return;
    }
    let base = MODULE_BASE.load(Ordering::SeqCst);
    for (name, rva, prologue, detour, orig) in [
        (
            "solid_rocket_draw",
            RVA_SOLID_ROCKET_DRAW,
            &SOLID_ROCKET_DRAW_PROLOGUE[..],
            crate::paint::rocket_draw_detour as *mut c_void,
            &crate::paint::ORIGINAL_ROCKET_DRAW,
        ),
        ("rudder_draw", RVA_RUDDER_DRAW, &RUDDER_DRAW_PROLOGUE[..], crate::paint::rudder_draw_detour as *mut c_void, &crate::paint::ORIGINAL_RUDDER_DRAW),
    ] {
        if let Err(e) = install(name, base + rva, prologue, detour, orig) {
            log_line(&format!("{e}; its moving mesh is not painted"));
        }
    }
}

type QueueForce = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_THRESHOLD: OnceLock<QueueForce> = OnceLock::new();
static ORIGINAL_CLAMPED: OnceLock<QueueForce> = OnceLock::new();
/// Caller of the current queue-force call, stored by the naked shims (update thread only, so one slot is enough).
static RET_THRESHOLD: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
static RET_CLAMPED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

// At entry [rsp] is the return address; rax is volatile and carries no argument.
#[unsafe(naked)]
unsafe extern "system" fn threshold_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym RET_THRESHOLD, detour = sym threshold_detour);
}
#[unsafe(naked)]
unsafe extern "system" fn clamped_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym RET_CLAMPED, detour = sym clamped_detour);
}

/// Forces queued from a known thrust call site (jets, rockets, propellers/rotors, RCS, water jets) are thrust (world frame) on `phys_obj`'s rigid body.
unsafe fn note_thrust(ret: usize, returns: &[(usize, u8)], phys_obj: usize, force: usize, rel: usize, max: usize, scale: usize) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if force == 0 || !crate::game::flight::flies_obj(phys_obj) {
        return;
    }
    let Some(&(_, source)) = returns.iter().find(|(r, _)| base + r == ret) else {
        return;
    };
    if !crate::game::editor::ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return;
    }
    let f = (force as *const [f32; 3]).read_unaligned();
    let rb = crate::memory::read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    // Point of action, from the centre of mass (world axes); unverified for the clamped wrapper, so only if sane.
    let rel = (rel != 0 && crate::memory::readable(rel, 12))
        .then(|| (rel as *const [f32; 3]).read_unaligned().map(|x| x as f64))
        .filter(|r| r.iter().all(|x| x.is_finite() && x.abs() < 200.0));
    crate::game::flight::note_engine_force(rb, f.map(|x| x as f64), source, rel, f32::from_bits(max as u32), f32::from_bits(scale as u32));
}

unsafe extern "system" fn threshold_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    let ret = RET_THRESHOLD.load(Ordering::Relaxed);
    // A propeller the plugin flies: its blade-element forces replace the game's thrust.
    if ret == MODULE_BASE.load(Ordering::Relaxed) + PROP_THRUST_RETURN && crate::game::flight::prop_modeled(a4.wrapping_sub(OFF_PROP_FORCE_ACC)) {
        crate::game::flight::touch(a2, 16);
        return 0;
    }
    // A jet nozzle's thrust follows its spool: queue a reshaped copy of the force instead.
    let mut shaped: [f32; 3];
    let mut force = a3;
    if a3 != 0 && ret == MODULE_BASE.load(Ordering::Relaxed) + JET_NOZZLE_RETURN && crate::game::flight::flies_obj(a2) {
        let f = (a3 as *const [f32; 3]).read_unaligned();
        if let Some(g) = crate::game::flight::jet_sample(a4.wrapping_sub(JET_THIS_FROM_ARG4), a2, f, a5 as *const f32) {
            crate::game::flight::touch(a2, 64);
            shaped = g;
            force = shaped.as_ptr() as usize;
        }
    }
    // A large intake's fan loses thrust with speed.
    if a3 != 0 && ret == MODULE_BASE.load(Ordering::Relaxed) + JET_FAN_RETURN && crate::game::flight::flies_obj(a2) {
        let k = crate::game::flight::fan_scale(a2);
        shaped = (a3 as *const [f32; 3]).read_unaligned().map(|x| (x as f64 * k) as f32);
        force = shaped.as_ptr() as usize;
    }
    note_thrust(ret, &THRESHOLD_THRUST_RETURNS, a2, force, a5, a6, a7);
    ORIGINAL_THRESHOLD.get().map_or(0, |o| o(a1, a2, force, a4, a5, a6, a7))
}

unsafe extern "system" fn clamped_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize) -> usize {
    let ret = RET_CLAMPED.load(Ordering::Relaxed);
    // The game's fin / wing air force: ours replace it (callers ignore the return value).
    if GAME_AIR_FORCE_RETURNS.iter().any(|r| MODULE_BASE.load(Ordering::Relaxed) + r == ret) && crate::game::flight::flies_obj(a2) {
        crate::game::flight::touch(a2, 8);
        return 0;
    }
    // Coaxial rotors' anti-torque couple: the plugin's two counter-rotating discs replace it.
    if PROP_COUPLE_RETURNS.iter().any(|r| MODULE_BASE.load(Ordering::Relaxed) + r == ret) && crate::game::flight::any_prop_modeled() && crate::game::flight::props_obj(a2) {
        crate::game::flight::touch(a2, 32);
        return 0;
    }
    note_thrust(ret, &CLAMPED_THRUST_RETURNS, a2, a3, a5, a6, a7);
    ORIGINAL_CLAMPED.get().map_or(0, |o| o(a1, a2, a3, a4, a5, a6, a7))
}

type PropTick = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_PROP_TICK: OnceLock<PropTick> = OnceLock::new();

/// `force_emitter_tick_propeller_rotor`: note the speed it starts from, then let our blades'
/// torque set the speed it leaves (`flight::prop_after_tick`).
unsafe extern "system" fn prop_tick_detour(comp: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, a8: usize) -> usize {
    let Some(original) = ORIGINAL_PROP_TICK.get() else {
        return 0;
    };
    let w_in = if crate::game::editor::ptr_ok(comp, OFF_PROP_FORCE_ACC) {
        let from = if read_usize_at(comp + OFF_PROP_LINK) != 0 { OFF_PROP_SHAFT } else { OFF_PROP_SPEED };
        Some(f32::from_bits(crate::memory::read_u32_at(comp + from)))
    } else {
        None
    };
    let angle = w_in.map(|_| f32::from_bits(crate::memory::read_u32_at(comp + OFF_PROP_ANGLE)));
    let r = original(comp, a2, a3, a4, a5, a6, a7, a8);
    if let Some(w) = w_in {
        let _ = std::panic::catch_unwind(|| crate::game::flight::prop_after_tick(comp, w));
        if w.abs() > 0.01 {
            keep_hub_awake(comp, a3);
        }
    }
    if let (Some(before), Some(w)) = (angle, w_in) {
        true_spin(comp, before, w);
        let step = f32::from_bits(crate::memory::read_u32_at(comp + OFF_PROP_ANGLE)) - before;
        let _ = std::panic::catch_unwind(|| crate::rotor::blur::track_hinge(comp, step as f64));
    }
    r
}

/// `physics_scene_queue_set_activate(scene, physics object)` (knowledge/vehicle-model.md, "Sleep").
const RVA_QUEUE_ACTIVATE: usize = 0x1af5f0;
const QUEUE_ACTIVATE_PROLOGUE: [u8; 24] = [0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xDA, 0x48, 0x8D, 0x79, 0x30, 0xB9, 0x18];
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
    use crate::memory::{bytes_match, readable, PTR_MIN};
    static OK: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if !*OK.get_or_init(|| bytes_match(base + RVA_QUEUE_ACTIVATE, &QUEUE_ACTIVATE_PROLOGUE)) || scene < PTR_MIN || !readable(comp + OFF_PROP_HUB_OBJECT, 8) {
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
        let activate: unsafe extern "system" fn(usize, usize) -> usize = std::mem::transmute(base + RVA_QUEUE_ACTIVATE);
        activate(scene, hub);
    }
}

/// Air props and rotors drawn at their real speed (shaft RPS × rotation_speed rev/s). The game
/// turns them by `w_prev·rotation_speed·0.5/60`, 4π too slow, and `w_prev` is the speed after
/// the load, not the shaft's: use the shaft speed the tick started from.
unsafe fn true_spin(comp: usize, before: f32, w_in: f32) {
    let def = read_usize_at(comp + OFF_COMP_DEF);
    if !crate::game::editor::ptr_ok(def + OFF_DEF_PROP_FLAGS, 4) || crate::memory::read_u32_at(def + OFF_DEF_PROP_FLAGS) & 2 != 0 {
        return;
    }
    if !crate::game::editor::ptr_ok(def, OFF_DEF_ROTATION_SPEED + 4) {
        return;
    }
    let tau = std::f32::consts::TAU;
    let at = (comp + OFF_PROP_ANGLE) as *mut f32;
    let rot = f32::from_bits(crate::memory::read_u32_at(def + OFF_DEF_ROTATION_SPEED));
    let next = (before + w_in * rot * tau / 60.0).rem_euclid(tau);
    if next.is_finite() {
        at.write_unaligned(next);
    }
}

unsafe fn install_prop_hook() {
    let at = MODULE_BASE.load(Ordering::SeqCst) + RVA_PROP_TICK;
    match install("force_emitter tick", at, &PROP_TICK_PROLOGUE, prop_tick_detour as *mut c_void, &ORIGINAL_PROP_TICK) {
        Ok(()) => crate::game::flight::PROPS_HOOKED.store(true, Ordering::Relaxed),
        Err(e) => log_line(&format!("{e}; propellers keep the game's forces")),
    }
}

/// Engine thrust capture; failure leaves the applyForce sum / estimate in F9.
unsafe fn install_thrust_hooks() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    for (name, rva, prologue, shim, orig) in [
        ("apply_force_threshold", RVA_APPLY_FORCE_THRESHOLD, &APPLY_FORCE_THRESHOLD_PROLOGUE[..], threshold_shim as *mut c_void, &ORIGINAL_THRESHOLD),
        ("apply_force_clamped", RVA_APPLY_FORCE_CLAMPED, &APPLY_FORCE_CLAMPED_PROLOGUE[..], clamped_shim as *mut c_void, &ORIGINAL_CLAMPED),
    ] {
        if let Err(e) = install(name, base + rva, prologue, shim, orig) {
            log_line(&format!("{e}; engine thrust not captured from it"));
        }
    }
}

/// In-game flight forces: post-step-sync tick and damping override, both or neither. The hull air,
/// thrust and propeller hooks after them may each fail on their own.
pub(crate) unsafe fn install_flight_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let (sync, damping, apply) = (base + RVA_POST_STEP_SYNC, base + RVA_SET_DAMPING, base + RVA_APPLY_FORCE);
    for (name, at, ok) in [
        ("physics_scene_post_step_sync", sync, crate::hook::verify(sync, &POST_STEP_SYNC_PROLOGUE)),
        ("physics_scene_set_damping", damping, crate::hook::verify(damping, &SET_DAMPING_PROLOGUE)),
        ("btRigidBody::applyForce", apply, crate::hook::verify(apply, &APPLY_FORCE_PROLOGUE)),
    ] {
        if !ok {
            return Err(format!(
                "{name} prologue mismatch at {at:#x} (hooked by another plugin, or not build {GAME_BUILD_LABEL}); in-game flight forces disabled"
            ));
        }
    }
    // Not detoured: its callers rely on registers it leaves untouched (rax at 0x1A1605, r9 at 0x1A171B),
    // which a detour can't guarantee. Thrust comes from the queue-force wrappers instead.
    let _ = crate::game::flight::APPLY_FORCE.set(std::mem::transmute::<usize, unsafe extern "system" fn(usize, *const f64, *const f64)>(apply));
    let o = MinHook::create_hook(damping as *mut c_void, set_damping_detour as *mut c_void).map_err(|e| format!("create damping hook: {e:?}"))?;
    let _ = ORIGINAL_SET_DAMPING.set(std::mem::transmute::<*mut c_void, SetDamping>(o));
    let o = MinHook::create_hook(sync as *mut c_void, post_step_sync_detour as *mut c_void).map_err(|e| format!("create post-step hook: {e:?}"))?;
    let _ = ORIGINAL_POST_STEP_SYNC.set(std::mem::transmute::<*mut c_void, PostStepSync>(o));
    MinHook::enable_hook(damping as *mut c_void).map_err(|e| format!("enable damping hook: {e:?}"))?;
    MinHook::enable_hook(sync as *mut c_void).map_err(|e| format!("enable post-step hook: {e:?}"))?;
    install_air_node_hook();
    stormworks_core::steamnet::install();
    crate::pilot::gload::install();
    install_thrust_hooks();
    install_prop_hook();
    // Ground effect: the game's raycast and water height (called, not hooked).
    let (ray, water) = (base + RVA_RAYCAST_CLOSEST, base + RVA_WATER_HEIGHT);
    if crate::hook::verify(ray, &RAYCAST_CLOSEST_PROLOGUE) && crate::hook::verify(water, &WATER_HEIGHT_PROLOGUE) {
        let _ = crate::game::flight::RAYCAST.set(std::mem::transmute::<usize, crate::game::flight::Raycast>(ray));
        let _ = crate::game::flight::WATER_HEIGHT.set(std::mem::transmute::<usize, crate::game::flight::WaterHeight>(water));
    } else {
        log_line("raycast / water height prologue mismatch: no ground effect");
    }
    let weather = base + RVA_WEATHER_SAMPLE;
    if crate::hook::verify(weather, &WEATHER_SAMPLE_PROLOGUE) {
        let _ = crate::game::flight::WEATHER_SAMPLE.set(std::mem::transmute::<usize, crate::game::flight::WeatherSample>(weather));
    } else {
        log_line("weather sample prologue mismatch: condensation as in clear air");
    }
    log_line(&format!("flight hooks installed (post-step sync {sync:#x}, damping {damping:#x})"));
    Ok(())
}

pub(crate) unsafe fn install_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let target = base + RVA_EDITOR_UPDATE;
    if !crate::hook::verify(target, &EDITOR_UPDATE_PROLOGUE) {
        return Err(format!(
            "editor update prologue mismatch at {target:#x} (another plugin hooked it, or this game build is not {GAME_BUILD_LABEL}); workbench analysis disabled"
        ));
    }
    let original = MinHook::create_hook(target as *mut c_void, editor_update_detour as *mut c_void).map_err(|e| format!("create editor update hook: {e:?}"))?;
    let _ = ORIGINAL_EDITOR_UPDATE.set(std::mem::transmute::<*mut c_void, EditorUpdate>(original));
    MinHook::enable_hook(target as *mut c_void).map_err(|e| format!("enable editor update hook: {e:?}"))?;
    log_line(&format!("editor update hooked at {target:#x}"));
    if crate::plugin::toolbar_disabled() {
        log_line("Aero wings toolbar button disabled by request (aero_disable_toolbar)");
    } else {
        crate::gui::toolbar::install();
    }
    Ok(())
}
