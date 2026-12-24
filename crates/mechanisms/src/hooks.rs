//! The plugin's game hooks, each gated on its recorded prologue (skip + log on mismatch); the
//! ones the aero plugin also places chain through `crate::hook`.

#[cfg(feature = "standalone")]
use std::ffi::c_void;
use std::sync::atomic::Ordering;

#[cfg(feature = "standalone")]
use crate::hook::install_rva;
use crate::hook::get_orig;
use crate::logging::log_line;
use crate::marks::Mark;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::offsets::{OFF_COMP_DEF, OFF_DEF_PROP_FLAGS, OFF_JOINT_INFO, OFF_JOINT_INVERT, OFF_JOINT_POWER};
use crate::state::MODULE_BASE;
use crate::toolbar::{JOINT_CHILD_HALF, OFF_DEF_CONSTRAINT_TYPE};

type EditorUpdate = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_EDITOR_UPDATE: stormworks_core::hook::Original<EditorUpdate> = stormworks_core::hook::Original::new();

unsafe extern "system" fn editor_update_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    if let Some(original) = get_orig(&ORIGINAL_EDITOR_UPDATE) {
        original(a1, a2, a3, a4, a5, a6);
    }
    // A panic cannot unwind out of an extern "system" fn: contain it here.
    let _ = std::panic::catch_unwind(|| crate::editor::on_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::sound::on_editor_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::toolbar::panel_rows_tick(a1));
    let _ = std::panic::catch_unwind(|| stormworks_core::toolbar::on_tick(a1));
    #[cfg(not(feature = "standalone"))]
    let _ = std::panic::catch_unwind(crate::plugin::sync_events_tick);
}

// --- "Lock angle at spawn" (`Mark::lock_spawn`): the spawned joint's hinge gets equal lower and
// upper limits at its workbench angle, and its motor no power, so it holds rigidly there.

/// `(comp, physics_scene, parent body, child body, parent_origin, child_origin)`.
type CreateConstraint = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_CREATE_CONSTRAINT: stormworks_core::hook::Original<CreateConstraint> = stormworks_core::hook::Original::new();
type PhysicsTick = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize);
static ORIGINAL_PHYSICS_TICK: stormworks_core::hook::Original<PhysicsTick> = stormworks_core::hook::Original::new();
/// `(physics_scene, constraint handle, low rad, high rad)`.
type HingeLimits = unsafe extern "system" fn(usize, usize, f32, f32);

/// The mark of a turning joint's parent half set to lock at spawn.
unsafe fn spawn_locked(comp: usize) -> Option<Mark> {
    // The mark first: a table lookup, before any memory probe, on every joint's physics tick.
    let m = crate::marks::get(comp).filter(|m| m.lock_spawn)?;
    if comp < PTR_MIN || !readable(comp + OFF_COMP_DEF, 8) {
        return None;
    }
    let def = read_usize_at(comp + OFF_COMP_DEF);
    let hinge_parent = def >= PTR_MIN
        && readable(def + OFF_DEF_PROP_FLAGS, 4)
        && readable(def + OFF_DEF_CONSTRAINT_TYPE, 4)
        && read_u32_at(def + OFF_DEF_CONSTRAINT_TYPE) == 0
        && read_u32_at(def + OFF_DEF_PROP_FLAGS) & JOINT_CHILD_HALF == 0;
    hinge_parent.then_some(m)
}

unsafe extern "system" fn multibody_create_constraint_detour(comp: usize, physics_scene: usize, parent: usize, child: usize, parent_origin: usize, child_origin: usize) {
    if let Some(orig) = get_orig(&ORIGINAL_CREATE_CONSTRAINT) {
        orig(comp, physics_scene, parent, child, parent_origin, child_origin);
    }
    let _ = std::panic::catch_unwind(|| lock_hinge(comp, physics_scene));
}

/// Queued after the game's own (range) limits, so these replace them.
unsafe fn lock_hinge(comp: usize, physics_scene: usize) {
    let a = stormworks_core::addrs::get();
    let Some(rva) = a.physics_queue_hinge_angular_limits else { return };
    let Some(m) = spawn_locked(comp) else { return };
    let off_invert = a.off_joint_invert.unwrap_or(OFF_JOINT_INVERT);
    if !readable(comp + OFF_JOINT_INFO, 8) || !readable(comp + off_invert, 1) {
        return;
    }
    let handle = read_usize_at(comp + OFF_JOINT_INFO);
    if handle < PTR_MIN {
        return;
    }
    // The game negates a mirrored joint's input; the workbench angle is in input terms.
    let invert = *((comp + off_invert) as *const u8) != 0;
    let deg = m.joint_angle.unwrap_or(0.0) as f64;
    let target_rad = (if invert { -deg } else { deg }).to_radians() as f32;
    let limits: HingeLimits = std::mem::transmute(MODULE_BASE.load(Ordering::Relaxed) + rva);
    limits(physics_scene, handle, target_rad, target_rad);
    log_line(&format!("joint {comp:#x} locked at {deg:.0} deg"));
}

/// Puts a joint's max power setting back after its tick.
struct RestorePower(usize, u32);

impl Drop for RestorePower {
    fn drop(&mut self) {
        unsafe { (self.0 as *mut u32).write_unaligned(self.1) };
    }
}

unsafe extern "system" fn multibody_physics_tick_detour(comp: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, a8: usize) {
    let Some(orig) = get_orig(&ORIGINAL_PHYSICS_TICK) else { return };
    // A locked joint's motor would fight the limits: no power for the tick.
    let power = std::panic::catch_unwind(|| {
        let at = comp + stormworks_core::addrs::get().off_joint_power.unwrap_or(OFF_JOINT_POWER);
        (spawn_locked(comp).is_some() && readable(at, 4)).then(|| at)
    });
    let _restore = power.ok().flatten().map(|at| {
        let prev = RestorePower(at, read_u32_at(at));
        (at as *mut u32).write_unaligned(0.0f32.to_bits());
        prev
    });
    orig(comp, a2, a3, a4, a5, a6, a7, a8);
}

/// The editor tick, the toolbar, the pose in the game's view, the joint panel rows and the spawn lock. Call under
/// `crate::hook::Exclusive`.
pub(crate) unsafe fn install_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    let at = install_rva("editor update", base, a.editor_update, editor_update_detour as *mut c_void, &ORIGINAL_EDITOR_UPDATE)?;
    #[cfg(not(feature = "standalone"))]
    let at = {
        let Some(rva) = a.editor_update else { return Err("editor update: address not resolved".into()) };
        let at = base + rva;
        if !(crate::hook::verify(at, &[]) && swml::hook_address!(at, editor_update_detour, ORIGINAL_EDITOR_UPDATE)) {
            return Err(format!("editor update hook failed at {at:#x}"));
        }
        at
    };
    log_line(&format!("editor update hooked at {at:#x}"));
    crate::toolbar::install();
    // Workbench pose drawn in the game's view (sub-grids at their joints' workbench angles).
    if let Err(e) = crate::posing::install_hook(base, a.editor_render_scene) {
        log_line(&format!("{e}: sub-grids are not moved in the workbench view"));
    }
    if let Err(e) = crate::toolbar::install_joint_panel_hook(base, a.joint_panel) {
        log_line(&format!("{e}: no Workbench Angle row"));
    }
    #[cfg(feature = "standalone")]
    {
        if let Err(e) = install_rva("joint create constraint", base, a.multibody_create_constraint, multibody_create_constraint_detour as *mut c_void, &ORIGINAL_CREATE_CONSTRAINT) {
            log_line(&format!("{e}: joints are not locked at spawn"));
        }
        if let Err(e) = install_rva("joint physics tick", base, a.multibody_physics_tick, multibody_physics_tick_detour as *mut c_void, &ORIGINAL_PHYSICS_TICK) {
            log_line(&format!("{e}: locked joints keep their motor power"));
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = a.multibody_create_constraint {
            let at = base + rva;
            if !(crate::hook::verify(at, &[]) && swml::hook_address!(at, multibody_create_constraint_detour, ORIGINAL_CREATE_CONSTRAINT)) {
                log_line("joint create constraint hook failed: joints are not locked at spawn");
            }
        }
        if let Some(rva) = a.multibody_physics_tick {
            let at = base + rva;
            if !(crate::hook::verify(at, &[]) && swml::hook_address!(at, multibody_physics_tick_detour, ORIGINAL_PHYSICS_TICK)) {
                log_line("joint physics tick hook failed: locked joints keep their motor power");
            }
        }
    }
    // Labels, hints and highlights drawn under the game's own UI.
    if let Err(e) = stormworks_core::ui_pass::install(Some(crate::mechmode::draw_pre_ui), None) {
        log_line(&format!("ui_pass: {e}"));
    }
    Ok(())
}
