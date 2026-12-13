//! The plugin's game hooks, each gated on its recorded prologue (skip + log on mismatch); the
//! ones the aero plugin also places chain through `crate::hook`.

use std::ffi::c_void;
use std::sync::atomic::Ordering;
use std::sync::OnceLock;

use crate::hook::install_rva;
use crate::logging::log_line;
use crate::state::MODULE_BASE;

type EditorUpdate = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize);
static ORIGINAL_EDITOR_UPDATE: OnceLock<EditorUpdate> = OnceLock::new();

unsafe extern "system" fn editor_update_detour(a1: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize) {
    if let Some(original) = ORIGINAL_EDITOR_UPDATE.get() {
        original(a1, a2, a3, a4, a5, a6);
    }
    // A panic cannot unwind out of an extern "system" fn: contain it here.
    let _ = std::panic::catch_unwind(|| crate::editor::on_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::sound::on_editor_tick(a1));
    let _ = std::panic::catch_unwind(|| crate::toolbar::panel_rows_tick(a1));
    let _ = std::panic::catch_unwind(|| stormworks_core::toolbar::on_tick(a1));
}

/// The editor tick, the toolbar, the pose in the game's view and the joint panel rows. Call under
/// `crate::hook::Exclusive`.
pub(crate) unsafe fn install_hooks() -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    let at = install_rva("editor update", base, a.editor_update, editor_update_detour as *mut c_void, &ORIGINAL_EDITOR_UPDATE)?;
    log_line(&format!("editor update hooked at {at:#x}"));
    crate::toolbar::install();
    // Workbench pose drawn in the game's view (sub-grids at their joints' workbench angles).
    if let Err(e) = install_rva("editor scene draw", base, a.editor_render_scene, crate::posing::render_scene_detour as *mut c_void, &crate::posing::ORIGINAL_RENDER_SCENE) {
        log_line(&format!("{e}: sub-grids are not moved in the workbench view"));
    }
    if let Err(e) = install_rva("joint config panel", base, a.joint_panel, crate::toolbar::joint_panel_detour as *mut c_void, &crate::toolbar::ORIGINAL_JOINT_PANEL) {
        log_line(&format!("{e}: no Workbench Angle row"));
    }
    // Labels, hints and highlights drawn under the game's own UI.
    if let Err(e) = stormworks_core::ui_pass::install(Some(crate::mechmode::draw_pre_ui), None) {
        log_line(&format!("ui_pass: {e}"));
    }
    Ok(())
}
