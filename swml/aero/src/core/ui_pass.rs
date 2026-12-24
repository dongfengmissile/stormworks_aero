//! Plugin 2D drawing under the game's own UI: `ui_root_draw(ui_root, gl_ctx)` draws one 2D UI root
//! (the workbench UI, the in-game HUD, the map, the pause menu); a plugin's callback draws just
//! before the workbench or HUD root, so the game's panels and dialogs cover it. Also tracks what
//! covers the 3D view (pause menu, map, in-game dialogs).

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::OnceLock;

use crate::core::canvas2d::Canvas;
use crate::core::editor::now_ms;
use crate::core::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::core::offsets::*;
use crate::core::state::MODULE_BASE;

/// Draws into the canvas; the second argument is the viewport size in pixels.
pub type PreUiFn = fn(&mut Canvas, [f32; 2]);

static WORKBENCH_CB: OnceLock<Option<PreUiFn>> = OnceLock::new();
static FLIGHT_CB: OnceLock<Option<PreUiFn>> = OnceLock::new();

static LAST_EDITOR: AtomicUsize = AtomicUsize::new(0);
static LAST_SIM: AtomicUsize = AtomicUsize::new(0);
static IN_SIM_RENDER: AtomicBool = AtomicBool::new(false);
static SIM_SEEN_MS: AtomicU64 = AtomicU64::new(0);
static MAP_OPEN_MS: AtomicU64 = AtomicU64::new(0);
static SIM_MODAL_MS: AtomicU64 = AtomicU64::new(0);
static PAUSE_OPEN_MS: AtomicU64 = AtomicU64::new(0);

const RECENT_MS: u64 = 250;

fn recent(at: &AtomicU64) -> bool {
    let t = at.load(Ordering::Relaxed);
    t != 0 && now_ms().saturating_sub(t) < RECENT_MS
}

fn stamp(at: &AtomicU64) {
    at.store(now_ms().max(1), Ordering::Relaxed);
}

/// The editor seen by its tick (game thread).
pub fn note_editor(editor: usize) {
    LAST_EDITOR.store(editor, Ordering::Relaxed);
}

/// The simulation state's frame render begins (render thread).
pub unsafe fn note_sim_begin(sim: usize) {
    LAST_SIM.store(sim, Ordering::Relaxed);
    stamp(&SIM_SEEN_MS);
    IN_SIM_RENDER.store(true, Ordering::Relaxed);
    if readable(sim + OFF_SIM_VIEW_3D, 1) && *((sim + OFF_SIM_VIEW_3D) as *const u8) == 0 {
        stamp(&MAP_OPEN_MS);
    }
    let byte = |at: usize| readable(at, 1) && *(at as *const u8) != 0;
    let via = |ptr: usize, off: usize| {
        if !readable(sim + ptr, 8) {
            return false;
        }
        let p = read_usize_at(sim + ptr);
        p >= PTR_MIN && byte(p + off)
    };
    if via(OFF_SIM_MODAL_PTR1, 36)
        || via(OFF_SIM_MODAL_PTR2, 36)
        || byte(sim + OFF_SIM_MODAL_B1)
        || byte(sim + OFF_SIM_MODAL_B2)
        || via(OFF_SIM_MODAL_PTR3, 129)
        || via(OFF_SIM_MODAL_PTR4, 28)
    {
        stamp(&SIM_MODAL_MS);
    }
}

/// The simulation state's frame render ended (render thread).
pub fn note_sim_end() {
    IN_SIM_RENDER.store(false, Ordering::Relaxed);
}

/// The pause / settings menu is open (workbench or in game).
pub fn pause_open() -> bool {
    recent(&PAUSE_OPEN_MS)
}

/// The full-screen map is open.
pub fn map_open() -> bool {
    recent(&MAP_OPEN_MS)
}

/// An in-game dialog is open.
pub fn sim_modal_open() -> bool {
    recent(&SIM_MODAL_MS)
}

/// The simulation is being rendered.
pub fn sim_rendering() -> bool {
    recent(&SIM_SEEN_MS)
}

/// In game with nothing covering the 3D view.
pub fn in_flight_3d() -> bool {
    sim_rendering() && !map_open() && !sim_modal_open() && !pause_open()
}

/// Current GL viewport size, pixels.
unsafe fn viewport() -> Option<[f32; 2]> {
    let gl = crate::core::paint::gl()?;
    let mut vp = [0i32; 4];
    (gl.get_integerv)(0x0BA2, vp.as_mut_ptr()); // GL_VIEWPORT
    Some([vp[2] as f32, vp[3] as f32])
}

unsafe fn draw(cb: &OnceLock<Option<PreUiFn>>) {
    let (Some(Some(cb)), Some([w, h])) = (cb.get(), viewport()) else { return };
    let mut canvas = Canvas::new();
    cb(&mut canvas, [w, h]);
    canvas.flush(w, h);
}

unsafe fn pre_ui(ui_root: usize) {
    let (ed, sim) = (LAST_EDITOR.load(Ordering::Relaxed), LAST_SIM.load(Ordering::Relaxed));
    // The application's pause UI root serves the current editor or simulation.
    if readable(ui_root + OFF_APP_UI_PAUSE_IFACE, 0x50)
        && ((ed != 0 && read_usize_at(ui_root + OFF_APP_UI_EDITOR) == ed) || (sim != 0 && read_usize_at(ui_root + OFF_APP_UI_SIM) == sim))
    {
        let (pause, modal) = (read_usize_at(ui_root + OFF_APP_UI_PAUSE_IFACE), read_usize_at(ui_root + OFF_APP_UI_MODAL2));
        let open = (pause >= PTR_MIN && readable(pause + 0x58, 4) && read_u32_at(pause + 0x58) != 0)
            || (modal >= PTR_MIN && readable(modal + 0x80, 1) && *((modal + 0x80) as *const u8) != 0);
        PAUSE_OPEN_MS.store(if open { now_ms().max(1) } else { 0 }, Ordering::Relaxed);
    }
    if ed != 0 && ui_root == ed + OFF_EDITOR_UI_ROOT {
        draw(&WORKBENCH_CB);
    } else if IN_SIM_RENDER.load(Ordering::Relaxed)
        && sim != 0
        && ui_root == sim + OFF_SIM_UI_HUD
        && readable(sim + OFF_SIM_VIEW_3D, 1)
        && *((sim + OFF_SIM_VIEW_3D) as *const u8) != 0
    {
        draw(&FLIGHT_CB);
    }
}

type UiRootDraw = unsafe extern "system" fn(usize, usize);
static ORIGINAL: crate::core::hook::Original<UiRootDraw> = crate::core::hook::Original::new();

unsafe extern "system" fn ui_root_draw_detour(ui_root: usize, gl_ctx: usize) {
    let Some(orig) = crate::core::hook::get_orig(&ORIGINAL) else { return };
    let _ = std::panic::catch_unwind(|| {
        let _fault = crate::core::fault::enter(crate::core::fault::stage::OVERLAY_RENDER);
        pre_ui(ui_root);
    });
    orig(ui_root, gl_ctx);
}

/// Hooks `ui_root_draw` with the plugin's workbench and in-flight callbacks. Call under
/// `crate::core::hook::Exclusive`.
pub unsafe fn install(workbench: Option<PreUiFn>, flight: Option<PreUiFn>) -> Result<(), String> {
    let _ = WORKBENCH_CB.set(workbench);
    let _ = FLIGHT_CB.set(flight);
    let base = MODULE_BASE.load(Ordering::SeqCst);
    #[cfg(feature = "standalone")]
    {
        crate::core::hook::install_rva("ui_root_draw", base, crate::core::addrs::get().ui_root_draw, ui_root_draw_detour as *mut std::ffi::c_void, &ORIGINAL).map(|_| ())
    }
    #[cfg(not(feature = "standalone"))]
    {
        let Some(rva) = crate::core::addrs::get().ui_root_draw else {
            return Err("ui_root_draw: address not resolved".into());
        };
        let at = base + rva;
        if crate::core::hook::verify(at, &[]) && swml::hook_address!(at, ui_root_draw_detour, ORIGINAL) {
            Ok(())
        } else {
            Err(format!("ui_root_draw hook failed at {at:#x}"))
        }
    }
}
