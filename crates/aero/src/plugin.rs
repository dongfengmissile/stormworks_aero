//! DLL entry, bootstrap (log, fault handler, kill switches), editor hook and overlay start.

#[cfg(all(feature = "standalone", feature = "swml"))]
compile_error!("enable either `standalone` or `swml`, not both");

#[cfg(feature = "standalone")]
use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::Ordering;
#[cfg(feature = "logging")]
use std::thread;

use stormworks_core::host;
use stormworks_core::plugin::{appdata, disabled, exe_dir};
#[cfg(feature = "standalone")]
use windows_sys::Win32::Foundation::HINSTANCE;
#[cfg(feature = "standalone")]
use windows_sys::Win32::System::LibraryLoader::DisableThreadLibraryCalls;

use crate::logging::log_line;
use crate::offsets::GAME_BUILD_LABEL;
#[cfg(feature = "standalone")]
use crate::state::SELF_MODULE;

/// Compile-time stamp of THIS binary, logged at bootstrap: tells which DLL the game loaded.
#[cfg(feature = "standalone")]
const PLUGIN_BUILD_LABEL: &str = env!("AERO_BUILD_STAMP");
#[cfg(not(feature = "standalone"))]
const PLUGIN_BUILD_LABEL: &str = "1.2.5";

static TOOLBAR_OFF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub(crate) fn toolbar_disabled() -> bool {
    TOOLBAR_OFF.load(Ordering::SeqCst)
}

static PAINT_OFF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub(crate) fn paint_disabled() -> bool {
    PAINT_OFF.load(Ordering::SeqCst)
}

fn bootstrap() -> bool {
    let booted = stormworks_core::unload::Booted;
    let Some(plugin_dir) = host::start("aero", GAME_BUILD_LABEL, PLUGIN_BUILD_LABEL) else {
        return false;
    };

    let mut editor_ok = true;
    let mut flight_ok = true;

    // The other plugins wait until our hooks are in (crate::hook).
    let installing = crate::hook::Exclusive::take();
    if disabled(&plugin_dir, "aero_disable_hook", "AERO_NO_HOOK") {
        log_line("editor hook disabled by request (aero_disable_hook / AERO_NO_HOOK)");
    } else {
        TOOLBAR_OFF.store(disabled(&plugin_dir, "aero_disable_toolbar", "AERO_NO_TOOLBAR"), Ordering::SeqCst);
        match unsafe { crate::game::hooks::install_hooks() } {
            Ok(()) => log_line("hooks installed"),
            Err(e) => {
                editor_ok = false;
                log_line(&e);
            }
        }
        unsafe {
            crate::game::lua::install();
            crate::markhooks::install(b"aero\0", None);
            crate::markhooks::tag_player_spawns(crate::marks::with_player_tag);
        }
    }

    {
        let game = exe_dir().unwrap_or_else(|| plugin_dir.clone());
        let _ = crate::game::flight::PATHS.set((game, appdata()));
        crate::settings::load();
        crate::settings::install_keys();
        #[cfg(not(feature = "standalone"))]
        crate::game::mechlink::install();
    }
    if disabled(&plugin_dir, "aero_disable_flight", "AERO_NO_FLIGHT") {
        log_line("in-game flight forces disabled by request (aero_disable_flight / AERO_NO_FLIGHT)");
    } else {
        match unsafe { crate::game::hooks::install_flight_hooks() } {
            Ok(()) => crate::game::flight::HOOKED.store(true, Ordering::SeqCst),
            Err(e) => {
                flight_ok = false;
                log_line(&e);
            }
        }
        PAINT_OFF.store(disabled(&plugin_dir, "aero_disable_paint", "AERO_NO_PAINT"), Ordering::SeqCst);
        if let Err(e) = unsafe { crate::game::hooks::install_camera_hook() } {
            log_line(&e);
        }
    }

    if disabled(&plugin_dir, "aero_disable_overlay", "AERO_NO_OVERLAY") {
        log_line("overlay disabled by request (aero_disable_overlay / AERO_NO_OVERLAY)");
        stormworks_core::unload::OVERLAY_UP.store(true, Ordering::SeqCst);
    } else {
        let game = exe_dir().unwrap_or_else(|| plugin_dir.clone());
        let appdata = appdata();
        log_line(&format!("game dir {} appdata {}", game.display(), appdata.display()));
        start_overlay(game, appdata);
    }
    drop(installing);
    drop(booted);
    match (editor_ok, flight_ok) {
        (true, true) => host::set_status("OK"),
        (false, false) => host::set_status("failed: editor and flight hooks unavailable"),
        (false, true) => host::set_status("partial: editor hooks unavailable"),
        (true, false) => host::set_status("partial: flight hooks unavailable"),
    }
    #[cfg(feature = "logging")]
    let _ = thread::Builder::new().name("stormworks-aero-watch".into()).spawn(watch);
    true
}

#[cfg(feature = "logging")]
fn watch() {
    // Verbose builds: per-10-second counters, so "never called" and "rejected" are distinguishable;
    // the hang watch looks every second.
    let mut watch = crate::hang::Watch::new();
    for second in 1u64.. {
        thread::sleep(std::time::Duration::from_secs(1));
        if stormworks_core::unload::STOP.load(Ordering::Relaxed) {
            break;
        }
        watch.check();
        if second % 10 != 0 {
            continue;
        }
        log_line(&format!(
            "heartbeat: {} MB, {} frames | editor ticks={} active={} snapshots={} rejects={} | flight on={} ticks={} vehicles={} models={} applied={}",
            crate::hang::rss_mb(),
            crate::hang::FRAMES.load(Ordering::Relaxed),
            crate::game::editor::TICKS.load(Ordering::Relaxed),
            crate::game::editor::editor_active(),
            crate::game::editor::SNAPSHOTS.load(Ordering::Relaxed),
            crate::game::editor::REJECTS.load(Ordering::Relaxed),
            crate::game::flight::ENABLED.load(Ordering::Relaxed),
            crate::game::flight::TICKS.load(Ordering::Relaxed),
            crate::game::flight::VEHICLES.load(Ordering::Relaxed),
            crate::game::flight::MODELS.load(Ordering::Relaxed),
            crate::game::flight::APPLIED.load(Ordering::Relaxed),
        ));
    }
}

#[cfg(feature = "standalone")]
fn start_overlay(game: PathBuf, appdata: PathBuf) {
    use hudhook::hooks::opengl3::ImguiOpenGl3Hooks;
    use hudhook::{windows, Hudhook};
    let module_raw = SELF_MODULE.load(Ordering::SeqCst);
    let apply = move || -> Result<(), String> {
        let overlay = crate::gui::overlay::Overlay::new(game, appdata);
        // SAFETY: hudhook hooks wglSwapBuffers and the window procedure with its own MinHook
        // instance; it chains with swQolSuite / video_get doing the same.
        Hudhook::builder()
            .with::<ImguiOpenGl3Hooks>(overlay)
            .with_hmodule(windows::Win32::Foundation::HINSTANCE(module_raw as isize))
            .build()
            .apply()
            .map_err(|status| format!("hudhook apply failed: {status:?}"))
    };
    let failed = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(apply)) {
        Ok(Ok(())) => return log_line("overlay hooks applied"),
        Ok(Err(e)) => format!("overlay failed: {e}"),
        Err(_) => "overlay setup panicked".into(),
    };
    log_line(&failed);
    // No overlay frame will come: ready for the mod loader without one.
    stormworks_core::unload::OVERLAY_UP.store(true, Ordering::SeqCst);
}

#[cfg(not(feature = "standalone"))]
fn start_overlay(game: PathBuf, appdata: PathBuf) {
    let overlay = crate::gui::overlay::Overlay::new(game, appdata);
    match stormworks_core::host::swml::install_overlay(overlay) {
        Ok(()) => log_line("overlay registered on SWML present"),
        Err(e) => {
            log_line(&format!("overlay failed: {e}"));
            stormworks_core::unload::OVERLAY_UP.store(true, Ordering::SeqCst);
        }
    }
}
/// Regular / SWPML injectable entry points (omitted from `swml` builds).
#[cfg(feature = "standalone")]
mod standalone {
    use super::bootstrap;

    /// Mod loader: hooks in (and the overlay's first frame drawn), so the next plugin may load.
    #[no_mangle]
    pub extern "C" fn swpml_ready() -> bool {
        stormworks_core::unload::ready()
    }

    /// Mod loader: out of the game, so the DLL can be freed (and a new build loaded).
    #[no_mangle]
    pub extern "C" fn swpml_unload() -> bool {
        stormworks_core::unload::unload(
            || unsafe {
                crate::game::hooks::restore_jet_slot();
                crate::game::midhook::restore_all();
            },
            || {
                crate::rotor::audio::reset();
                crate::modjet::audio::reset();
                crate::modjet::snap::clear();
                crate::game::flight::restore_air_constants();
            },
        )
    }

    pub(super) fn on_attach() {
        let _ = std::thread::Builder::new().name("stormworks-aero-bootstrap".into()).spawn(|| {
            bootstrap();
        });
    }
}

/// Official SWML Rust template entry point (`api = 4`, `pub static PARTS`).
#[cfg(not(feature = "standalone"))]
pub use swml_entry::PARTS;

#[cfg(not(feature = "standalone"))]
mod swml_entry {
    use super::bootstrap;

    pub static PARTS: &[swml::Part] = &[
        swml::Part::new(c"aero", bootstrap).on(swml::Side::Client),
    ];
}

#[cfg(feature = "standalone")]
#[no_mangle]
pub extern "system" fn DllMain(module: HINSTANCE, reason: u32, reserved: *mut c_void) -> i32 {
    const DLL_PROCESS_ATTACH: u32 = 1;
    const DLL_PROCESS_DETACH: u32 = 0;
    if reason == DLL_PROCESS_DETACH {
        crate::fault::note_detach(!reserved.is_null());
    }
    if reason == DLL_PROCESS_ATTACH {
        unsafe {
            let _ = DisableThreadLibraryCalls(module);
        }
        SELF_MODULE.store(module as usize, Ordering::SeqCst);
        standalone::on_attach();
    }
    1
}
