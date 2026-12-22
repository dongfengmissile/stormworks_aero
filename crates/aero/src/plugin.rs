//! DLL entry, bootstrap (log, fault handler, kill switches), editor hook and overlay start.

use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::Ordering;
#[cfg(any(not(feature = "swml-native"), feature = "logging"))]
use std::thread;

use stormworks_core::plugin::{appdata, disabled, exe_dir};
use windows_sys::Win32::Foundation::HINSTANCE;
use windows_sys::Win32::System::LibraryLoader::DisableThreadLibraryCalls;

use crate::logging::log_line;
use crate::offsets::GAME_BUILD_LABEL;
use crate::state::SELF_MODULE;

/// Compile-time stamp of THIS binary, logged at bootstrap: tells which DLL the game loaded.
const PLUGIN_BUILD_LABEL: &str = env!("AERO_BUILD_STAMP");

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
    let Some(plugin_dir) = stormworks_core::plugin::start("aero", GAME_BUILD_LABEL, PLUGIN_BUILD_LABEL) else {
        return false;
    };

    // The other plugins wait until our hooks are in (crate::hook).
    let installing = crate::hook::Exclusive::take();
    if disabled(&plugin_dir, "aero_disable_hook", "AERO_NO_HOOK") {
        log_line("editor hook disabled by request (aero_disable_hook / AERO_NO_HOOK)");
    } else {
        TOOLBAR_OFF.store(disabled(&plugin_dir, "aero_disable_toolbar", "AERO_NO_TOOLBAR"), Ordering::SeqCst);
        match unsafe { crate::game::hooks::install_hooks() } {
            Ok(()) => log_line("hooks installed"),
            Err(e) => log_line(&e),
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
    }
    if disabled(&plugin_dir, "aero_disable_flight", "AERO_NO_FLIGHT") {
        log_line("in-game flight forces disabled by request (aero_disable_flight / AERO_NO_FLIGHT)");
    } else {
        match unsafe { crate::game::hooks::install_flight_hooks() } {
            Ok(()) => crate::game::flight::HOOKED.store(true, Ordering::SeqCst),
            Err(e) => log_line(&e),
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
/// Mod loader: hooks in (and the overlay's first frame drawn), so the next plugin may load.
#[no_mangle]
pub extern "C" fn swml_ready() -> bool {
    stormworks_core::unload::ready()
}

/// Mod loader: out of the game, so the DLL can be freed (and a new build loaded).
#[no_mangle]
pub extern "C" fn swml_unload() -> bool {
    stormworks_core::unload::unload(
        || unsafe {
            crate::game::hooks::restore_jet_slot();
            crate::game::midhook::restore_all();
        },
        || {
            crate::rotor::audio::reset();
            crate::game::flight::restore_air_constants();
        },
    )
}

/// # Safety
/// Called once by SWML with its API table and this mod's handle.
#[cfg(feature = "swml-native")]
#[no_mangle]
pub unsafe extern "C" fn swml_mod_init(
    api: *const stormworks_core::swml::native::Api,
    module: *mut c_void,
) -> std::ffi::c_int {
    stormworks_core::swml::native::init(api, module, bootstrap)
}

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
        #[cfg(not(feature = "swml-native"))]
        let _ = thread::Builder::new().name("stormworks-aero-bootstrap".into()).spawn(|| {
            bootstrap();
        });
    }
    1
}
