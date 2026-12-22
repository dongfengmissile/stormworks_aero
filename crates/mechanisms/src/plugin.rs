//! DLL entry and bootstrap (log, fault handler, kill switches, hooks, overlay).

#[cfg(all(feature = "standalone", feature = "swml"))]
compile_error!("enable either `standalone` or `swml`, not both");
#[cfg(not(any(feature = "standalone", feature = "swml")))]
compile_error!("enable either `standalone` or `swml`");

use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::Ordering;
use std::sync::OnceLock;
#[cfg(feature = "logging")]
use std::thread;

use stormworks_core::bind::Bind;
use stormworks_core::host;
use stormworks_core::plugin::{appdata, disabled, exe_dir};
use windows_sys::Win32::Foundation::HINSTANCE;
use windows_sys::Win32::System::LibraryLoader::DisableThreadLibraryCalls;

use crate::logging::log_line;
use crate::offsets::GAME_BUILD_LABEL;
use crate::state::SELF_MODULE;

/// Compile-time stamp of THIS binary, logged at bootstrap: tells which DLL the game loaded.
const PLUGIN_BUILD_LABEL: &str = env!("MECH_BUILD_STAMP");

pub(crate) static MECH_KEY: Bind = Bind::new("Shift");
pub(crate) static PLAY_KEY: Bind = Bind::new("Space");
pub(crate) static DELETE_KEY: Bind = Bind::new("Delete");
pub(crate) static CANCEL_KEY: Bind = Bind::new("Escape");

/// The game's folder and `%APPDATA%/Stormworks`.
pub(crate) static PATHS: OnceLock<(PathBuf, PathBuf)> = OnceLock::new();

fn bootstrap() -> bool {
    let booted = stormworks_core::unload::Booted;
    let Some(dir) = host::start("mechanisms", GAME_BUILD_LABEL, PLUGIN_BUILD_LABEL) else { return false };
    let game = exe_dir().unwrap_or_else(|| dir.clone());
    let _ = PATHS.set((game, appdata()));
    let mut hooks_ok = true;
    // The other plugins wait until our hooks are in (crate::hook).
    let installing = crate::hook::Exclusive::take();
    if disabled(&dir, "mechanisms_disable_hook", "MECH_NO_HOOK") {
        log_line("hooks disabled by request (mechanisms_disable_hook / MECH_NO_HOOK)");
    } else {
        match unsafe { crate::hooks::install_hooks() } {
            Ok(()) => log_line("hooks installed"),
            Err(e) => {
                hooks_ok = false;
                log_line(&format!("{e}; the plugin stays off"));
            }
        }
        // Joint settings in the `mech` attribute; older files have them in the aero plugin's.
        unsafe { crate::markhooks::install(b"mech\0", Some((b"aero\0", crate::marks::from_aero))) };
        if disabled(&dir, "mechanisms_disable_paint", "MECH_NO_PAINT") {
            log_line("block paint disabled by request (mechanisms_disable_paint)");
        } else {
            unsafe { crate::paint::install() };
        }
    }
    if disabled(&dir, "mechanisms_disable_overlay", "MECH_NO_OVERLAY") {
        log_line("overlay disabled by request (mechanisms_disable_overlay / MECH_NO_OVERLAY)");
        stormworks_core::unload::OVERLAY_UP.store(true, Ordering::SeqCst);
    } else {
        start_overlay();
    }
    #[cfg(feature = "swml")]
    swml::publish_service();
    drop(installing);
    drop(booted);
    host::set_status(if hooks_ok { "OK" } else { "failed: editor hooks unavailable" });
    #[cfg(feature = "logging")]
    let _ = thread::Builder::new().name("stormworks-mechanisms-watch".into()).spawn(watch);
    true
}

#[cfg(feature = "logging")]
fn watch() {
    // Verbose builds: the hang watch looks every second, a heartbeat every ten.
    let mut watch = crate::hang::Watch::new();
    for second in 1u64.. {
        thread::sleep(std::time::Duration::from_secs(1));
        if stormworks_core::unload::STOP.load(Ordering::Relaxed) {
            break;
        }
        watch.check();
        if second % 10 == 0 {
            log_line(&format!(
                "heartbeat: {} MB, {} frames | editor ticks={} active={} snapshots={} mode={}",
                crate::hang::rss_mb(),
                crate::hang::FRAMES.load(Ordering::Relaxed),
                crate::editor::TICKS.load(Ordering::Relaxed),
                crate::editor::editor_active(),
                crate::editor::SNAPSHOTS.load(Ordering::Relaxed),
                crate::toolbar::mech_active(),
            ));
        }
    }
}

#[cfg(feature = "standalone")]
fn start_overlay() {
    use hudhook::hooks::opengl3::ImguiOpenGl3Hooks;
    use hudhook::{windows, Hudhook};
    let module_raw = SELF_MODULE.load(Ordering::SeqCst);
    let apply = move || -> Result<(), String> {
        // hudhook hooks wglSwapBuffers and the window procedure with its own MinHook instance; it
        // chains with the aero plugin and swQolSuite doing the same.
        Hudhook::builder()
            .with::<ImguiOpenGl3Hooks>(crate::overlay::Overlay::default())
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

#[cfg(feature = "swml")]
fn start_overlay() {
    match stormworks_core::host::swml::install_overlay(crate::overlay::Overlay::default()) {
        Ok(()) => log_line("overlay registered on SWML present"),
        Err(e) => {
            log_line(&format!("overlay failed: {e}"));
            stormworks_core::unload::OVERLAY_UP.store(true, Ordering::SeqCst);
        }
    }
}
extern "C" fn mech_gen() -> u64 {
    crate::marks::GEN.load(Ordering::Relaxed)
}

extern "C" fn mech_show_pose(on: u8) {
    if crate::posing::AERO_POSE.swap(on != 0, Ordering::Relaxed) != (on != 0) {
        log_line(&format!("aero plugin: Workbench Pose {}", if on != 0 { "on" } else { "off" }));
    }
}

unsafe extern "C" fn mech_joints(ptrs: *const usize, n: usize, out: *mut f64) {
    let (ptrs, out) = (std::slice::from_raw_parts(ptrs, n), std::slice::from_raw_parts_mut(out, 3 * n));
    let t = stormworks_core::marks::table();
    for (p, o) in ptrs.iter().zip(out.chunks_exact_mut(3)) {
        let m = t.get(p).map(|s| crate::marks::Mark::decode(s)).unwrap_or_default();
        o[0] = m.joint_angle.map_or(f64::NAN, |a| a as f64);
        o[1] = m.joint_offset.map_or(f64::NAN, |a| a as f64);
        o[2] = if m.fixed { 1.0 } else { 0.0 };
    }
}

/// Regular / SWPML injectable entry points and DLL exports (omitted from `swml` builds).
#[cfg(feature = "standalone")]
mod standalone {
    use std::ffi::{c_char, CString};
    use std::sync::OnceLock;

    use stormworks_core::host::standalone::swpml::{self, Setting, Value};

    use super::{bootstrap, mech_gen, mech_joints, mech_show_pose, CANCEL_KEY, DELETE_KEY, MECH_KEY, PLAY_KEY};

    fn settings() -> [Setting; 4] {
        [
            Setting {
                id: "mech_modifier",
                label: "Fix multiple sub-grids (Mechanisms)",
                tip: "Hold and click to toggle additional fixed sub-grids.",
                value: Value::Hold(&MECH_KEY),
                section: None,
                depth: 0,
                parents: &[],
            },
            Setting { id: "sequence_play", label: "Play sequence (sequence window)", tip: "Play the sequence.", value: Value::Key(&PLAY_KEY), section: None, depth: 0, parents: &[] },
            Setting { id: "sequence_delete_move", label: "Delete move (sequence window)", tip: "Delete the selected move.", value: Value::Key(&DELETE_KEY), section: None, depth: 0, parents: &[] },
            Setting { id: "dialog_cancel", label: "Cancel dialog (sequence window)", tip: "Close the open dialog.", value: Value::Key(&CANCEL_KEY), section: None, depth: 0, parents: &[] },
        ]
    }

    #[no_mangle]
    pub extern "C" fn swpml_describe() -> *const c_char {
        static TEXT: OnceLock<CString> = OnceLock::new();
        TEXT.get_or_init(|| CString::new(swpml::describe(&settings())).unwrap_or_default()).as_ptr()
    }

    /// # Safety
    /// NUL-terminated strings, from the mod loader.
    #[no_mangle]
    pub unsafe extern "C" fn swpml_set(id: *const c_char, value: *const c_char) {
        swpml::set(&settings(), id, value)
    }

    #[no_mangle]
    pub extern "C" fn swpml_ready() -> bool {
        stormworks_core::unload::ready()
    }

    #[no_mangle]
    pub extern "C" fn swpml_unload() -> bool {
        stormworks_core::unload::unload(|| {}, || {})
    }

    #[no_mangle]
    pub extern "C" fn stormworks_mech_gen() -> u64 {
        mech_gen()
    }

    #[no_mangle]
    pub extern "C" fn stormworks_mech_show_pose(on: u8) {
        mech_show_pose(on)
    }

    /// # Safety
    /// `ptrs` holds `n` component pointers and `out` room for `3 * n` values.
    #[no_mangle]
    pub unsafe extern "C" fn stormworks_mech_joints(ptrs: *const usize, n: usize, out: *mut f64) {
        mech_joints(ptrs, n, out)
    }

    pub(super) fn on_attach() {
        let _ = std::thread::Builder::new().name("stormworks-mechanisms-bootstrap".into()).spawn(|| {
            bootstrap();
        });
    }
}

/// Native SWML entry point and v2 service registration (omitted from `standalone` builds).
#[cfg(feature = "swml")]
mod swml {
    use std::ffi::c_void;
    use std::mem::size_of;

    use stormworks_core::host::swml::{service_publish, Api, ServiceHeader};

    use super::{bootstrap, mech_gen, mech_joints, mech_show_pose};

    #[repr(C)]
    struct MechService {
        header: ServiceHeader,
        gen: extern "C" fn() -> u64,
        joints: unsafe extern "C" fn(*const usize, usize, *mut f64),
        show_pose: extern "C" fn(u8),
    }

    static SERVICE: MechService = MechService {
        header: ServiceHeader { version: 1, size: size_of::<MechService>() as u32 },
        gen: mech_gen,
        joints: mech_joints,
        show_pose: mech_show_pose,
    };

    pub(super) fn publish_service() {
        if unsafe { service_publish("stormworks_mechanisms.api", &SERVICE.header) } {
            crate::logging::log_line("published SWML service stormworks_mechanisms.api");
        }
    }

    /// # Safety
    /// Called once by SWML with its API table and this mod's handle.
    #[no_mangle]
    pub unsafe extern "C" fn swml_mod_init(api: *const Api, module: *mut c_void) -> std::ffi::c_int {
        stormworks_core::host::swml::init(api, module, bootstrap)
    }
}

#[no_mangle]
pub extern "system" fn DllMain(module: HINSTANCE, reason: u32, reserved: *mut c_void) -> i32 {
    const DLL_PROCESS_ATTACH: u32 = 1;
    const DLL_PROCESS_DETACH: u32 = 0;
    #[cfg(feature = "standalone")]
    if reason == DLL_PROCESS_DETACH {
        crate::fault::note_detach(!reserved.is_null());
    }
    #[cfg(not(feature = "standalone"))]
    let _ = (DLL_PROCESS_DETACH, reserved);
    if reason == DLL_PROCESS_ATTACH {
        unsafe {
            let _ = DisableThreadLibraryCalls(module);
        }
        SELF_MODULE.store(module as usize, Ordering::SeqCst);
        #[cfg(feature = "standalone")]
        standalone::on_attach();
    }
    1
}
