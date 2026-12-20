//! SWML's native C ABI, separate from the proxy loader's settings and reload exports.

use std::ffi::{c_char, c_int, c_void};
use std::mem::size_of;

// Stable v1 prefix of swml_api.h. Only set_status is called.
#[repr(C)]
pub struct Api {
    version: u32,
    size: u32,
    _log: *const c_void,
    _mod_dir: *const c_void,
    _logs_dir: *const c_void,
    _settings_path: *const c_void,
    _game_base: *const c_void,
    _game_build_known: *const c_void,
    _hook: *const c_void,
    _hook_export: *const c_void,
    _on_present: *const c_void,
    _on_frame: *const c_void,
    _on_loop: *const c_void,
    set_status: Option<unsafe extern "C" fn(*mut c_void, *const c_char)>,
}

/// # Safety
/// `api` and `module` must be the table and mod handle passed by SWML to the DLL entry point.
pub unsafe fn init(api: *const Api, module: *mut c_void, bootstrap: fn() -> bool) -> c_int {
    if api.is_null() || module.is_null() {
        return 0;
    }
    let size = (&raw const (*api).size).read() as usize;
    if (&raw const (*api).version).read() < 1 || size < size_of::<Api>() {
        return 0;
    }
    let Some(set_status) = (&raw const (*api).set_status).read() else {
        return 0;
    };
    let started = std::panic::catch_unwind(bootstrap).unwrap_or(false);
    let status = if started {
        c"OK"
    } else {
        c"failed: see plugin log"
    };
    set_status(module, status.as_ptr());
    c_int::from(started)
}

#[cfg(target_pointer_width = "64")]
const _: () = assert!(std::mem::offset_of!(Api, set_status) == 96 && size_of::<Api>() == 104);
