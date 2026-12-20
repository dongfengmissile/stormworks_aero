//! SWML's native C ABI, separate from the proxy loader's settings and reload exports.

use std::ffi::{c_char, c_int, c_void};
use std::mem::{offset_of, size_of};
use std::sync::atomic::AtomicPtr;
use std::sync::OnceLock;

type Hook = unsafe extern "C" fn(
    *mut c_void,
    *mut c_void,
    *mut c_void,
    *mut *mut c_void,
    *const c_char,
) -> c_int;
type Unhook = unsafe extern "C" fn(*mut c_void, *mut c_void);

// swml_api.h through the optional unhook extension (SWML 5.0.4).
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
    hook: Option<Hook>,
    _hook_export: *const c_void,
    _on_present: *const c_void,
    _on_frame: *const c_void,
    _on_loop: *const c_void,
    set_status: Option<unsafe extern "C" fn(*mut c_void, *const c_char)>,
    _v2: *const c_void,
    _v3: *const c_void,
    _v4: *const c_void,
    _runtime_status: *const c_void,
    _report_fault: *const c_void,
    _port_info: *const c_void,
    _port_ranges: *const c_void,
    _port_fields: *const c_void,
    _status_line: *const c_void,
    _host_info: *const c_void,
    unhook: Option<Unhook>,
}

pub(crate) struct Hooks {
    module: usize,
    hook: Hook,
    unhook: Unhook,
}

static HOOKS: OnceLock<Hooks> = OnceLock::new();

pub(crate) fn hooks() -> Option<&'static Hooks> {
    HOOKS.get()
}

impl Hooks {
    pub(crate) unsafe fn create(
        &self,
        name: &str,
        target: *mut c_void,
        detour: *mut c_void,
        original: &'static AtomicPtr<c_void>,
    ) -> Result<(), String> {
        let label =
            std::ffi::CString::new(name).map_err(|_| format!("invalid hook name: {name:?}"))?;
        // SWML retains this address and can relink it if a lower detour is removed.
        if (self.hook)(
            self.module as *mut c_void,
            target,
            detour,
            original.as_ptr(),
            label.as_ptr(),
        ) == 0
        {
            return Err(format!("SWML could not hook {name}"));
        }
        Ok(())
    }

    pub(crate) unsafe fn remove(&self, target: *mut c_void) {
        (self.unhook)(self.module as *mut c_void, target);
    }
}

/// # Safety
/// `api` and `module` must be the table and mod handle passed by SWML to the DLL entry point.
pub unsafe fn init(api: *const Api, module: *mut c_void, bootstrap: fn() -> bool) -> c_int {
    if api.is_null() || module.is_null() {
        return 0;
    }
    let size = (&raw const (*api).size).read() as usize;
    if (&raw const (*api).version).read() < 1 || size < offset_of!(Api, _v2) {
        return 0;
    }
    let Some(set_status) = (&raw const (*api).set_status).read() else {
        return 0;
    };
    if size < size_of::<Api>() {
        set_status(
            module,
            c"failed: requires SWML shared hooks and rollback (5.0.4 or newer)".as_ptr(),
        );
        return 0;
    }
    let (Some(hook), Some(unhook)) = (
        (&raw const (*api).hook).read(),
        (&raw const (*api).unhook).read(),
    ) else {
        set_status(module, c"failed: SWML shared hooks unavailable".as_ptr());
        return 0;
    };
    if HOOKS
        .set(Hooks {
            module: module as usize,
            hook,
            unhook,
        })
        .is_err()
    {
        return 0;
    }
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
const _: () = assert!(
    offset_of!(Api, hook) == 56
        && offset_of!(Api, set_status) == 96
        && offset_of!(Api, unhook) == 184
);
