//! Regular injectable DLL backend: works with any DLL injector and optionally integrates with
//! SWPML (`swpml_describe` / `swpml_set` / `swpml_get`).

use std::ffi::c_void;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};

use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;

use crate::logging::{log_line, set_log_path};
use crate::plugin::{appdata, exe_dir};

/// Set by the first `swpml_describe`: SWPML keeps the settings, so the plugin's own file is not
/// read or written.
pub static MANAGED: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "logging")]
fn install_panic_hook() {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let message =
            info.payload().downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| info.payload().downcast_ref::<String>().cloned()).unwrap_or_default();
        let at = info.location().map(|l| format!("{}:{}", l.file(), l.line())).unwrap_or_default();
        log_line(&format!("PANIC: {} at {at} stage={}", message.replace('\n', " "), crate::fault::stage_name(crate::fault::STAGE.load(Ordering::Relaxed))));
        previous(info);
    }));
}

pub(super) fn start(name: &str, game_build: &str, plugin_build: &str) -> Option<PathBuf> {
    let dll_path = crate::memory::self_module_path()?;
    let plugin_dir = dll_path.parent().unwrap_or_else(|| Path::new(".")).to_path_buf();
    let log_dir = exe_dir().unwrap_or_else(|| plugin_dir.clone()).join("UserData").join("logs");
    let _ = std::fs::create_dir_all(&log_dir);
    let log_path = log_dir.join(format!("{name}.log"));
    if log_path.exists() {
        let _ = std::fs::rename(&log_path, log_dir.join(format!("{name}.prev.log")));
    }
    set_log_path(log_path.clone());
    #[cfg(feature = "logging")]
    install_panic_hook();
    crate::fault::install(&log_path);
    log_line(&format!("{name} bootstrap start build={game_build} plugin={plugin_build} dll={}", dll_path.display()));
    let base = unsafe { GetModuleHandleW(std::ptr::null()) } as usize;
    if base == 0 {
        log_line("could not resolve the main module base");
        return None;
    }
    crate::state::MODULE_BASE.store(base, Ordering::SeqCst);
    Some(plugin_dir)
}

pub(super) fn log(message: &str) {
    crate::logging::log_line_file(message);
}

pub(super) fn set_status(_text: &str) {}

pub(super) fn report_fault() {}

fn settings_path(file_name: &str) -> Option<PathBuf> {
    let dir = appdata();
    dir.is_dir().then(|| dir.join(file_name))
}

pub(super) fn read_settings(file_name: &str) -> Option<String> {
    if MANAGED.load(Ordering::Relaxed) {
        return None;
    }
    std::fs::read_to_string(settings_path(file_name)?).ok()
}

pub(super) fn write_settings(file_name: &str, text: &str) -> Result<(), String> {
    if MANAGED.load(Ordering::Relaxed) {
        return Ok(());
    }
    let Some(p) = settings_path(file_name) else {
        return Ok(());
    };
    let tmp = p.with_extension("xml.tmp");
    std::fs::write(&tmp, text)
        .and_then(|_| std::fs::rename(&tmp, &p))
        .map_err(|e| format!("settings not saved to {}: {e}", p.display()))
}

pub(super) unsafe fn hook_create(name: &str, at: usize, detour: *mut c_void, slot: &'static AtomicPtr<c_void>) -> Result<(), String> {
    let o = minhook::MinHook::create_hook(at as *mut c_void, detour).map_err(|e| format!("create {name} hook: {e:?}"))?;
    slot.store(o, Ordering::Release);
    Ok(())
}

pub(super) unsafe fn hook_enable(name: &str, at: usize) -> Result<(), String> {
    minhook::MinHook::enable_hook(at as *mut c_void).map_err(|e| format!("enable {name} hook: {e:?}"))
}

pub(super) unsafe fn hook_remove(at: usize) {
    let _ = minhook::MinHook::remove_hook(at as *mut c_void);
}

pub(super) unsafe fn hook_enable_group(targets: &[(&str, usize)]) -> Result<(), String> {
    for &(name, at) in targets {
        minhook::MinHook::queue_enable_hook(at as *mut c_void).map_err(|e| format!("queue {name} hook: {e:?}"))?;
    }
    minhook::MinHook::apply_queued().map_err(|e| format!("apply queued hooks: {e:?}"))
}

/// Settings and key bindings for SWPML's manager (`swpml_describe` / `swpml_set` / `swpml_get`).
#[cfg(feature = "bind")]
pub mod swpml {
    use std::ffi::{c_char, CStr};
    use std::sync::atomic::{AtomicBool, Ordering};

    pub use super::MANAGED;
    pub use crate::bind::Bind;

    pub enum Value {
        Flag(&'static AtomicBool),
        /// Pressed: `F7`, `Ctrl+Z`.
        Key(&'static Bind),
        /// Held: `Ctrl`, `Shift`, a key.
        Hold(&'static Bind),
    }

    pub struct Setting {
        pub id: &'static str,
        pub label: &'static str,
        /// The manager's tooltip; one line.
        pub tip: &'static str,
        pub value: Value,
        pub section: Option<&'static str>,
        pub depth: u8,
        pub parents: &'static [&'static str],
    }

    /// `<bool|key|hold> <id> <default> <label> | <tooltip>` per setting, plus optional layout
    /// directives (`section <title>`, `indent <id> <depth>`, `requires <id> <parent…>`); a flag's
    /// default is its current value.
    pub fn describe(list: &[Setting]) -> String {
        let mut out = String::new();
        let mut current_section: Option<&'static str> = None;
        for s in list {
            let is_flag = matches!(s.value, Value::Flag(_));
            if is_flag && s.section != current_section {
                current_section = s.section;
                match current_section {
                    Some(title) => out.push_str(&format!("section {title}\n")),
                    None => out.push_str("section -\n"),
                }
            }
            let (kind, default) = match &s.value {
                Value::Flag(f) => ("bool", if f.load(Ordering::Relaxed) { "true" } else { "false" }),
                Value::Key(b) => ("key", b.default_name()),
                Value::Hold(b) => ("hold", b.default_name()),
            };
            let tip = if s.tip.is_empty() { String::new() } else { format!(" | {}", s.tip.replace('\n', " ")) };
            out.push_str(&format!("{kind} {} {default} {}{tip}\n", s.id, s.label));
            if is_flag {
                if s.depth > 0 {
                    out.push_str(&format!("indent {} {}\n", s.id, s.depth));
                }
                if !s.parents.is_empty() {
                    out.push_str(&format!("requires {} {}\n", s.id, s.parents.join(" ")));
                }
            }
        }
        out
    }

    /// # Safety
    /// `id` and `value` are NUL-terminated (or null: ignored).
    pub unsafe fn set(list: &[Setting], id: *const c_char, value: *const c_char) {
        if id.is_null() || value.is_null() {
            return;
        }
        let (id, value) = (CStr::from_ptr(id).to_string_lossy(), CStr::from_ptr(value).to_string_lossy());
        match list.iter().find(|s| s.id == id).map(|s| &s.value) {
            Some(Value::Flag(f)) => {
                if let Ok(v) = value.parse() {
                    f.store(v, Ordering::Relaxed);
                }
            }
            Some(Value::Key(b) | Value::Hold(b)) => {
                b.set(&value);
            }
            None => {}
        }
    }

    /// A flag's current value (its plugin's own UI changes it too); null for the rest.
    /// # Safety
    /// `id` is NUL-terminated (or null).
    pub unsafe fn get(list: &[Setting], id: *const c_char) -> *const c_char {
        if id.is_null() {
            return std::ptr::null();
        }
        let id = CStr::from_ptr(id).to_string_lossy();
        match list.iter().find(|s| s.id == id).map(|s| &s.value) {
            Some(Value::Flag(f)) if f.load(Ordering::Relaxed) => c"true".as_ptr(),
            Some(Value::Flag(_)) => c"false".as_ptr(),
            _ => std::ptr::null(),
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn describe_set_get() {
            static F: AtomicBool = AtomicBool::new(true);
            static C: AtomicBool = AtomicBool::new(true);
            static K: Bind = Bind::new("F9");
            let list = [
                Setting { id: "fly", label: "Flight model", tip: "", value: Value::Flag(&F), section: Some("Flight"), depth: 0, parents: &[] },
                Setting { id: "child", label: "Child", tip: "", value: Value::Flag(&C), section: Some("Flight"), depth: 1, parents: &["fly"] },
                Setting { id: "data", label: "Flight data", tip: "Shows it.", value: Value::Key(&K), section: None, depth: 0, parents: &[] },
            ];
            assert_eq!(
                describe(&list),
                "section Flight\nbool fly true Flight model\nbool child true Child\nindent child 1\nrequires child fly\nkey data F9 Flight data | Shows it.\n"
            );
            unsafe {
                set(&list, c"fly".as_ptr(), c"false".as_ptr());
                set(&list, c"data".as_ptr(), c"Ctrl+F9".as_ptr());
                assert_eq!(CStr::from_ptr(get(&list, c"fly".as_ptr())), c"false");
                assert!(get(&list, c"data".as_ptr()).is_null());
            }
            assert_eq!(K.bracket_label(), "[ctrl+f9]");
        }
    }
}
