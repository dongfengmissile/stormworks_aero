//! Official SWML Rust template backend (`swml` crate, `api = 4`).
//! Compiled whenever `standalone` is off (both Cargo `--no-default-features --features swml`
//! and SWML's `rust_build.py` community build).

use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::{AtomicPtr, Ordering};

use crate::core::logging::log_line;
use crate::core::state::MODULE_BASE;

pub fn start(name: &str, game_build: &str, plugin_build: &str) -> Option<PathBuf> {
    let dir = swml::mod_dir();
    let base = swml::game::base();
    if base == 0 {
        log_line("swml::game::base() returned 0");
        return None;
    }
    MODULE_BASE.store(base, Ordering::SeqCst);
    log_line(&format!(
        "{name} bootstrap (swml, build {plugin_build}, game {game_build}, base {base:#x})"
    ));
    Some(dir)
}

pub fn log(message: &str) {
    swml::log!("{message}");
}

pub fn set_status(text: &str) {
    swml::status!("{text}");
}

pub fn report_fault() {}

pub fn read_settings(file_name: &str) -> Option<String> {
    let path = swml::mod_dir().join(file_name);
    if let Ok(text) = std::fs::read_to_string(&path) {
        return Some(text);
    }
    std::fs::read_to_string(crate::core::plugin::appdata().join(file_name)).ok()
}

pub fn write_settings(file_name: &str, text: &str) -> Result<(), String> {
    let path = swml::mod_dir().join(file_name);
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, text).map_err(|e| format!("write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, &path).map_err(|e| format!("rename {}: {e}", path.display()))
}

pub fn install_overlay<A: crate::core::overlay::OverlayApp>(app: A) -> Result<(), String> {
    super::swml_overlay::install(app)
}

pub unsafe fn hook_create(_name: &str, _at: usize, _detour: *mut c_void, _slot: &'static AtomicPtr<c_void>) -> Result<(), String> {
    Err("swml installs hooks directly via swml::hook_address!".into())
}

pub unsafe fn hook_enable(_name: &str, _at: usize) -> Result<(), String> {
    Ok(())
}

pub unsafe fn hook_remove(at: usize) {
    let _ = swml::hooks::unhook(at);
}

pub unsafe fn hook_enable_group(_targets: &[(&str, usize)]) -> Result<(), String> {
    Ok(())
}
