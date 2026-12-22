//! Loader boundary: separates the regular injectable DLL backend (`standalone`, works with any
//! DLL injector or SWPML) from the native SWML backend (`swml`).

#[cfg(all(feature = "standalone", feature = "swml"))]
compile_error!("enable either `standalone` or `swml`, not both");
#[cfg(not(any(feature = "standalone", feature = "swml")))]
compile_error!("enable either `standalone` or `swml`");

use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::AtomicPtr;

#[cfg(feature = "standalone")]
pub mod standalone;
#[cfg(feature = "swml")]
pub mod swml;
#[cfg(all(feature = "swml", feature = "bind"))]
mod swml_overlay;

#[cfg(feature = "standalone")]
use standalone as imp;
#[cfg(feature = "swml")]
use swml as imp;

/// Initialise logging, fault reporting and the game's base address. Returns the plugin/mod folder
/// (for kill-switch markers or local fallback), or `None` if the game base cannot be resolved.
pub fn start(name: &str, game_build: &str, plugin_build: &str) -> Option<PathBuf> {
    imp::start(name, game_build, plugin_build)
}

/// Write one diagnostic line to the host's log sink.
pub fn log(message: &str) {
    imp::log(message)
}

/// Report a short status string to the loader UI (SWML mod list; no-op on standalone).
pub fn set_status(text: &str) {
    imp::set_status(text)
}

/// Notify the loader of an internal fault/panic (SWML `report_fault`; no-op on standalone).
pub fn report_fault() {
    imp::report_fault()
}

/// Read a plugin settings file (e.g. `"aero.xml"`). Returns `None` when managed externally (SWPML)
/// or absent.
pub fn read_settings(file_name: &str) -> Option<String> {
    imp::read_settings(file_name)
}

/// Write a plugin settings file atomically. No-op when managed externally (SWPML).
pub fn write_settings(file_name: &str, text: &str) -> Result<(), String> {
    imp::write_settings(file_name, text)
}

/// # Safety
/// `at` and `detour` must be valid function pointers and `slot` must outlive the hook.
pub unsafe fn hook_create(name: &str, at: usize, detour: *mut c_void, slot: &'static AtomicPtr<c_void>) -> Result<(), String> {
    imp::hook_create(name, at, detour, slot)
}

/// # Safety
/// `at` must have been created by [`hook_create`].
pub unsafe fn hook_enable(name: &str, at: usize) -> Result<(), String> {
    imp::hook_enable(name, at)
}

/// # Safety
/// `at` must have been created by [`hook_create`].
pub unsafe fn hook_remove(at: usize) {
    imp::hook_remove(at)
}

/// # Safety
/// Every entry in `targets` must have been created by [`hook_create`].
pub unsafe fn hook_enable_group(targets: &[(&str, usize)]) -> Result<(), String> {
    imp::hook_enable_group(targets)
}
