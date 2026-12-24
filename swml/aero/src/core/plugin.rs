//! Plugin paths, kill switches and bootstrap entry (`crate::core::host::start`).

use std::path::{Path, PathBuf};

#[cfg(feature = "standalone")]
use windows_sys::Win32::System::LibraryLoader::GetModuleFileNameW;
#[cfg(not(feature = "standalone"))]
use crate::core::host::win32_min::GetModuleFileNameW;

/// Kill switch: `<dir>/<marker>` file or `<env>=1`, so a crash can be bisected without a rebuild.
pub fn disabled(dir: &Path, marker: &str, env: &str) -> bool {
    std::env::var(env).as_deref() == Ok("1") || dir.join(marker).exists()
}

/// The game's folder (where stormworks64.exe is).
pub fn exe_dir() -> Option<PathBuf> {
    let mut buf = vec![0u16; 1024];
    let len = unsafe { GetModuleFileNameW(std::ptr::null_mut(), buf.as_mut_ptr(), buf.len() as u32) } as usize;
    (len > 0 && len < buf.len()).then(|| PathBuf::from(String::from_utf16_lossy(&buf[..len])).parent().map(Path::to_path_buf))?
}

/// `%APPDATA%/Stormworks` (saved vehicles, standalone settings).
pub fn appdata() -> PathBuf {
    std::env::var_os("APPDATA").map(|a| PathBuf::from(a).join("Stormworks")).unwrap_or_default()
}

/// Initialise the active loader backend (`standalone` or `swml`) and resolve the game's base.
pub fn start(name: &str, game_build: &str, plugin_build: &str) -> Option<PathBuf> {
    crate::core::host::start(name, game_build, plugin_build)
}
