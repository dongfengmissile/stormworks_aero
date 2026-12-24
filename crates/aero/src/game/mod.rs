//! In-game integration: detours, the flight loop and the editor/camera hooks (Windows).

#[cfg(feature = "standalone")]
pub(crate) mod midhook;
#[cfg(windows)]
pub(crate) mod drawcap;
#[cfg(windows)]
pub(crate) mod editor;
#[cfg(windows)]
pub(crate) mod flight;
#[cfg(windows)]
pub(crate) mod hooks;
pub(crate) mod lua;
#[cfg(windows)]
pub(crate) mod mechlink;
#[cfg(windows)]
pub(crate) mod watch;
