//! Shared by the Stormworks plugins (aero, mechanisms): the game's part definitions and vehicle
//! files, voxels and collision shapes, the joint tree and its poses. Platform independent, tested
//! on the host.
pub mod addrs;
pub mod canvas2d;
pub mod defs;
pub mod hostsync;
pub mod joints;
pub mod marks;
pub mod math;
pub mod pose;
pub mod resolve;
pub mod shape;
pub mod trailer;
pub mod vehicle;
pub mod voxel;
pub mod xml;
#[cfg(windows)]
pub mod fault;
#[cfg(all(windows, feature = "logging"))]
pub mod hang;
#[cfg(windows)]
pub mod hook;
#[cfg(windows)]
pub mod logging;
#[cfg(windows)]
pub mod memory;
#[cfg(windows)]
pub mod state;
#[cfg(windows)]
pub mod editor;
#[cfg(windows)]
pub mod markhooks;
#[cfg(windows)]
pub mod offsets;
#[cfg(windows)]
pub mod steamnet;
#[cfg(windows)]
pub mod paint;
#[cfg(windows)]
pub mod toolbar;
#[cfg(windows)]
pub mod ui_pass;
#[cfg(windows)]
pub mod unload;
#[cfg(windows)]
pub mod host;
#[cfg(windows)]
pub mod plugin;
#[cfg(all(windows, any(feature = "bind", not(feature = "standalone"))))]
pub mod bind;
#[cfg(all(windows, any(feature = "bind", not(feature = "standalone"))))]
pub mod overlay;
