//! Modular jet engine catalog, topology solver, dual-spool Brayton simulation,
//! runtime Lua/flight bridge, 3D audio, multiplayer sync, and shared snapshots.

pub mod audio;
#[cfg(any(windows, test))]
pub(crate) mod blast;
#[cfg(windows)]
pub mod bridge;
pub mod catalog;
pub mod draw;
pub mod graph;
pub mod inventory;
pub mod net;
#[cfg(any(windows, test))]
pub(crate) mod particles;
#[cfg(any(windows, test))]
mod runtime_cache;
pub mod sim;
pub mod snap;
