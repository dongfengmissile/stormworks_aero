//! Stormworks aerodynamics plugin: a FAR-style (Ferram Aerospace Research) voxel
//! aerodynamics model and workbench analysis menu.
//!
//! Platform-independent core (tested on the host): the `pub mod`s below. Windows-only plugin
//! (`#[cfg(windows)]`): bootstrap, game hooks, ImGui overlay.

#![allow(non_snake_case)] // crate name matches the DLL name

pub use stormworks_core::{defs, joints, math, pose, shape, vehicle, voxel, xml};
#[cfg(windows)]
use stormworks_core::{fault, hook, logging, markhooks, memory, offsets, paint, state};
#[cfg(all(windows, feature = "logging"))]
use stormworks_core::hang;

// Platform-independent (host-tested) modules are `pub`; Windows-only ones are `pub(crate)` inside
// their group, behind `#[cfg(windows)]`.
/// Aerodynamic models: voxel body, wing panels, blade-element props, the analysed vehicle.
pub mod physics;
/// Rotor heads beyond the blade elements: lead-lag, stabilizer bar, blade pose and bending, and
/// the in-game drawing of heads and blades.
pub mod rotor;
/// Visual aerodynamic effects (condensation, vapour, wakes) and their shaders.
pub mod fx;
/// In-game wing flexibility runtime: shadow VBO bending, dynamic component transforms, wheel/collision flex.
#[cfg(windows)]
pub(crate) mod flex;
/// The seated player's g-tolerance and its in-game effects.
pub mod pilot;
/// In-game integration: hooks, the flight loop, editor tick, watch camera.
pub mod game;
/// Modular jet engine simulation, topology solver, and VFX/audio snapshots.
pub mod modjet;
/// Workbench analysis window, toolbar and widgets.
pub mod gui;
pub mod marks;
pub mod settings;

#[cfg(windows)]
mod plugin;

#[cfg(all(windows, not(feature = "standalone")))]
pub use plugin::PARTS;
