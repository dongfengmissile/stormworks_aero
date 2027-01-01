//! Workbench UI: the F7 analysis window, toolbar, widgets and the voxel view.

pub mod view;
#[cfg(any(windows, test))]
pub(crate) mod icons;
#[cfg(windows)]
pub(crate) mod overlay;
#[cfg(windows)]
pub(crate) mod toolbar;
#[cfg(windows)]
pub(crate) mod widgets;
