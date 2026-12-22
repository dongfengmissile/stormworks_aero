//! Rotor heads: dynamics beyond `physics::prop` (pure) and their in-game drawing (Windows).

#[cfg(any(windows, test))]
pub(crate) mod audio;
pub mod bladebend;
pub mod bladepose;
pub mod hubmodel;
pub mod lag;
pub mod propport;
pub mod spiralshader;
pub mod stabbar;

#[cfg(windows)]
pub(crate) mod bentblades;
#[cfg(windows)]
pub(crate) mod blur;
#[cfg(windows)]
pub(crate) mod coaxport;
#[cfg(windows)]
pub(crate) mod hubdraw;
#[cfg(windows)]
pub(crate) mod paintpick;
