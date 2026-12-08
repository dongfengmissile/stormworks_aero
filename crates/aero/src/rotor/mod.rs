//! Rotor heads: dynamics beyond `physics::prop` (pure) and their in-game drawing (Windows).


pub mod bladebend;
pub mod bladepose;
pub mod lag;
pub mod stabbar;

#[cfg(windows)]
pub(crate) mod bentblades;
#[cfg(windows)]
pub(crate) mod blur;
