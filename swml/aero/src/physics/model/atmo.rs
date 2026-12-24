//! Atmosphere, viscosity/Reynolds, jet/fan/turboshaft lapse curves, ground effect, and step timing.

use crate::math::V3;
use crate::physics::body::Flow;
use crate::physics::wing::skin_friction;

pub const G: f64 = 9.81;

/// Physics step from the last move: Bullet integrates `x += v·dt` with the post-step velocity, so
/// dt = Δx·v / |v|². Kept only when moving and plausible, then filtered; the previous value otherwise.
pub fn measure_step(dt: f64, dx: V3, v: V3) -> f64 {
    let v2 = v.dot(v);
    if v2 < 4.0 {
        return dt; // under 2 m/s the ratio is noise
    }
    let raw = dx.dot(v) / v2;
    if (0.002..0.25).contains(&raw) {
        dt + (raw - dt) * 0.2
    } else {
        dt
    }
}

/// Ground effect factor on induced drag (McCormick): φ = (16h/b)² / (1 + (16h/b)²) for a wing of span `b`
/// at height `h` above the surface; the wing behaves as if its aspect ratio were AR/φ.
pub fn ground_effect(h: f64, span: f64) -> f64 {
    if !(h.is_finite() && span > 0.0) {
        return 1.0;
    }
    let x = (16.0 * h.max(0.0) / span).powi(2);
    x / (1.0 + x)
}


/// International Standard Atmosphere (troposphere + lower stratosphere).
#[derive(Clone, Copy, Debug)]
pub struct Atmo {
    pub rho: f64,
    pub temp: f64,
    pub a: f64,
    pub gamma: f64,
}

/// A jet's full-throttle thrust at `mach` and altitude over its thrust standing still at sea level:
/// the installed thrust lapse of an afterburning turbojet, Mattingly, Heiser & Pratt, Aircraft
/// Engine Design 2nd ed. eq. 2.55a. θ0, δ0: total temperature and pressure over sea level's.
/// shortcut: throttle ratio 1.05, the middle of the book's 1.0 to 1.08 for fighters.
pub fn jet_thrust_lapse(mach: f64, alt: f64) -> f64 {
    const TR: f64 = 1.05;
    let (theta0, delta0) = ram_ratios(mach, alt);
    let hot = if theta0 > TR { 1.5 * (theta0 - TR) / theta0 } else { 0.0 };
    (delta0 * (1.0 - 0.3 * (theta0 - 1.0) - 0.1 * mach.sqrt() - hot)).max(0.0)
}

/// The same for the large intake's fan: a high bypass turbofan, eq. 2.53 of the same book.
/// shortcut: the book fits it to Mach 0.9; past that it keeps falling, to nothing near Mach 1.5.
pub fn fan_thrust_lapse(mach: f64, alt: f64) -> f64 {
    const TR: f64 = 1.05;
    let (theta0, delta0) = ram_ratios(mach, alt);
    let hot = if theta0 > TR { 3.0 * (theta0 - TR) / (1.5 + mach) } else { 0.0 };
    (delta0 * (1.0 - 0.49 * mach.sqrt() - hot)).max(0.0)
}

/// A turboshaft's air mass flow at `mach` and altitude over sea-level static: corrected flow
/// ṁ·√θ0/δ0 held (fixed corrected spool speed), so ṁ ∝ δ0/√θ0. Shaft power follows it; unlike a
/// jet's net thrust there is no ram drag, so forward speed adds a little.
/// shortcut: specific work held too (turbine entry temperature rising with θ0 is ignored).
pub fn turboshaft_flow_lapse(mach: f64, alt: f64) -> f64 {
    let (theta0, delta0) = ram_ratios(mach, alt);
    delta0 / theta0.max(1e-9).sqrt()
}

/// Total temperature and pressure at the engine face over sea-level static (θ0, δ0).
fn ram_ratios(mach: f64, alt: f64) -> (f64, f64) {
    let (at, sl) = (atmosphere(alt), atmosphere(0.0));
    let theta = at.temp / sl.temp;
    let ram = 1.0 + 0.2 * mach * mach;
    (theta * ram, at.rho / sl.rho.max(1e-9) * theta * ram.powf(3.5))
}

/// The flow a slender body of length `len` sees.
pub(super) fn body_flow(mach: f64, re_m: f64, len: f64) -> Flow {
    let re = re_m * len;
    Flow { mach, reynolds_per_m: re_m, pseudo_knudsen: mach / (re + mach), cf: skin_friction(re, mach) }
}

pub fn atmosphere(alt: f64) -> Atmo {
    // Density: Stormworks' own curve (air_density_ratio 0x2B8F90), sea-level value from the game's settings.
    let ratio = if alt > 40_000.0 { 0.0 } else { (1.0 - alt.max(-1000.0) * 2.241_379_3e-5).max(0.0).powf(5.359_502_3) };
    let rho = f64::from_bits(SEA_LEVEL_RHO.load(std::sync::atomic::Ordering::Relaxed)) * ratio;
    // Temperature (speed of sound, viscosity): the game has none, so Earth's ISA.
    let h = alt.clamp(-500.0, 20000.0);
    let t = if h < 11000.0 { 288.15 - 0.0065 * h } else { 216.65 };
    Atmo { rho, temp: t, a: (1.4 * 287.05 * t).sqrt(), gamma: 1.4 }
}

/// Sea-level air density, kg/m³ (the game's `air_density` setting, read in flight; f64 bits).
pub static SEA_LEVEL_RHO: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0x3FF3_9999_9999_999A); // 1.225

/// Sutherland viscosity at FAR's reference (wall-ish) temperature for this Mach.
pub(super) fn reynolds_per_m(at: &Atmo, mach: f64) -> f64 {
    let g = at.gamma;
    let t_ref = at.temp * (1.0 + 0.032 * mach * mach + 0.58 * 0.843 * 0.5 * (g - 1.0) * mach * mach);
    let mu = 1.7894e-5 * (288.16 + 110.0) / (t_ref + 110.0) * (t_ref / 288.16).powf(1.5);
    at.rho * mach * at.a / mu
}

