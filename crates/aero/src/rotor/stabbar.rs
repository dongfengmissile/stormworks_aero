//! Bell stabilizer bar on teetering heads (UH-1, Bell 204/205): a weighted bar across the mast,
//! turning with the rotor at right angles to the blades. Spinning, it holds its plane in space like
//! a gyroscope, while two dampers on the mast pull it back toward the shaft (`TAU`). Mixing levers
//! on the bar feed its tilt from the shaft to the blades as cyclic, so the disc leans toward the
//! bar's plane by `MIX` of that tilt (in hover a teetering disc follows its cyclic one to one).
//!
//! What it does: a shaft turning at rate q leaves the bar behind by q·TAU at most, and the rotor
//! tilts back against the turn. Faster than 1/TAU the bar is a fixed reference in space: the disc
//! keeps MIX of its attitude whatever the airframe does, which damps roll and pitch and turns the
//! stick's quick response toward an attitude rather than a rate; held for longer, the dampers wash
//! it out and the stick commands a rate again.
//!
//! Left out: the blades' pitching moments fed back through the mixing levers onto the bar, any
//! aerodynamics of the bar (Bell bars have none; Hiller paddles do), the bar's mass and spin on the
//! rotor's own inertia. The pilot's cyclic does not move the bar (Bell mixing).

use crate::math::V3;

/// Time constant of the bar following the shaft with the rotor turning, s: UH-1H τ_B 3.3 s (Bell
/// Helicopter Co. in Talbot & Corliss, NASA TM X-73,254, 1977, table 3). Physically the rotating
/// bar's tilt decays at C/(2I) in the fixed frame (damper C, bar inertia I), whatever the rotor speed.
pub const TAU: f64 = 3.3;
/// Blade cyclic per unit of the bar's tilt from the shaft (the mixing levers): UH-1H K_ℓ 0.16 (same
/// source: bar cyclic K_B/(τ_B s + 1) · body rate, K_B = K_ℓ·τ_B = 0.528 s). A teetering disc
/// follows its cyclic one to one in hover, so this is also the disc's lean per bar tilt.
pub const MIX: f64 = 0.16;
/// Bar stops on the supports: its largest tilt from the shaft, rad. shortcut: an estimate (the
/// UH-1's travel isn't published; the drawn head is built for 10°). A steady roll or pitch faster
/// than STOP/TAU (3°/s) holds the bar on a stop: the bar's cyclic then stays at MIX·STOP.
pub const STOP: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Below this rotor speed (rad/s) the bar no longer holds its plane: the dampers drag it along
/// with the mast within about 0.1 s. shortcut: a spun-down bar resting on its stops.
const HOLD_SPIN: f64 = 6.0;

/// One rotor's bar: its plane's normal (world, unit, on the shaft's side; zero before the first step).
#[derive(Clone, Copy, Debug, Default)]
pub struct Bar {
    pub normal: V3,
}

/// How fast the bar's tilt from the shaft decays at rotor speed `omega` (rad/s), 1/s.
pub fn follow(omega: f64) -> f64 {
    1.0 / TAU + (1.0 - omega.abs() / HOLD_SPIN).max(0.0) * 10.0
}

impl Bar {
    /// Steps the bar by `dt` s with the shaft along `shaft` (world, any length) at rotor speed
    /// `omega` (rad/s). Returns its tilt from the shaft: the normal's part across the shaft (world).
    pub fn step(&mut self, shaft: V3, omega: f64, dt: f64) -> V3 {
        let a = shaft.norm();
        if !(self.normal.dot(a) > 0.5) {
            self.normal = a;
        }
        let k = (follow(omega) * dt).clamp(0.0, 1.0);
        let n = (self.normal + (a - self.normal) * k).norm();
        let mut d = n.reject(a);
        let (len, s) = (d.len(), STOP.sin());
        if len > s {
            d = d * (s / len);
        }
        self.normal = a * (1.0 - d.dot(d)).max(0.0).sqrt() + d;
        d
    }
}

/// The cyclic inputs that add a bar tilt `d` (from `Bar::step`) to the disc's lean, in the units
/// and axes of `PropLive::cyclic`: along the part's cyclic axes `ex`, `ez` (unit, the frame of `d`).
pub fn cyclic(d: V3, ex: V3, ez: V3) -> [f64; 2] {
    let g = MIX / crate::physics::model::CYCLIC_RAD;
    [d.dot(ex) * g, d.dot(ez) * g]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    #[test]
    fn holds_its_plane_then_follows_the_shaft() {
        let mut b = Bar::default();
        let up = v3(0.0, 1.0, 0.0);
        assert!(b.step(up, 30.0, 1.0 / 60.0).len() < 1e-12);
        // The shaft tips 5° toward +x at once: the bar stays, 5° behind it.
        let tipped = v3(5f64.to_radians().sin(), 5f64.to_radians().cos(), 0.0);
        let d = b.step(tipped, 30.0, 1.0 / 60.0);
        assert!((d.len().asin().to_degrees() - 5.0 * (1.0 - 1.0 / (60.0 * TAU))).abs() < 0.05, "{d:?}");
        assert!(d.x < 0.0, "bar left behind, toward −x: {d:?}");
        // After one time constant about 1/e of it is left.
        let mut d = d;
        for _ in 1..(60.0 * TAU) as usize {
            d = b.step(tipped, 30.0, 1.0 / 60.0);
        }
        let left = d.len().asin().to_degrees() / 5.0;
        assert!((left - (-1.0f64).exp()).abs() < 0.02, "{left}");
        // A stopped rotor's bar goes with the mast.
        let mut b = Bar::default();
        b.step(up, 0.0, 1.0 / 60.0);
        for _ in 0..30 {
            b.step(tipped, 0.0, 1.0 / 60.0);
        }
        assert!(b.step(tipped, 0.0, 1.0 / 60.0).len() < 0.01);
    }

    #[test]
    fn stops_hold_it() {
        let mut b = Bar::default();
        b.step(v3(0.0, 1.0, 0.0), 30.0, 1.0 / 60.0);
        let d = b.step(v3(1.0, 1.0, 0.0), 30.0, 1.0 / 60.0);
        assert!((d.len() - STOP.sin()).abs() < 1e-9);
        assert!((b.normal.len() - 1.0).abs() < 1e-9);
    }
}
