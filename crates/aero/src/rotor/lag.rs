//! Rotor blade lead-lag: each blade swings in the disc plane about its lag hinge (articulated and
//! coaxial heads) or its soft root (hingeless), held by the spin's pull and its damper.
//!
//! - Steady lag: the air's torque against the centrifugal pull at the hinge (`Params::steady`).
//! - Cyclic lag (three or more blades): the blades' first harmonic in the fixed frame, a vector
//!   `Z` in the disc plane (each blade lags `ζ0 + Z · r̂` at its radial direction r̂). It whirls at
//!   (1 ± ν)Ω, and it carries the rotor's centre of mass off the shaft, so it pushes the hub round
//!   and the hub's motion drives it back: with a soft airframe (on the ground, the landing gear)
//!   the slow (regressive) whirl can feed on an airframe mode and grow, ground resonance (Coleman &
//!   Feingold, NACA TR 1351; Johnson, Helicopter Theory ch. 12). Both the lag damping and the
//!   airframe's own are needed to hold it. Forward flight drives it at 1/rev (the blades' drag
//!   changes round the disc, and flapping blades speed up and slow down: Coriolis).
//!
//! Multiblade coordinates (Johnson): with ψ the blade azimuth in the spin's direction, J the
//! quarter turn in the spin's direction (`spin × ·`), ζ1 = ζ1c + iζ1s and hub in-plane
//! acceleration a, the blades' equation `ζ̈ + Cζ̇ + ν²Ω²ζ = (S/I)·a·t̂ + M/I` becomes
//! `Z̈ + (C − 2ΩJ)Ż + ((ν² − 1)Ω² − CΩJ)Z = −(S/I)·J·a + F`, and the blades push the hub with
//! `(N/2)·S·J·Z̈`. It is integrated in `W = Ż + (S/I)·J·v` (v the hub's velocity), so the airframe
//! hands over its velocity, which the game has exact each tick, rather than an acceleration by
//! differences. Left out: the blades' share of the hub's own inertia ((N/2)·S²/I·a, about 40 % of
//! the blades' mass, as if the rotor were that much heavier), two-bladed rotors (not isotropic:
//! steady lag only), collective and differential lag modes (no hub force), and the drive train.

use crate::math::V3;
use crate::physics::prop::{Hub, Prop};
use std::f64::consts::TAU;
use std::ops::{Add, Mul, Sub};

/// Articulated and coaxial heads at 100 % lag damping: damping ratio of the blade's lag mode
/// (rotating frame), the hydraulic dampers. shortcut: an estimate; it holds the regressive whirl
/// on an airframe of 50 times the blades' mass with 5 % damping of its own (`tests`).
const DAMPING_ARTICULATED: f64 = 0.25;
/// Hingeless (soft in plane, Bo 105): structural and aerodynamic damping only, a few percent.
const DAMPING_HINGELESS: f64 = 0.03;
/// Hingeless lag frequency ratio squared (Bo 105: ν_ζ ≈ 0.65).
const NU2_HINGELESS: f64 = 0.42;
/// Lag stops, rad, each blade's lag from its place.
const STOP: f64 = 0.2;
/// Steady lag range, rad (lead stop, lag stop).
const STEADY: (f64, f64) = (-0.05, 0.14);
/// Below this rotor speed (rad/s) the blades rest on their dampers: no lag motion.
const OMEGA_MIN: f64 = 3.0;

/// One rotor's lag: blade count, ν² (lag frequency over Ω, squared), damping ratio, the blade's
/// inertia I (kg·m²) and first moment S (kg·m) about its lag hinge, and its mass (kg).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub blades: u32,
    pub nu2: f64,
    pub zeta: f64,
    pub i: f64,
    pub s: f64,
    pub mass: f64,
}

impl Params {
    /// The lag of rotor `p` with `damping` × its hub's own lag damping. None: propellers, and
    /// teetering heads (stiff in plane, ν_ζ > 1: no lag hinge, no ground resonance).
    pub fn of(p: &Prop, damping: f64) -> Option<Params> {
        let r = p.radius;
        if p.propeller || p.blades == 0 || !(r > 0.0) || !(p.chord > 0.0) {
            return None;
        }
        // A uniform blade from the hinge out, of the flight model's Lock-number mass
        // (`prop::LOCK_NUMBER`: I_b = ρ·a·c·R⁴/γ about the shaft, m = 3·I_b/R²).
        let e = (0.035 * r).clamp(0.2, 0.4).min(0.5 * r);
        let mass = 3.0 * 1.225 * TAU * p.chord * r * r / crate::physics::prop::LOCK_NUMBER;
        let l = r - e;
        let (i, s) = (mass * l * l / 3.0, mass * l / 2.0);
        let (nu2, zeta) = match Hub::of(p.hub_type).dynamics() {
            Hub::Teetering => return None,
            Hub::Hingeless => (NU2_HINGELESS, DAMPING_HINGELESS),
            // The spin's pull at a hinge e out: ν² = e·S/I = 1.5·e/(R − e).
            _ => (e * s / i, DAMPING_ARTICULATED),
        };
        Some(Params { blades: p.blades, nu2, zeta: zeta * damping.max(0.0), i, s, mass })
    }

    /// Every blade's steady lag (rad, + behind) under the air's torque `torque` (N·m, whole rotor,
    /// > 0 against the spin) at `omega` rad/s, on the stops.
    pub fn steady(&self, torque: f64, omega: f64) -> f64 {
        if omega > 1.0 {
            (torque / self.blades as f64 / (self.nu2 * omega * omega * self.i)).clamp(STEADY.0, STEADY.1)
        } else {
            0.0
        }
    }

    /// Whether the cyclic lag is simulated (three or more blades).
    pub fn whirls(&self) -> bool {
        self.blades >= 3
    }

    /// What drives the cyclic lag in flight, rad/s² (`State::step`'s `f`): `harm`, the air's first
    /// harmonic of each blade's torque (`prop::PropForce::lag_harm`), and Coriolis from flapping:
    /// coning `cone` (rad) and the tip-path plane's tilt `flap` (each blade flaps `flap · r̂` up,
    /// rad), with `spin` the unit vector along the rotor's angular velocity.
    pub fn forcing(&self, harm: V3, spin: V3, omega: f64, cone: f64, flap: V3) -> V3 {
        // A blade flapping up comes in toward the shaft and speeds up (leads): −2Ω·β·β̇ per blade,
        // whose first harmonic is 2Ω²·β0·J·β1.
        harm * (1.0 / self.i) + spin.cross(flap) * (2.0 * omega * omega * cone)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct C {
    re: f64,
    im: f64,
}

impl C {
    const I: C = C { re: 0.0, im: 1.0 };
    fn new(re: f64, im: f64) -> C {
        C { re, im }
    }
    fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
}

impl Add for C {
    type Output = C;
    fn add(self, o: C) -> C {
        C::new(self.re + o.re, self.im + o.im)
    }
}

impl Sub for C {
    type Output = C;
    fn sub(self, o: C) -> C {
        C::new(self.re - o.re, self.im - o.im)
    }
}

impl Mul for C {
    type Output = C;
    fn mul(self, o: C) -> C {
        C::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
}

impl Mul<f64> for C {
    type Output = C;
    fn mul(self, k: f64) -> C {
        C::new(self.re * k, self.im * k)
    }
}

/// A rotor's cyclic lag, carried from tick to tick (world vectors in the disc plane).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// Cyclic lag Z, rad: each blade lags `Z · r̂` more than the steady lag.
    pub z: V3,
    /// W = Ż + (S/I)·J·v.
    w: V3,
    live: bool,
}

impl State {
    /// Advance by `dt` (s) and return the force the blades put on the hub (N, world, in the disc
    /// plane). `spin`: unit vector along the rotor's angular velocity (its plane is the disc's);
    /// `omega` rad/s; `v`: the hub's velocity (m/s, world), held over the step; `f`: the forcing
    /// (`Params::forcing`), held; `steady`: the steady lag (the stops take what is left).
    pub fn step(&mut self, p: &Params, spin: V3, omega: f64, v: V3, f: V3, steady: f64, dt: f64) -> V3 {
        if !p.whirls() || !(omega >= OMEGA_MIN) || !(dt > 0.0) || !(spin.len() > 0.5) {
            *self = State::default();
            return V3::ZERO;
        }
        let ax = spin.norm();
        let e1 = (if ax.x.abs() < 0.9 { crate::math::v3(1.0, 0.0, 0.0) } else { crate::math::v3(0.0, 1.0, 0.0) }).reject(ax).norm();
        let e2 = ax.cross(e1);
        let c = |a: V3| C::new(a.dot(e1), a.dot(e2));
        let sigma = p.s / p.i;
        let iv = C::I * c(v) * sigma;
        let f = c(f);
        let (mut z, mut w) = if self.live { (c(self.z), c(self.w)) } else { (C::default(), iv) };
        let nu = p.nu2.max(0.0).sqrt();
        let damp = 2.0 * p.zeta * nu * omega;
        let a = C::new(damp, -2.0 * omega);
        let k = C::new((p.nu2 - 1.0) * omega * omega, -damp * omega);
        let rhs = |z: C, w: C| {
            let zd = w - iv;
            (zd, f - a * zd - k * z)
        };
        // RK4, a few steps per turn of the fastest whirl.
        let n = (((1.0 + nu) * omega + damp) * dt / 0.3).ceil().clamp(1.0, 256.0) as usize;
        let h = dt / n as f64;
        let w0 = w;
        for _ in 0..n {
            let (k1z, k1w) = rhs(z, w);
            let (k2z, k2w) = rhs(z + k1z * (0.5 * h), w + k1w * (0.5 * h));
            let (k3z, k3w) = rhs(z + k2z * (0.5 * h), w + k2w * (0.5 * h));
            let (k4z, k4w) = rhs(z + k3z * h, w + k3w * h);
            z = z + (k1z + k2z * 2.0 + k3z * 2.0 + k4z) * (h / 6.0);
            w = w + (k1w + k2w * 2.0 + k3w * 2.0 + k4w) * (h / 6.0);
        }
        // The stops: the blades go no further and lose the speed that took them there (the
        // hub takes the knock).
        let room = (STOP - steady.abs()).max(0.05);
        let len = z.abs();
        if len > room {
            let u = z * (1.0 / len);
            z = u * room;
            let zd = w - iv;
            let out = zd.re * u.re + zd.im * u.im;
            if out > 0.0 {
                w = w - u * out;
            }
        }
        if !(z.abs().is_finite() && w.abs().is_finite()) {
            *self = State::default();
            return V3::ZERO;
        }
        *self = State { z: e1 * z.re + e2 * z.im, w: e1 * w.re + e2 * w.im, live: true };
        let force = C::I * (w - w0) * (p.blades as f64 * 0.5 * p.s / dt);
        // At most the whirl of blades on their stops (and a knock as they reach them).
        let cap = 2.0 * p.blades as f64 * p.s * STOP * omega * omega;
        let force = if force.abs() > cap { force * (cap / force.abs()) } else { force };
        e1 * force.re + e2 * force.im
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    fn rotor(hub: Hub, blades: u32) -> Prop {
        Prop { radius: 4.0, hub: 0.3, chord: 0.25, blades, foil: 4, propeller: false, hub_type: Some(hub), stiffness: 1.0 }
    }

    const UP: V3 = v3(0.0, 1.0, 0.0);

    /// Undamped, hub held: the cyclic lag is the sum of two whirls at (1 + ν)Ω and (1 − ν)Ω in
    /// the spin's direction (Coleman), from a start with every blade still.
    #[test]
    fn cyclic_lag_whirls_at_one_plus_and_minus_nu() {
        let p = Params::of(&rotor(Hub::Hinged, 4), 0.0).unwrap();
        let nu = p.nu2.sqrt();
        let omega = 30.0;
        let z0 = 0.05;
        // Z along x with Ż = 0 (W = Ż with the hub still).
        let mut s = State { z: v3(z0, 0.0, 0.0), w: V3::ZERO, live: true };
        let dt = 1.0 / 60.0;
        for tick in 1..=120 {
            s.step(&p, UP, omega, V3::ZERO, V3::ZERO, 0.0, dt);
            let t = tick as f64 * dt;
            // z(t) = A·e^{i(1+ν)Ωt} + B·e^{i(1−ν)Ωt}, A + B = z0, (1+ν)A + (1−ν)B = 0.
            let (a, b) = (-(1.0 - nu) / (2.0 * nu) * z0, (1.0 + nu) / (2.0 * nu) * z0);
            let (p1, p2) = ((1.0 + nu) * omega * t, (1.0 - nu) * omega * t);
            let want = C::new(a * p1.cos() + b * p2.cos(), a * p1.sin() + b * p2.sin());
            // The quarter turn in the spin's direction about +y takes x to y × x = −z.
            let got = C::new(s.z.x, -s.z.z);
            assert!((got - want).abs() < 2e-3 * z0, "t {t:.3}: {got:?} vs {want:?}");
        }
    }

    /// A steady push settles where the spring holds it: Z = F / ((ν² − 1)Ω² − iCΩ).
    #[test]
    fn steady_forcing_settles() {
        let p = Params::of(&rotor(Hub::Hingeless, 4), 1.0).unwrap();
        let omega = 35.0;
        let f = v3(2.0, 0.0, 0.0);
        let mut s = State::default();
        for _ in 0..60 * 60 {
            s.step(&p, UP, omega, V3::ZERO, f, 0.0, 1.0 / 60.0);
        }
        let damp = 2.0 * p.zeta * p.nu2.sqrt() * omega;
        let k = C::new((p.nu2 - 1.0) * omega * omega, -damp * omega);
        let den = k.re * k.re + k.im * k.im;
        let want = C::new(2.0 * k.re / den, -2.0 * k.im / den);
        let got = C::new(s.z.x, -s.z.z);
        assert!((got - want).abs() < 1e-3 * want.abs(), "{got:?} vs {want:?}");
    }

    /// An isotropic airframe mode at the hub (mass `m`, `freq` Hz, damping ratio `zeta`), stepped
    /// as the game does: the blades' force held over each tick of `tick` s, the airframe in three
    /// substeps (semi-implicit Euler), from a nudge small enough to stay off the lag stops.
    /// Returns the hub's sway amplitude over the last two seconds over the first two's.
    fn grow(p: &Params, omega: f64, m: f64, freq: f64, zeta: f64, tick: f64, secs: f64) -> f64 {
        let k = m * (TAU * freq).powi(2);
        let c = 2.0 * zeta * (k * m).sqrt();
        let (mut x, mut v) = (V3::ZERO, v3(1e-7, 0.0, 0.0));
        let mut s = State::default();
        let (mut first, mut last) = (0.0f64, 0.0f64);
        let n = (secs / tick).round() as usize;
        for i in 0..n {
            let f = s.step(p, UP, omega, v, V3::ZERO, 0.0, tick);
            for _ in 0..3 {
                let h = tick / 3.0;
                v += (f - x * k - v * c) * (h / m);
                x += v * h;
            }
            let t = i as f64 * tick;
            if t < 2.0 {
                first = first.max(x.len());
            } else if t > secs - 2.0 {
                last = last.max(x.len());
            }
        }
        last / first
    }

    /// Ground resonance: the regressive whirl, (1 − ν)Ω, on an airframe mode at the same
    /// frequency (100 times the blades' mass, 5 % damping) grows without a lag damper, and the
    /// articulated damper holds it. Growth rates as the blades simulated one by one in their own
    /// frame give (checked once in Python): 0.37/s bare at the crossing.
    #[test]
    fn ground_resonance_needs_the_lag_damper() {
        let freq = 2.0;
        let bare = Params::of(&rotor(Hub::Hinged, 4), 0.0).unwrap();
        let damped = Params::of(&rotor(Hub::Hinged, 4), 1.0).unwrap();
        let omega = TAU * freq / (1.0 - bare.nu2.sqrt());
        let m = 100.0 * 4.0 * bare.mass;
        let g0 = grow(&bare, omega, m, freq, 0.05, 1.0 / 60.0, 20.0);
        let g1 = grow(&damped, omega, m, freq, 0.05, 1.0 / 60.0, 20.0);
        println!("blade {:.1} kg, ν {:.3}, Ω {omega:.1} rad/s: sway ×{g0:.2} bare, ×{g1:.4} damped", bare.mass, bare.nu2.sqrt());
        assert!(g0 > 100.0, "{g0}");
        assert!(g1 < 0.1, "{g1}");
        // Away from the crossing the bare rotor is stable (only the airframe's damping at work).
        assert!(grow(&bare, 0.5 * omega, m, freq, 0.05, 1.0 / 60.0, 20.0) < 0.1);
    }

    /// The game's 60 Hz ticks (the force held over each, the velocity sampled at its start) grow
    /// or damp it about as finely stepped coupling does.
    #[test]
    fn sixty_hertz_coupling_matches_fine_steps() {
        let freq = 2.0;
        for (damping, hub) in [(0.0, Hub::Hinged), (0.3, Hub::Hinged), (1.0, Hub::Hingeless)] {
            let p = Params::of(&rotor(hub, 4), damping).unwrap();
            for scale in [0.9, 1.0, 1.1] {
                let omega = scale * TAU * freq / (1.0 - p.nu2.sqrt());
                let m = 20.0 * 4.0 * p.mass;
                let coarse = grow(&p, omega, m, freq, 0.03, 1.0 / 60.0, 12.0).ln() / 10.0;
                let fine = grow(&p, omega, m, freq, 0.03, 1.0 / 1200.0, 12.0).ln() / 10.0;
                println!("{hub:?} damping {damping} Ω ×{scale}: growth {coarse:+.3}/s at 60 Hz, {fine:+.3}/s fine");
                assert!((coarse - fine).abs() < 0.1 + 0.25 * fine.abs(), "{coarse} vs {fine}");
            }
        }
    }

    /// In hover the cyclic lag is nil; in forward flight the blades' drag round the disc and their
    /// flapping swing them about a degree once a turn (real rotors: about ±1°).
    #[test]
    fn forward_flight_swings_the_blades_a_little() {
        for hub in [Hub::Hinged, Hub::Hingeless] {
            let prop = rotor(hub, 4);
            let p = Params::of(&prop, 1.0).unwrap();
            let omega = 50.0;
            for speed in [0.0, 25.0, 50.0] {
                let f = crate::physics::prop::PropFlow { axis: UP, spin: 1.0, omega, pitch: 8f64.to_radians(), cyclic: V3::ZERO, air: v3(0.0, 0.0, -speed), rate: V3::ZERO, rho: 1.225, a: 340.0 };
                let (o, _) = prop.trim(&f, false);
                let cone = prop.coning(o.thrust, omega, 9.81);
                let flap = o.axis.reject(UP) * (-1.0 / o.axis.dot(UP));
                let force = p.forcing(o.lag_harm, UP, omega, cone, flap);
                let air = p.forcing(o.lag_harm, UP, omega, 0.0, V3::ZERO);
                let lag0 = p.steady(o.torque, omega);
                let mut s = State::default();
                for _ in 0..600 {
                    s.step(&p, UP, omega, V3::ZERO, force, lag0, 1.0 / 60.0);
                }
                let amp = s.z.len().to_degrees();
                println!(
                    "{hub:?} {speed} m/s: steady {:.2}°, 1/rev ±{amp:.2}° (air {:.1}, Coriolis {:.1} rad/s²; cone {:.1}°, flap {:.1}°)",
                    lag0.to_degrees(),
                    air.len(),
                    (force - air).len(),
                    cone.to_degrees(),
                    flap.len().to_degrees()
                );
                if speed == 0.0 {
                    assert!(amp < 0.05, "{amp}");
                } else {
                    assert!(amp > 0.05 && amp < 3.0, "{amp}");
                }
            }
        }
    }

    #[test]
    fn teetering_and_propellers_have_no_lag() {
        assert!(Params::of(&rotor(Hub::Teetering, 2), 1.0).is_none());
        assert!(Params::of(&Prop { propeller: true, ..rotor(Hub::Hinged, 3) }, 1.0).is_none());
        // Two blades: steady lag, no whirl.
        let p = Params::of(&rotor(Hub::Hinged, 2), 1.0).unwrap();
        let mut s = State::default();
        assert_eq!(s.step(&p, UP, 30.0, v3(1.0, 0.0, 0.0), v3(1.0, 0.0, 0.0), 0.0, 1.0 / 60.0), V3::ZERO);
    }
}
