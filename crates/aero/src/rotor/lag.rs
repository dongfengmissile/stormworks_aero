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
/// Hingeless (soft in plane, Bo 105): structural damping plus the in-flight aerodynamic
/// flap-lag damping, about ten percent.
const DAMPING_HINGELESS: f64 = 0.10;
/// Hingeless lag frequency ratio squared (Bo 105: ν_ζ ≈ 0.65).
const NU2_HINGELESS: f64 = 0.42;
/// Lag stops, rad, each blade's lag from its place.
const STOP: f64 = 0.2;
/// Steady lag range, rad (lead stop, lag stop).
const STEADY: (f64, f64) = (-0.05, 0.14);
/// Below this rotor speed (rad/s) the blades rest on their dampers: no lag motion.
const OMEGA_MIN: f64 = 3.0;
/// Low-pass time constant (s) of the air's and Coriolis forcing `f`: quick cyclic and flapping
/// transients do not ring the lag whirls, while the steady 1/rev swing of forward flight and the
/// hub's coupling (ground resonance) pass unfiltered.
const TAU_FORCING: f64 = 0.5;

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
    /// The lag of rotor `p` with `damping` × its hub's own lag damping. None: propellers, tail
    /// rotors (too small and stiff to whirl), and teetering heads (stiff in plane, ν_ζ > 1: no lag
    /// hinge, no ground resonance).
    pub fn of(p: &Prop, damping: f64) -> Option<Params> {
        let r = p.radius;
        if p.propeller || p.tail_rotor || p.blades == 0 || !(r > 0.0) || !(p.chord > 0.0) {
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

/// The airframe's inverse mass at the hub, `inv_m(u, v)`: the hub's velocity change along `u` per
/// unit impulse along `v` (world), from the craft's `mass` (kg) and `inertia` (`Model::inertia`,
/// aero body frame), with the hub at `r` from the centre of mass (world) and `to_aero` turning a
/// world axial vector into the aero frame.
pub fn hub_inv_mass(mass: f64, inertia: [f64; 6], r: V3, to_aero: impl Fn(V3) -> V3) -> impl Fn(V3, V3) -> f64 {
    let [ix, iy, iz, ixy, iyz, ixz] = inertia;
    let (c00, c01, c02) = (iy * iz - iyz * iyz, ixz * iyz - ixy * iz, ixy * iyz - ixz * iy);
    let (c11, c12, c22) = (ix * iz - ixz * ixz, ixy * ixz - ix * iyz, ix * iy - ixy * ixy);
    let det = ix * c00 + ixy * c01 + ixz * c02;
    // Singular or not positive: the principal moments alone.
    let i_inv = if det.is_finite() && det > 1e-12 * ix * iy * iz {
        [[c00 / det, c01 / det, c02 / det], [c01 / det, c11 / det, c12 / det], [c02 / det, c12 / det, c22 / det]]
    } else {
        [[1.0 / ix.max(1.0), 0.0, 0.0], [0.0, 1.0 / iy.max(1.0), 0.0], [0.0, 0.0, 1.0 / iz.max(1.0)]]
    };
    let inv_m_lin = 1.0 / mass.max(1.0);
    move |u: V3, v: V3| -> f64 {
        let tu = to_aero(r.cross(u));
        let tv = to_aero(r.cross(v));
        let row = |k: usize| i_inv[k][0] * tv.x + i_inv[k][1] * tv.y + i_inv[k][2] * tv.z;
        let i_inv_tv = crate::math::v3(row(0), row(1), row(2));
        u.dot(v) * inv_m_lin + tu.dot(i_inv_tv)
    }
}

/// A rotor's cyclic lag, carried from tick to tick (world vectors in the disc plane).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// Cyclic lag Z, rad: each blade lags `Z · r̂` more than the steady lag.
    pub z: V3,
    /// W = Ż + (S/I)·J·v.
    w: V3,
    /// The forcing, low-passed (`TAU_FORCING`).
    f: V3,
    live: bool,
}

impl State {
    /// Advance by `dt` (s) and return the force the blades put on the hub (N, world, in the disc
    /// plane). `spin`: unit vector along the rotor's angular velocity (its plane is the disc's);
    /// `omega` rad/s; `v`: the hub's velocity (m/s, world), held over the step; `f`: the forcing
    /// (`Params::forcing`), held; `steady`: the steady lag (the stops take what is left); `inv_m`:
    /// the airframe's inverse mass at the hub (`hub_inv_mass`), so the hub's sway under the
    /// blades' push this tick is taken in the step, not a tick late (stable at 60 Hz on light
    /// airframes).
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, p: &Params, spin: V3, omega: f64, v: V3, f: V3, steady: f64, dt: f64, inv_m: impl Fn(V3, V3) -> f64) -> V3 {
        if !p.whirls() || !(omega >= OMEGA_MIN) || !(dt > 0.0) || !(spin.len() > 0.5) {
            *self = State::default();
            return V3::ZERO;
        }
        let ax = spin.norm();
        let e1 = (if ax.x.abs() < 0.9 { crate::math::v3(1.0, 0.0, 0.0) } else { crate::math::v3(0.0, 1.0, 0.0) }).reject(ax).norm();
        let e2 = ax.cross(e1);
        let m11 = inv_m(e1, e1).max(0.0);
        let m22 = inv_m(e2, e2).max(0.0);
        let m12_raw = 0.5 * (inv_m(e1, e2) + inv_m(e2, e1));
        let m12_lim = (m11 * m22).sqrt();
        let m12 = if m12_raw.is_finite() { m12_raw.clamp(-m12_lim, m12_lim) } else { 0.0 };
        let c = |a: V3| C::new(a.dot(e1), a.dot(e2));
        let sigma = p.s / p.i;
        let iv = C::I * c(v) * sigma;
        let f_filt = if self.live { self.f + (f - self.f) * (dt / TAU_FORCING).min(1.0) } else { f };
        let f = c(f_filt);
        let (mut z, mut w) = if self.live { (c(self.z), c(self.w)) } else { (C::default(), iv) };
        let nu = p.nu2.max(0.0).sqrt();
        let damp = 2.0 * p.zeta * nu * omega;
        let a = C::new(damp, -2.0 * omega);
        let k = C::new((p.nu2 - 1.0) * omega * omega, -damp * omega);
        // The hub's velocity change from the blades' impulse since the tick began: (N/2)·S·J·ΔW,
        // through the airframe's inverse mass in the disc plane.
        let imp_scale = p.blades as f64 * 0.5 * p.s;
        let m_add = imp_scale * sigma;
        let w0 = w;
        let rhs = |z: C, w: C| {
            let imp = C::I * (w - w0) * imp_scale;
            let dv = C::new(m11 * imp.re + m12 * imp.im, m12 * imp.re + m22 * imp.im);
            let zd = w - iv - C::I * dv * sigma;
            (zd, f - a * zd - k * z)
        };
        // RK4, a few steps per turn of the fastest whirl, stiffened by the hub's coupling.
        let max_inv_m = 0.5 * (m11 + m22 + (m11 - m22).hypot(2.0 * m12));
        let freq_scale = (1.0 + m_add * max_inv_m).sqrt();
        let n = (((1.0 + nu) * omega + damp) * freq_scale * dt / 0.3).ceil().clamp(1.0, 256.0) as usize;
        let h = dt / n as f64;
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
            let imp = C::I * (w - w0) * imp_scale;
            let dv = C::new(m11 * imp.re + m12 * imp.im, m12 * imp.re + m22 * imp.im);
            let zd = w - iv - C::I * dv * sigma;
            let out = zd.re * u.re + zd.im * u.im;
            if out > 0.0 {
                // The hub gives way to the knock too: the outward speed shared with its mass.
                let m_perp = m11 * u.im * u.im - 2.0 * m12 * u.re * u.im + m22 * u.re * u.re;
                w = w - u * (out / (1.0 + m_add * m_perp.max(0.0)));
            }
        }
        if !(z.abs().is_finite() && w.abs().is_finite()) {
            *self = State::default();
            return V3::ZERO;
        }
        *self = State { z: e1 * z.re + e2 * z.im, w: e1 * w.re + e2 * w.im, f: f_filt, live: true };
        let force = C::I * (w - w0) * (imp_scale / dt);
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
        Prop { radius: 4.0, hub: 0.3, chord: 0.25, blades, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(hub), stiffness: 1.0 }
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
        let mut s = State { z: v3(z0, 0.0, 0.0), w: V3::ZERO, f: V3::ZERO, live: true };
        let dt = 1.0 / 60.0;
        for tick in 1..=120 {
            s.step(&p, UP, omega, V3::ZERO, V3::ZERO, 0.0, dt, |_, _| 0.0);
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
            s.step(&p, UP, omega, V3::ZERO, f, 0.0, 1.0 / 60.0, |_, _| 0.0);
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
            let f = s.step(p, UP, omega, v, V3::ZERO, 0.0, tick, |u, v| u.dot(v) / m);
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

    /// A small helicopter in free flight (700 kg, rotor 1.2 m above the centre of mass), the
    /// blades' push held over each 60 Hz tick: a kick to the roll rate sets the blades whirling,
    /// and with the hub's own give taken in the step the whirl dies away and the roll rate settles,
    /// where a hub pushed a tick late (the blades' share of the light airframe's sway) blows up.
    #[test]
    fn small_helicopter_free_flight_is_stable_at_60hz() {
        let (mass, i_roll, i_pitch, h_mast) = (700.0, 150.0, 450.0, 1.2);
        // x forward (roll), y up (the shaft), z across (pitch); the aero frame is the world's.
        let inertia = [i_roll, 400.0, i_pitch, 0.0, 0.0, 0.0];
        let r = v3(0.0, h_mast, 0.0);
        let dt = 1.0 / 60.0;
        for hub in [Hub::Hinged, Hub::Hingeless] {
            let prop = Prop { radius: 3.5, hub: 0.25, chord: 0.22, blades: 4, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(hub), stiffness: 1.0 };
            let p = Params::of(&prop, 1.0).unwrap();
            for omega in [60.0, 100.0] {
                // The blades settled on a still hub, then the airframe kicked into a roll.
                let mut s = State { z: V3::ZERO, w: V3::ZERO, f: V3::ZERO, live: true };
                let (mut vel, mut rate) = (V3::ZERO, v3(0.05, 0.0, 0.0));
                let (mut first, mut last) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
                let ticks = 20 * 60;
                for t in 0..ticks {
                    let f = s.step(&p, UP, omega, vel + rate.cross(r), V3::ZERO, 0.0, dt, hub_inv_mass(mass, inertia, r, |v| v));
                    vel += f * (dt / mass);
                    let tq = r.cross(f);
                    rate += v3(tq.x / inertia[0], tq.y / inertia[1], tq.z / inertia[2]) * dt;
                    assert!(rate.len().is_finite() && rate.len() < 0.5, "{hub:?} Ω {omega}: roll rate {rate:?} at tick {t}");
                    // The roll rate's range over the first and last two seconds.
                    let span = |(lo, hi): (f64, f64)| (lo.min(rate.x), hi.max(rate.x));
                    if t < 2 * 60 {
                        first = span(first);
                    } else if t >= ticks - 2 * 60 {
                        last = span(last);
                    }
                }
                let (first, last) = (first.1 - first.0, last.1 - last.0);
                println!("{hub:?} Ω {omega}: roll rate {:.4} rad/s, swing {first:.2e} -> {last:.2e}", rate.x);
                assert!(rate.x > 0.0 && rate.x < 0.06, "{hub:?} Ω {omega}: {rate:?}");
                assert!(last < 0.2 * first + 1e-6, "{hub:?} Ω {omega}: swing {first} -> {last}");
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
                    s.step(&p, UP, omega, V3::ZERO, force, lag0, 1.0 / 60.0, |_, _| 0.0);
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

    /// A small helicopter (635 kg) holding its attitude with rate-damping cyclic: the disc's
    /// tilt lags the command, the blades' 1/rev drag and Coriolis from the flapping drive the
    /// cyclic lag, and its push on the hub must die away with the roll rate (no limit cycle).
    #[test]
    fn cyclic_gyro_loop_is_stable_for_hinged_and_hingeless() {
        let (mass, i_roll, i_pitch, h, thrust) = (635.0, 250.0, 600.0, 1.0, 6500.0);
        let (r_rot, chord, omega, kd, cone) = (4.31f64, 0.31, 42.0, 0.5, 0.05);
        let inertia = [i_roll, 500.0, i_pitch, 0.0, 0.0, 0.0];
        let r = v3(0.0, h, 0.0);
        let dt = 1.0 / 60.0;
        let tau_flap = 0.1;
        // The air's 1/rev drag torque per rad of the disc's tilt off its command.
        let k_harm = 0.5 * 1.225 * omega * omega * chord * TAU * 0.05 * (r_rot.powi(4) / 4.0);
        for hub in [Hub::Hinged, Hub::Hingeless] {
            let prop = Prop { radius: r_rot, hub: 0.3, chord, blades: 4, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(hub), stiffness: 1.0 };
            let p = Params::of(&prop, 1.0).unwrap();
            let mut s = State::default();
            let (mut vel, mut rate, mut t_flap, mut push) = (V3::ZERO, v3(0.1, 0.0, 0.0), V3::ZERO, V3::ZERO);
            for tick in 0..360 {
                // Tilt the disc to put a moment against the rate: h·T·(UP × t) = −h·T·kd·rate.
                let t_cmd = UP.cross(rate) * kd;
                t_flap += (t_cmd - t_flap) * (dt / tau_flap);
                let f_harm = (t_cmd - t_flap) * (k_harm / p.i);
                let f_cor = UP.cross(t_flap) * (2.0 * omega * omega * cone);
                push = s.step(&p, UP, omega, vel + rate.cross(r), f_harm + f_cor, 0.0, dt, hub_inv_mass(mass, inertia, r, |v| v));
                vel += push * (dt / mass);
                let tq = r.cross(t_flap * thrust + push);
                rate += v3(tq.x / inertia[0], tq.y / inertia[1], tq.z / inertia[2]) * dt;
                assert!(rate.len().is_finite() && rate.len() < 0.5, "{hub:?}: rate {rate:?} at tick {tick}");
            }
            println!("{hub:?}: rate {:.2e} rad/s, push {:.2} N", rate.len(), push.len());
            assert!(rate.len() < 0.01, "{hub:?}: rate {rate:?}");
            assert!(push.len() < 50.0, "{hub:?}: push {push:?}");
        }
    }

    #[test]
    fn teetering_and_propellers_have_no_lag() {
        assert!(Params::of(&rotor(Hub::Teetering, 2), 1.0).is_none());
        assert!(Params::of(&Prop { propeller: true, ..rotor(Hub::Hinged, 3) }, 1.0).is_none());
        assert!(Params::of(&Prop { tail_rotor: true, ..rotor(Hub::Hinged, 3) }, 1.0).is_none());
        // Two blades: steady lag, no whirl.
        let p = Params::of(&rotor(Hub::Hinged, 2), 1.0).unwrap();
        let mut s = State::default();
        assert_eq!(s.step(&p, UP, 30.0, v3(1.0, 0.0, 0.0), v3(1.0, 0.0, 0.0), 0.0, 1.0 / 60.0, |_, _| 0.0), V3::ZERO);
    }
}
