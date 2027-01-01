//! Blade-element propellers and rotors: each blade's lift and drag from its speed, pitch and
//! the air at the hub, averaged over a turn (blades spin far faster than a physics step).
//!
//! Inflow is one mean induced velocity over the disc (uniform-inflow blade element, as real-time
//! rotor simulations use), with Prandtl tip loss on the lift. Its quasi-steady value comes from
//! Johnson's model (NASA TP-2005-213477, tables 3 and 4): momentum theory in climb, forward
//! flight and the windmill brake state, a cubic bridge through ideal autorotation, and optionally
//! the vortex ring state increment that makes descent at 0.45..1.5 v_h unstable. Live, the
//! inflow follows it with Johnson's first-order lag, τ = 0.7·2πR / v_h.
//!
//! Rotors flap: the in-plane moment a rigid disc would feel (lift asymmetry, cyclic) becomes a
//! tilt of the thrust, about 90° later in the turn; a stiff hub passes a spring moment on.
//! Propellers are rigid and keep the whole moment (P-factor).

use std::f64::consts::PI;

use crate::math::V3;
use crate::physics::wing::{skin_friction, AEROFOILS};

pub const PROPELLER_FOIL: usize = 2; // NACA 2412
pub const ROTOR_FOIL: usize = 4; // NACA 0012

/// Rotor geometry.
#[derive(Clone, Copy, Debug)]
pub struct Prop {
    /// Tip radius and blade root radius, m.
    pub radius: f64,
    pub hub: f64,
    /// Blade chord, m (constant).
    pub chord: f64,
    pub blades: u32,
    /// Index into `AEROFOILS`.
    pub foil: usize,
    /// Propeller: twisted to a constant-pitch helix through the 0.75 R angle, rigid hub.
    /// Rotor (false): linearly twisted blades (`ROTOR_TWIST`) that flap.
    pub propeller: bool,
    /// Tail rotor: untwisted rotor blades, so pitch either way thrusts alike.
    pub tail_rotor: bool,
    /// Pitch-flap coupling tan δ₃: a blade flapped up by β loses `delta3 · β` of pitch (0: none).
    pub delta3: f64,
    /// Rotor hub type (None: auto, `Prop::hub_spring`).
    pub hub_type: Option<Hub>,
    /// Blade bending stiffness, x a typical blade's (`marks::BLADE_STIFFNESS_RANGE`): a hingeless
    /// hub's spring, and how far the drawn blades droop at rest.
    pub stiffness: f64,
}

/// How a rotor's blades are held at the hub, which sets the moment the disc's tilt puts on the shaft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Hub {
    /// One seesaw through the shaft (two blades) or a gimbal: no moment (UH-1, Robinson, V-22).
    Teetering,
    /// Articulated: flapping hinges a few % of the radius out (Puma, UH-60, Mi-8).
    Hinged,
    /// Hingeless or bearingless: the blades bend at the root instead (Bo 105, Lynx, EC135).
    Hingeless,
    /// Kamov coaxial heads (Ka-32: articulated, flown as `Hinged`), on parts with a top power
    /// connection: the lower one drives a rotor stacked on it through its top connection, the
    /// upper one ends the stack. No mast tilt (`marks`).
    CoaxialLower,
    CoaxialUpper,
}

impl Hub {
    pub const ALL: [Hub; 5] = [Hub::Teetering, Hub::Hinged, Hub::Hingeless, Hub::CoaxialLower, Hub::CoaxialUpper];
    /// A rotor without a hub setting (most current helicopters). Before 2026-12 it was "Auto":
    /// teetering with two blades, else a spring between hinged and hingeless.
    pub const DEFAULT: Hub = Hub::Hingeless;

    /// A part's hub: its setting, else `DEFAULT`.
    pub fn of(setting: Option<Hub>) -> Hub {
        setting.unwrap_or(Hub::DEFAULT)
    }

    /// One of the coaxial heads (only on parts with a top power connection).
    pub fn coaxial(self) -> bool {
        matches!(self, Hub::CoaxialLower | Hub::CoaxialUpper)
    }

    /// The head the rotor model flies it as.
    pub fn dynamics(self) -> Hub {
        if self.coaxial() {
            Hub::Hinged
        } else {
            self
        }
    }

    pub fn token(self) -> &'static str {
        match self {
            Hub::Teetering => "teeter",
            Hub::Hinged => "hinged",
            Hub::Hingeless => "hingeless",
            Hub::CoaxialLower => "coax_lower",
            Hub::CoaxialUpper => "coax_upper",
        }
    }

    pub fn parse(s: &str) -> Option<Hub> {
        Hub::ALL.into_iter().find(|h| h.token() == s)
    }

    pub fn name(self) -> &'static str {
        match self {
            Hub::Teetering => "Teetering",
            Hub::Hinged => "Articulated",
            Hub::Hingeless => "Hingeless",
            Hub::CoaxialLower => "Coaxial (lower)",
            Hub::CoaxialUpper => "Coaxial (upper)",
        }
    }
}

/// Operating point.
#[derive(Clone, Copy, Debug)]
pub struct PropFlow {
    /// Thrust axis (unit): positive pitch pushes the vehicle this way.
    pub axis: V3,
    /// Spin: +1 blades move along `axis × r`, −1 the other way.
    pub spin: f64,
    /// rad/s, ≥ 0.
    pub omega: f64,
    /// Blade angle at 0.75 R, rad (0 = flat, 90° = feathered edge-on).
    pub pitch: f64,
    /// Cyclic: extra blade angle `cyclic · r̂` at blade direction r̂ (rad; in the disc plane).
    pub cyclic: V3,
    /// Air velocity relative to the hub (air motion; flying forward along `axis` gives −V·axis).
    pub air: V3,
    /// The vehicle's angular velocity, rad/s: the blades sweep with it, and a rotor disc has to be
    /// precessed along with the shaft.
    pub rate: V3,
    pub rho: f64,
    /// Speed of sound, m/s.
    pub a: f64,
}

/// Forces at a given inflow.
#[derive(Clone, Copy, Debug, Default)]
pub struct PropForce {
    /// Net force (N) and moment about the hub (N·m), the inputs' frame.
    pub force: V3,
    pub moment: V3,
    /// Thrust along the axis, N, and the air's torque against the spin, N·m (> 0 absorbs power).
    pub thrust: f64,
    pub torque: f64,
    /// Share of the outer half of the blades (by area and turn) past its stall angle, 0..1; reverse
    /// flow does not count.
    pub stalled: f64,
    /// Disc normal the blades ran in: the shaft axis, or a rotor's tip-path plane.
    pub axis: V3,
    /// First harmonic of one blade's torque round the disc, N·m: a blade at radial direction r̂
    /// carries `torque / blades + lag_harm · r̂` (what drives the blades' cyclic lag, `lag`).
    pub lag_harm: V3,
    /// Rotors on their flap stops (`MAX_FLAP`): the part of `moment` the stops carry (world).
    pub stop: V3,
}

/// Quasi-steady mean induced velocity (m/s, along −normal for positive thrust): the momentum
/// baseline and the vortex ring's increment, each with its own time constant (s), and the depth
/// in the ring (0..1).
#[derive(Clone, Copy, Debug, Default)]
pub struct Inflow {
    pub base: f64,
    pub ring: f64,
    pub depth: f64,
    pub tau: f64,
    pub tau_ring: f64,
}

/// Johnson's VRS model parameters (table 4, velocities / v_h).
const VZ_A: f64 = -1.5;
const VZ_B: f64 = -2.1;
const VX_C: f64 = 0.75;
const VZ_D: f64 = -0.2;
const VZ_N: f64 = -0.45;
const VV_N: f64 = 0.85;
const VZ_X: f64 = -1.5;
const VV_X: f64 = 1.25;
const VZ_E: f64 = -2.0;
const VX_M: f64 = 0.95;

/// Momentum theory, v·sqrt(vx² + (vz + v)²) = 1: the largest root (helicopter branch) or the
/// smallest (windmill brake state).
fn momentum(vz: f64, vx: f64, helicopter: bool) -> f64 {
    // An infinite inflow would never step down to the root.
    if !(vz.is_finite() && vx.is_finite()) {
        return 0.0;
    }
    let g = |v: f64| v * (vx * vx + (vz + v) * (vz + v)).sqrt() - 1.0;
    let hi = vz.abs() + 1.5;
    let step = 0.02;
    let (mut a, mut b);
    if helicopter {
        let mut v = hi;
        while v > 0.0 && g(v) >= 0.0 {
            v -= step;
        }
        a = v.max(0.0);
        b = (v + step).min(hi);
    } else {
        let mut v = 0.0;
        while v < hi && g(v) < 0.0 {
            v += step;
        }
        a = (v - step).max(0.0);
        b = v.min(hi);
    }
    for _ in 0..40 {
        let m = 0.5 * (a + b);
        if g(m) < 0.0 {
            a = m
        } else {
            b = m
        }
    }
    0.5 * (a + b)
}

/// Solve the 3×3 system m·x = r (Cramer).
fn solve3(m: [[f64; 3]; 3], r: [f64; 3]) -> [f64; 3] {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(m);
    std::array::from_fn(|k| {
        let mut mk = m;
        (0..3).for_each(|i| mk[i][k] = r[i]);
        det(mk) / d
    })
}

/// Cubic through (z0, f0, s0) and (z1, f1, s1) (Hermite), at z.
fn hermite(z: f64, z0: f64, f0: f64, s0: f64, z1: f64, f1: f64, s1: f64) -> f64 {
    let h = z1 - z0;
    let t = (z - z0) / h;
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * f0 + (t3 - 2.0 * t2 + t) * h * s0 + (-2.0 * t3 + 3.0 * t2) * f1 + (t3 - t2) * h * s1
}

/// Baseline inflow (Johnson table 3 step 2): momentum theory, bridged through ideal autorotation.
fn baseline(vz: f64, vx: f64) -> f64 {
    if vz >= 0.0 || vx >= VX_C {
        return momentum(vz, vx, true);
    }
    let r = vx / VX_C;
    let za = VZ_A + 0.2 * r * r;
    let mut zb = VZ_B + 0.2 * r * r;
    if r > 0.5 {
        zb += 0.7 * (za - zb) * (2.0 * r - 1.0).powi(3);
    }
    if vz >= za {
        return momentum(vz, vx, true);
    }
    if vz <= zb {
        return momentum(vz, vx, false);
    }
    let va = momentum(za, vx, true);
    let sa = (momentum(za + 1e-4, vx, true) - momentum(za - 1e-4, vx, true)) / 2e-4;
    let vb = momentum(zb, vx, false);
    let [b, c, d] = solve3([[za, za * za, za.powi(3)], [1.0, 2.0 * za, 3.0 * za * za], [zb, zb * zb, zb.powi(3)]], [va, sa, vb]);
    b * vz + c * vz * vz + d * vz.powi(3)
}

/// Mean induced velocity / v_h at climb `vz` and edgewise speed `vx` (both / v_h), and the depth
/// in the vortex ring state (0..1). `vrs`: include the ring's unstable increment.
pub fn induced(vz: f64, vx: f64, vrs: bool) -> (f64, f64) {
    let vx = vx.abs();
    let base = baseline(vz, vx);
    if vz >= 0.0 || vx >= VX_M {
        return (base, 0.0);
    }
    let r2 = (vx / VX_M).powi(2);
    let mid = 0.5 * (VZ_N + VZ_X);
    let half = 0.5 * (VZ_N - VZ_X);
    let (zd, zn, zx) = (VZ_D, mid + half * (1.0 - r2).powf(0.2), mid - half * (1.0 - r2).powf(1.5));
    let ze = VZ_E + (zx - VZ_X);
    if vz <= ze || vz >= zd {
        return (base, 0.0);
    }
    let depth = if vz > zn {
        (zd - vz) / (zd - zn)
    } else if vz < zx {
        (vz - ze) / (zx - ze)
    } else {
        1.0
    };
    let fade = (1.0 - r2.powi(3)).max(0.0).sqrt();
    if !vrs {
        return (base, depth * fade);
    }
    let slope = |z: f64| (baseline(z + 1e-4, vx) - baseline(z - 1e-4, vx)) / 2e-4;
    let (dn, sn) = ((VV_N - (zn + baseline(zn, vx))) * fade, -(1.0 + slope(zn)));
    let (dx, sx) = ((VV_X - (zx + baseline(zx, vx))) * fade, -(1.0 + slope(zx)));
    let delta = if vz >= zn {
        hermite(vz, zd, 0.0, 0.0, zn, dn, sn)
    } else if vz >= zx {
        hermite(vz, zn, dn, sn, zx, dx, sx)
    } else {
        // X to E: Johnson leaves the slope at E free; zero there too keeps the curve smooth.
        hermite(vz, ze, 0.0, 0.0, zx, dx, sx)
    };
    (base + delta, depth * fade)
}

/// Zero-lift angle, lift slope (per rad) and stall angle past it (rad) at `mach`.
fn stall_angle(foil: usize, mach: f64) -> (f64, f64, f64) {
    let f = &AEROFOILS[foil.min(AEROFOILS.len() - 1)];
    // Prandtl-Glauert below Mach 1, Ackeret's 4/√(M²−1) above, capped where they would run away near Mach 1.
    let slope = (if mach < 1.0 { 2.0 * PI } else { 4.0 } / (1.0 - mach * mach).abs().sqrt().max(1e-3)).min(10.0);
    (-f.camber_aoa(), slope, cl_max(foil, mach) / slope)
}

/// Section maximum lift at `mach`. Symmetric sections (rotor blades' NACA 0012) lose it from Mach
/// 0.22 to the leading-edge shock stall, as NASA TP-2828 measures on the NACA 0012 (stall a few
/// degrees earlier by Mach 0.45). Cambered propeller sections fall above Mach 0.3, a third as fast,
/// since spinning blades hold their lift: NACA TR 684 measures only a 3-5 % static thrust-per-power
/// loss at 20° blade angle from tip Mach 0.5 to 0.7.
fn cl_max(foil: usize, mach: f64) -> f64 {
    let f = &AEROFOILS[foil.min(AEROFOILS.len() - 1)];
    let fall = if f.cl0 == 0.0 { (1.0 - 1.15 * (mach - 0.22).max(0.0)).clamp(0.45, 1.0) } else { (1.0 - 0.35 * (mach - 0.3).max(0.0)).clamp(0.5, 1.0) };
    f.cl_max * fall
}

/// Section lift and drag coefficients at any angle (rad, wrapped), Mach and Reynolds number:
/// thin-aerofoil lift to the stall, flat plate beyond, with the section's drag rise.
pub fn section(foil: usize, alpha: f64, mach: f64, re: f64) -> (f64, f64) {
    let f = &AEROFOILS[foil.min(AEROFOILS.len() - 1)];
    let alpha = (alpha + PI).rem_euclid(2.0 * PI) - PI;
    let (a0, slope, stall) = stall_angle(foil, mach);
    let attached = slope * (alpha - a0);
    let (s, c) = alpha.sin_cos();
    let cd0 = 2.0 * skin_friction(re, mach) * f.form_factor();
    let ae = alpha - a0;
    // Lift rounds off before the stall (p-norm soft limit, 0.84·cl_max at the stall angle).
    let soft = |a: f64| a / (1.0 + (a.abs() / cl_max(foil, mach)).powi(4)).powf(0.25);
    let cl = if ae.abs() <= stall {
        soft(attached)
    } else if ae.abs() < PI / 2.0 {
        // Viterna & Corrigan post-stall lift: falls gently from cl_max to zero at 90° (the
        // flat-plate cliff made static thrust collapse past ~20° blade angle; NACA TR 684
        // measures it level).
        let (ss, cs) = stall.sin_cos();
        let k = (soft(slope * stall) - VITERNA_CD_MAX * ss * cs) * ss / (cs * cs);
        let (sa, ca) = ae.abs().sin_cos();
        ae.signum() * (VITERNA_CD_MAX * sa * ca + k * ca * ca / sa)
    } else {
        2.0 * s * c
    };
    // Drag: the section's own below the stall, a flat plate's past it, blended over 4°. As the lift
    // rounds off the flow separates: the lift lost against the attached flow's leaves as pressure drag.
    let w = ((ae.abs() - stall) / (4f64).to_radians()).clamp(0.0, 1.0);
    let cd_sep = (attached.abs() - cl.abs()).max(0.0) * ae.abs().sin();
    let mut cd = cd0 + (0.01 * cl * cl + cd_sep) * (1.0 - w) + 2.0 * s * s * w;
    // Drag divergence (Korn), then wave drag past Mach 1.
    let mdd = f.kappa - f.t_c - cl.abs() / 10.0;
    if mach > mdd {
        cd += 20.0 * (mach.min(1.0) - mdd).powi(4);
    }
    if mach > 1.0 {
        cd += f.k_wave * f.t_c * f.t_c / (mach * mach - 1.0).sqrt().max(0.3);
    }
    // Supersonic flow gives no leading-edge suction: the lift leans back by the angle of attack (wave drag
    // due to lift, cd = cl·α), coming in from Mach 0.9 to 1.1. Without it supersonic blades thrust for free.
    cd += ((mach - 0.9) / 0.2).clamp(0.0, 1.0) * (1.0 - w) * (cl * ae.tan()).abs();
    (cl, cd)
}

/// Viterna's maximum drag coefficient for the post-stall lift (1.11 + 0.018·AR for a blade of
/// aspect ratio AR; 2 for a 2-D section).
const VITERNA_CD_MAX: f64 = 2.0;

/// Induced power factor: real inflow is uneven over the disc, so it takes ~15 % more induced
/// power than the ideal even inflow (Leishman, Principles of Helicopter Aerodynamics).
const KAPPA: f64 = 1.15;

const STATIONS: usize = 10;
const AZIMUTHS: usize = 8;
const DESIGN_PITCH: f64 = 25.0 * PI / 180.0;
/// Rotor blade twist root to tip, rad (UH-1 about −10.9°); zero at 0.75 R, where collective sets the pitch.
pub const ROTOR_TWIST: f64 = -10.0 * PI / 180.0;

/// A rotor blade's twist at radius `r` (rad, nose up positive): `ROTOR_TWIST` from `hub` to the
/// tip, zero at 0.75 R.
pub fn rotor_twist(r: f64, radius: f64, hub: f64) -> f64 {
    ROTOR_TWIST * (r - 0.75 * radius) / (radius - hub).max(1e-6)
}
/// A propeller blade's helical twist at radius `r` (rad, nose up positive): a constant geometric
/// pitch for the design pitch at 0.75 R, zero there.
pub fn prop_twist(r: f64, radius: f64) -> f64 {
    (0.75 * radius * DESIGN_PITCH.tan() / r.max(1e-6)).atan() - DESIGN_PITCH
}
/// Hub springs, as the blades' flap frequency ratio squared less one, ν_β² − 1 (Padfield,
/// Helicopter Flight Dynamics: Puma 0.052 articulated, Lynx 0.193 and Bo 105 0.248 hingeless). With
/// the Lock number below the hub's moment is (N/2)·(ν_β² − 1)·I_b·Ω² per radian of disc tilt.
/// Hinged: a 3.5 % hinge offset (ν_β² − 1 = 1.5·e / (1 − e)).
const HINGED_SPRING: f64 = 0.05;
/// Hingeless at stiffness 1 (scales with `Prop::stiffness`).
const HINGELESS_SPRING: f64 = 0.2;
/// Largest flapping tilt, rad.
const MAX_FLAP: f64 = 0.3;
/// Slow rotors: the blades rest on their droop and flap stops (teetering ones on the teeter stops)
/// until the spin pulls on them about three times their weight (Ω²R/2 = 3g). The stops hold the
/// disc to the shaft like a hub spring of ν_β² − 1 = Ω_s⁴ / (Ω²(Ω_s² + Ω²)), Ω_s² = REST_PULL·g/R,
/// which is gone by flight speed. Without it a stopped disc had no stiffness at all: the lightest
/// breeze flapped it onto `MAX_FLAP`, and gusts flipped it from stop to stop. shortcut: one linear
/// spring for the stops, their friction and the blades' weight.
const REST_PULL: f64 = 6.0;
/// Lock number γ = ρ·a·c·R⁴ / I_b (blade aerodynamic over flapping inertia), which sets the blades'
/// flapping inertia: the game has no blade mass. shortcut: 8, typical of articulated and teetering
/// rotors (Padfield, Helicopter Flight Dynamics: 5..10). The disc lags a pitching or rolling shaft by
/// 16·q/(γΩ) rad (Prouty), which is most of a helicopter's pitch and roll damping.
pub(crate) const LOCK_NUMBER: f64 = 8.0;
/// The teetering yoke's built-in grip angle (rad), shared with the drawn head.
pub(crate) const TEETER_PRECONE: f64 = 2.5 * PI / 180.0;
/// Articulated hinge travel to the droop stop, elastic sag at one g, and upper stop (rad).
const DROOP_STOP: f64 = 1.0 * PI / 180.0;
const BLADE_SAG: f64 = 1.5 * PI / 180.0;
const CONE_STOP: f64 = 12.0 * PI / 180.0;
/// Articulated blades: the share of their coning drawn as the blades bowing (the hub
/// turns them through the rest), at stiffness 1.
const BOW: f64 = 0.3;

impl Prop {
    /// The hub's spring, ν_β² − 1 (see `HINGED_SPRING`); no setting: `Hub::DEFAULT`.
    pub fn hub_spring(&self) -> f64 {
        match Hub::of(self.hub_type).dynamics() {
            Hub::Teetering => 0.0,
            Hub::Hinged | Hub::CoaxialLower | Hub::CoaxialUpper => HINGED_SPRING,
            Hub::Hingeless => HINGELESS_SPRING * self.stiffness,
        }
    }

    /// Coning toward the part's own shaft (rad). Thrust is positive along it; `g_axial` is 9.81
    /// for an upright shaft. The lift at 0.75 R and blade weight at 0.5 R are balanced by static
    /// bending stiffness about the grip angle and centrifugal stiffness about the disc plane.
    pub fn coning(&self, thrust: f64, omega: f64, g_axial: f64) -> f64 {
        if self.propeller || self.tail_rotor || self.blades == 0 || !(self.radius > 0.0) {
            return 0.0;
        }
        let r = self.radius;
        let i_b = 1.225 * 2.0 * PI * self.chord * r.powi(4) / LOCK_NUMBER;
        // Uniform blade: I_b = m R²/3. Calibrate the effective static spring to one g of sag,
        // including hinge travel only where each blade can flap independently.
        let weight_arm = 1.5 * i_b / r;
        let sag = BLADE_SAG / self.stiffness.max(0.1);
        let (grip, droop) = match Hub::of(self.hub_type).dynamics() {
            Hub::Teetering => (TEETER_PRECONE, sag),
            Hub::Hingeless => (0.0, sag),
            _ => (0.0, DROOP_STOP + sag),
        };
        let spring = weight_arm * 9.81 / droop;
        let spin = i_b * omega * omega * (1.0 + self.hub_spring());
        let moment = thrust / self.blades as f64 * 0.75 * r - weight_arm * g_axial;
        let beta = (moment + spring * grip) / (spring + spin);
        if beta.is_finite() {
            beta.clamp(-droop, CONE_STOP)
        } else {
            0.0
        }
    }

    /// How much of the drawn coning `beta` (`coning`) is the blades bending, rad: all of it on a
    /// hingeless hub, the departure from precone on a teetering yoke, and the elastic share
    /// plus any sag past the droop stop on articulated heads.
    pub fn bend_of(&self, beta: f64) -> f64 {
        if self.propeller || self.tail_rotor {
            0.0
        } else if Hub::of(self.hub_type) == Hub::Teetering {
            beta - TEETER_PRECONE
        } else if Hub::of(self.hub_type) == Hub::Hingeless {
            beta
        } else {
            let bow = (BOW / self.stiffness.max(0.1)).min(1.0);
            beta - (beta * (1.0 - bow)).max(-DROOP_STOP)
        }
    }

    fn twist(&self, r: f64) -> f64 {
        if self.tail_rotor {
            0.0
        } else if self.propeller {
            prop_twist(r, self.radius)
        } else {
            rotor_twist(r, self.radius, self.hub)
        }
    }

    /// Blade forces at mean induced velocity `v` (m/s, along −disc normal for positive thrust).
    /// Rotors flap: the blades ride in a tip-path plane tilted until the disc's aerodynamic moment
    /// is what precesses it with the shaft plus what its hub spring holds, and their angle of attack
    /// is taken in that plane. Cyclic in hover then only tilts the disc (no torque of its own, NACA
    /// TN 2990 / Johnson), forward flight flaps the disc back, and a turning shaft drags it behind.
    pub fn forces(&self, f: &PropFlow, v: f64) -> PropForce {
        self.forces_lagged(f, v, None, 0.0).0
    }

    /// `forces` with the rotor's tip-path plane as a first-order state: from `prev_tilt` (world,
    /// the tilt the last step returned) it moves toward the quasi-steady tilt over the flapping time
    /// constant, 16/(γΩ) plus the inflow's lag, and not at once. The moment the air puts on a disc
    /// still on its way goes into flapping it; the airframe gets the hub spring's and the stops'.
    /// None or `dt` 0 (and propellers): the quasi-steady disc. Returns the forces and the tilt.
    pub fn forces_lagged(&self, f: &PropFlow, v: f64, prev_tilt: Option<V3>, dt: f64) -> (PropForce, V3) {
        if self.radius <= self.hub || self.blades == 0 || f.rho <= 0.0 {
            return (PropForce::default(), V3::ZERO);
        }
        let ax = f.axis.norm();
        if self.propeller {
            // A rigid disc's own moment loads one side, and its wake's inflow gradient answers it
            // (relaxed fixed point: the inflow takes back about a third of the moment).
            let mut h = V3::ZERO;
            let mut o = self.blades_in(f, ax, f.cyclic, v, h);
            for _ in 0..3 {
                h = h * 0.3 + o.moment.reject(ax) * 0.7;
                o = self.blades_in(f, ax, f.cyclic, v, h);
            }
            return (o, V3::ZERO);
        }
        // The spinning blades' angular momentum turns with the shaft only if the air pushes it round:
        // the disc's moment balance is aero = dH/dt + hub, dH/dt = I·Ω·spin·(ω × axis) (I = N·I_b),
        // so the disc lags a turning shaft by 16·ω/(γΩ).
        let i_b = 1.225 * 2.0 * PI * self.chord * self.radius.powi(4) / LOCK_NUMBER;
        let precess = (f.rate.cross(ax) * (self.blades as f64 * i_b * f.omega * f.spin)).reject(ax);
        // A stiff hub (hinge offset, hingeless) is a spring between disc and shaft: on the airframe it
        // turns the shaft toward the disc's tilt t (normal = axis − t). Structural, so sea-level density
        // (ρ·a·c·R⁴ = γ·I_b: k = (N/2)·(ν_β² − 1)·I_b·Ω²). A slow rotor's stops add theirs (`REST_PULL`).
        let (w2, rest) = (f.omega * f.omega, REST_PULL * 9.81 / self.radius);
        let k_hub = (self.hub_spring() * w2.max(1.0) + rest * rest / (rest + w2)) * self.blades as f64 * 1.225 * 2.0 * PI * self.chord * self.radius.powi(4) / 16.0;
        let hub_moment = |t: V3| t.cross(ax) * k_hub;
        // Blades in the plane tilted by `t`: their flapping speed along their path takes
        // `spin · (t × ax)` off the cyclic pitch (in hover the disc follows the cyclic exactly). The air
        // carries the disc's whole moment, precession and hub spring: that sets the inflow gradient.
        // A blade at r̂ is flapped up by r̂·t, and δ₃ takes `delta3` of that off its pitch.
        let tilted = |t: V3| {
            let a = (ax - t).norm();
            let cyc_eff = (f.cyclic - t.cross(ax) * f.spin - t * self.delta3).reject(a);
            let mut o = self.blades_in(f, a, cyc_eff, v, precess + hub_moment(t));
            o.axis = a;
            o
        };
        // What the air's moment leaves over after precessing the disc and loading the hub.
        let resid = |o: &PropForce, t: V3| (o.moment - precess - hub_moment(t)).reject(o.axis);
        let rigid = tilted(V3::ZERO);
        let m0 = resid(&rigid, V3::ZERO);
        let solve = m0.len() > 1e-6 * (1.0 + rigid.torque.abs() + rigid.thrust.abs() * self.radius);
        // Solve resid(t) = 0 for the tilt in the shaft plane (basis e1, e2) inside the flap stops
        // (`MAX_FLAP`): Newton's method with a finite-difference Jacobian and a backtracking line
        // search, from the best of the rigid disc and two linear guesses. Until 2026-12 this was
        // Broyden's method from the rigid disc, which could wander onto a stalled branch when big
        // cyclic, forward speed and a fast roll together asked for a disc near the stops: it settled
        // on the stops with most of the disc stalled, 20-30 times the rotor's torque and a hub moment
        // of hundreds of kN·m, though a smooth solution existed (a UH-1-like build at 28 m/s rolling
        // 65°/s on full cyclic: the rotor stopped dead and flipped the craft). Before that, a scalar
        // secant left up to 1 % of the rigid disc's moment unresolved, which reached the hub.
        let e1 = (if ax.x.abs() < 0.9 { crate::math::v3(1.0, 0.0, 0.0) } else { crate::math::v3(0.0, 1.0, 0.0) }).reject(ax).norm();
        let e2 = ax.cross(e1);
        let to2 = |m: V3| [m.dot(e1), m.dot(e2)];
        let norm2 = |m: [f64; 2]| (m[0] * m[0] + m[1] * m[1]).sqrt();
        let k = self.blades as f64 * f.rho * 2.0 * PI * self.chord * (f.omega * f.omega).max(1.0) * self.radius.powi(4) / 16.0;
        // Linear model resid ≈ m0 − spin·k·t − k_hub·(t × ax): a moment m flaps the disc a quarter
        // turn later (k the blades' aerodynamic flap stiffness, lift slope 2π), the hub spring holds
        // it ([[−spin·k, −k_hub], [k_hub, −spin·k]] in (e1, e2)); a stopped rotor's stops are most of it.
        // δ3 holds it like a hub spring of `delta3·k`.
        let kh = k_hub + self.delta3 * k;
        let det = k * k + kh * kh;
        let jinv = [[-f.spin * k / det, kh / det], [-kh / det, -f.spin * k / det]];
        let lin = |m: [f64; 2]| [-(jinv[0][0] * m[0] + jinv[0][1] * m[1]), -(jinv[1][0] * m[0] + jinv[1][1] * m[1])];
        let stops = |t: [f64; 2]| {
            let len = norm2(t);
            if len > MAX_FLAP {
                [t[0] * MAX_FLAP / len, t[1] * MAX_FLAP / len]
            } else {
                t
            }
        };
        let eval = |t: [f64; 2]| {
            let tv = e1 * t[0] + e2 * t[1];
            let o = tilted(tv);
            (to2(resid(&o, tv)), o)
        };
        let tol = 1e-4 * m0.len() + 1e-6 * (rigid.thrust.abs() * self.radius + 1.0);
        let (mut t, mut m, mut o) = ([0.0, 0.0], to2(m0), rigid);
        // The disc that follows the cyclic (t × ax = spin·cyclic) and the linear step from the rigid disc.
        let follow = to2(ax.cross(f.cyclic) * f.spin);
        let lin0 = lin(m);
        for guess in [lin0, follow].into_iter().filter(|_| solve) {
            let g = stops(guess);
            let (gm, go) = eval(g);
            if norm2(gm) < norm2(m) {
                (t, m, o) = (g, gm, go);
            }
        }
        for _ in 0..10 {
            if !solve || norm2(m) < tol {
                break;
            }
            // Jacobian by forward differences (the linear model's where they degenerate).
            let h = 2e-3;
            let (ma, _) = eval([t[0] + h, t[1]]);
            let (mb, _) = eval([t[0], t[1] + h]);
            let j = [[(ma[0] - m[0]) / h, (mb[0] - m[0]) / h], [(ma[1] - m[1]) / h, (mb[1] - m[1]) / h]];
            let d = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            let step = if d.abs() > 1e-12 * det {
                [-(j[1][1] * m[0] - j[0][1] * m[1]) / d, -(-j[1][0] * m[0] + j[0][0] * m[1]) / d]
            } else {
                lin(m)
            };
            let mut lam = 1.0;
            let mut better = false;
            for _ in 0..6 {
                let nt = stops([t[0] + lam * step[0], t[1] + lam * step[1]]);
                let (nm, no) = eval(nt);
                if norm2(nm) < norm2(m) * (1.0 - 1e-4 * lam) {
                    (t, m, o) = (nt, nm, no);
                    better = true;
                    break;
                }
                lam *= 0.5;
            }
            if !better {
                break;
            }
        }
        let tv_eq = e1 * t[0] + e2 * t[1];
        if let Some(prev) = prev_tilt.filter(|_| dt > 0.0) {
            let tau_flap = (16.0 / (LOCK_NUMBER * f.omega.max(1.0)) + 0.03).clamp(0.04, 0.22);
            let mut tv = (prev + (tv_eq - prev) * (dt / tau_flap).min(1.0)).reject(ax);
            if tv.len() > MAX_FLAP {
                tv = tv * (MAX_FLAP / tv.len());
            }
            // The blades' 1/rev drag torque at the equilibrium tilt: the flapping lag's transient
            // would otherwise drive the lead-lag whirl through `lag_harm`.
            let eq_lag_harm = o.lag_harm;
            let mut o = tilted(tv);
            o.lag_harm = eq_lag_harm;
            let stop = if tv.len() > 0.999 * MAX_FLAP { resid(&o, tv) } else { V3::ZERO };
            o.moment = ax * o.moment.dot(o.axis) + hub_moment(tv) + stop;
            o.stop = stop;
            return (o, tv);
        }
        if !solve {
            return (o, tv_eq);
        }
        let capped = (t[0] * t[0] + t[1] * t[1]).sqrt() > 0.999 * MAX_FLAP && (m[0] * m[0] + m[1] * m[1]).sqrt() >= tol;
        let tv = tv_eq;
        // The airframe gets the hub spring's moment; at the flap stops (`MAX_FLAP`) also what they hold.
        let stop = if capped { e1 * m[0] + e2 * m[1] } else { V3::ZERO };
        // The air's torque about the disc reaches the airframe about the shaft.
        o.moment = ax * o.moment.dot(o.axis) + hub_moment(tv) + stop;
        o.stop = stop;
        (o, tv)
    }

    /// The spinning blades' gyroscopic stiffness, N·m per rad/s of shaft turn (N·I_b·Ω): the
    /// moment a disc held to the shaft (on its flap stops) puts on the airframe per unit of its
    /// rate across the shaft. Blade inertia from the Lock number (`LOCK_NUMBER`).
    pub fn gyro(&self, omega: f64) -> f64 {
        if self.propeller {
            return 0.0;
        }
        self.blades as f64 * 1.225 * 2.0 * PI * self.chord * self.radius.powi(4) / LOCK_NUMBER * omega.abs()
    }

    /// One pass over the blades with disc normal `ax` and cyclic pitch `cyclic` relative to it.
    /// `harm`: the disc's in-plane aerodynamic moment, which sets the wake's first-harmonic inflow.
    fn blades_in(&self, f: &PropFlow, ax: V3, cyclic: V3, v: f64, harm: V3) -> PropForce {
        let mut out = PropForce { axis: ax, ..PropForce::default() };
        let u_ip = f.air.reject(ax);
        let e1 = if u_ip.len() > 1e-6 {
            u_ip.norm()
        } else {
            let t = if ax.x.abs() < 0.9 { crate::math::v3(1.0, 0.0, 0.0) } else { crate::math::v3(0.0, 1.0, 0.0) };
            t.reject(ax).norm()
        };
        let e2 = ax.cross(e1);
        let dr = (self.radius - self.hub) / STATIONS as f64;
        let b = self.blades as f64;
        let (mut n_all, mut n_stall) = (0.0, 0.0);
        // Drees: in forward flight the wake skews back, so inflow is larger at the rear (ψ = 0,
        // downwind along e1) and smaller at the front. Drees' lateral term (ky = −2μ) is left out, as
        // in Pitt-Peters and the other inflow models Chen surveys (NASA TM 102219): it alone has one,
        // and it made the disc flap back about 30 % more than blade-element theory (Gessow & Myers).
        let mut kx = 0.0;
        let vtip = f.omega * self.radius;
        if !self.propeller && vtip > 1.0 {
            let mu = u_ip.len() / vtip;
            let lam = ((v - f.air.dot(ax)) / vtip).abs();
            let chi = mu.atan2(lam);
            if chi.sin() > 1e-3 {
                kx = ((4.0 / 3.0) * (1.0 - chi.cos() - 1.8 * mu * mu) / chi.sin()).max(0.0);
            }
        }
        // Pitt-Peters' first harmonic, quasi-static: the side that carries more thrust gets more
        // downwash, λ1 = 2·C_M / V at the tip (V the mass-flow parameter: 2v in hover, the flight speed
        // when fast; the hover form for both axes). It takes back part of every aerodynamic hub moment.
        let (e_harm, v_harm) = {
            let sign = if v < 0.0 { -1.0 } else { 1.0 };
            let (vx, vi) = (u_ip.len(), v.abs());
            let vn = -f.air.dot(ax) * sign + vi;
            let veff = ((vx * vx + vn.abs() * (vn.abs() + vi)) / (vx * vx + vn * vn).sqrt().max(1e-6)).max(1.0);
            let g = 2.0 * harm.reject(ax).len() / (f.rho * PI * self.radius.powi(3) * veff);
            (ax.cross(harm.reject(ax)).norm(), g.min(1.5 * vi.max(1.0)))
        };
        for i in 0..STATIONS {
            let r = self.hub + (i as f64 + 0.5) * dr;
            for k in 0..AZIMUTHS {
                let psi = 2.0 * PI * (k as f64 + 0.5) / AZIMUTHS as f64;
                let rh = e1 * psi.cos() + e2 * psi.sin();
                let q = ax.cross(rh) * f.spin; // blade motion direction
                let beta = f.pitch + self.twist(r) + cyclic.dot(rh);
                let vi = v * (1.0 + (r / self.radius) * kx * psi.cos()) + v_harm * (r / self.radius) * rh.dot(e_harm);
                let w = f.air - f.rate.cross(rh * r) - ax * vi - q * (f.omega * r); // air relative to the element
                let (up, ut) = (-w.dot(ax), -w.dot(q)); // inflow from ahead, and along the motion
                let ww = (up * up + ut * ut).sqrt();
                if ww < 1e-6 {
                    continue;
                }
                let phi = up.atan2(ut);
                // Prandtl tip loss, while the blade's own speed dominates.
                let tip = if f.omega * r > 0.3 * ww {
                    (2.0 / PI) * (-(b * (self.radius - r)) / (2.0 * r * phi.sin().abs().max(0.02))).exp().clamp(0.0, 1.0).acos()
                } else {
                    1.0
                };
                let re = f.rho * ww * self.chord / 1.8e-5;
                let (cl, cd) = section(self.foil, beta - phi, ww / f.a, re);
                let qd = 0.5 * f.rho * ww * ww * self.chord * dr;
                if r >= 0.5 * self.radius {
                    let (a0, _, stall) = stall_angle(self.foil, ww / f.a);
                    let aoa = (beta - phi + PI).rem_euclid(2.0 * PI) - PI;
                    n_all += 1.0;
                    if ut > 0.0 && (aoa - a0).abs() > stall {
                        n_stall += 1.0;
                    }
                }
                let (l, d) = (qd * cl * tip, qd * cd);
                let fp = (l * ut - d * up) / ww;
                let fq = (-l * up - d * ut) / ww;
                let fe = ax * fp + q * fq;
                out.force += fe;
                out.moment += (rh * r).cross(fe);
                out.thrust += fp;
                out.torque -= fq * r;
                out.lag_harm -= rh * (fq * r);
            }
        }
        let n = b / AZIMUTHS as f64;
        out.lag_harm = out.lag_harm * (2.0 / AZIMUTHS as f64);
        out.stalled = if n_all > 0.0 { n_stall / n_all } else { 0.0 };
        out.force = out.force * n;
        out.moment = out.moment * n;
        out.thrust *= n;
        out.torque *= n;
        out
    }

    /// Quasi-steady mean induced velocity for the disc's thrust and normal (`out`), split into the
    /// momentum-theory baseline and the vortex ring increment, with each one's time constant.
    /// `v`: the induced velocity now (m/s).
    pub fn inflow(&self, f: &PropFlow, out: &PropForce, v: f64, vrs: bool) -> Inflow {
        let area = PI * self.radius * self.radius;
        let vh = (out.thrust.abs() / (2.0 * f.rho.max(1e-6) * area)).sqrt();
        if vh < 0.05 {
            return Inflow { base: 0.0, ring: 0.0, depth: 0.0, tau: 0.5, tau_ring: 0.5 };
        }
        let ax = if out.axis.len() > 0.5 { out.axis } else { f.axis.norm() };
        let sign = out.thrust.signum();
        let climb = -f.air.dot(ax) * sign;
        let vx = f.air.reject(ax).len();
        let (vb, depth_raw) = induced(climb / vh, vx / vh, false);
        let main_rotor = !self.propeller && !self.tail_rotor;
        let depth = if main_rotor { depth_raw } else { 0.0 };
        let vt = if vrs && main_rotor { induced(climb / vh, vx / vh, true).0 } else { vb };
        let base = sign * KAPPA * vb * vh;
        // Momentum inflow: Pitt-Peters' mean mode, apparent mass (8/3)ρR³ (0.637 of the sphere's, as
        // Carpenter & Fridovich NACA TN 3044 measured), over the mass-flow parameter V_eff (2v in hover,
        // the flight speed when fast): τ = (8/3π)·R / (2·V_eff), 0.21·R/v_h in hover.
        let vi = v.abs().max(base.abs());
        let vn = climb + vi;
        let veff = (vx * vx + vn.abs() * (vn.abs() + vi)) / (vx * vx + vn * vn).sqrt().max(1e-6);
        let tau = (8.0 / (3.0 * PI) * self.radius / (2.0 * veff.max(1e-3))).clamp(0.05, 3.0);
        // The ring builds and breaks up far slower: Johnson's τ = 0.7/λ_h revolutions, fitted to the
        // Dauphin's VRS encounters (NASA TP-2005-213477 p. 16), only for the ring's increment.
        let tau_ring = (0.7 * 2.0 * PI * self.radius / vh).clamp(0.05, 3.0);
        Inflow { base, ring: sign * KAPPA * (vt - vb) * vh, depth, tau, tau_ring }
    }

    /// Steady state: forces with the inflow settled (analysis, tests).
    pub fn trim(&self, f: &PropFlow, vrs: bool) -> (PropForce, f64) {
        let mut v = 0.0;
        for _ in 0..80 {
            let pf = self.forces(f, v);
            let q = self.inflow(f, &pf, v, vrs);
            v += 0.3 * (q.base + q.ring - v);
        }
        (self.forces(f, v), v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    fn prop() -> Prop {
        Prop { radius: 1.0, hub: 0.15, chord: 0.12, blades: 3, foil: 2, propeller: true, tail_rotor: false, delta3: 0.0, hub_type: None, stiffness: 1.0 }
    }
    fn flow(omega: f64, pitch_deg: f64, air: V3) -> PropFlow {
        PropFlow { axis: v3(1.0, 0.0, 0.0), spin: 1.0, omega, pitch: pitch_deg.to_radians(), cyclic: V3::ZERO, air, rate: V3::ZERO, rho: 1.225, a: 340.0 }
    }

    #[test]
    fn static_thrust_and_figure_of_merit() {
        let (f, _) = prop().trim(&flow(200.0, 15.0, V3::ZERO), false);
        let power = f.torque * 200.0;
        let ideal = f.thrust.powf(1.5) / (2.0 * 1.225 * PI).sqrt();
        println!("static T {:.0} N P {power:.0} W FM {:.2}", f.thrust, ideal / power);
        assert!(f.thrust > 500.0 && power > 0.0);
        assert!((0.4..0.9).contains(&(ideal / power)), "figure of merit {}", ideal / power);
        assert!(f.force.y.abs() + f.force.z.abs() < 1e-6 * f.thrust);
    }

    #[test]
    fn static_thrust_matches_naca_tr_684() {
        // NACA TR 684 fig. 21: 3-blade Clark Y propeller 5868-9, static, tip Mach 0.5, (blade angle
        // at 0.75 R, CT, CP). The model blade is 12 % more solid (sigma 0.14 vs 0.125), so CT is
        // compared at x1.12. Thrust levels off past the stall (~17.5°) while power keeps rising.
        const MEASURED: [(f64, f64, f64); 6] = [(10.0, 0.098, 0.025), (15.0, 0.133, 0.052), (20.0, 0.148, 0.098), (25.0, 0.157, 0.148), (30.0, 0.160, 0.195), (35.0, 0.163, 0.245)];
        let g = Prop { radius: 1.44, hub: 0.2, chord: 0.212, blades: 3, foil: 2, propeller: true, tail_rotor: false, delta3: 0.0, hub_type: None, stiffness: 1.0 };
        let n = 0.5 * 340.0 / (2.0 * PI * 1.44);
        let d = 2.88f64;
        for (beta, ct_m, cp_m) in MEASURED {
            let f = PropFlow { axis: v3(1.0, 0.0, 0.0), spin: 1.0, omega: 2.0 * PI * n, pitch: beta.to_radians(), cyclic: V3::ZERO, air: V3::ZERO, rate: V3::ZERO, rho: 1.225, a: 340.0 };
            let (o, _) = g.trim(&f, false);
            let ct = o.thrust / (1.225 * n * n * d.powi(4));
            let cp = o.torque * f.omega / (1.225 * n.powi(3) * d.powi(5));
            println!("{beta}°: CT {ct:.3} (measured x1.12 {:.3}) CP {cp:.3} (measured {cp_m:.3})", 1.12 * ct_m);
            assert!((ct / (1.12 * ct_m) - 1.0).abs() < 0.2, "{beta}°: CT {ct:.3} vs {:.3}", 1.12 * ct_m);
            if beta >= 20.0 {
                assert!((cp / cp_m - 1.0).abs() < 0.2, "{beta}°: CP {cp:.3} vs {cp_m:.3}");
            }
        }
    }

    #[test]
    fn zero_thrust_speed_matches_naca_tr_640() {
        // NACA TR 640 fig. 9 (same 3-blade 5868-9 in the wind tunnel): V/nD where thrust reaches
        // zero, per blade angle at 0.75 R.
        let g = Prop { radius: 1.44, hub: 0.2, chord: 0.212, blades: 3, foil: 2, propeller: true, tail_rotor: false, delta3: 0.0, hub_type: None, stiffness: 1.0 };
        let n = 0.5 * 340.0 / (2.0 * PI * 1.44);
        let d = 2.88f64;
        for (beta, j0_m) in [(15.0f64, 0.82), (25.0, 1.28), (35.0, 1.78), (45.0, 2.65)] {
            let ct = |j: f64| {
                let f = PropFlow { axis: v3(1.0, 0.0, 0.0), spin: 1.0, omega: 2.0 * PI * n, pitch: beta.to_radians(), cyclic: V3::ZERO, air: v3(-j * n * d, 0.0, 0.0), rate: V3::ZERO, rho: 1.225, a: 340.0 };
                g.trim(&f, false).0.thrust
            };
            let (mut lo, mut hi) = (0.5 * j0_m, 1.5 * j0_m);
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                if ct(mid) > 0.0 { lo = mid } else { hi = mid }
            }
            println!("{beta}°: zero thrust at J {lo:.2} (measured {j0_m})");
            assert!((lo / j0_m - 1.0).abs() < 0.1, "{beta}°: J0 {lo:.2} vs {j0_m}");
        }
    }

    #[test]
    fn windmilling_and_feathering_drag() {
        let p = prop();
        let wind = flow(5.0, 10.0, v3(-60.0, 0.0, 0.0));
        let flat = p.trim(&wind, false).0.thrust;
        let feathered = p.trim(&PropFlow { pitch: 88f64.to_radians(), omega: 0.0, ..wind }, false).0.thrust;
        println!("windmill {flat:.0} N, feathered {feathered:.0} N");
        assert!(flat < 0.0 && feathered < 0.0);
        assert!(feathered.abs() < 0.3 * flat.abs());
        // Faster than the pitch speed: the prop drags even under power.
        assert!(p.trim(&flow(60.0, 10.0, v3(-100.0, 0.0, 0.0)), false).0.thrust < 0.0);
    }

    #[test]
    fn edgewise_flow_gives_a_normal_force_and_spin_mirrors() {
        let p = prop();
        // Climbing nose-up: air arrives from below the disc, moving up (+z) relative to it.
        let (f, _) = p.trim(&flow(200.0, 25.0, v3(-50.0, 0.0, 8.0)), false);
        println!("normal {:.0} N of thrust {:.0}", f.force.z, f.thrust);
        assert!(f.force.z > 0.0);
        let (g, _) = p.trim(&PropFlow { spin: -1.0, ..flow(200.0, 25.0, v3(-50.0, 0.0, 8.0)) }, false);
        assert!((g.thrust - f.thrust).abs() < 1e-6 * f.thrust.abs());
        assert!((g.moment.x + f.moment.x).abs() < 1e-6 * f.moment.x.abs());
    }

    #[test]
    fn section_is_continuous_and_symmetric() {
        let (cl, _) = section(4, 5f64.to_radians(), 0.2, 1e6);
        let (cln, _) = section(4, -5f64.to_radians(), 0.2, 1e6);
        assert!((cl + cln).abs() < 1e-9 && cl > 0.4);
        let mut prev = section(2, -PI, 0.3, 1e6);
        for i in 1..=720 {
            let s = section(2, -PI + i as f64 * PI / 360.0, 0.3, 1e6);
            assert!((s.0 - prev.0).abs() < 0.2 && (s.1 - prev.1).abs() < 0.2, "jump at {i}");
            prev = s;
        }
    }

    #[test]
    fn johnson_inflow_curve() {
        // Momentum theory in hover and the windmill brake state; continuous through the bridge.
        assert!((induced(0.0, 0.0, true).0 - 1.0).abs() < 1e-6);
        assert!((induced(-3.0, 0.0, true).0 - (1.5 - 1.25f64.sqrt())).abs() < 1e-6);
        for vrs in [false, true] {
            let mut prev = induced(-3.0, 0.0, vrs).0;
            for i in 1..=400 {
                let z = -3.0 + i as f64 * 0.01;
                let v = induced(z, 0.0, vrs).0;
                assert!((v - prev).abs() < 0.1, "jump at {z} (vrs {vrs})"); // steep but continuous next to the windmill branch
                prev = v;
            }
        }
        // The ring: total inflow 0.85 at N, 1.25 at X, rising as the descent deepens (unstable).
        let total = |z: f64| z + induced(z, 0.0, true).0;
        assert!((total(VZ_N) - VV_N).abs() < 1e-6 && (total(VZ_X) - VV_X).abs() < 1e-6);
        assert!(total(-1.2) > total(-0.8));
        // Baseline (no ring): total inflow falls as the descent deepens (stable).
        let base = |z: f64| z + induced(z, 0.0, false).0;
        assert!(base(-1.2) < base(-0.8));
        // Forward speed: no ring.
        assert_eq!(induced(-1.0, 1.0, true).1, 0.0);
    }
}

#[cfg(test)]
mod rotors {
    use super::*;
    use crate::math::v3;

    fn rotor() -> Prop {
        Prop { radius: 4.0, hub: 0.3, chord: 0.25, blades: 3, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: None, stiffness: 1.0 }
    }
    fn flow(omega: f64, pitch_deg: f64, air: V3) -> PropFlow {
        PropFlow { axis: v3(0.0, 0.0, 1.0), spin: 1.0, omega, pitch: pitch_deg.to_radians(), cyclic: V3::ZERO, air, rate: V3::ZERO, rho: 1.225, a: 340.0 }
    }

    /// At fixed collective, sinking faster in the ring lifts less (the descent runs away);
    /// without the ring option it lifts more (stable). Forward speed removes it.
    #[test]
    fn vortex_ring_state() {
        let r = rotor();
        let hover = r.trim(&flow(35.0, 10.0, V3::ZERO), true).0.thrust;
        let vh = (hover / (2.0 * 1.225 * PI * 16.0)).sqrt();
        let at = |sink: f64, fwd: f64, vrs: bool| r.trim(&flow(35.0, 10.0, v3(-fwd * vh, 0.0, sink * vh)), vrs).0.thrust;
        println!(
            "v_h {vh:.1} | hover {hover:.0} | ring 0.6 {:.0} 1.2 {:.0} | baseline 0.6 {:.0} 1.2 {:.0} | fwd 1.5: {:.0}",
            at(0.6, 0.0, true),
            at(1.2, 0.0, true),
            at(0.6, 0.0, false),
            at(1.2, 0.0, false),
            at(1.2, 1.5, true)
        );
        assert!(at(1.2, 0.0, true) < at(0.6, 0.0, true));
        assert!(at(1.2, 0.0, false) > at(0.6, 0.0, false));
        let fwd = flow(35.0, 10.0, v3(-1.5 * vh, 0.0, 1.0 * vh));
        let q = r.inflow(&fwd, &r.forces(&fwd, vh), vh, true);
        assert_eq!(q.depth, 0.0);
        assert_eq!(q.ring, 0.0);
    }

    #[test]
    fn rotor_twist_spans_root_to_tip() {
        let r = rotor();
        assert!(r.twist(0.75 * r.radius).abs() < 1e-12);
        assert!((r.twist(r.radius) - r.twist(r.hub) - ROTOR_TWIST).abs() < 1e-12);
    }

    /// Stall share: none in a normal hover, most of the outer blade past the thrust peak, and the
    /// retreating side first in fast forward flight.
    /// Supersonic blade sections: lift slope falls (Ackeret) and the lift leans back, so L/D is about 1/α.
    #[test]
    fn supersonic_section_pays_for_its_lift() {
        let a = 0.1;
        let (cl, cd) = section(2, a, 2.0, 1e6);
        assert!((0.15..0.4).contains(&cl) && cd > cl * a, "cl {cl} cd {cd}");
        let (cl_sub, cd_sub) = section(2, a, 0.5, 1e6);
        assert!(cl_sub / cd_sub > 5.0 * cl / cd);
    }

    #[test]
    fn stall_share() {
        let r = Prop { blades: 2, hub_type: Some(Hub::Teetering), ..rotor() };
        let at = |pitch: f64, fwd: f64| r.trim(&flow(35.0, pitch, v3(-fwd, 0.0, 0.0)), false).0.stalled;
        println!("hover 8° {:.2} 25° {:.2} | 60 m/s 8° {:.2} 14° {:.2}", at(8.0, 0.0), at(25.0, 0.0), at(8.0, 60.0), at(14.0, 60.0));
        assert!(at(8.0, 0.0) < 0.05 && at(25.0, 0.0) > 0.5);
        assert!(at(14.0, 60.0) > at(8.0, 60.0));
    }

    /// Forward flight: the skewed wake (Drees) tilts the disc towards the advancing side
    /// (transverse flow effect: b1 ≈ 0.75·kx·λi, about 1 % of thrust sideways here); `spin` mirrors it.
    #[test]
    fn transverse_flow_tilts_to_the_advancing_side() {
        let r = Prop { blades: 2, hub_type: Some(Hub::Teetering), ..rotor() };
        for spin in [1.0, -1.0] {
            let (f, _) = r.trim(&PropFlow { spin, ..flow(35.0, 8.0, v3(-30.0, 0.0, 0.0)) }, false);
            // Air from +x: e1 = -x (downwind), advancing side e2·spin = z × e1 · spin = -y · spin.
            println!("spin {spin}: thrust {:.0} side {:.0}", f.thrust, f.force.y);
            assert!(-f.force.y * spin > 0.004 * f.thrust);
        }
    }

    /// Unpowered, disc tilted back into a 30 m/s wind: the air spins it up to where its torque
    /// is zero, and it lifts there. The stable speed is the highest crossing (torque rises through
    /// zero): at μ ≈ 0.75 the flapped, half-stalled disc can touch zero without settling.
    #[test]
    fn autorotation() {
        let r = Prop { radius: 4.0, hub: 0.3, chord: 0.2, blades: 2, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(Hub::Teetering), stiffness: 1.0 };
        let at = |omega: f64| {
            let (f, _) = r.trim(
                &PropFlow {
                    axis: v3(0.0, 0.0, 1.0),
                    spin: 1.0,
                    omega,
                    pitch: 2f64.to_radians(),
                    cyclic: V3::ZERO,
                    air: v3(-30.0, 0.0, 3.0),
                    rate: V3::ZERO,
                    rho: 1.225,
                    a: 340.0,
                },
                false,
            );
            (f.torque, f.thrust)
        };
        let mut eq = None;
        for i in (2..200).rev() {
            let w = i as f64 * 0.5;
            if eq.is_none() && at(w).0 > 0.0 && at(w - 0.5).0 < 0.0 {
                eq = Some((w, at(w).1));
            }
        }
        let (w, lift) = eq.expect("no autorotation speed");
        println!("autorotates at {w} rad/s ({:.2} RPS), lift {lift:.0} N", w / (2.0 * PI));
        assert!(lift > 500.0);
    }

    /// The drawn coning splits into a turn at the hub and a bend: a hingeless hub's blades bend
    /// through all of it, hinged ones bow 30 % and sag past the droop stop when slow.
    #[test]
    fn coning_splits_into_hinge_and_bend() {
        let deg = PI / 180.0;
        let hinged = Prop { hub_type: Some(Hub::Hinged), ..rotor() };
        assert!((hinged.bend_of(3.0 * deg) - 0.9 * deg).abs() < 1e-12);
        // Stopped: 1° on the stop, 1.5° of sag.
        let rest = hinged.coning(0.0, 0.0, 9.81);
        assert!((rest + 2.5 * deg).abs() < 1e-12 && (hinged.bend_of(rest) + 1.5 * deg).abs() < 1e-12, "{rest}");
        let stiff = Prop { stiffness: 2.0, ..hinged };
        assert!((stiff.bend_of(stiff.coning(0.0, 0.0, 9.81)) + 0.75 * deg).abs() < 1e-12);
        let hingeless = Prop { hub_type: Some(Hub::Hingeless), ..rotor() };
        assert_eq!(hingeless.bend_of(3.0 * deg), 3.0 * deg);
        assert!((hingeless.coning(0.0, 0.0, 9.81) + 1.5 * deg).abs() < 1e-12);
        // In flight the hingeless head has both the stiffer static spring and the larger
        // centrifugal term. The ratio tends to 1.05 / 1.2 as speed rises.
        let ratio = |w| hingeless.coning(4000.0, w, 9.81) / hinged.coning(4000.0, w, 9.81);
        assert!(ratio(30.0) > 0.8 && ratio(30.0) < ratio(60.0) && ratio(60.0) < 1.05 / 1.2);
    }

    #[test]
    fn static_coning_is_continuous_through_zero_speed_and_inversion() {
        for hub in Hub::ALL {
            let p = Prop { hub_type: Some(hub), ..rotor() };
            let grip = if hub == Hub::Teetering { TEETER_PRECONE } else { 0.0 };
            let rest = p.coning(0.0, 0.0, 9.81);
            let inverted = p.coning(0.0, 0.0, -9.81);
            assert!((rest + inverted - 2.0 * grip).abs() < 1e-12);
            assert!(inverted < 5f64.to_radians());
            assert!((p.coning(0.0, 0.0, 0.0) - grip).abs() < 1e-12);
            assert!((p.coning(0.0, 0.01, -9.81) - inverted).abs() < 1e-6);
            let mut last = inverted;
            for step in 1..=600 {
                let b = p.coning(0.0, step as f64 * 0.1, -9.81);
                assert!(b > 0.0 && b < last && last - b < 0.001, "{hub:?}: {last} -> {b}");
                last = b;
            }
        }
    }

    /// Cyclic tilts the thrust toward the side asked for, a quarter turn after the pitch change.
    #[test]
    fn cyclic_tilts_the_thrust() {
        let r = rotor();
        let target = v3(1.0, 0.0, 0.0);
        let ax = v3(0.0, 0.0, 1.0);
        let cyclic = ax.cross(target) * 0.05; // spin +1
        let (f, _) = r.trim(&PropFlow { cyclic, ..flow(35.0, 10.0, V3::ZERO) }, false);
        println!("tilt force {:?} thrust {:.0}", f.force, f.thrust);
        assert!(f.force.x > 0.02 * f.thrust && f.force.y.abs() < 0.3 * f.force.x);
    }

    /// Flapping takes cyclic out of the blades' angle of attack: in hover cyclic tilts the disc by
    /// its own angle and costs no torque (the rigid blade took 40 % more at 0.1 rad and stalled at 0.2).
    #[test]
    fn a_pitching_shaft_drags_the_disc_behind_it() {
        // Prouty: the tip-path plane lags the shaft by 16·q/(γΩ); a teetering rotor passes no moment to
        // the hub. The wake's first-harmonic inflow lowers the effective Lock number to
        // γ* = γ / (1 + σa/(16λ)) (Johnson, Helicopter Theory, quasi-static inflow), so the lag grows.
        let r = Prop { radius: 4.0, hub: 0.3, chord: 0.2, blades: 2, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(Hub::Teetering), stiffness: 1.0 };
        let (omega, q) = (35.0, 0.2);
        let (still, v) = r.trim(&flow(omega, 8.0, V3::ZERO), false);
        let (o, _) = r.trim(&PropFlow { rate: v3(q, 0.0, 0.0), ..flow(omega, 8.0, V3::ZERO) }, false);
        let sigma = r.blades as f64 * r.chord / (PI * r.radius);
        let lam = v / (omega * r.radius);
        let lock = LOCK_NUMBER / (1.0 + sigma * 2.0 * PI / (16.0 * lam));
        let lag = 16.0 * q / (lock * omega);
        println!("disc normal {:?}, lag {lag:.4} (γ* {lock:.2}), across {:.4}", o.axis, q / omega);
        // Shaft (z) swings toward −y; the disc stays behind on +y, plus the blades' own sweep (q/Ω) across.
        assert!((o.axis.y - lag).abs() < 0.2 * lag && o.axis.x.abs() < 0.6 * lag, "{:?} vs lag {lag:.4}", o.axis);
        let hub = o.moment.reject(v3(0.0, 0.0, 1.0)).len();
        assert!(hub < 0.01 * still.thrust * r.radius * lag, "hub moment {hub:.1}");
    }

    #[test]
    fn cyclic_in_hover_tilts_the_disc_for_free() {
        for blades in [2, 3] {
            let r = Prop { blades, hub_type: Some(if blades == 2 { Hub::Teetering } else { Hub::Hinged }), ..rotor() };
            let (plain, _) = r.trim(&flow(35.0, 10.0, V3::ZERO), false);
            for c in [0.05, 0.1, 0.2] {
                let cyclic = v3(0.0, 0.0, 1.0).cross(v3(1.0, 0.0, 0.0)) * c;
                let (o, _) = r.trim(&PropFlow { cyclic, ..flow(35.0, 10.0, V3::ZERO) }, false);
                let tilt = o.force.x.atan2(o.force.z);
                println!("{blades} blades, cyclic {c}: torque {:+.1}% tilt {:.3} rad, hub moment {:?}, stalled {:.2}", 100.0 * (o.torque / plain.torque - 1.0), tilt, o.moment, o.stalled);
                assert!((o.torque / plain.torque - 1.0).abs() < 0.03, "torque {} vs {}", o.torque, plain.torque);
                assert!(tilt > 0.95 * c && tilt < 1.12 * c, "tilt {tilt} for cyclic {c}");
                // The disc leans to +x; a stiff hub turns the shaft after it (about +y). Restrained, the
                // disc flaps less than a quarter turn after the moment, so some moment comes out across:
                // about tan Δφ = 8(λβ² − 1)/γ* = 8·0.05/6 = 0.07 (articulated).
                if blades > 2 {
                    assert!(o.moment.y > 0.0 && o.moment.x.abs() < 0.3 * o.moment.y, "{:?}", o.moment);
                } else {
                    assert!(o.moment.reject(v3(0.0, 0.0, 1.0)).len() < 1e-3 * plain.thrust * r.radius * c);
                }
                assert!(o.stalled < 0.05);
            }
        }
    }

    /// Cyclic reversed in one step: the lagged disc is still tilted the old way, so the blades meet
    /// twice the cyclic against it and the shaft takes a torque spike the quasi-steady disc (which
    /// follows the cyclic at once, for free) never shows. A step longer than the flapping time
    /// constant lands on the quasi-steady disc.
    #[test]
    fn reversed_cyclic_spikes_the_torque_while_the_disc_catches_up() {
        let r = Prop { hub_type: Some(Hub::Hingeless), ..rotor() };
        let cyc = |c: f64| PropFlow { cyclic: v3(0.0, 0.0, 1.0).cross(v3(1.0, 0.0, 0.0)) * c, ..flow(35.0, 10.0, V3::ZERO) };
        let (_, v) = r.trim(&cyc(0.1), false);
        let (_, before) = r.forces_lagged(&cyc(0.1), v, None, 0.0);
        let steady = r.forces(&cyc(-0.1), v);
        let (eq, t_eq) = r.forces_lagged(&cyc(-0.1), v, None, 0.0);
        let (lagged, t) = r.forces_lagged(&cyc(-0.1), v, Some(before), 1.0 / 60.0);
        println!("tilt before {before:?} lagged {t:?} steady {t_eq:?}; torque steady {:.0} lagged {:.0}, hub moment steady {:?} lagged {:?}", steady.torque, lagged.torque, steady.moment, lagged.moment);
        assert_eq!(steady.torque, eq.torque);
        // The tilt is what the normal leans away from (normal = axis − t): leaning +x, t.x < 0.
        assert!(before.x < -0.05 && t_eq.x > 0.05, "{before:?} {t_eq:?}");
        assert!(t.x > before.x && t.x < 0.0, "{t:?}");
        assert!(lagged.torque > 1.1 * steady.torque, "{} vs {}", lagged.torque, steady.torque);
        // The hub spring still holds the old tilt: its moment points the old way.
        assert!(lagged.moment.y * steady.moment.y < 0.0, "{:?} vs {:?}", lagged.moment, steady.moment);
        let (settled, t1) = r.forces_lagged(&cyc(-0.1), v, Some(before), 1.0);
        assert!((t1 - t_eq).len() < 1e-9 && (settled.torque - steady.torque).abs() < 1e-6 * steady.torque.abs());
    }

    /// NACA 0012 at Mach 0.45 stalls earlier than at 0.2 (NASA TP-2828), and as its lift rounds off
    /// before the stall it pays the separated flow's drag; the cambered propeller section keeps its
    /// Mach 0.3 maximum.
    #[test]
    fn naca_0012_stalls_early_at_mach_045() {
        let (_, _, slow) = stall_angle(4, 0.2);
        let (_, _, fast) = stall_angle(4, 0.45);
        println!("stall {:.1} deg at M 0.2, {:.1} deg at M 0.45; cl_max {:.2}", slow.to_degrees(), fast.to_degrees(), cl_max(4, 0.45));
        assert!(fast < 0.75 * slow && fast.to_degrees() > 8.0, "{} vs {}", fast.to_degrees(), slow.to_degrees());
        assert!((cl_max(4, 0.45) / cl_max(4, 0.0) - (1.0 - 1.15 * 0.23)).abs() < 1e-12);
        assert_eq!(cl_max(2, 0.3), cl_max(2, 0.0));
        // Just short of the stall: more drag than the attached polar's 0.01·cl².
        let a = 0.95 * fast;
        let (cl, cd) = section(4, a, 0.45, 3e6);
        let cd0 = 2.0 * skin_friction(3e6, 0.45) * AEROFOILS[ROTOR_FOIL].form_factor();
        let (_, slope, _) = stall_angle(4, 0.45);
        let sep = (slope * a - cl) * a.sin();
        println!("alpha {:.1} deg: cl {cl:.3} cd {cd:.4} (separation {sep:.4})", a.to_degrees());
        assert!(sep > 0.01 && (cd - (cd0 + 0.01 * cl * cl + sep)).abs() < 1e-9, "{cd} {sep}");
    }

    /// A stopped or barely turning rotor sits on its stops: a breeze or the cyclic barely tilts it
    /// (it used to flap onto `MAX_FLAP` and flip between the stops), and by a few rad/s the disc
    /// follows the cyclic again.
    #[test]
    fn a_stopped_disc_rests_on_its_stops() {
        let r = Prop { radius: 7.0, chord: 0.5, blades: 2, hub_type: Some(Hub::Teetering), ..rotor() };
        let tilt = |omega: f64, air: V3, c: f64| {
            let o = r.forces(&PropFlow { cyclic: v3(0.0, c, 0.0), ..flow(omega, 5.0, air) }, 0.0);
            o.axis.reject(v3(0.0, 0.0, 1.0)).len().asin()
        };
        for omega in [0.0, 0.1, 0.5] {
            assert!(tilt(omega, v3(2.0, 1.0, 0.0), 0.05) < 0.01, "{omega}: {}", tilt(omega, v3(2.0, 1.0, 0.0), 0.05));
        }
        assert!((tilt(8.0, V3::ZERO, 0.05) / 0.05 - 1.0).abs() < 0.05);
    }

    /// Forward flight with no cyclic: the advancing side lifts more, so the disc flaps back
    /// (Gessow & Myers: a1 ≈ 2μ(4θ/3 − λ)/(1 − μ²/2) for a hinged rotor, zero twist).
    #[test]
    fn forward_flight_flaps_the_disc_back() {
        let r = Prop { blades: 2, hub_type: Some(Hub::Teetering), ..rotor() };
        let omega = 35.0;
        let (o, v) = r.trim(&flow(omega, 8.0, v3(-20.0, 0.0, 0.0)), false);
        let back = (-o.force.x).atan2(o.force.z);
        let (mu, lam) = (20.0 / (omega * 4.0), v / (omega * 4.0));
        let a1 = 2.0 * mu * (4.0 / 3.0 * 8f64.to_radians() - lam) / (1.0 - mu * mu / 2.0);
        println!("flapback {back:.3} rad, hinged-rotor estimate {a1:.3}");
        assert!(back > 0.4 * a1 && back < 2.5 * a1);
    }

    /// A tail rotor's untwisted symmetric blades thrust alike either way, and δ₃ holds its disc
    /// closer to the shaft in edgewise flight.
    #[test]
    fn tail_rotor_delta3_reduces_flapping_and_is_symmetric() {
        let tail = |delta3: f64| Prop { radius: 1.2, hub: 0.15, chord: 0.18, blades: 2, foil: 4, propeller: false, tail_rotor: true, delta3, hub_type: Some(Hub::Teetering), stiffness: 1.0 };
        let omega = 150.0;
        let r = tail(1.0);
        for air in [V3::ZERO, v3(-30.0, 0.0, 0.0)] {
            let up = r.trim(&flow(omega, 15.0, air), false).0.thrust;
            let down = r.trim(&flow(omega, -15.0, air), false).0.thrust;
            println!("air {air:?}: thrust {up:.1} / {down:.1}");
            assert!(up > 100.0 && (up + down).abs() < 1e-4 * up, "{up} vs {down}");
        }
        let flap = |p: &Prop| {
            let (o, _) = p.trim(&flow(omega, 15.0, v3(-40.0, 0.0, 0.0)), false);
            o.axis.reject(v3(0.0, 0.0, 1.0)).len()
        };
        let (free, coupled) = (flap(&tail(0.0)), flap(&r));
        println!("edgewise flapping: delta3 0 {free:.4} rad, delta3 1 {coupled:.4} rad");
        assert!(coupled < 0.8 * free, "{coupled} vs {free}");
        // Tail rotors do not enter vortex ring state.
        let desc = flow(omega, 15.0, v3(8.0, 0.0, 0.0));
        let (df, _) = r.trim(&desc, true);
        let q = r.inflow(&desc, &df, 0.0, true);
        assert_eq!(q.ring, 0.0);
        assert_eq!(q.depth, 0.0);
    }

    /// Inflow follows thrust in a fraction of a second (Pitt-Peters: 0.21·R/v in hover; NACA TN 3044
    /// measured the full build-up in 0.4-0.7 s), faster still in forward flight; only the vortex
    /// ring keeps Johnson's slow lag.
    #[test]
    fn inflow_time_constants() {
        let r = rotor();
        let hover = flow(35.0, 10.0, V3::ZERO);
        let (f, v) = r.trim(&hover, false);
        let q = r.inflow(&hover, &f, v, false);
        println!("hover v {v:.2} tau {:.3} (0.21 R/v {:.3}) ring tau {:.2}", q.tau, 0.212 * r.radius / v, q.tau_ring);
        assert!((q.tau / (0.212 * r.radius / v) - 1.0).abs() < 0.05);
        assert!(q.tau_ring > 5.0 * q.tau);
        let fast = flow(35.0, 10.0, v3(-40.0, 0.0, 0.0));
        let (ff, fv) = r.trim(&fast, false);
        assert!(r.inflow(&fast, &ff, fv, false).tau < 0.5 * q.tau);
    }

    /// A slow or stopped rotor in strong horizontal wind must not blow up Drees's inflow skew `kx`
    /// (which diverged as −μ² once vtip > 1 m/s) or spike negative torque.
    #[test]
    fn slow_rotor_in_strong_wind_stays_bounded() {
        let r = Prop { radius: 4.5, hub: 0.3, chord: 0.25, blades: 4, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(Hub::Hingeless), stiffness: 1.0 };
        for pitch in [0.0, 10.0] {
            let (o, _) = r.trim(&flow(0.5, pitch, v3(-35.0, 0.0, 0.0)), false);
            assert!(o.torque > -100.0, "pitch {pitch}°: torque {}", o.torque);
        }
        // Flat collective in a 35 m/s gale cannot spin up to flight speed.
        assert!(r.trim(&flow(5.0, 0.0, v3(-35.0, 0.0, 0.0)), false).0.torque > 0.0);
    }
}

