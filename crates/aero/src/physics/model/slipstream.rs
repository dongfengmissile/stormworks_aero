//! Propeller/rotor units, flap stops, slipstream tube, pitch helpers, and live propwash.

use std::f64::consts::PI;

use super::{atmosphere, LiveBody, Model};
use crate::math::{v3, V3};

/// One propeller or rotor part.
#[derive(Clone, Debug)]
pub struct PropUnit {
    pub comp: usize,
    pub body: u32,
    /// Blade-plane centre and spin axis, the part's x and z axes (cyclic): aero body frame.
    pub hub: V3,
    pub axis: V3,
    pub ex: V3,
    pub ez: V3,
    /// Spin for positive shaft speed: mirrored parts turn the other way (`force_emitter_draw`).
    pub spin: f64,
    pub def: crate::defs::PropDef,
    /// Blade width, x the part's own (`Designations::widths`).
    pub width: f64,
    /// Propeller blades (cambered, helical twist, rigid), else rotor: `def.airscrew`, not on tail rotors.
    pub airscrew: bool,
    /// The vanilla tail rotor (`marks::tail_rotor`): untwisted symmetric blades, pitch both ways,
    /// and its head (`Designations::tail_styles`).
    pub tail_rotor: bool,
    pub tail_style: Option<crate::marks::TailStyle>,
    /// Rotor hub type (`Designations::hubs`) and blade stiffness (`Designations::stiffness`).
    pub hub_type: Option<crate::physics::prop::Hub>,
    pub stiffness: f64,
    /// Lag damping, x the hub's own (`Designations::lag_damping`).
    pub lag_damping: f64,
}

/// A propeller's live state, read from the game each step.
#[derive(Clone, Copy, Debug, Default)]
pub struct PropLive {
    /// Shaft speed (game units: the blades turn `w · rotation_speed` rev/s).
    pub w: f64,
    /// Blade pitch −1..1 (blade angle 0.75·pitch rad, as drawn) and the cyclic inputs.
    pub pitch: f64,
    pub cyclic: [f64; 2],
    /// Blades still on (`OFF_PROP_ACTIVE`), of the part's `total_blades` slots: `active_mask`
    /// bit i is slot i, at `angle + i·2π/total_blades` (`OFF_PROP_ANGLE`, rad).
    pub blades: u32,
    pub total_blades: u32,
    pub active_mask: u32,
    pub angle: f64,
    pub length: f64,
    pub reversed: bool,
    /// The hinge turns the hub against the shaft speed's sign (`blur::hinge_against`).
    pub flip: bool,
}

/// A propeller's forces this step (world frame).
#[derive(Clone, Copy, Debug, Default)]
pub struct PropOut {
    pub force: V3,
    pub at: V3,
    /// Moment about the hub: in-plane (P-factor, hub stiffness) and the air's torque on the spin axis.
    pub moment: V3,
    pub axial: V3,
    pub thrust: f64,
    /// The air's torque against the spin (N·m) and the spin direction it was computed for.
    pub torque: f64,
    pub spin: f64,
    pub omega: f64,
    /// Quasi-steady inflow (m/s) the disc's inflow lags towards: the total, then its momentum
    /// baseline and vortex ring increment with their time constants (s), and the ring depth (0..1).
    pub v_target: f64,
    pub v_base: f64,
    pub tau: f64,
    pub v_ring: f64,
    pub tau_ring: f64,
    pub vrs: f64,
    /// Blade angle at 0.75 R (rad, collective only) and the stalled share of the blades (0..1).
    pub blade_angle: f64,
    pub stalled: f64,
    /// The plane the blade tips ride in (`prop::PropForce::axis`, world, unit) and the blades'
    /// coning toward the part's own shaft (`PropUnit::axis`), rad (`prop::Prop::coning`).
    pub disc: V3,
    pub cone: f64,
    /// The part of `cone` the blades bend through rather than turn at the hub (`prop::Prop::bend_of`).
    pub bend: f64,
    /// First harmonic of each blade's torque round the disc (`prop::PropForce::lag_harm`), world.
    pub lag_harm: V3,
    /// Rotors on their flap stops: the part of `moment` the stops carry (world), and the blades'
    /// gyroscopic stiffness (`prop::Prop::gyro`), for `stops_implicit`.
    pub stop: V3,
    pub gyro: f64,
    /// The tip-path plane's tilt from the shaft (`prop::Prop::forces_lagged`), world: the state
    /// `prop_live_step` takes back next step.
    pub flap: V3,
}

/// The flap stops' moment `stop` (world, `PropOut::stop`) as an implicit step of `dt` s takes it.
/// On the stops the disc goes with the shaft, so they carry the blades' whole gyroscopic moment, a
/// damper of `gyro` (N·I_b·Ω) on the airframe's turn across the shaft: on a light airframe far too
/// stiff for an explicit 60 Hz step (a 2 t UH-1-like build: about 100/s, the roll rate flipped
/// every tick). Implicit Euler scales it by 1/(1 + dt·gyro/I), I the airframe's inertia about the
/// moment (`inertia`: `Model::inertia`, aero body frame; `to_aero` turns a world axial vector into it).
pub fn stops_implicit(stop: V3, gyro: f64, inertia: [f64; 6], to_aero: impl Fn(V3) -> V3, dt: f64) -> V3 {
    if !(stop.len() > 0.0) || !(gyro > 0.0) {
        return stop;
    }
    let n = to_aero(stop).norm();
    let [ix, iy, iz, ixy, iyz, ixz] = inertia;
    let i = n.x * (ix * n.x + ixy * n.y + ixz * n.z) + n.y * (ixy * n.x + iy * n.y + iyz * n.z) + n.z * (ixz * n.x + iyz * n.y + iz * n.z);
    stop * (1.0 / (1.0 + dt * gyro / i.max(1.0)))
}

/// Shaft inertia per unit of the game's slot mass, kg·m². The shaft network conserves slot
/// mass × speed (`vehicle_shaft_network_step` 0x4C02A0), so a torque removes `Q·dt / (2π·I)`.
/// The game has no torque unit, so this is a choice: set so an aircraft propeller at its best static
/// pitch drains about half of what the game's own model takes for the same thrust (`T/1500` momentum
/// per tick). Matching the game there (2.4) stalled engines at coarse pitch on take-off, where stalled
/// blades take ~3x the power per thrust; at half, load passes the game's from about 50 m/s (it follows
/// power, the game's follows thrust). Smaller rotors load the shaft less still.
/// shortcut: one factor for all propellers; retune from players' readings.
const SHAFT_INERTIA: f64 = 4.8;
/// Rotor blades (not propellers, so not tail rotors) load the shaft about four times as hard per N·m
/// as propellers (`SHAFT_INERTIA`), calibrated against single-turbine jet and diesel output so a
/// hover leaves power margin while a sudden collective pull or stalled disc droops the shaft.
/// shortcut: one factor for all rotors; retune from players' readings.
const ROTOR_SHAFT_INERTIA: f64 = 1.0;

/// A propeller's or rotor's slipstream this tick, world frame: a tube behind the disc whose speed
/// along the thrust axis grows from `v0 + vi` at the disc to `v0 + 2·vi` far behind, and narrows to
/// keep its flow (momentum theory). In edgewise flight the in-plane air `v_in` carries it off
/// along the skewed `wake` (Glauert's skewed wake), so a rotor's wash sweeps aft as it speeds up.
#[derive(Clone, Copy, Debug)]
pub struct Slipstream {
    pub hub: V3,
    /// Thrust direction (the tip-path plane's normal for rotors).
    pub axis: V3,
    /// Upstream along the wake's centreline: the tube runs the other way. `axis` for propellers.
    pub wake: V3,
    pub radius: f64,
    /// Flight speed along the axis and the induced speed at the disc, m/s.
    pub v0: f64,
    pub vi: f64,
    /// Airspeed in the disc's plane, m/s (0 for propellers).
    pub v_in: f64,
}

impl Slipstream {
    /// Induced speed along the axis `s` m down the wake.
    pub fn induced_at(&self, s: f64) -> f64 {
        self.vi * (1.0 + s / (s * s + self.radius * self.radius).sqrt())
    }

    /// The air's speed along the wake `s` m down it.
    pub fn wake_speed_at(&self, s: f64) -> f64 {
        self.v_in.hypot(self.v0 + self.induced_at(s))
    }

    /// The air's speed along the axis and the tube's radius, `s` m down the wake. The tube keeps
    /// its flow at the whole speed through it, in-plane part included.
    pub fn section(&self, s: f64) -> (f64, f64) {
        let v_ind = self.induced_at(s);
        let v_disc = self.v_in.hypot(self.v0 + self.vi).max(1e-3);
        let v_wake = self.v_in.hypot(self.v0 + v_ind).max(1e-3);
        (self.v0 + v_ind, self.radius * (v_disc / v_wake).sqrt())
    }

    /// The slipstream as line segments for the F9 view: (from, to, opacity 0..1, thickness px).
    /// Rings along the narrowing, skewed tube and streamlines that twist with the swirl (`circ` = r·vθ,
    /// m²/s, signed about the thrust axis), with bright bands drifting downstream over `time` (s).
    /// Brightest at the disc, fading to nothing 8 radii down the wake (the wash itself has no end).
    pub fn wash_lines(&self, circ: f64, time: f64) -> Vec<(V3, V3, f32, f32)> {
        use std::f64::consts::TAU;
        const RINGS: usize = 8;
        const AROUND: usize = 24;
        const LINES: usize = 6;
        const STEPS: usize = 32;
        let len = 8.0 * self.radius;
        // A weak wash (idling, or cruising: a few m/s over the free stream) is fainter, but stays
        // readable; full strength from 30 m/s over the free stream.
        let strength = 0.5 + 0.5 * (2.0 * self.vi / 30.0).clamp(0.0, 1.0);
        let side = if self.axis.y.abs() < 0.9 { v3(0.0, 1.0, 0.0) } else { v3(1.0, 0.0, 0.0) };
        let e1 = self.axis.cross(side).norm();
        let e2 = self.axis.cross(e1);
        // Rings lie parallel to the disc, their centres down the wake.
        let at = |s: f64, r: f64, th: f64| self.hub - self.wake * s + (e1 * th.cos() + e2 * th.sin()) * r;
        let fade = |x: f64| (1.0 - x / len).max(0.0).powf(1.5);
        let mut out = Vec::with_capacity(RINGS * AROUND + LINES * STEPS);
        for i in 0..RINGS {
            let x = len * i as f64 / RINGS as f64;
            let r = self.section(x).1;
            for k in 0..AROUND {
                out.push((at(x, r, TAU * k as f64 / AROUND as f64), at(x, r, TAU * (k + 1) as f64 / AROUND as f64), (0.8 * strength * fade(x)) as f32, 2.0));
            }
        }
        let dx = len / STEPS as f64;
        // Bands a radius and a half apart, drifting at a quarter of the wash's speed (readable, not a flicker).
        let drift = 0.25 * self.v_in.hypot(self.v0 + 2.0 * self.vi) * time;
        for j in 0..LINES {
            let mut th = TAU * j as f64 / LINES as f64;
            let mut prev = at(0.0, 0.75 * self.radius, th);
            for i in 1..=STEPS {
                let x = dx * i as f64;
                let r = 0.75 * self.section(x).1;
                // The air turns vθ/r = circ/r² while it moves down the wake.
                th += circ / (r * r * self.wake_speed_at(x)) * dx;
                let p = at(x, r, th);
                let band = 0.5 + 0.5 * (TAU * (x - drift) / (1.5 * self.radius)).cos();
                out.push((prev, p, (strength * fade(x - 0.5 * dx) * (0.4 + 0.6 * band)) as f32, 2.5));
                prev = p;
            }
        }
        out
    }

    /// Inside the tube at world point `p`: the air's speed along the axis there and the radial vector
    /// from the wake's centreline, in a plane parallel to the disc.
    pub fn at(&self, p: V3) -> Option<(f64, V3)> {
        let d = p - self.hub;
        let x = -d.dot(self.axis);
        if x <= 0.0 {
            return None; // ahead of the disc
        }
        let s = x / self.wake.dot(self.axis).max(0.05);
        let rv = d + self.wake * s;
        let (speed, tube) = self.section(s);
        (rv.len() <= tube).then_some((speed, rv))
    }
}

/// Propeller blade angle at 0.75 R per unit pitch input, rad: full input feathers the blades at
/// 90°. The game's own is 0.75 (43°, `knowledge/vehicle-model.md`); `blur` draws ours.
pub const BLADE_PITCH_RAD: f64 = std::f64::consts::FRAC_PI_2;
/// Rotor blade angle at 0.75 R at full collective up and down, rad: the pitch stops of a real
/// head (a rotor feathered to 90° has no use). Linear either side of 0 (flat blades); the drawn
/// heads' swashplates are built for this whole range plus full cyclic (`hubmodel`).
pub const ROTOR_PITCH_UP: f64 = 20.0 * std::f64::consts::PI / 180.0;
pub const ROTOR_PITCH_DOWN: f64 = 6.0 * std::f64::consts::PI / 180.0;
/// Tail rotor blade angle at full pedal either way, rad.
pub const TAIL_ROTOR_PITCH: f64 = 25.0 * PI / 180.0;

/// Blade angle at 0.75 R for collective input `p` (−1..1): rotor blades (`airscrew` false)
/// between their stops, propeller blades to feathering.
pub fn blade_pitch(p: f64, airscrew: bool) -> f64 {
    blade_pitch_for(p, airscrew, false)
}

/// `blade_pitch`, with tail rotor blades (`tail_rotor`) symmetric to `TAIL_ROTOR_PITCH`.
pub fn blade_pitch_for(p: f64, airscrew: bool, tail_rotor: bool) -> f64 {
    let p = p.clamp(-1.0, 1.0);
    if tail_rotor {
        TAIL_ROTOR_PITCH * p
    } else if airscrew {
        BLADE_PITCH_RAD * p
    } else if p >= 0.0 {
        ROTOR_PITCH_UP * p
    } else {
        ROTOR_PITCH_DOWN * p
    }
}

/// The blade angle as drawn in the part's frame for collective `p`: `blade_pitch`, its stops
/// mirrored when the shaft turns backwards (`back`), as `prop_live` flies it: the mirror-image
/// rotor, whose climb range is negative collective.
pub fn drawn_pitch(p: f64, airscrew: bool, back: bool) -> f64 {
    drawn_pitch_for(p, airscrew, false, back)
}

/// `drawn_pitch` with `blade_pitch_for`'s tail rotor blades.
pub fn drawn_pitch_for(p: f64, airscrew: bool, tail_rotor: bool, back: bool) -> f64 {
    if back {
        -blade_pitch_for(-p, airscrew, tail_rotor)
    } else {
        blade_pitch_for(p, airscrew, tail_rotor)
    }
}

/// Cyclic blade angle per unit input, rad.
pub const CYCLIC_RAD: f64 = 0.2;


impl Model {
    /// The shaft load of part `k` at shaft speed `w`: (the part's slot mass, `max_force/1000 ·
    /// blades/8`; the shaft speed drop per tick per N·m of our blades' torque, shaft torque = blade
    /// torque × `rotation_speed`; the blades' polar inertia, kg·m², from the Lock number; the
    /// inertia the slot stands for at that drop, kg·m²).
    pub fn prop_load(&self, k: usize, blades: u32, length: f64, w: f64) -> (f64, f64, f64, f64) {
        let d = &self.props[k].def;
        let geom = self.prop_geom(k, blades, length);
        let mass = d.max_force / 1000.0 * blades.clamp(1, 8) as f64 / 8.0;
        // Tail rotors load the shaft as the propellers they were flown as before.
        let prop_like = self.props[k].airscrew || self.props[k].tail_rotor;
        let inertia = if prop_like { SHAFT_INERTIA } else { ROTOR_SHAFT_INERTIA };
        // Tail rotors run behind step-up gearboxes, which hand on slot mass × speed, not
        // power: the faster the shaft, the less of the engine's power reaches the load.
        let step_up = if prop_like && d.max_force <= 5_000.0 && geom.radius < 1.5 { (w.abs() / 8.0).clamp(1.0, 2.5) } else { 1.0 };
        let per_nm = if mass > 0.0 { step_up * d.rotation_speed / (60.0 * 2.0 * PI * inertia * mass) } else { 0.0 };
        let i_b = 1.225 * 2.0 * PI * geom.chord * geom.radius.powi(4) / crate::physics::prop::LOCK_NUMBER;
        let i_phys = (1.15 * blades.clamp(1, 8) as f64 * i_b).max(5.0);
        let i_slot = inertia * (1.0 + mass) / d.rotation_speed.powi(2).max(1e-4);
        (mass, per_nm, i_phys, i_slot)
    }

    /// The pitch input (−1..1, blade angle 0.75·p rad) where part `k` makes the most static
    /// sea-level thrust at blade speed `rps`: the knee where the blades stall and thrust levels
    /// off (more pitch then costs power for no thrust). Returns (pitch, thrust N, power W, blade stall share there).
    pub fn prop_peak(&self, k: usize, blades: u32, length: f64, rps: f64) -> Option<(f64, f64, f64, f64)> {
        let u = &self.props[k];
        if !(rps > 0.0) || u.def.rotation_speed <= 0.0 {
            return None;
        }
        let mut best: Option<(f64, PropOut)> = None;
        for i in 1..=100 {
            let p = i as f64 * 0.01;
            let o = self.prop_settled(k, blades, length, rps, p, 0.0);
            match &best {
                // Past the stall thrust levels off while power keeps climbing: stop at the knee.
                Some((_, b)) if o.stalled > 0.0 && o.thrust < 1.005 * b.thrust => break,
                Some((_, b)) if o.thrust <= b.thrust => {}
                _ => best = Some((p, o)),
            }
        }
        best.map(|(p, o)| (p, o.thrust, o.torque * o.omega, o.stalled))
    }

    /// Part `k` at sea level with its inflow settled: blade speed `rps`, pitch input `pitch`,
    /// flying along its thrust axis at `speed` m/s.
    pub fn prop_settled(&self, k: usize, blades: u32, length: f64, rps: f64, pitch: f64, speed: f64) -> PropOut {
        let u = &self.props[k];
        let mut lb = LiveBody {
            origin: V3::ZERO,
            rot: [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)],
            trans: v3(0.0, 100.0, 0.0),
            com: V3::ZERO,
            vel: V3::ZERO,
            omega: V3::ZERO,
            wind: V3::ZERO,
        };
        lb.vel = lb.dir_to_world(u.axis).norm() * speed;
        let s = PropLive {
            w: rps / u.def.rotation_speed,
            pitch,
            cyclic: [0.0; 2],
            blades,
            total_blades: blades,
            active_mask: (1u32 << blades.clamp(1, 8)) - 1,
            angle: 0.0,
            length,
            reversed: false,
            flip: false,
        };
        // Bisect the inflow: more inflow, less thrust, so `v_target − v` falls with v. (Fixed-point
        // iteration oscillates near zero thrust.)
        let vtip = 2.0 * PI * rps * self.prop_geom(k, blades, length).radius;
        let (mut lo, mut hi) = (-0.5 * vtip, 0.5 * vtip);
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if self.prop_live(k, &lb, &s, mid, false).v_target > mid {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        self.prop_live(k, &lb, &s, 0.5 * (lo + hi), false)
    }

    /// Blade geometry at the part's blade count and length.
    pub fn prop_geom(&self, k: usize, blades: u32, length: f64) -> crate::physics::prop::Prop {
        let u = &self.props[k];
        let d = &u.def;
        let s = crate::defs::PropDef::scale(length);
        let blades = blades.clamp(1, 8);
        let hub_type = if u.tail_rotor {
            use crate::marks::TailStyle;
            Some(match TailStyle::of(u.tail_style, blades) {
                TailStyle::Teetering | TailStyle::Scissor => crate::physics::prop::Hub::Teetering,
                TailStyle::Crossbeam => crate::physics::prop::Hub::Hingeless,
                TailStyle::Articulated => crate::physics::prop::Hub::Hinged,
            })
        } else {
            u.hub_type
        };
        crate::physics::prop::Prop {
            radius: d.radius * s,
            hub: d.root * s,
            chord: d.chord * s * u.width,
            blades,
            foil: if u.airscrew { 2 } else { 4 }, // NACA 2412 propellers, NACA 0012 rotors and tail rotors
            propeller: u.airscrew,
            tail_rotor: u.tail_rotor,
            // Tail rotor heads have their flap hinge skewed 45° (δ3) to keep the blades' flapping down.
            delta3: if u.tail_rotor { 1.0 } else { 0.0 },
            hub_type,
            stiffness: u.stiffness,
        }
    }

    /// The lead-lag of rotor `k` (None: propellers and teetering heads).
    pub fn prop_lag(&self, k: usize, blades: u32, length: f64) -> Option<crate::rotor::lag::Params> {
        crate::rotor::lag::Params::of(&self.prop_geom(k, blades, length), self.props[k].lag_damping)
    }

    /// Forces of propeller `k` on body pose `lb` at mean inflow `v` (m/s).
    /// A stopped rotor's drawn coning and bend (`PropOut::cone`, `bend`), shaft upright: for a body
    /// that is asleep and steps no physics.
    pub fn prop_rest(&self, k: usize, s: &PropLive) -> (f64, f64) {
        let geom = self.prop_geom(k, s.blades, s.length);
        let cone = geom.coning(0.0, 0.0, 9.81);
        let turn = if s.reversed { -1.0 } else { 1.0 };
        (cone * turn, geom.bend_of(cone) * turn)
    }

    pub fn prop_live(&self, k: usize, lb: &LiveBody, s: &PropLive, v: f64, vrs: bool) -> PropOut {
        self.prop_live_step(k, lb, s, v, vrs, None, 0.0)
    }

    /// `prop_live` with the rotor's tip-path plane carried over from the last step (`PropOut::flap`,
    /// world) and lagging `dt` s behind (`prop::Prop::forces_lagged`).
    #[allow(clippy::too_many_arguments)]
    pub fn prop_live_step(&self, k: usize, lb: &LiveBody, s: &PropLive, v: f64, vrs: bool, prev_flap: Option<V3>, dt: f64) -> PropOut {
        let u = &self.props[k];
        let geom = self.prop_geom(k, s.blades, s.length);
        let at = lb.to_world(u.hub);
        let axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
        let air = lb.wind - (lb.vel + lb.omega.cross(at - lb.com));
        let atm = atmosphere(at.y);
        // Turning backwards (a counter-rotating rotor on a reversing gearbox) it is the mirror-image rotor:
        // left-handed blades at the opposite pitch, so thrust follows sign(speed · pitch) as in the game.
        // The game has no left-handed blades, so the trailing edge leading is not held against it.
        let back = s.w < 0.0;
        let spin = u.spin * if back { -1.0 } else { 1.0 } * if s.flip { -1.0 } else { 1.0 };
        // Its pitch stops are mirrored too: negative collective is its climb range (`ROTOR_PITCH_UP`).
        let beta = blade_pitch_for(if back { -s.pitch } else { s.pitch }, u.airscrew, u.tail_rotor);
        let mut cyclic = V3::ZERO;
        if u.def.rotor() {
            let t = lb.dir_to_world(u.ex) * s.cyclic[0] + lb.dir_to_world(u.ez) * s.cyclic[1];
            cyclic = axis.cross(t) * (CYCLIC_RAD * spin);
        }
        let flow = crate::physics::prop::PropFlow {
            rate: lb.omega,
            axis,
            spin,
            omega: 2.0 * PI * s.w.abs() * u.def.rotation_speed,
            pitch: beta,
            cyclic,
            air,
            rho: atm.rho,
            a: atm.a,
        };
        // "Coaxial" rotors are one disc with a power output on top for a second rotor.
        let (f, flap) = geom.forces_lagged(&flow, v, prev_flap, dt);
        let q = geom.inflow(&flow, &f, v, vrs);
        // The thrust and coning act along `axis`, which is the part's shaft turned round when reversed.
        let cone = geom.coning(f.thrust, flow.omega, 9.81 * axis.y);
        let turn = if s.reversed { -1.0 } else { 1.0 };
        let (mut force, mut moment) = (f.force, f.moment);
        // Blades lost unevenly: the rest whirl the hub round with the spin (their centrifugal pull)
        // and lift on one side of it. The averaged-over-a-turn model above has neither.
        if s.total_blades >= 2 && s.blades > 0 && s.blades < s.total_blades && flow.omega > 0.5 {
            let (mut ux, mut uz) = (0.0f64, 0.0f64);
            let step = std::f64::consts::TAU / s.total_blades as f64;
            for i in 0..s.total_blades {
                if (s.active_mask & (1u32 << i)) != 0 {
                    let psi = s.angle + i as f64 * step;
                    ux += psi.cos();
                    uz += psi.sin();
                }
            }
            if ux.hypot(uz) > 1e-4 {
                let mut ex_w = lb.dir_to_world(u.ex).reject(axis);
                if ex_w.len() < 1e-6 {
                    let t = if axis.x.abs() < 0.9 { v3(1.0, 0.0, 0.0) } else { v3(0.0, 1.0, 0.0) };
                    ex_w = t.reject(axis);
                }
                let ex_w = ex_w.norm();
                let ez_w = axis.cross(ex_w);
                let u_world = ex_w * ux + ez_w * uz;
                // Blade first mass moment from the Lock-number blade (`prop::LOCK_NUMBER` ~ 8), capped
                // at 2.5 g of the airframe so a light build is shaken, not thrown.
                let s_blade = 1.5 * (1.225 * 2.0 * PI * geom.chord * geom.radius.powi(3) / 8.0);
                let f_cf_raw = s_blade * flow.omega * flow.omega * u_world.len();
                let f_cf_cap = 2.5 * 9.81 * self.mass.max(50.0);
                force = force + u_world.norm() * f_cf_raw.min(f_cf_cap);
                let m_asym_raw = (u_world * (0.7 * geom.radius)).cross(axis * (f.thrust / s.blades as f64));
                let m_cap = f_cf_cap * geom.radius.max(0.5);
                moment = moment + if m_asym_raw.len() > m_cap { m_asym_raw.norm() * m_cap } else { m_asym_raw };
            }
        }
        PropOut {
            force,
            at,
            moment,
            axial: axis * f.moment.dot(axis),
            thrust: f.thrust,
            torque: f.torque,
            spin,
            omega: flow.omega,
            v_target: q.base + q.ring,
            v_base: q.base,
            tau: q.tau,
            v_ring: q.ring,
            tau_ring: q.tau_ring,
            vrs: q.depth,
            blade_angle: flow.pitch,
            stalled: f.stalled,
            disc: f.axis,
            cone: cone * turn,
            bend: geom.bend_of(cone) * turn,
            lag_harm: f.lag_harm,
            stop: f.stop,
            gyro: geom.gyro(flow.omega),
            flap,
        }
    }

    /// The slipstream of propeller or rotor `k` (None when it is stopped or near zero thrust).
    /// `v`: induced speed at the disc, m/s (negative when thrust reverses, e.g. negative collective).
    /// `flap_world`: a rotor's tip-path plane tilt from the shaft (`PropOut::flap`), which turns its
    /// wash with the disc.
    pub fn slipstream(&self, k: usize, lb: &LiveBody, s: &PropLive, v: f64, flap_world: Option<V3>) -> Option<Slipstream> {
        let u = &self.props[k];
        let mut axis = lb.dir_to_world(u.axis).norm() * if s.reversed { -1.0 } else { 1.0 };
        let hub = lb.to_world(u.hub);
        let radius = self.prop_geom(k, s.blades, s.length).radius;
        let vi = v.abs();
        if !(vi > 0.5 && radius > 0.0) {
            return None;
        }
        let v_hub = lb.vel + lb.omega.cross(hub - lb.com) - lb.wind;
        if u.airscrew {
            if v < 0.0 {
                axis = -axis;
            }
            let v0 = v_hub.dot(axis).max(0.0);
            return Some(Slipstream { hub, axis, wake: axis, radius, v0, vi, v_in: 0.0 });
        }
        if let Some(f) = flap_world {
            axis = (axis - f).norm();
        }
        if v < 0.0 {
            axis = -axis;
        }
        let v0 = v_hub.dot(axis).max(0.0);
        let v_in = v_hub - axis * v_hub.dot(axis);
        // The air leaves the disc at the in-plane flow plus the axial flow through it.
        let wake = v_in + axis * (v0 + vi);
        let wake = if wake.len() > 1e-3 { wake.norm() } else { axis };
        Some(Slipstream { hub, axis, wake, radius, v0, vi, v_in: v_in.len() })
    }

    /// Rolling moment (world, N·m) the propeller's rotating slipstream puts on the wing and tail
    /// cells inside it: it opposes the torque reaction. Momentum theory, constant circulation: the
    /// wake carries the torque as swirl, r·vθ = Q / (ρ·V_disc·πR²). A cell meets the swirl as a
    /// change of angle of attack at the wake's speed; its lift slope is that of a wing as wide as
    /// the tube, and it stalls at cl 1.2. Never more than Q: that is all the swirl there is.
    /// NACA TN 1146 measured 40-50 % cancelled by wing + fuselage on a low-wing single without its tail.
    pub fn swirl_recovery(&self, slip: &Slipstream, bodies: &[LiveBody], out: &PropOut) -> V3 {
        if !(out.torque > 1.0) || bodies.is_empty() {
            return V3::ZERO;
        }
        let (axis, radius) = (slip.axis, slip.radius);
        // `out.spin` is signed about `out.disc`; flip it when reverse thrust flipped `slip.axis`.
        let spin = if slip.axis.dot(out.disc) < 0.0 { -out.spin } else { out.spin };
        let rho = atmosphere(slip.hub.y).rho;
        let circ = out.torque / (rho * (slip.v0 + slip.vi) * PI * radius * radius);
        // Per panel: how far behind the disc it sits, and the moment the full swirl would give it.
        let mut parts: Vec<(f64, f64)> = Vec::new();
        for p in self.panels.iter().filter(|p| !p.cells.is_empty()) {
            let b = &bodies[self.panel_body(p).min(bodies.len() - 1)];
            let n = b.dir_to_world(p.n);
            let cell_area = p.area / p.cells.len() as f64;
            let ar = 2.0 * radius / p.mac.max(0.05);
            let slope = 2.0 * PI * ar / (ar + 2.0);
            let mut m = 0.0;
            for &c in &p.cells {
                let Some((speed, rv)) = slip.at(b.to_world(crate::physics::body::aero_pos(self.grid.cell(c)))) else { continue };
                let r = rv.len().max(1e-6);
                // The air turns the way the blades do: along spin·(axis × r).
                let swirl = axis.cross(rv) * (spin * circ / (r * r.max(0.2 * radius)));
                let cl = (slope * swirl.dot(n) / speed).clamp(-1.2, 1.2);
                let f = n * (0.5 * rho * speed * speed * cl * cell_area);
                m += rv.cross(f).dot(axis) * spin;
            }
            if m != 0.0 {
                parts.push((-(b.to_world(p.centroid) - slip.hub).dot(axis), m));
            }
        }
        // Front to back: each surface meets only the swirl the ones ahead of it left.
        parts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut left = out.torque;
        for (_, m) in parts {
            left -= (m * left / out.torque).clamp(-left, left);
        }
        // Against the torque reaction (−spin·Q about the axis) only; `left` never passes zero, so at
        // most all of it: a design with enough surface in the slipstream straightens it completely.
        axis * ((out.torque - left).clamp(0.0, out.torque) * spin)
    }
}
