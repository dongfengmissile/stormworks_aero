//! F9 telemetry structs, watch diagnostics, and per-tick flight data calculation.

use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::Mutex;

#[cfg(feature = "logging")]
use std::sync::atomic::{AtomicU64, Ordering};
#[cfg(feature = "logging")]
use super::v3_f64;
#[cfg(feature = "logging")]
use crate::game::editor::ptr_ok;
#[cfg(feature = "logging")]
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::physics::model::{LiveBody, Model};

/// One force for the debug arrows: world point, lift part (across the airflow), drag part.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Arrow {
    pub at: V3,
    pub lift: V3,
    pub drag: V3,
    /// Body pointer and the same arrow in its grid frame (voxel·0.25 m), so the overlay can
    /// place it with the body's render matrix every frame instead of at physics-tick positions.
    pub body: usize,
    pub local_at: V3,
    pub local_lift: V3,
    pub local_drag: V3,
    /// Panel (true) or fuselage (false).
    pub wing: bool,
}

/// Flight data of one vehicle this tick (FAR's flight data readout).
#[derive(Clone, Debug, Default)]
pub(crate) struct VehicleDebug {
    pub id: u32,
    pub designations: String,
    pub airspeed: f64,
    pub mach: f64,
    pub alt: f64,
    pub q: f64,
    /// Air density at the vehicle, kg/m³.
    pub rho: f64,
    pub aoa: f64,
    pub beta: f64,
    pub cl: f64,
    pub cd: f64,
    pub lift: f64,
    pub drag: f64,
    pub weight: f64,
    /// Vehicle mass gravity acts on, kg: the physics bodies plus the fluid in their tanks (`fluid_mass`).
    pub mass: f64,
    /// Estimated thrust along the nose, N.
    pub thrust: f64,
    /// Game-applied force along the nose last step (engines, propellers), N, if the game applied any.
    pub thrust_exact: Option<f64>,
    pub thrust_source: String,
    /// Measured physics step, s (game time per step).
    pub step: f64,
    /// Lowest wing panel's height above the surface, m, and its induced-drag factor φ (ground effect).
    pub ground: Option<(f64, f64)>,
    /// Main body pointer, and the CG / centre of lift as (world point, main-body grid position).
    pub main_body: usize,
    pub cg: Option<(V3, V3)>,
    pub col: Option<(V3, V3)>,
    /// Static margin: CG ahead of the centre of lift, m (positive = stable), and the reference chord.
    pub margin: Option<f64>,
    pub mac: f64,
    /// Centre of thrust (world, main-body grid) and the total thrust vector (world, N).
    pub thrust_at: Option<((V3, V3), V3)>,
    /// Live centre of lift (world, main-body grid).
    pub lift_at: Option<(V3, V3)>,
    pub com: V3,
    pub arrows: Vec<Arrow>,
    pub stalled: usize,
    pub panels: usize,
    pub flex_tip_m: f64,
    pub flex_twist_deg: f64,
    pub flex_flutter: f64,
    pub flex_strain: f64,
    pub props: Vec<PropDebug>,
}

/// One propeller or rotor in the flight data.
#[derive(Clone, Debug, Default)]
pub(crate) struct PropDebug {
    pub name: String,
    /// Blade speed, RPS.
    pub rps: f64,
    /// Shaft speed, RPS (the game's unit).
    pub shaft: f64,
    pub thrust: f64,
    /// Power the air takes from the shaft, W (negative: the air drives it), the air's torque
    /// against the spin (N·m), and the most power taken in the last 2 s.
    pub power: f64,
    pub torque: f64,
    pub peak_power: f64,
    pub vrs: f64,
    /// Blade angle at 0.75 R, degrees, and the stalled share of the blades (0..1).
    pub blade_deg: f64,
    pub stalled: f64,
    /// Body pointer, then hub and net force as (world, the body's grid frame): the overlay places
    /// them with the body's render matrix every frame.
    pub body: usize,
    pub hub: (V3, V3),
    pub force: (V3, V3),
    /// Slipstream of a propeller or rotor under power (world), its `axis` and `wake` in the body's
    /// grid frame, and its swirl r·vθ (m²/s, signed by the spin).
    pub wash: Option<(crate::physics::model::Slipstream, [V3; 2], f64)>,
}

/// Set by the overlay while the flight data window or the arrows are shown.
pub(crate) static DEBUG_WANTED: AtomicBool = AtomicBool::new(false);

/// Flight data, arrows and stall paint only for vehicles whose CoM is within this of `debug_focus`,
/// plus the vehicle's own size (a long aircraft's seat is far from its CoM).
pub(super) const DEBUG_RADIUS: f64 = 20.0;
/// Once shown, a vehicle stays until this much further out, so one hovering at the edge does not flicker.
pub(super) const DEBUG_HYSTERESIS: f64 = 5.0;

/// Latest flight data of every vehicle the plugin flies (update thread -> overlay).
pub(crate) static DEBUG: Mutex<Vec<VehicleDebug>> = Mutex::new(Vec::new());

/// Watched vehicle, 5 lines a second: attitude, rates and our air moment in its own frame, and the
/// game's rotational inertia beside the model's (a tumble diagnosis).
#[cfg(feature = "logging")]
pub(super) fn watch_log(id: u32, mb: &LiveBody, rb: usize, model: &Model, forces: &[crate::physics::model::LiveForce], dt: f64, fmax: f64, deflect: &[f64]) {
    // Step lag check: Bullet should turn the moment we apply now into the next spin change,
    // dω = I⁻¹·M·dt. Compare the measured dω with this tick's and the previous tick's moment.
    // (id, ω, moments applied 1 and 2 ticks ago, sums: |dω|², |dω − pred(M₋₁)|², |dω − pred(M₋₂)|²)
    static LAG: Mutex<(u32, V3, V3, V3, [f64; 3])> = Mutex::new((0, V3::ZERO, V3::ZERO, V3::ZERO, [0.0; 3]));
    // Spin change our moment does not explain, summed over the window (aero frame, rad/s), and ticks.
    static RESID: Mutex<(V3, f64)> = Mutex::new((V3::ZERO, 0.0));
    let applied = forces.iter().fold(V3::ZERO, |a, f| {
        let k = if f.force.len() > fmax { fmax / f.force.len() } else { 1.0 };
        a + (f.at - mb.com).cross(f.force * k) + f.torque * k
    });
    let row = |r: usize| if ptr_ok(rb, 0x330 + 96) { unsafe { v3_f64(rb + 0x330 + 32 * r) } } else { V3::ZERO };
    let iinv = [row(0), row(1), row(2)]; // btRigidBody::m_invInertiaTensorWorld, rows
    let pred = |m: V3| v3(iinv[0].dot(m), iinv[1].dot(m), iinv[2].dot(m)) * dt;
    let lag_line = {
        let mut g = LAG.lock().unwrap_or_else(|p| p.into_inner());
        if g.0 != id {
            *g = (id, mb.omega, applied, applied, [0.0; 3]);
        }
        let dw = mb.omega - g.1;
        {
            let mut r = RESID.lock().unwrap_or_else(|p| p.into_inner());
            *r = (r.0 + mb.axial_to_aero(dw - pred(g.2)), r.1 + 1.0);
        }
        g.4[0] += dw.dot(dw);
        g.4[1] += (dw - pred(g.2)).dot(dw - pred(g.2));
        g.4[2] += (dw - pred(g.3)).dot(dw - pred(g.3));
        (g.1, g.3, g.2) = (mb.omega, g.2, applied);
        g.4
    };
    static LAST: AtomicU64 = AtomicU64::new(0);
    let now = crate::game::editor::now_ms();
    if now.saturating_sub(LAST.load(Ordering::Relaxed)) < 200 {
        return;
    }
    LAST.store(now, Ordering::Relaxed);
    LAG.lock().unwrap_or_else(|p| p.into_inner()).4 = [0.0; 3];
    let rel = |x: f64| if lag_line[0] > 1e-12 { (x / lag_line[0]).sqrt() } else { 0.0 };
    let (rs, n) = std::mem::replace(&mut *RESID.lock().unwrap_or_else(|p| p.into_inner()), (V3::ZERO, 0.0));
    let racc = rs * (1.0 / (n.max(1.0) * dt.max(1e-4))); // mean angular acceleration from everything but our air moment
    let fins: Vec<String> = deflect.iter().filter(|d| **d != 0.0).map(|d| format!("{:.1}", d.to_degrees())).collect();
    log_line(&format!(
        "watch {id}: spin change unexplained by our moment of the last tick {:.2}, of the tick before {:.2} (0 = exact); other angular accel roll/pitch/yaw {:.1} {:.1} {:.1} rad/s²; live fin angles deg [{}]",
        rel(lag_line[1]), rel(lag_line[2]), racc.x, racc.y, racc.z, fins.join(" ")
    ));
    let va = mb.dir_to_aero(mb.vel - mb.wind);
    let speed = va.len().max(1e-6);
    let w = mb.axial_to_aero(mb.omega);
    let mo = mb.axial_to_aero(forces.iter().fold(V3::ZERO, |a, f| a + (f.at - mb.com).cross(f.force) + f.torque));
    // btRigidBody::m_invInertiaLocal (rb+0x440, f64x3, principal axes): from the layout around +976 / +1056 / +1152.
    let inv = if ptr_ok(rb, 0x440 + 24) { unsafe { v3_f64(rb + 0x440) } } else { V3::ZERO };
    let gi = |x: f64| if x > 0.0 { 1.0 / x } else { 0.0 };
    log_line(&format!(
        "watch {id}: M {:.2} alpha {:.1} beta {:.1} deg | p q r {:.1} {:.1} {:.1} rad/s | air moment {:.0} {:.0} {:.0} N·m | dt {:.4} | I game {:.2} {:.2} {:.2} model {:.2} {:.2} {:.2}",
        speed / crate::physics::model::atmosphere(mb.com.y).a,
        va.z.atan2(va.x).to_degrees(),
        (va.y / speed).asin().to_degrees(),
        w.x, w.y, w.z, mo.x, mo.y, mo.z, dt,
        gi(inv.x), gi(inv.y), gi(inv.z),
        model.inertia[0], model.inertia[1], model.inertia[2]
    ));
}

/// Airflow, coefficients and lift/drag arrows (fuselage + one per whole wing) from this tick's forces.
#[allow(clippy::too_many_arguments)]
pub(super) fn flight_data(
    id: u32,
    des: &str,
    m: &Model,
    lbs: &[LiveBody],
    bodies: &[usize],
    main: usize,
    forces: &[crate::physics::model::LiveForce],
    stall: &[f64],
    mass: f64,
) -> VehicleDebug {
    let mb = &lbs[main];
    let com = mb.to_world(m.com);
    let v = mb.vel + mb.omega.cross(com - mb.com) - mb.wind;
    let speed = v.len();
    let at = crate::physics::model::atmosphere(com.y);
    let q = 0.5 * at.rho * speed * speed;
    let va = mb.dir_to_aero(v);
    let d = if speed > 1e-6 { v * (1.0 / speed) } else { V3::ZERO };
    let split = |f: V3| {
        let drag = d * f.dot(d);
        (f - drag, drag)
    };
    // Group: 0 = fuselage, 1 + wing id per panel (forces[1 + i] is panel i).
    let mut groups: HashMap<usize, (V3, V3, f64, usize, f64)> = HashMap::new(); // force, Σ|F|·at, Σ|F|, body, best area
    let (mut lift, mut drag) = (V3::ZERO, V3::ZERO);
    for (i, f) in forces.iter().enumerate() {
        let (l, dr) = split(f.force);
        lift += l;
        drag += dr;
        let (key, area) =
            if i == 0 { (0, f64::MAX) } else { (1 + m.wing_of.get(i - 1).copied().unwrap_or(i - 1), m.panels.get(i - 1).map_or(0.0, |p| p.area)) };
        let g = groups.entry(key).or_insert((V3::ZERO, V3::ZERO, 0.0, f.body, -1.0));
        let w = f.force.len().max(1e-6);
        g.0 += f.force;
        g.1 += f.at * w;
        g.2 += w;
        if area > g.4 {
            (g.3, g.4) = (f.body, area); // the surface rides on its biggest panel's body
        }
    }
    let mut arrows: Vec<Arrow> = groups
        .into_iter()
        .map(|(key, (force, sum_at, w, b, _))| {
            let at = sum_at * (1.0 / w);
            let (l, dr) = split(force);
            let lb = &lbs[b.min(lbs.len() - 1)];
            Arrow {
                at,
                lift: l,
                drag: dr,
                body: bodies.get(b).copied().unwrap_or(0),
                local_at: lb.world_to_grid(at),
                local_lift: lb.world_dir_to_grid(l),
                local_drag: lb.world_dir_to_grid(dr),
                wing: key > 0,
            }
        })
        .collect();
    arrows.sort_by_key(|a| a.wing);
    // Lift is positive toward the vehicle's up (aero −z).
    let up = mb.dir_to_world(v3(0.0, 0.0, -1.0));
    let qs = (q * m.s_ref).max(1e-9);
    // Centre of lift (KSP's CoL): where the live lift acts, so it moves with flaps, AoA and stall.
    let (wl, wlp) = forces.iter().fold((0.0, V3::ZERO), |a, f| {
        let l = split(f.force).0.dot(up);
        (a.0 + l, a.1 + f.at * l)
    });
    let lift_at = (wl.abs() > 0.02 * mass * 9.81).then(|| {
        let p = wlp * (1.0 / wl);
        (p, mb.world_to_grid(p))
    });
    VehicleDebug {
        lift_at,
        id,
        designations: des.to_string(),
        airspeed: speed,
        mach: speed / at.a,
        alt: com.y,
        q,
        rho: at.rho,
        aoa: va.z.atan2(va.x),
        beta: (va.y / speed.max(1e-9)).clamp(-1.0, 1.0).asin(),
        cl: lift.dot(up).signum() * lift.len() / qs,
        cd: -drag.dot(d) / qs,
        lift: lift.len(),
        drag: drag.len(),
        weight: mass * 9.81,
        mass,
        thrust: 0.0,
        thrust_exact: None,
        thrust_source: String::new(),
        ground: None,
        main_body: 0,
        cg: None,
        col: None,
        margin: None,
        mac: 0.0,
        thrust_at: None,
        step: 0.0,
        com,
        arrows,
        stalled: stall.iter().filter(|&&s| s > 0.5).count(),
        panels: m.panels.len(),
        flex_tip_m: 0.0,
        flex_twist_deg: 0.0,
        flex_flutter: 0.0,
        flex_strain: 0.0,
        props: Vec::new(),
    }
}
