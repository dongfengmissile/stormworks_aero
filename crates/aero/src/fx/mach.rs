//! The vapour cone round the fuselage near and past Mach 1. The air speeds up over the body's
//! thickest parts, so it expands and cools; where it cools past the dew point (with the same
//! supersaturation margin as the wing mist) it condenses, and the shock that ends the supersonic
//! pocket behind the suction peak warms it again: a bell of mist with a sharp rear face. Its
//! pressure field is the linearised flow round the body's area distribution (`BodyAero::xs`), a
//! line of sources of strength dA/ds, with Kármán-Tsien's compressibility near Mach 1. Far out the
//! flow sees the area distribution smoothed (Whitcomb's equivalent body), so a canopy, intakes and
//! the wing root merge into one cone over the main wing-body. Faster, the shock moves aft across the
//! pocket, and past Mach 1 the bow shock ahead warms and dries the air (Rankine-Hugoniot): the cone
//! leans back to the Mach angle and fades on blunt bodies. Drawn by ray-marching a box round it
//! (`fx::draw`, `fx::glsl::CONE_FRAGMENT`).

use std::f64::consts::PI;

use crate::fx::{extinction_per_pa, saturation_drop, saturation_pressure};
use crate::math::V3;
use crate::physics::body::BodyAero;
use crate::physics::model::{LiveBody, LiveForce, Model};

const R_AIR: f64 = 287.05;
/// Supersaturation the air must reach for the cone to show (as `fx::wing`'s mist: it crosses the
/// cold zone in milliseconds).
const S_CONE: f64 = 1.20;
/// Its droplets are about as small as the wing mist's, so the same water is denser than a trail's.
const CONE_DENSER: f64 = 2.0;
/// The cone eases in and out over these, s.
const RISE_S: f64 = 0.08;
const FALL_S: f64 = 0.20;
/// The flow distance wraps here, m (as `fx::wing`).
const FLOW_WRAP: f64 = 1e5;
/// Below this Mach nothing on a body expands enough.
const MIN_MACH: f64 = 0.72;
/// Axial stations the body's pressure is sampled at.
const STATIONS: usize = 28;
/// The lowest effective β: linear theory's 1/β runs away at Mach 1, real flow does not.
const MIN_BETA: f64 = 0.22;
/// One cone per vehicle, over its main wing-body.
const MAX_CONES: usize = 1;
/// Width of the area distribution's smoothing, over the body length: the far field's transonic
/// equivalent body of revolution.
const AREA_SIGMA: f64 = 0.12;

/// Per vehicle: the cones as last drawn (eased) and how far the air has flowed past, m.
#[derive(Default)]
pub struct MachState {
    cones: [Option<MachCone>; MAX_CONES],
    flow: f64,
}

/// One vapour cone this tick.
#[derive(Clone, Copy, Debug)]
pub struct MachCone {
    /// Body index into the live bodies; `flight` swaps in the game's body for drawing.
    pub body: usize,
    /// Grid-local points of that body: the shock base's centre on the axis, and one metre from it
    /// along the flight path and across it (two ways).
    pub pts: [V3; 4],
    /// Body radius at the shock and the condensed region's radius there, m.
    pub r_inner: f64,
    pub r_outer: f64,
    /// How far ahead of the shock it starts, at the body, m.
    pub length: f64,
    /// How far aft the shock leans per metre out from the axis (past Mach 1, √(M² − 1)).
    pub sweep: f64,
    /// Shape of its leading edge: 1 a cone, lower a rounded bell.
    pub front_exp: f64,
    /// The mist evaporates behind the shock by e over this, m.
    pub evap_len: f64,
    /// Extinction per unit of the drop past saturation's, 1/m.
    pub density_k: f64,
    /// Eased in and out, 0..1.
    pub strength: f64,
    /// How far the air has flowed past, m, and the airspeed, m/s: its texture rides the flow.
    pub flow: f64,
    pub speed: f64,
    pub seed: f64,
}

/// A cone in the body's aero frame, before easing.
#[derive(Clone, Copy, Debug)]
struct Zone {
    /// Shock base centre.
    at: V3,
    /// Shock station, metres aft of the nose; the tests check where it sits.
    #[cfg_attr(not(test), allow(dead_code))]
    s_shock: f64,
    r_inner: f64,
    r_outer: f64,
    length: f64,
    sweep: f64,
    front_exp: f64,
    evap_len: f64,
    density_k: f64,
    strength: f64,
}

fn smooth(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Relative humidity the body's cone sees behind the bow shock at `mach` > 1 (air at `t` K): the
/// shock compresses (wetter) and warms it (far drier). A slender nose's shock is oblique and weak,
/// a blunt one's near normal: its normal Mach falls with `fineness`.
fn behind_bow(rh: f64, mach: f64, fineness: f64, t: f64) -> f64 {
    if mach <= 1.0 {
        return rh;
    }
    let f = fineness.max(1.5);
    let m_n = 1.0 + (mach - 1.0) * (1.0 / (1.0 + 0.25 * f)).clamp(0.25, 1.0);
    let m2 = m_n * m_n;
    let p2_p1 = 1.0 + 2.0 * 1.4 / 2.4 * (m2 - 1.0);
    let t2_t1 = p2_p1 * (2.0 + 0.4 * m2) / (2.4 * m2);
    (rh * p2_p1 * saturation_pressure(t) / saturation_pressure(t * t2_t1)).clamp(0.0, 1.0)
}

/// The cones round body `b` at `mach` and altitude `alt` in air of humidity `rh`, the vehicle's
/// lift coefficient `cl` adding to the suction: at most one, at the strongest suction.
fn zones(b: &BodyAero, mach: f64, alt: f64, rh: f64, cl: f64) -> Vec<Zone> {
    let mut out = Vec::new();
    if b.back <= b.front + 1 || b.back >= b.xs.len() || !(b.length > 0.0) || !(mach >= MIN_MACH) || !mach.is_finite() {
        return out;
    }
    let atmo = crate::physics::model::atmosphere(alt);
    let pa = atmo.rho * R_AIR * atmo.temp;
    let rh_eff = behind_bow(rh, mach, b.fineness, atmo.temp);
    let dp_sat = saturation_drop(pa, atmo.temp, rh_eff / S_CONE);
    if !dp_sat.is_finite() {
        return out;
    }
    let xs = &b.xs[b.front..=b.back];
    let (th, len, n) = (b.thickness, b.length, xs.len());
    // The area distribution smoothed (renormalised at the ends): steps and plateaus merge into one
    // expansion rather than each edge making its own suction peak.
    let sig = (AREA_SIGMA * len / th).max(1.0);
    let smoothed: Vec<f64> = (0..n)
        .map(|i| {
            let (mut a, mut w) = (0.0, 0.0);
            for (j, x) in xs.iter().enumerate() {
                let k = (-0.5 * ((i as f64 - j as f64) / sig).powi(2)).exp();
                a += k * x.area;
                w += k;
            }
            a / w
        })
        .collect();
    // Sources along the axis: (s from the nose, dA/ds), one-sided at the ends.
    let src: Vec<(f64, f64)> = (0..n)
        .map(|i| {
            let (lo, hi) = (i.saturating_sub(1), (i + 1).min(n - 1));
            (xs[0].x - xs[i].x, (smoothed[hi] - smoothed[lo]) / ((hi - lo) as f64 * th))
        })
        .collect();
    let area = |s: f64| {
        let f = (s / th).clamp(0.0, (n - 1) as f64);
        let i = (f.floor() as usize).min(n - 2);
        xs[i].area + (xs[i + 1].area - xs[i].area) * (f - i as f64)
    };
    let r_body = |s: f64| (area(s) / PI).sqrt();
    let r_ref = |s: f64| r_body(s).max(0.75);
    let beta = ((1.0 - mach * mach).abs() + MIN_BETA * MIN_BETA).sqrt();
    let lift = 1.0 + 0.5 * cl.abs().min(1.0);
    let cp = |s: f64, r: f64| {
        // Voxel bodies step in area every few slices: a kernel narrower than a few of them would
        // see each step as its own suction peak.
        let br2 = (beta * r).max(th).max(0.06 * len).powi(2);
        let sum: f64 = src.iter().map(|&(sj, q)| q * (s - sj) / ((s - sj).powi(2) + br2).powf(1.5)).sum();
        let c = -sum * th / (2.0 * PI);
        // Kármán-Tsien; past Mach 1 at Mach 1's strength, so the suction does not jump there.
        let c = if c < 0.0 { c / (beta + mach.min(1.0).powi(2) / (1.0 + beta) * 0.5 * c).max(0.25) } else { c };
        if c < 0.0 { c * lift } else { c }
    };
    // Pressure drop, Pa: q = ½ρV² = 0.7·p·M².
    let drop = |s: f64, r: f64| 0.7 * mach * mach * (-cp(s, r)) * pa;
    let ds = len / STATIONS as f64;
    let at_k = |k: usize| (k as f64 + 0.5) * ds;
    let c: Vec<f64> = (0..STATIONS).map(|k| cp(at_k(k), r_ref(at_k(k)))).collect();
    let d: Vec<f64> = c.iter().map(|&c| 0.7 * mach * mach * (-c) * pa).collect();
    let Some(k) = (0..STATIONS).min_by(|&a, &b| c[a].total_cmp(&c[b])) else {
        return out;
    };
    if !(c[k] < 0.0 && d[k] > dp_sat) {
        return out;
    }
    // Where the drop falls through saturation between stations `inside` and `outside`.
    let edge = |inside: usize, outside: usize| {
        let (a, b) = (d[inside] - dp_sat, d[outside] - dp_sat);
        at_k(inside) + (at_k(outside) - at_k(inside)) * (a / (a - b).max(1e-9)).clamp(0.0, 1.0)
    };
    // The supersonic pocket's shock stands just behind the suction peak at the critical Mach and
    // moves aft across the condensing stretch towards Mach 1.
    let mc = b.critical_mach.clamp(0.5, 0.97);
    let aft_share = 0.1 + 0.9 * smooth((mach - mc) / (1.02 - mc));
    let r_max = (1.2 * len.max(8.0)).min(25.0);
    // The whole condensing stretch round the peak.
    let mut a = k;
    while a > 0 && d[a - 1] > dp_sat {
        a -= 1;
    }
    let mut z = k;
    while z + 1 < STATIONS && d[z + 1] > dp_sat {
        z += 1;
    }
    let s_on = if a > 0 && d[a - 1] <= dp_sat { edge(a, a - 1) } else { at_k(a) - 0.5 * ds };
    let s_end = if z + 1 < STATIONS && d[z + 1] <= dp_sat { edge(z, z + 1) } else { at_k(z) + 0.5 * ds };
    let s_peak = at_k(k);
    let s_shock = s_peak + aft_share * (s_end - s_peak).max(0.0);
    let r_inner = r_body(s_shock).max(0.1);
    // Out from the body at the peak until the drop no longer saturates the air.
    let (mut lo, mut hi) = (r_ref(s_peak), r_max);
    let r_outer = if drop(s_peak, hi) > dp_sat {
        hi
    } else {
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if drop(s_peak, mid) > dp_sat {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    let r_outer = r_outer.min(r_max).max(r_inner + 0.3);
    // A cone, not a disc: at least about as long as the mist is deep.
    let length = (s_shock - s_on).max(0.65 * (r_outer - r_inner)).clamp(1.2, (0.65 * len).max(4.0));
    let sweep = if mach <= 1.0 { 0.12 * smooth((mach - MIN_MACH) / (1.0 - MIN_MACH)) } else { (mach * mach - 1.0).sqrt().max(0.12) };
    let i = ((s_shock / th).round() as usize).min(n - 1);
    out.push(Zone {
        at: crate::math::v3(xs[0].x - s_shock, xs[i].centroid.y, xs[i].centroid.z),
        s_shock,
        r_inner,
        r_outer,
        length,
        sweep,
        front_exp: 0.85 + 0.25 * smooth((mach - 0.95) / 0.2),
        // Wetter air evaporates the droplets more slowly.
        evap_len: 0.08 + 0.10 * (rh_eff / crate::fx::MAX_RH).clamp(0.0, 1.0),
        density_k: CONE_DENSER * extinction_per_pa(pa, atmo.temp) * dp_sat,
        // Fades in as the peak passes saturation, not at a switch.
        strength: smooth((d[k] / dp_sat - 1.0) / 0.25),
    });
    out
}

/// The vehicle's vapour cones from this tick's flight (`forces`: its lift adds suction), eased in
/// and out over `dt` steps in `state`.
pub fn mach_cones(m: &Model, bodies: &[LiveBody], forces: &[LiveForce], rh: f64, dt: f64, state: &mut MachState) -> Vec<MachCone> {
    let mut targets: Vec<MachCone> = Vec::new();
    let mut speed = state.cones.iter().flatten().map(|c| c.speed).next().unwrap_or(0.0);
    if !bodies.is_empty() {
        let bi = m.main_body.min(bodies.len() - 1);
        let lb = &bodies[bi];
        let at = lb.com;
        let air = lb.vel - lb.wind;
        speed = air.len();
        let atmo = crate::physics::model::atmosphere(at.y);
        let mach = speed / atmo.a;
        if speed > 50.0 && mach >= MIN_MACH && rh > 0.0 && mach.is_finite() {
            let air_dir = air * (1.0 / speed);
            let total = forces.iter().fold(V3::ZERO, |a, f| a + f.force);
            let cl = total.reject(air_dir).len() / (0.5 * atmo.rho * speed * speed * m.s_ref.max(1.0));
            let ax = (lb.world_to_grid(at + air_dir) - lb.world_to_grid(at)).norm();
            let up = if ax.y.abs() < 0.9 { crate::math::v3(0.0, 1.0, 0.0) } else { crate::math::v3(1.0, 0.0, 0.0) };
            let r1 = up.reject(ax).norm();
            let r2 = ax.cross(r1);
            for z in zones(&m.body, mach, at.y, rh, cl) {
                let c = lb.world_to_grid(lb.to_world(z.at));
                targets.push(MachCone {
                    body: bi,
                    pts: [c, c + ax, c + r1, c + r2],
                    r_inner: z.r_inner,
                    r_outer: z.r_outer,
                    length: z.length,
                    sweep: z.sweep,
                    front_exp: z.front_exp,
                    evap_len: z.evap_len,
                    density_k: z.density_k,
                    strength: z.strength,
                    flow: 0.0,
                    speed,
                    seed: 0.0,
                });
            }
        }
        state.flow = (state.flow + speed * dt) % FLOW_WRAP;
    }
    // Farther than this from the last, it is a new cone: the old one fades and this one rises.
    let of_slot = to_slots(&state.cones, targets, 0.125 * m.body.length);
    let ease = |e: &mut f64, t: f64, tau: f64| *e += (t - *e) * (1.0 - (-dt.max(0.0) / tau).exp());
    let mut out = Vec::new();
    for (k, slot) in state.cones.iter_mut().enumerate() {
        match (slot.as_mut(), of_slot[k].as_ref()) {
            (Some(c), Some(t)) => {
                let tau = if t.strength > c.strength { RISE_S } else { FALL_S };
                ease(&mut c.strength, t.strength, tau);
                for (e, v) in [(&mut c.r_inner, t.r_inner), (&mut c.r_outer, t.r_outer), (&mut c.length, t.length), (&mut c.sweep, t.sweep), (&mut c.front_exp, t.front_exp), (&mut c.evap_len, t.evap_len), (&mut c.density_k, t.density_k)] {
                    ease(e, v, RISE_S);
                }
                for (p, q) in c.pts.iter_mut().zip(t.pts) {
                    for (e, v) in [(&mut p.x, q.x), (&mut p.y, q.y), (&mut p.z, q.z)] {
                        ease(e, v, RISE_S);
                    }
                }
                c.speed = t.speed;
            }
            (None, Some(t)) => {
                // Its own noise for as long as it lasts.
                let mut c = MachCone { strength: 0.0, seed: 11.0 + 37.0 * k as f64, ..*t };
                ease(&mut c.strength, t.strength, RISE_S);
                *slot = Some(c);
            }
            (Some(c), None) => ease(&mut c.strength, 0.0, FALL_S),
            (None, None) => {}
        }
        if slot.is_some_and(|c| !(c.strength > 0.01)) {
            *slot = None;
        }
        if let Some(c) = slot {
            out.push(MachCone { flow: state.flow, speed, ..*c });
        }
    }
    out
}

/// Which slot's cone each target eases: the one it continues (same body, within `near` m), so a
/// cone does not slide along the body when its peak jumps. A new one waits for a free slot.
fn to_slots(cones: &[Option<MachCone>; MAX_CONES], targets: Vec<MachCone>, near: f64) -> [Option<MachCone>; MAX_CONES] {
    let mut of_slot = [None; MAX_CONES];
    let mut fresh = Vec::new();
    for t in targets {
        let dist = |k: usize| cones[k].filter(|c| c.body == t.body && of_slot[k].is_none()).map(|c| (c.pts[0] - t.pts[0]).len());
        match (0..MAX_CONES).filter_map(|k| Some((dist(k)?, k))).filter(|&(d, _)| d < near).min_by(|a, b| a.0.total_cmp(&b.0)) {
            Some((_, k)) => of_slot[k] = Some(t),
            None => fresh.push(t),
        }
    }
    for t in fresh {
        if let Some(k) = (0..MAX_CONES).find(|&k| cones[k].is_none() && of_slot[k].is_none()) {
            of_slot[k] = Some(t);
        }
    }
    of_slot
}

/// Cone vertex: position relative to the camera (the fourth float 1 when the camera is in or next
/// to the box); the shock base's centre (camera-relative) and the flight-path and two cross axes;
/// (r_inner, r_outer, length, sweep); (front_exp, evap_len, density_k, strength); (flow, seed).
pub type ConeVertex = [f32; 26];
const _: () = {
    let (mut i, mut n) = (0, 0);
    while i < crate::fx::glsl::CONE_ATTRS.len() {
        n += crate::fx::glsl::CONE_ATTRS[i];
        i += 1;
    }
    assert!(n == 26, "CONE_ATTRS must add up to ConeVertex");
};

/// As `fx::wing::cloud_mesh`: closer than this to a box, m, its far faces are drawn instead.
const INSIDE_M: f64 = 1.0;

/// The boxes round the cones, as triangles: the faces turned to the camera, or turned away from
/// it when it is in the box (the shader marches the ray through the box either way).
/// `anchor(body, grid-local point)`: where it is drawn.
pub fn cone_mesh(snaps: &[crate::fx::Snapshot], eye: V3, alpha: f64, anchor: &dyn Fn(usize, V3) -> Option<V3>) -> Vec<ConeVertex> {
    let mut out = Vec::new();
    for snap in snaps {
        let back = (1.0 - alpha.clamp(0.0, 1.0)) * snap.dt;
        for c in &snap.cones {
            let Some([o, pf, p1, p2]) = c.pts.iter().map(|&q| anchor(c.body, q)).collect::<Option<Vec<_>>>().and_then(|v| <[V3; 4]>::try_from(v).ok()) else {
                continue;
            };
            let (f, a1, a2) = ((pf - o).norm(), (p1 - o).norm(), (p2 - o).norm());
            if f.len() < 0.5 || a1.len() < 0.5 || a2.len() < 0.5 {
                continue;
            }
            // The box: the cone's radius across, from the swept shock's foot (and the mist
            // evaporating behind it) to past its billowing leading edge. As CONE_FRAGMENT.
            let r = c.r_outer;
            let margin = 3.0 * c.evap_len + 0.05 * r;
            let (z0, z1) = (-c.sweep * r - margin, 1.35 * c.length + margin);
            let corner = |i: usize| o + a1 * if i & 1 == 0 { -r } else { r } + a2 * if i & 2 == 0 { -r } else { r } + f * if i & 4 == 0 { z0 } else { z1 };
            let mid = o + f * (0.5 * (z0 + z1));
            let head: [f32; 22] = {
                let rel = o - eye;
                [rel.x, rel.y, rel.z, f.x, f.y, f.z, a1.x, a1.y, a1.z, a2.x, a2.y, a2.z, c.r_inner, c.r_outer, c.length, c.sweep, c.front_exp, c.evap_len, c.density_k, c.strength, c.flow - back * c.speed, c.seed]
                    .map(|v| v as f32)
            };
            let vert = |p: V3, inside: bool| {
                let d = p - eye;
                let mut v = [0f32; 26];
                v[..4].copy_from_slice(&[d.x as f32, d.y as f32, d.z as f32, if inside { 1.0 } else { 0.0 }]);
                v[4..].copy_from_slice(&head);
                v
            };
            let faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
            // Each face's corners, and how far the eye is out past its plane, m.
            let quads = faces.map(|q| {
                let q = q.map(corner);
                let centre = (q[0] + q[1] + q[2] + q[3]) * 0.25;
                let outward = (centre - mid).norm();
                (q, outward.dot(eye - centre))
            });
            let inside = quads.iter().all(|&(_, past)| past < INSIDE_M);
            for (q, past) in quads {
                if (past > 0.0) != inside {
                    out.extend([q[0], q[1], q[2], q[0], q[2], q[3]].map(|p| vert(p, inside)));
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    /// A round body `len` m long (grid z forward), radius `r(s)` m at `s` m from the nose.
    fn body(len: f64, r: &dyn Fn(f64) -> f64) -> BodyAero {
        let nz = (len / 0.25) as i32;
        let mut cells = Vec::new();
        for z in 0..nz {
            let s = (nz - 1 - z) as f64 * 0.25;
            let rv = r(s) / 0.25;
            let n = rv.ceil() as i32 + 1;
            for x in -n..=n {
                for y in -n..=n {
                    if ((x * x + y * y) as f64) <= rv * rv {
                        cells.push(([x, y, z], 1.0, 0));
                    }
                }
            }
        }
        BodyAero::build(&crate::voxel::Grid::from_cells(&cells), &[], &[])
    }

    fn bump(s: f64, at: f64, half: f64) -> f64 {
        let u = ((s - at) / half).clamp(-1.0, 1.0);
        (1.0 - u * u).max(0.0)
    }

    /// A fuselage 16 m long, 1.1 m at its widest.
    fn fuselage() -> BodyAero {
        body(16.0, &|s| 0.15 + 0.95 * bump(s, 8.0, 7.5))
    }

    /// A canopy bulge ahead of the wing's: two suction peaks with a waist between.
    fn two_bulges() -> BodyAero {
        body(18.0, &|s| 0.3 + 0.7 * bump(s, 3.5, 2.5) + 1.1 * bump(s, 11.5, 5.5))
    }

    #[test]
    fn humid_air_makes_a_cone_dry_air_none() {
        let b = fuselage();
        assert!(zones(&b, 0.93, 0.0, 0.0, 0.3).is_empty());
        let z = zones(&b, 0.93, 0.0, 0.7, 0.3);
        assert_eq!(z.len(), 1, "{z:?}");
        let z = z[0];
        assert!(z.r_outer > z.r_inner + 0.3 && z.length >= 0.4 && z.density_k > 0.0 && z.strength > 0.0, "{z:?}");
        // Slow: clear.
        assert!(zones(&b, 0.6, 0.0, 0.7, 0.3).is_empty());
    }

    #[test]
    fn thin_cold_air_holds_less_water_so_the_cone_is_fainter() {
        let b = fuselage();
        let (low, high) = (zones(&b, 0.95, 0.0, 0.7, 0.3), zones(&b, 0.95, 9000.0, 0.7, 0.3));
        assert!(!low.is_empty() && !high.is_empty());
        assert!(high[0].density_k < 0.5 * low[0].density_k, "{} vs {}", high[0].density_k, low[0].density_k);
    }

    #[test]
    fn the_shock_moves_aft_with_mach() {
        let b = fuselage();
        let s: Vec<f64> = [0.93, 0.95, 0.98, 1.00].iter().map(|&m| zones(&b, m, 0.0, 0.7, 0.3)[0].s_shock).collect();
        assert!(s.windows(2).all(|w| w[1] > w[0]), "{s:?}");
        assert!(s.iter().all(|&s| s > 3.0 && s < 16.0), "{s:?}");
    }

    #[test]
    fn a_canopy_merges_into_one_conical_cloud_over_the_wing_body() {
        for mach in [0.95, 0.98, 1.02] {
            let z = zones(&two_bulges(), mach, 0.0, 0.7, 0.3);
            assert_eq!(z.len(), 1, "{z:?}");
            let z = z[0];
            // Over the main bulge, not the canopy; deep and long enough to read as a cone.
            assert!(z.s_shock > 7.0, "{z:?}");
            assert!(z.r_outer > z.r_inner + 2.0 && z.length >= 0.45 * (z.r_outer - z.r_inner), "{z:?}");
        }
    }

    #[test]
    fn supersonic_the_cone_leans_to_the_mach_angle_and_blunt_bodies_lose_it() {
        let b = fuselage();
        let z = zones(&two_bulges(), 1.15, 0.0, 0.7, 0.3);
        assert!(!z.is_empty(), "{z:?}");
        assert!(z.iter().all(|z| (z.sweep - (1.15f64 * 1.15 - 1.0).sqrt()).abs() < 1e-9), "{z:?}");
        assert!((zones(&b, 0.95, 0.0, 0.7, 0.3)[0].sweep - 0.12 * smooth((0.95 - MIN_MACH) / (1.0 - MIN_MACH))).abs() < 1e-9);
        // The bow shock dries the air, a blunt body's more than a slender one's.
        assert_eq!(behind_bow(0.7, 0.95, 8.0, 288.15), 0.7);
        let (fine, blunt) = (behind_bow(0.7, 1.3, 10.0, 288.15), behind_bow(0.7, 1.3, 2.0, 288.15));
        assert!(blunt < fine && fine < 0.7, "{fine} {blunt}");
        assert!(zones(&b, 1.6, 0.0, 0.7, 0.3).is_empty());
    }

    fn cone() -> MachCone {
        let o = v3(0.0, 0.0, 0.0);
        MachCone { body: 1, pts: [o, v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)], r_inner: 0.8, r_outer: 3.0, length: 4.0, sweep: 0.1, front_exp: 0.65, evap_len: 0.1, density_k: 5.0, strength: 1.0, flow: 0.0, speed: 300.0, seed: 11.0 }
    }

    #[test]
    fn each_cone_keeps_its_slot_when_their_order_swaps() {
        let at = |z: f64, body: usize| MachCone { body, pts: [v3(0.0, 0.0, z); 4], ..cone() };
        let slots = [Some(at(0.0, 1))];
        // The slot eases the target continuing it, whatever their order.
        let s = to_slots(&slots, vec![at(-5.8, 1), at(0.1, 1)], 2.0);
        assert_eq!(s.map(|c| c.map(|c| c.pts[0].z)), [Some(0.1)]);
        // A cone elsewhere (or on another body) waits for a free slot; the old one fades.
        let s = to_slots(&slots, vec![at(5.0, 1), at(0.0, 2)], 2.0);
        assert!(s.iter().all(|c| c.is_none()));
        let s = to_slots(&[None], vec![at(5.0, 1)], 2.0);
        assert!(s[0].is_some_and(|c| c.pts[0].z == 5.0));
    }

    #[test]
    fn the_box_shows_its_near_faces_from_outside_and_far_faces_from_inside() {
        let snap = crate::fx::Snapshot { id: 1, now: 0.0, dt: 1.0 / 60.0, trails: Vec::new(), clouds: Vec::new(), lerx: Vec::new(), cones: vec![cone()], dust: Vec::new(), pace: None };
        let snaps = [snap];
        let anchor = |_: usize, p: V3| Some(p + v3(100.0, 50.0, 0.0));
        // Off a corner: three faces turned to the eye.
        let out = cone_mesh(&snaps, v3(120.0, 70.0, 20.0), 1.0, &anchor);
        assert_eq!(out.len(), 18);
        assert!(out.iter().all(|v| v[3] == 0.0 && v[18] == 4.0 && v[23] == 1.0));
        // In the box: all six from inside.
        let inside = cone_mesh(&snaps, v3(101.0, 50.0, 2.0), 1.0, &anchor);
        assert_eq!(inside.len(), 36);
        assert!(inside.iter().all(|v| v[3] == 1.0));
        // Nothing anchored, nothing drawn.
        assert!(cone_mesh(&snaps, V3::ZERO, 1.0, &|_, _| None).is_empty());
    }
}
