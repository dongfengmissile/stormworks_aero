//! Leading-edge vortices of strakes (LERX): the white ropes of vapour that start at the root
//! extensions of an F-5, F-16, F/A-18 or MiG-29 pulling hard. A strake's edge is swept so far that
//! the flow separates along it and rolls up into a vortex over the wing, which grows in proportion
//! from the apex to where the strake meets the wing's leading edge, then runs aft over the inboard
//! wing at about that strength until it bursts or its mist evaporates. Its low-pressure core is
//! saturated long before the wing's own suction side is, so it is the first and densest
//! condensation on such aircraft.
//!
//! The strakes come from the wings' outline, strip by strip (`planform`), not from their panels: a
//! strake may be a panel of its own or the inboard part of the wing's, whose straight trapezoid
//! fits it badly. Drawn by ray-marching a box round the vortex (`fx::draw`,
//! `fx::glsl::VORTEX_FRAGMENT`).

use std::collections::BTreeMap;

use crate::fx::wing::{Mist, HALF_THICK, MAIN_WING};
use crate::fx::{condensed_radius, extinction_per_pa, saturation_drop, TipSpec};
use crate::math::{fit_line, V3};
use crate::physics::model::{LiveBody, Model};
use crate::physics::wing::{Panel, Role};
use crate::voxel::VOXEL_M;

const R_AIR: f64 = 287.05;
/// Stations along a vortex, at `(i / (STATIONS - 1))²` of its length: closest at the apex.
pub const STATIONS: usize = 8;

/// A strip's leading edge this far ahead of the outer wing's line (m) is a strake's, not the
/// staircase of voxels along a swept edge.
const AHEAD: f64 = 0.3;
/// A strake reaches at least this far ahead of the outer wing's line, m (less is a root fairing),
const MIN_REACH: f64 = 0.6;
/// is swept at least this much (tangent: 50°, where a leading edge sheds one steady vortex)
const MIN_TAN: f64 = 1.2;
/// and spans at most this share of the wing.
const MAX_SHARE: f64 = 0.5;
/// Panels within this of the wing's plane belong to its outline, m.
const COPLANAR: f64 = 0.75;
/// Holes in a strip's chord up to this long are bridged (hatches, plain blocks), m.
const HOLE: f64 = 0.75;

/// The angle of attack at a strake over the wing's: it sits in the upwash of the wing behind it
/// (a section lifting at 3.5α adds cl·c/4πd ≈ 0.55α half a chord ahead) and of the fuselage beside it.
const UPWASH: f64 = 1.6;
/// Supersaturation at which the mist shows (as the wing's, `fx::wing::S_VISIBLE`, but the core
/// holds its air a little longer).
const S_VORTEX: f64 = 1.6;
/// Its droplets are small, like the wing mist's (`fx::wing::DENSER`).
const DENSER: f64 = 3.0;
/// Peak swirl over the airspeed (delta wings' primary vortices: about 1.0 to 1.5).
const MAX_SWIRL: f64 = 1.5;
/// Viscous core radius over the strake's local width.
const CORE: f64 = 0.13;
/// Lateral stretch of the vortex: flattened by the wing under it, the more the further aft, where it
/// spreads into the wing's mist. As the shader.
const STRETCH: f64 = 1.25;
const FLAT: f64 = 2.2;
/// The core's extinction stays under this over the vortex's radius: droplet growth bounds it, not
/// the excess vapour. Aft it thins by the share `THINNED`. As the shader.
const GROWN: f64 = 1.9;
const THINNED: f64 = 0.6;
/// The shader's lumps reach out to this many radii.
const LUMP: f64 = 1.4;

/// A strake, from the model as built (vehicle aero frame).
#[derive(Clone, Debug)]
pub struct Strake {
    pub body: usize,
    /// Its foremost point at the root, on the wing's mid-plane, and the wing's axes.
    pub apex: V3,
    pub u: V3,
    pub s: V3,
    pub n: V3,
    /// Apex to where its edge meets the wing's, along the chord and the span, m.
    pub length: f64,
    pub width: f64,
    /// Apex to the wing's trailing edge behind it, m.
    pub chord: f64,
}

/// A panel's trapezoid without the strake: its root's mid-chord, root chord, taper and sweep.
#[derive(Clone, Copy, Debug)]
pub struct Trap {
    pub root: V3,
    pub c_root: f64,
    pub taper: f64,
    pub tan_sweep: f64,
}

/// The strakes, and per panel its trapezoid where a strake is part of it.
#[derive(Clone, Debug, Default)]
pub struct Planform {
    pub strakes: Vec<Strake>,
    pub trim: Vec<Option<Trap>>,
}

/// A spanwise strip of cells of a wing: its middle along the span, the chord's ends, and the
/// panel at its leading edge.
struct Strip {
    y: f64,
    te: f64,
    le: f64,
    panel: usize,
}

/// The wing's outline from its tip in to its root (returned root first): per strip the stretch of
/// chord joined to the strip outboard of it. A canard ahead with a gap between is not part of it.
fn outline(panels: &[Panel], wing: &[usize], u: V3, s: V3, cell_pos: &dyn Fn(usize) -> V3) -> Vec<Strip> {
    let mut cells: BTreeMap<i64, Vec<(f64, usize)>> = BTreeMap::new();
    for &j in wing {
        for &c in &panels[j].cells {
            let p = cell_pos(c);
            cells.entry((p.dot(s) / VOXEL_M).round() as i64).or_default().push((p.dot(u), j));
        }
    }
    let mut out: Vec<Strip> = Vec::new();
    let mut last = None;
    for (k, mut row) in cells.into_iter().rev() {
        if last.is_some_and(|l| l - k > 2) {
            break;
        }
        row.sort_by(|a, b| a.0.total_cmp(&b.0));
        let runs = row.chunk_by(|a, b| b.0 - a.0 < HOLE + 1.5 * VOXEL_M).map(|r| {
            let (a, b) = (r[0], r[r.len() - 1]);
            Strip { y: k as f64 * VOXEL_M, te: a.0 - 0.5 * VOXEL_M, le: b.0 + 0.5 * VOXEL_M, panel: b.1 }
        });
        let joined = |r: &Strip| out.last().is_none_or(|o| r.le > o.te && r.te < o.le);
        let Some(run) = runs.filter(joined).max_by(|a, b| (a.le - a.te).total_cmp(&(b.le - b.te))) else { break };
        out.push(run);
        last = Some(k);
    }
    out.reverse();
    out
}

/// The strakes of the main wings (tips as `fx::free_tips`): inboard strips whose leading edge
/// stands well ahead of the outer wing's line, with a steep edge between. A straight, swept or
/// dogtoothed leading edge has none.
pub fn planform(panels: &[Panel], tips: &[TipSpec], cell_pos: &dyn Fn(usize) -> V3, body_of: &dyn Fn(usize) -> usize) -> Planform {
    let mut out = Planform { strakes: Vec::new(), trim: vec![None; panels.len()] };
    let wing_panel = |j: usize| !panels[j].cells.is_empty() && !matches!(panels[j].role, Role::Pitch | Role::Yaw);
    let biggest = tips.iter().map(|t| t.semispan).fold(0.0, f64::max);
    for t in tips.iter().filter(|t| t.semispan >= MAIN_WING * biggest) {
        let Some(r) = t.panels.iter().copied().filter(|&j| wing_panel(j) && panels[j].role == Role::None).max_by(|&a, &b| panels[a].area.total_cmp(&panels[b].area)) else {
            continue;
        };
        let (u, s, n, at) = (panels[r].u, panels[r].s, panels[r].n, panels[r].centroid);
        let wing: Vec<usize> = (0..panels.len())
            .filter(|&j| wing_panel(j) && panels[j].n.dot(n).abs() > 0.85 && panels[j].s.dot(s) > 0.7 && (panels[j].centroid - at).dot(n).abs() < COPLANAR)
            .collect();
        let strips = outline(panels, &wing, u, s, cell_pos);
        let count = strips.len();
        if count < 6 {
            continue;
        }
        // The outer wing's leading edge, fitted from the outer half (without the last strip,
        // often a rounded tip) and then as far in as the edge keeps to the line.
        let end = if count > 8 { count - 1 } else { count };
        let mut inner = count / 2;
        let line = loop {
            let (slope, my, ml) = fit_line(strips[inner..end].iter().map(|q| (q.y, q.le)), 1e-9);
            let line = move |y: f64| ml + slope * (y - my);
            if inner == 0 || (strips[inner - 1].le - line(strips[inner - 1].y)).abs() > AHEAD {
                break line;
            }
            inner -= 1;
        };
        // All of the strips inboard of it: a root strip notched by the fuselage counts as part of
        // the strake outboard of it.
        let Some(a) = (0..inner).rev().max_by(|&a, &b| strips[a].le.total_cmp(&strips[b].le)) else { continue };
        if !(strips[a].le - line(strips[a].y) >= MIN_REACH) || (a..inner).any(|k| strips[k].le - line(strips[k].y) < AHEAD) {
            continue;
        }
        let (y0, y1) = (strips[a].y - 0.5 * VOXEL_M, strips[inner - 1].y + 0.5 * VOXEL_M);
        let (length, width) = (strips[a].le - line(y1), y1 - y0);
        if length < MIN_TAN * width || width > MAX_SHARE * (strips[count - 1].y - strips[0].y + VOXEL_M) {
            continue;
        }
        let near = &strips[inner..(inner + 4).min(count)];
        let te = near.iter().map(|q| q.te).sum::<f64>() / near.len() as f64;
        let front = strips[a].panel;
        out.strakes.push(Strake {
            body: body_of(front),
            apex: u * strips[a].le + s * y0 + n * panels[front].centroid.dot(n),
            u,
            s,
            n,
            length,
            width,
            chord: (strips[a].le - te).max(length),
        });
        // The wing panels it is part of, fitted again to the outer wing's line.
        for &j in wing.iter().filter(|&&j| panels[j].role == Role::None) {
            let p = &panels[j];
            let mut rows: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
            for &c in &p.cells {
                let q = cell_pos(c);
                let e = rows.entry((q.dot(s) / VOXEL_M).round() as i64).or_insert((f64::MAX, f64::MIN));
                *e = (e.0.min(q.dot(u) - 0.5 * VOXEL_M), e.1.max(q.dot(u) + 0.5 * VOXEL_M));
            }
            let rows: Vec<(f64, f64, f64)> = rows.into_iter().map(|(k, (te, le))| (k as f64 * VOXEL_M, te, le)).collect();
            if !rows.iter().any(|&(y, _, le)| le > line(y) + AHEAD) {
                continue;
            }
            let cut: Vec<(f64, f64, f64)> = rows.iter().map(|&(y, te, le)| (y, te, le.min(line(y)))).filter(|&(_, te, le)| le - te >= VOXEL_M).collect();
            // A strake on its own panel keeps its own trapezoid.
            if 2 * cut.len() < rows.len() || cut.len() < 2 {
                continue;
            }
            let (dc, my, c) = fit_line(cut.iter().map(|&(y, te, le)| (y, le - te)), 1e-9);
            let (dm, _, m) = fit_line(cut.iter().map(|&(y, te, le)| (y, 0.5 * (le + te))), 1e-9);
            let y = rows[0].0 - 0.5 * VOXEL_M;
            let c_root = (c + dc * (y - my)).max(VOXEL_M);
            let c_tip = (c + dc * (y + p.b - my)).max(0.5 * VOXEL_M);
            out.trim[j] = Some(Trap {
                root: u * (m + dm * (y - my)) + s * y + n * p.centroid.dot(n),
                c_root,
                taper: (c_tip / c_root).clamp(0.01, 2.0),
                tan_sweep: -dm,
            });
        }
    }
    out
}

/// One condensing strake vortex this tick.
#[derive(Clone, Debug)]
pub struct Vortex {
    /// Body index into the live bodies; `flight` swaps in the game's body for drawing.
    pub body: usize,
    /// Grid-local points of that body: the strake's apex, and one metre from it along the chord
    /// (forward), the span (outboard) and the suction side's normal.
    pub pts: [V3; 4],
    /// How far aft of the apex it shows, m.
    pub length: f64,
    /// Per station: the axis outboard of and above the apex, m; the condensed radius, m; the
    /// extinction per unit excess, 1/m.
    pub out: [f32; STATIONS],
    pub up: [f32; STATIONS],
    pub r: [f32; STATIONS],
    pub k: [f32; STATIONS],
    /// Where it bursts, m aft of the apex.
    pub burst: f64,
    /// Core radius over the condensed one, where the strake ends.
    pub core: f64,
    /// Turn of its streaks, rad per metre aft (sign: from the up axis outboard).
    pub twist: f64,
    pub seed: f64,
    /// How far the air has flowed past, m, and the airspeed, m/s: its texture rides the flow.
    pub flow: f64,
    pub speed: f64,
}

/// How far it has spread into the wing's mist at station coordinate `t` (0: at the strake, 1: aft).
/// As the shader.
fn spread(t: f64) -> f64 {
    smooth((t - 2.0) / 4.5)
}

impl Vortex {
    /// Optical depth straight through its middle at its densest station, as the shader draws it
    /// with its filaments at their mean: how visible it is.
    pub fn depth(&self) -> f64 {
        let strake = self.r[3] as f64;
        let at = |i: usize| {
            let (r, k) = (self.r[i] as f64, self.k[i] as f64);
            let mean = k * super::chord_depth(0.0, self.core) / 2.0;
            let cap = GROWN * (1.0 - THINNED * spread(i as f64)) / r.max(0.7 * strake).max(1e-3);
            // Thinned to nothing at its edge (8/15 of a full chord) and by the noise.
            2.0 * r * mean / (1.0 + mean / cap) * 8.0 / 15.0 * 0.7
        };
        (0..STATIONS).filter(|&i| self.k[i] > 0.0).map(at).fold(0.0, f64::max)
    }
}

fn smooth(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Circulation of a strake's vortex where the strake ends, m²/s: a slender delta wing's (Hemsch &
/// Luckring 1990: Γ = 4.63·K^1.2·U·c·tan²ε·cos α, K = tan α / tan ε, ε the half-angle at the apex),
/// `aoa` (rad) being the strake's own.
pub fn circulation(speed: f64, aoa: f64, length: f64, width: f64) -> f64 {
    let tan_e = width / length;
    // Past 40° the sheet no longer rolls up tighter.
    let aoa = aoa.abs().min(0.7);
    4.63 * (aoa.tan() / tan_e).powf(1.2) * speed * length * tan_e * tan_e * aoa.cos()
}

/// Where a vortex shed at `sweep` (rad) bursts at angle of attack `aoa` (rad), in chords aft of the
/// apex. On delta wings the burst crosses the trailing edge near 21° at 65° of sweep and 29° at 70°
/// (Wentz & Kohlman), and climbs to the apex over the next 20°; below, it lies well downstream.
pub fn burst_point(aoa: f64, sweep: f64) -> f64 {
    let at_te = (21.0 + 1.6 * (sweep.to_degrees() - 65.0)).clamp(14.0, 40.0);
    let d = aoa.abs().to_degrees() - at_te;
    if d > 0.0 { (1.0 - d / 20.0).max(0.0) } else { 1.0 - d / 8.0 }
}

/// What the air does to a strake's vortex this tick.
#[derive(Clone, Copy, Debug)]
struct Air {
    speed: f64,
    /// The wing's angle of attack at the strake (towards the drawn side) and the flow's drift
    /// outboard per metre aft.
    aoa: f64,
    drift: f64,
    alt: f64,
    rh: f64,
}

/// `st`'s vortex, its texture unset; None where nothing condenses.
fn condensed(st: &Strake, air: Air) -> Option<Vortex> {
    let atmo = crate::physics::model::atmosphere(air.alt);
    let pa = atmo.rho * R_AIR * atmo.temp;
    let dp_sat = saturation_drop(pa, atmo.temp, air.rh / S_VORTEX);
    if !(air.speed > 30.0) || !dp_sat.is_finite() || !(air.aoa > 0.02) {
        return None;
    }
    // Sideslip sweeps the leeward strake more and the windward one less.
    let sweep = (st.length / st.width).atan() + air.drift.atan();
    // The edge sheds no vortex once the flow normal to it is supersonic.
    let normal_mach = air.speed / atmo.a * sweep.cos().max(0.0);
    let gamma = circulation(air.speed, UPWASH * air.aoa, st.length, st.width) * (1.0 - smooth((normal_mach - 0.6) / 0.4));
    let tau = 2.0 * std::f64::consts::PI;
    let r_core = (CORE * st.width).max(gamma / (tau * MAX_SWIRL * air.speed));
    let swirl = gamma / (tau * r_core);
    let wet = condensed_radius(gamma, r_core, atmo.rho, dp_sat);
    if !(wet > 0.01) {
        return None;
    }
    // It has only so much room between the fuselage and the strake's edge.
    let room = 0.8 * st.width.max(0.4);
    let r_end = wet / (1.0 + (wet / room).powi(4)).powf(0.25);
    // Few droplets show just past saturation: it fades in rather than switching on.
    // The core's drop levels off as it nears vacuum (an isothermal vortex's).
    let centre = pa * (1.0 - (-atmo.rho * swirl * swirl / pa).exp());
    // `saturation_drop` ends at 40 %: it is gone by there.
    let shown = smooth((centre / dp_sat - 1.0) / 1.2) * smooth((0.4 - dp_sat / pa) / 0.12);
    if !(shown > 0.005) {
        return None;
    }
    let burst = burst_point(air.aoa, sweep) * st.chord;
    // Over the wing the vortex stays saturated; behind it the pressure recovers and dry air mixes in.
    let fade = st.chord * (0.08 + 0.2 * (air.rh / crate::fx::MAX_RH).clamp(0.0, 1.0));
    let tail = 0.22 * st.chord;
    let length = (st.chord + 3.0 * fade).min(burst + 3.0 * tail).max(1.2 * st.length);
    let k0 = DENSER * extinction_per_pa(pa, atmo.temp) * dp_sat * shown * smooth(burst / (0.3 * st.chord));
    let tan_a = air.aoa.tan().min(0.8);
    let mut v = Vortex { body: st.body, pts: [V3::ZERO; 4], length, out: [0.0; STATIONS], up: [0.0; STATIONS], r: [0.0; STATIONS], k: [0.0; STATIONS], burst, core: (r_core / wet).clamp(0.15, 1.0), twist: 0.0, seed: 0.0, flow: 0.0, speed: air.speed };
    for i in 0..STATIONS {
        let x = length * (i as f64 / (STATIONS - 1) as f64).powi(2);
        // Conical from the apex to the end of the strake, then wider as it spreads; burst, much wider.
        let grown = (x / st.length).min(1.0);
        let (past, wake, torn) = ((x - st.length).max(0.0), (x - st.chord).max(0.0), (x - burst).max(0.0));
        let r = r_end * grown.max(0.05) * (1.0 + 0.6 * past / st.chord) * (1.0 + 1.2 * smooth(torn / tail));
        v.r[i] = r as f32;
        v.out[i] = (0.65 * st.width * grown + past * (0.04 + air.drift)) as f32;
        v.up[i] = (HALF_THICK + (0.35 * st.width * grown).max(0.75 * r) + tan_a * (0.25 * past + 0.4 * wake)) as f32;
        let last = if i + 1 == STATIONS { 0.0 } else { 1.0 };
        v.k[i] = (k0 * last * (-torn / tail - wake / fade).exp()) as f32;
    }
    // A turn over about ten radii (swirl and axial flow are of one size), at most as fast as reads.
    v.twist = 0.6 / r_end.max(0.1);
    Some(v)
}

/// The condensing strake vortices of the vehicle, each strake's flow eased over `dt` in `mist`.
pub fn vortices(m: &Model, bodies: &[LiveBody], rh: f64, dt: f64, mist: &mut Mist) -> Vec<Vortex> {
    mist.update_planform(m);
    let mut out = Vec::new();
    if bodies.is_empty() {
        return out;
    }
    let Mist { planform, strake_air, strake_flow, .. } = mist;
    strake_air.resize(planform.strakes.len(), [0.0; 2]);
    let mut speed0 = 0.0;
    for (i, (st, eased)) in planform.strakes.iter().zip(strake_air.iter_mut()).enumerate() {
        let bi = st.body.min(bodies.len() - 1);
        let lb = &bodies[bi];
        let at = lb.to_world(st.apex - st.u * (0.5 * st.length) + st.s * (0.5 * st.width));
        let air = lb.vel + lb.omega.cross(at - lb.com) - lb.wind;
        let ahead = air.dot(lb.dir_to_world(st.u));
        let (aoa, drift) = if ahead > 5.0 && air.len().is_finite() {
            // Moving towards −n meets the air from that side: suction on +n.
            ((-air.dot(lb.dir_to_world(st.n))).atan2(ahead), (-air.dot(lb.dir_to_world(st.s)) / ahead).clamp(-0.5, 0.5))
        } else {
            (0.0, 0.0)
        };
        for (e, v, tau) in [(0, aoa, if aoa.abs() > eased[0].abs() { crate::fx::wing::RISE_S } else { crate::fx::wing::FALL_S }), (1, drift, crate::fx::wing::FALL_S)] {
            eased[e] += (v - eased[e]) * (1.0 - (-dt.max(0.0) / tau).exp());
        }
        let speed = air.len();
        speed0 = f64::max(speed0, if speed.is_finite() { speed } else { 0.0 });
        let Some(mut v) = condensed(st, Air { speed, aoa: eased[0].abs(), drift: eased[1], alt: at.y, rh }) else { continue };
        let up = st.n * if eased[0] >= 0.0 { 1.0 } else { -1.0 };
        let local = |p: V3| lb.world_to_grid(lb.to_world(p));
        v.body = bi;
        v.pts = [local(st.apex), local(st.apex + st.u), local(st.apex + st.s), local(st.apex + up)];
        // Over the wing the air under the vortex runs outboard: it turns from up to inboard.
        v.twist = -v.twist;
        v.seed = 7.0 + 23.0 * i as f64;
        v.flow = *strake_flow;
        out.push(v);
    }
    *strake_flow = (*strake_flow + speed0 * dt.max(0.0)) % crate::fx::wing::FLOW_WRAP;
    out
}

/// Vortex vertex: position relative to the camera, and 1 when the camera is in or next to the box;
/// the apex (camera-relative) and length; the aft, outboard and up axes with the burst point, core
/// ratio and twist; the stations' positions outboard and up, radii and extinctions; (seed, flow,
/// widest radius, 0).
pub type VortexVertex = [f32; 56];
const _: () = {
    let (mut i, mut n) = (0, 0);
    while i < crate::fx::glsl::VORTEX_ATTRS.len() {
        n += crate::fx::glsl::VORTEX_ATTRS[i];
        i += 1;
    }
    assert!(n == 56, "VORTEX_ATTRS must add up to VortexVertex");
};

/// As `fx::wing::cloud_mesh`: closer than this to a box, m, its far faces are drawn instead.
const INSIDE_M: f64 = 1.0;

/// The boxes round the vortices, as triangles: the faces turned to the camera, or turned away
/// from it when it is in the box. `anchor(body, grid-local point)`: where it is drawn. They lie over
/// the wing's mist: the first list's, seen from under the wing's plane, are drawn before the mist,
/// the second's after it.
pub fn vortex_mesh(snaps: &[crate::fx::Snapshot], eye: V3, alpha: f64, anchor: &dyn Fn(usize, V3) -> Option<V3>) -> [Vec<VortexVertex>; 2] {
    let mut lists = [Vec::new(), Vec::new()];
    for snap in snaps {
        let back = (1.0 - alpha.clamp(0.0, 1.0)) * snap.dt;
        for c in &snap.lerx {
            let Some([o, pu, ps, pn]) = c.pts.iter().map(|&q| anchor(c.body, q)).collect::<Option<Vec<_>>>().and_then(|v| <[V3; 4]>::try_from(v).ok()) else {
                continue;
            };
            let (aft, s, n) = (o - pu, ps - o, pn - o);
            let out = &mut lists[((eye - o).dot(n) > 0.0) as usize];
            let (mut lo, mut hi, mut widest) = ([f64::MAX; 2], [f64::MIN; 2], 0f64);
            for i in 0..STATIONS {
                let r = c.r[i] as f64 * LUMP;
                widest = widest.max(c.r[i] as f64);
                // The stations are blended over 1.5 either way.
                let wide = STRETCH + (FLAT - STRETCH) * spread(i as f64 + 1.5);
                for (a, (at, half)) in [(c.out[i] as f64, r * wide), (c.up[i] as f64, r)].into_iter().enumerate() {
                    lo[a] = lo[a].min(at - half);
                    hi[a] = hi[a].max(at + half);
                }
            }
            let corner = |i: usize| o + aft * if i & 1 == 0 { 0.0 } else { c.length } + s * if i & 2 == 0 { lo[0] } else { hi[0] } + n * if i & 4 == 0 { lo[1] } else { hi[1] };
            let mid = (corner(0) + corner(7)) * 0.5;
            let head: [f32; 52] = {
                let mut h = [0f32; 52];
                let rel = o - eye;
                let axes = [rel.x, rel.y, rel.z, c.length, aft.x, aft.y, aft.z, c.burst, s.x, s.y, s.z, c.core, n.x, n.y, n.z, c.twist];
                h[..16].iter_mut().zip(axes).for_each(|(h, v)| *h = v as f32);
                for (k, st) in [c.out, c.up, c.r, c.k].iter().enumerate() {
                    h[16 + 8 * k..24 + 8 * k].copy_from_slice(st);
                }
                h[48..].copy_from_slice(&[c.seed as f32, (c.flow - back * c.speed) as f32, widest as f32, 0.0]);
                h
            };
            let vert = |p: V3, inside: bool| {
                let d = p - eye;
                let mut v = [0f32; 56];
                v[..4].copy_from_slice(&[d.x as f32, d.y as f32, d.z as f32, if inside { 1.0 } else { 0.0 }]);
                v[4..].copy_from_slice(&head);
                v
            };
            let faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
            // Each face's corners, and how far the eye is out past its plane, m.
            let quads = faces.map(|q| {
                let q = q.map(corner);
                let centre = (q[0] + q[2]) * 0.5;
                (q, (centre - mid).norm().dot(eye - centre))
            });
            let inside = quads.iter().all(|&(_, past)| past < INSIDE_M);
            for (q, past) in quads {
                if (past > 0.0) != inside {
                    out.extend([q[0], q[1], q[2], q[0], q[2], q[3]].map(|p| vert(p, inside)));
                }
            }
        }
    }
    lists
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;
    use crate::physics::body::aero_pos;
    use crate::physics::wing::{build_panels, Key};
    use crate::voxel::Grid;

    /// A pair of flat wings either side of a fuselage 5 cells wide: `chord(i)` the first and last
    /// cell along the chord at the i-th strip out, with the component the cells belong to.
    fn wings(strips: i32, chord: &dyn Fn(i32) -> Vec<(i32, i32, u32)>, roles: &dyn Fn(u32) -> Role) -> (Grid, Vec<Panel>, Planform) {
        let mut cells = Vec::new();
        for z in -30..30 {
            for x in -2..=2 {
                cells.push(([x, 0, z], 1.0, 0));
            }
        }
        for i in 0..strips {
            for (a, b, o) in chord(i) {
                for z in a..=b {
                    cells.push(([3 + i, 0, z], 1.0, o));
                    cells.push(([-3 - i, 0, z], 1.0, o));
                }
            }
        }
        let grid = Grid::from_cells(&cells);
        let panels = build_panels(&grid, &|o| (o > 0).then(|| (Key::Split(0, o), roles(o))), &|_| None, V3::ZERO);
        let tips = crate::fx::free_tips(&panels, &vec![0; panels.len()], &|_| 0);
        let plan = planform(&panels, &tips, &|c| aero_pos(grid.cell(c)), &|_| 0);
        (grid, panels, plan)
    }

    /// A fighter's wing: 16 strips (4 m), leading edge swept a cell every two, straight trailing edge.
    fn wing(i: i32) -> (i32, i32) {
        (-8, 4 - i / 2)
    }

    /// Its strake: 3 strips wide, 6 cells (1.5 m) ahead of it at the root.
    fn strake(i: i32) -> i32 {
        [10, 8, 6][i as usize]
    }

    #[test]
    fn finds_a_strake_built_into_the_wing_panel_and_trims_the_wing_to_its_own_edge() {
        let (_, panels, plan) = wings(16, &|i| vec![(wing(i).0, if i < 3 { strake(i) } else { wing(i).1 }, 1)], &|_| Role::None);
        assert_eq!((panels.len(), plan.strakes.len()), (2, 2), "{:?}", plan.strakes);
        for st in &plan.strakes {
            assert!((st.width - 0.75).abs() < 1e-9 && (1.4..2.4).contains(&st.length), "{st:?}");
            assert!((st.apex.x - 2.625).abs() < 1e-9 && (st.apex.y.abs() - 0.625).abs() < 1e-9 && st.chord > 4.0, "{st:?}");
            assert!(st.s.y * st.apex.y > 0.0, "outboard: {st:?}");
        }
        for (p, t) in panels.iter().zip(&plan.trim) {
            let t = t.expect("trimmed");
            // The leading edge at mid-span and the tip: the wing's, not one tilted by the strake.
            for (eta, le) in [(0.5, 0.125), (0.94, -0.75)] {
                let y = eta * p.b;
                let c = t.c_root * (1.0 + (t.taper - 1.0) * eta);
                let x = t.root.x - t.tan_sweep * y + 0.5 * c;
                assert!((x - le).abs() < 0.2, "at {eta}: {x} for {le} ({t:?})");
            }
        }
    }

    #[test]
    fn finds_a_strake_on_its_own_panel_and_leaves_both_panels_as_they_are() {
        let (_, panels, plan) = wings(16, &|i| if i < 3 { vec![(wing(i).0, wing(i).1, 1), (wing(i).1 + 1, strake(i), 2)] } else { vec![(wing(i).0, wing(i).1, 1)] }, &|_| Role::None);
        assert_eq!((panels.len(), plan.strakes.len()), (4, 2), "{:?}", plan.strakes);
        assert!(plan.trim.iter().all(|t| t.is_none()), "{:?}", plan.trim);
    }

    #[test]
    fn plain_wings_have_no_strakes() {
        let none = |name: &str, strips: i32, chord: &dyn Fn(i32) -> Vec<(i32, i32, u32)>, roles: &dyn Fn(u32) -> Role| {
            let (_, panels, plan) = wings(strips, chord, roles);
            assert!(!panels.is_empty() && plan.strakes.is_empty() && plan.trim.iter().all(|t| t.is_none()), "{name}: {:?}", plan.strakes);
        };
        let one = |i: (i32, i32)| vec![(i.0, i.1, 1)];
        none("straight", 20, &|_| one((-3, 2)), &|_| Role::None);
        none("straight with a root fairing", 20, &|i| one((-3, if i < 2 { 4 - i } else { 2 })), &|_| Role::None);
        none("swept", 16, &|i| one(wing(i)), &|_| Role::None);
        none("delta", 16, &|i| one((-8, 14 - i * 5 / 4)), &|_| Role::None);
        none("dogtooth", 16, &|i| one((-10, 6 - i + if i >= 9 { 2 } else { 0 })), &|_| Role::None);
        none("canard ahead", 16, &|i| if i < 5 { vec![(wing(i).0, wing(i).1, 1), (12, 15, 2)] } else { one(wing(i)) }, &|_| Role::None);
        none("canard close ahead, pitch control", 16, &|i| if i < 3 { vec![(wing(i).0, wing(i).1, 1), (wing(i).1 + 2, 12, 2)] } else { one(wing(i)) }, &|o| if o == 2 { Role::Pitch } else { Role::None });
    }

    fn lerx() -> Strake {
        Strake { body: 0, apex: V3::ZERO, u: v3(1.0, 0.0, 0.0), s: v3(0.0, 1.0, 0.0), n: v3(0.0, 0.0, -1.0), length: 1.5, width: 0.6, chord: 4.5 }
    }

    fn depth(speed: f64, aoa: f64, alt: f64, rh: f64) -> f64 {
        condensed(&lerx(), Air { speed, aoa: aoa.to_radians(), drift: 0.0, alt, rh }).map_or(0.0, |v| v.depth())
    }

    #[test]
    fn condenses_in_pulls_and_humid_air_not_in_level_flight_or_dry_air() {
        // Level flight, fast and slow.
        assert!(depth(220.0, 2.0, 500.0, 0.7) < 0.05 && depth(110.0, 6.0, 500.0, 0.7) < 0.05);
        // A pull, well short of the stall.
        assert!(depth(200.0, 12.0, 500.0, 0.7) > 0.8);
        assert!(depth(200.0, 12.0, 500.0, 0.0) == 0.0);
        // More angle, speed or humidity: never less, and setting in over degrees, not at a switch.
        let rows: [Vec<f64>; 3] = [
            (0..80).map(|i| depth(180.0, 0.25 * i as f64, 500.0, 0.6)).collect(),
            (0..80).map(|i| depth(60.0 + 2.5 * i as f64, 12.0, 500.0, 0.6)).collect(),
            (0..=70).map(|i| depth(180.0, 11.0, 500.0, 0.01 * i as f64)).collect(),
        ];
        for r in &rows {
            assert!(r.windows(2).all(|w| w[1] >= w[0] - 1e-3 && w[1] - w[0] < 0.35), "{r:.2?}");
        }
        // Thin cold air holds little water.
        assert!(depth(200.0, 12.0, 11_000.0, 0.7) < 0.5 * depth(200.0, 12.0, 500.0, 0.7));
    }

    #[test]
    fn it_grows_from_the_apex_runs_aft_over_the_wing_and_bursts_at_high_angles() {
        let at = |aoa: f64, drift: f64| condensed(&lerx(), Air { speed: 180.0, aoa: aoa.to_radians(), drift, alt: 500.0, rh: 0.7 }).unwrap();
        let v = at(14.0, 0.0);
        assert!(v.r[0] < 0.1 * v.r[4] && v.burst > v.length && v.length > lerx().chord, "{v:?}");
        // On the strake while it lasts, then over the inboard wing, clear of its surface.
        assert!(v.out.iter().all(|&y| y >= 0.0 && y < 1.0) && v.up.windows(2).all(|w| w[1] >= w[0]) && v.up[0] as f64 >= HALF_THICK, "{v:?}");
        // Past the trailing edge's burst angle it moves up to the apex, and the vortex ends there.
        let bursts: Vec<f64> = [14.0, 20.0, 26.0, 32.0, 38.0].iter().map(|&a| at(a, 0.0).burst).collect();
        assert!(bursts.windows(2).all(|w| w[1] < w[0]), "{bursts:?}");
        assert!(at(32.0, 0.0).length < v.length);
        assert!(depth(180.0, 55.0, 500.0, 0.7) == 0.0);
        // Sideslip: the windward strake's (drifting inboard) bursts first.
        assert!(at(26.0, -0.15).burst < at(26.0, 0.15).burst);
    }

    #[test]
    fn drawn_over_the_wings_mist_from_above_and_under_it_from_below() {
        let mut v = condensed(&lerx(), Air { speed: 180.0, aoa: 0.25, drift: 0.0, alt: 500.0, rh: 0.7 }).unwrap();
        v.pts = [V3::ZERO, v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)];
        let snap = crate::fx::Snapshot { id: 1, now: 0.0, dt: 1.0 / 60.0, trails: Vec::new(), clouds: Vec::new(), lerx: vec![v], cones: Vec::new(), dust: Vec::new(), pace: None };
        let lists = |y: f64| vortex_mesh(std::slice::from_ref(&snap), v3(8.0, y, -2.0), 1.0, &|_, p| Some(p)).map(|l| !l.is_empty());
        assert_eq!((lists(3.0), lists(-3.0)), ([false, true], [true, false]));
    }
}
