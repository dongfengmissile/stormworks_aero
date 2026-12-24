//! Teetering head after the Bell UH-1 (references: docs/HUB_MODELS.md). Two blades in grips on a
//! yoke that rocks on the mast's trunnion (teeter axis across the blades, above the blade plane:
//! underslung), built-in precone. Above the hub the stabilizer bar, at right angles to the blades,
//! pivots on its own axis along them and keeps its plane in space (two rotary dampers on the mast
//! pull it slowly back to the shaft). The bar's middle is an open frame round the mast. Controls:
//! swashplate low on the mast, control tubes up through the frame to a mixing lever on each of
//! its tubes, short pitch links down to the grips' horns, so the bar's tilt adds cyclic.
//!
//! Hub frame: blade 0 along −x, the teeter axis along z, the bar along z pivoting about x.

use super::asset::piece;
use super::m::*;
use super::shape::*;
use super::swash::{End, Swash};
use super::{dir, new_mesh, put, Check, Fit, Input, Piece, Placed};

/// Built-in precone, rad (Bell heads: a few degrees; estimate).
pub const PRECONE: f64 = 2.5 * std::f64::consts::PI / 180.0;
/// Teeter stops, rad (estimate; beyond them the blades bend).
pub const STOP: f64 = 11.0 * std::f64::consts::PI / 180.0;

#[derive(Clone, Debug)]
pub struct Geo {
    /// Teeter pin height above the hub centre (underslung).
    pin: f64,
    /// Stabilizer bar pivot height above the hub centre.
    bar_y: f64,
    /// Mixing lever (blade 0's): pivot on the bar frame, arm to the pitch link (toward the blade,
    /// −x) and to the control tube (+x).
    lever_p: V3,
    lever_o: f64,
    lever_i: f64,
    /// Horn ball in blade 0's grip frame.
    horn: V3,
    pitch_link: f64,
    /// Damper (blade 0's side): arm pivot (axis x), arm, link, link top in the bar frame.
    damp_p: V3,
    damp_arm: f64,
    damp_link: f64,
    damp_top: V3,
    swash: Swash,
    m: Meshes,
}

#[derive(Clone, Debug)]
struct Meshes {
    mast: usize,
    trunnion: usize,
    yoke: usize,
    grip: usize,
    bar: usize,
    lever: usize,
    link: usize,
    damp_arm: usize,
    damp_link: usize,
}

pub fn build(fit: &Fit, meshes: &mut Vec<(&'static str, Mesh)>) -> Geo {
    let a = |name: &str| piece(&format!("teeter/{name}"));
    let u = fit.unit();
    let us = Xf::scale([u, u, u]);
    let mast = a("mast");
    let mast_r = mast.mesh.radius() * u;
    let pin = a("trunnion").mark("pin").map_or(0.05, |p| p[1]) * u;
    let bar_y = a("mast_head").mark("bar").map_or(0.30, |p| p[1]) * u;
    let horn = mul(a("grip").mark("horn").unwrap_or([-0.42, 0.02, 0.17]), u);
    // Mixing lever over the bar's axis on a stub axle (a strut from the frame's tube), high enough
    // to swing clear of the frame; its inner end inside the frame, so the control tube comes up
    // through the frame's opening.
    let bar = a("stab_bar");
    let lever_p = add([0.0, bar_y, 0.0], mul(bar.mark("lever").unwrap_or([0.0, 0.11, 0.17]), u));
    // Little room under the hub (a small part): the dampers go above the trunnion, and a shorter
    // inner lever arm asks less travel of the swashplate.
    let cramped = fit.cramped();
    // The yoke's underside, lowest at the plate's rim with the head on its stops.
    let under = fit.height - if cramped { 0.04 * u + 0.25 * u * STOP.sin() } else { 0.33 * u };
    // The inner arm sets how far the swashplate moves for a blade angle: as long as the room
    // under the hub lets the plate cover ±`PITCH_HALF` of pitch, at most 0.26 of the outer arm
    // (the plate's tilt for full cyclic and the teeter stops) and 0.11 (inside the frame).
    let lever_o = lever_p[0] - horn[0];
    let (lo, hi) = Swash::room(fit, fit.height + lever_p[1], under);
    let horn_travel = 2.0 * horn[2] * super::hinged::PITCH_HALF.sin();
    let lever_i = (0.95 * (hi - lo) * lever_o / horn_travel).clamp(0.05 * u, (0.26 * lever_o).min(0.11 * u));
    let pitch_link = len(sub(add(lever_p, [-lever_o, 0.0, 0.0]), horn));
    let i_ref = add(lever_p, [lever_i, 0.0, 0.0]);
    let r_link = i_ref[0].hypot(i_ref[2]);
    let phase = i_ref[2].atan2(-i_ref[0]);
    // At the hover's blade angle the horn is up and the lever's inner end down by its ratio:
    // centre the plate's travel there.
    let top = fit.height + i_ref[1] - horn[2] * (super::hinged::PITCH_MID + fit.grip_pitch()).sin() * lever_i / lever_o;
    let swash = Swash::build(fit, meshes, mast_r, top, 1.35 * u, under, r_link, phase, horn_travel * lever_i / lever_o, a("control_tube"), false);
    // The UH-1's swashplate is far down the mast: long control tubes.
    let damp_p = if cramped { [0.0, 0.16 * u, 0.19 * u] } else { [0.0, -0.26 * u, 0.13 * u] };
    let damp_arm = a("damper_arm").mark("end").map_or(0.09, |p| p[2]) * u;
    let damp_top = mul(bar.mark("damper").unwrap_or([0.0, 0.0, 0.30]), u);
    let damp_link = len(sub(add(damp_top, [0.0, bar_y, 0.0]), add(damp_p, [0.0, 0.0, damp_arm])));
    // Boot over the mast between the swashplate's travel and the hub, where there is room.
    let boot = (swash.y_ref + 0.12 * u, fit.height - 0.32 * u);
    let m = Meshes {
        mast: new_mesh(meshes, "uh1_mast", |b| {
            b.with(Xf::tr([0.0, fit.height, 0.0]) * us, |b| {
                b.put_mesh(&mast.slice().map(|s| mast.sliced([(fit.mast_foot(mast_r) - fit.height) / u, s.at[1]])).unwrap_or_else(|| mast.mesh.clone()), Xf::ID);
                let fold = a("boot_fold");
                let h = fold.mesh.bounds().1[1].max(1e-6);
                let pairs = (((boot.1 - boot.0) / u / h).floor() as usize).min(6);
                if pairs >= 2 {
                    for k in 0..pairs {
                        b.put(fold, Xf::tr([0.0, (boot.0 - fit.height) / u + h * k as f64, 0.0]));
                    }
                }
                // Bar supports on the trunnion with the bar's bearings, the mast nut.
                b.put(a("mast_head"), Xf::ID);
                // Damper bodies on the mast (rotary dampers, axis x), mounts toward it.
                for s in [1.0, -1.0] {
                    let turn = if s > 0.0 { Xf::ID } else { Xf::rot(Y, std::f64::consts::PI) };
                    b.put(a("damper"), Xf::tr(mul([damp_p[0], damp_p[1], s * damp_p[2]], 1.0 / u)) * turn);
                }
            });
        }),
        trunnion: new_mesh(meshes, "uh1_trunnion", |b| b.put(a("trunnion"), us)),
        yoke: new_mesh(meshes, "uh1_yoke", |b| b.put(a("yoke"), us)),
        grip: new_mesh(meshes, "uh1_grip", |b| b.put(a("grip"), us)),
        bar: new_mesh(meshes, "uh1_stab_bar", |b| b.put(bar, us)),
        lever: new_mesh(meshes, "uh1_mixing_lever", |b| {
            let lv = a("mixing_lever");
            let shift = lever_i / u - lv.mark("inner").map_or(0.11, |p| p[0]);
            b.put_mesh(&lv.slice().map(|s| lv.sliced([s.at[0], s.at[1] + shift])).unwrap_or_else(|| lv.mesh.clone()), us);
        }),
        link: new_mesh(meshes, "uh1_pitch_link", |b| b.put(a("pitch_link"), Xf::scale([u, 1.0, u]))),
        damp_arm: new_mesh(meshes, "uh1_damper_arm", |b| b.put(a("damper_arm"), us)),
        damp_link: new_mesh(meshes, "uh1_damper_link", |b| b.put(a("damper_link"), Xf::scale([u, 1.0, u]))),
    };
    Geo { pin, bar_y, lever_p, lever_o, lever_i, horn, pitch_link, damp_p, damp_arm, damp_link, damp_top, swash, m }
}

/// A lever turning about `axis` through `p`, arm `l` pointing along `rest` at angle 0 (positive
/// angles toward `axis × rest`): where its end is `link` from `h`, nearest the rest angle.
pub fn lever(p: V3, axis: V3, rest: V3, l: f64, h: V3, link: f64) -> (V3, f64) {
    let up = cross(axis, rest);
    let hp = sub(h, p);
    let (hx, hy, hz) = (dot(hp, rest), dot(hp, up), dot(hp, axis));
    // |o − h|² = l² + |hp|² − 2l(hx cos a + hy sin a) = link²
    let r = hx.hypot(hy).max(1e-12);
    let c = ((l * l + hx * hx + hy * hy + hz * hz - link * link) / (2.0 * l * r)).clamp(-1.0, 1.0);
    let phi = hy.atan2(hx);
    let d = c.acos();
    let wrap = |a: f64| (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    let (a1, a2) = (wrap(phi - d), wrap(phi + d));
    let a = if a1.abs() < a2.abs() { a1 } else { a2 };
    (add(p, add(mul(rest, l * a.cos()), mul(up, l * a.sin()))), a)
}

/// Where the grip's jaws hold the blade (the plates' inner faces).
pub fn grip(fit: &Fit) -> super::blade::Grip {
    let u = fit.unit();
    super::blade::Grip { x0: 0.64 * u, x1: 1.06 * u, half_w: 0.1 * u, half_t: 0.027 * u }
}

pub fn pose(g: &Geo, fit: &Fit, inp: &Input, out: &mut Vec<Placed>) -> Check {
    let pi = std::f64::consts::PI;
    let hub = Xf::tr([0.0, fit.height, 0.0]) * Xf::rot(Y, inp.azimuth);
    put(out, g.m.mast, Xf::rot(Y, inp.azimuth), None);
    put(out, g.m.trunnion, hub, None);
    // Yoke: rocks with the disc along blade 0 about the pin (axis z), held by the stops.
    let t = Input::tilt_along(inp.disc, dir(inp.azimuth)).clamp(-STOP, STOP);
    let yoke = hub * Xf::about(Z, -t, [0.0, g.pin, 0.0]);
    put(out, g.m.yoke, yoke, None);
    // Bar: rises toward its +z end by the bar plane's tilt that way (turning about x).
    let rise = Input::tilt_along(inp.bar, hub.d(Z));
    let tilt = hub * Xf::about(X, -rise, [0.0, g.bar_y, 0.0]);
    let bar = tilt * Xf::tr([0.0, g.bar_y, 0.0]);
    put(out, g.m.bar, bar, None);
    let mut ends = Vec::new();
    let mut worst: f64 = 0.0;
    for i in 0..2 {
        let turn = Xf::rot(Y, i as f64 * pi);
        let psi = inp.psi(i, 2);
        let theta = inp.pitch_at(psi) + fit.grip_pitch();
        // Grip: on the yoke at the precone, feathered.
        let grip = yoke * turn * Xf::rot(Z, -PRECONE) * Xf::rot(X, -theta);
        put(out, g.m.grip, grip, Some(i));
        // Blade: the rest of its flap (coning past the precone, the disc past the stops) is bend.
        let side = if i == 0 { 1.0 } else { -1.0 };
        let bend = inp.flap_at(psi) - (PRECONE + side * t);
        out.push(Placed { piece: Piece::Blade(i), xf: grip * fit.blade_scale(), turns: true, blade: Some(i), bend });
        // Mixing lever on the bar frame, its pitch link down to the horn.
        let frame = tilt * turn;
        let p = frame.p(g.lever_p);
        let (ax, ay, az) = (frame.d(X), frame.d(Y), frame.d(Z));
        let horn = grip.p(g.horn);
        let (o, a) = lever(p, az, mul(ax, -1.0), g.lever_o, horn, g.pitch_link);
        let lv = Xf::basis(ax, ay, az, p) * Xf::rot(Z, a);
        put(out, g.m.lever, lv, Some(i));
        put(out, g.m.link, Xf::rod(horn, o), Some(i));
        worst = worst.max((len(sub(o, horn)) - g.pitch_link).abs());
        // Control tube end: the lever's inner end, at its azimuth on the swashplate.
        let inner = lv.p([g.lever_i, 0.0, 0.0]);
        ends.push(End { at: inner, azimuth: g.swash.ball_az(inp.azimuth, i), weight: 1.0 });
        // Damper: arm on the mast-mounted damper (axis x), link up to the bar frame.
        let hf = hub * turn;
        let dp = hf.p(g.damp_p);
        let dtop = bar.p(turn.p(g.damp_top));
        let (dx, dz) = (hf.d(X), hf.d(Z));
        let (de, da) = lever(dp, dx, dz, g.damp_arm, dtop, g.damp_link);
        put(out, g.m.damp_arm, Xf::basis(dx, cross(dz, dx), dz, dp) * Xf::rot(X, da), None);
        put(out, g.m.damp_link, Xf::rod(de, dtop), None);
        worst = worst.max((len(sub(de, dtop)) - g.damp_link).abs());
    }
    let plate = g.swash.solve(&ends);
    let (links, scissors) = g.swash.place(plate, inp, &ends, out);
    Check { link_error: worst.max(links), scissors }
}
