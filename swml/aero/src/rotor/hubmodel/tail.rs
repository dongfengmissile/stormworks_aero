//! Tail rotor heads (`marks::TailStyle`): no swashplate, a spider on the shaft's outboard end
//! slides along it with the collective and its pitch links work the grips' horns.
//!
//! - Teetering (UH-1): two blades on a yoke rocking on a trunnion skewed by δ3.
//! - Scissor (AH-64): two such yokes stacked on the shaft, the upper one 60° on.
//! - Crossbeam (UH-60): bearingless flex arms, each blade's cuff flapping at the arm's end.
//! - Articulated (Mi-8): a hub with a flapping hinge per blade, pitch sleeves.
//!
//! Hub frame as the main rotors' (`super`): blade 0 along −x, leading edge +z. The blades are
//! untwisted, so the grips turn by the collective alone.

use super::asset::piece;
use super::m::*;
use super::shape::*;
use super::teeter::{lever, STOP};
use super::{new_mesh, put, Check, Fit, Input, Piece, Placed};
use crate::marks::TailStyle;
use std::f64::consts::{PI, TAU};

/// Teetering heads' trunnion skew (δ3): flapping up feathers the blade down.
const DELTA3: f64 = 45.0 * PI / 180.0;

#[derive(Clone, Debug)]
pub struct Geo {
    style: TailStyle,
    /// Each blade's azimuth in the hub and height above the hub centre.
    blades: Vec<(f64, f64)>,
    /// Flap hinge radius (crossbeam: where the flex arm gives); teetering: the yoke's pin height.
    e: f64,
    pin: f64,
    /// Horn ball in the grip frame at zero pitch.
    horn: V3,
    /// The top tier's pitch link (lower tiers' are longer by the tier spacing).
    link: f64,
    m: Meshes,
}

#[derive(Clone, Debug)]
struct Meshes {
    shaft: usize,
    hub: usize,
    /// Teetering: the yoke (one per tier); articulated: the flap link (one per blade).
    rocker: Option<usize>,
    grip: usize,
    link: usize,
    spider: usize,
}

fn teeters(style: TailStyle) -> bool {
    matches!(style, TailStyle::Teetering | TailStyle::Scissor)
}

/// Blade azimuths and heights: teetering heads fix their count, the others take the part's.
fn blade_angles(fit: &Fit, style: TailStyle) -> Vec<(f64, f64)> {
    match style {
        TailStyle::Teetering => vec![(0.0, 0.0), (PI, 0.0)],
        TailStyle::Scissor => {
            let s = (0.75 * fit.thick).max(0.045);
            let a = 60f64.to_radians();
            vec![(0.0, -s), (PI, -s), (a, s), (a + PI, s)]
        }
        TailStyle::Crossbeam | TailStyle::Articulated => (0..fit.blades).map(|i| (TAU * i as f64 / fit.blades as f64, 0.0)).collect(),
    }
}

pub fn grip(fit: &Fit, style: TailStyle) -> super::blade::Grip {
    match style {
        TailStyle::Teetering | TailStyle::Scissor => super::teeter::grip(fit),
        TailStyle::Crossbeam => super::hingeless::grip(fit),
        TailStyle::Articulated => super::hinged::grip(fit),
    }
}

pub fn build(fit: &Fit, style: TailStyle, meshes: &mut Vec<(&'static str, Mesh)>) -> Geo {
    let u = fit.unit();
    let us = Xf::scale([u, u, u]);
    let blades = blade_angles(fit, style);
    let n = blades.len();
    let teeter = |name: &str| piece(&format!("teeter/{name}"));
    let hinged = |name: &str| piece(&format!("hinged/{name}"));
    let hingeless = |name: &str| piece(&format!("hingeless/{name}"));
    // Horn reach: no farther sideways than about a third of the way to the next blade.
    let reach = |x: f64| (-x * (0.35 * TAU / n.max(2) as f64).tan()).clamp(0.06 * u, 0.15 * u);
    let (e, horn) = match style {
        TailStyle::Teetering | TailStyle::Scissor => (0.0, mul(teeter("grip").mark("horn").unwrap_or([-0.42, 0.02, 0.17]), u)),
        TailStyle::Crossbeam => (0.43 * u, [-0.47 * u, 0.0, reach(-0.47 * u)]),
        TailStyle::Articulated => (0.25 * u, [-0.35 * u, 0.0, reach(-0.35 * u)]),
    };
    let pin = teeter("trunnion").mark("pin").map_or(0.05, |p| p[1]) * u;
    let link = 0.32 * u;
    let top = blades.iter().map(|b| b.1).fold(f64::MIN, f64::max);
    // The shaft runs up past the spider at full pitch (`pose`), a nut on its end.
    let shaft_top = fit.height + top + horn[1] + link + horn[2] * 0.45 + 0.06 * u;
    let thin = Xf::scale([0.6 * u, u, 0.6 * u]);
    let mast = hingeless("mast");
    let mast_r = 0.6 * mast.mesh.radius() * u;
    // Sunk well into the base, deeper the more it cants: the game's tail base holds the shaft in
    // an open bearing ring, so a foot at the ring's top shows cut off down the hole.
    let foot = fit.mast_foot(mast_r) - (0.25 + 0.35 * fit.mast.abs().sin()) * u;
    let arm_turn = |az: f64| Xf::rot(Y, az);
    let m = Meshes {
        shaft: new_mesh(meshes, "tail_shaft", |b| {
            b.put_mesh(&mast.stretched((shaft_top - foot) / u), Xf::tr([0.0, foot, 0.0]) * thin);
            b.put(hingeless("hub_cap"), Xf::tr([0.0, shaft_top - 0.08 * u, 0.0]) * thin);
        }),
        hub: new_mesh(meshes, "tail_hub", |b| match style {
            // A trunnion per tier, skewed by δ3 from its yoke's blades.
            TailStyle::Teetering | TailStyle::Scissor => {
                for &(az, dy) in blades.iter().step_by(2) {
                    b.put(teeter("trunnion"), Xf::tr([0.0, dy, 0.0]) * arm_turn(az - DELTA3) * us);
                }
            }
            TailStyle::Crossbeam => {
                b.put(hingeless("hub_band"), us);
                for &(az, _) in &blades {
                    b.put(hingeless("arm"), arm_turn(az) * us);
                }
            }
            TailStyle::Articulated => {
                b.put(hinged("hub_band"), us);
                let arm = hinged("arm_puma");
                let p = arm.mark("pin").map_or(-0.27, |p| p[0]);
                let arm_mesh = arm.slice().map(|s| arm.sliced([s.at[0] - e / u - p, s.at[1]])).unwrap_or_else(|| arm.mesh.clone());
                for &(az, _) in &blades {
                    b.put_mesh(&arm_mesh, arm_turn(az) * us);
                }
            }
        }),
        rocker: match style {
            TailStyle::Teetering | TailStyle::Scissor => Some(new_mesh(meshes, "tail_yoke", |b| b.put(teeter("yoke"), us))),
            TailStyle::Articulated => Some(new_mesh(meshes, "tail_flap_link", |b| b.put(hinged("flap_link"), Xf::tr([-e, 0.0, 0.0]) * us))),
            TailStyle::Crossbeam => None,
        },
        grip: new_mesh(meshes, "tail_grip", |b| {
            if teeters(style) {
                b.put(teeter("grip"), us);
                return;
            }
            // A pitch sleeve (articulated) or the cuff's bearing flange (crossbeam), the fork
            // round the blade root, the horn ahead of the blade.
            let (fz, fy) = super::hinged::fork_size(fit);
            let a = if style == TailStyle::Articulated { hinged } else { hingeless };
            let (cheek_x, bolts, root) = if style == TailStyle::Articulated {
                let sl = a("sleeve");
                b.put_mesh(&sl.slice().map(|s| sl.sliced([s.at[0], -(e + 0.15 * u) / u])).unwrap_or_else(|| sl.mesh.clone()), us);
                (0.92, [0.87, 0.98], [-(e + 0.22 * u), 0.0, 0.06 * u])
            } else {
                b.put(a("fork_base"), us);
                (0.78, [0.64, 0.86], [-0.5 * u, 0.0, 0.05 * u])
            };
            let cheek = a("fork_cheek");
            let half_w = cheek.mesh.bounds().1[2].max(1e-6);
            for s in [-1.0, 1.0] {
                b.put(cheek, Xf::tr([-cheek_x * u, s * fy, 0.0]) * Xf::scale([u, u, fz / half_w]));
            }
            let bolt = a("fork_bolt");
            let bolt_mesh = bolt.sliced([-(fy / u + 0.02), fy / u + 0.02]);
            for x in bolts {
                b.put_mesh(&bolt_mesh, Xf::tr([-x * u, 0.0, 0.0]) * us);
            }
            b.put_mesh(&a("horn_arm").stretched(len(sub(horn, root)) / u), B::along(root, horn) * us);
            b.put(a("horn_ball"), Xf::tr(horn) * us);
        }),
        link: new_mesh(meshes, "tail_pitch_link", |b| b.put(teeter("pitch_link"), Xf::scale([u, 1.0, u]))),
        // Hub on the shaft, an arm out to a ball over each horn (spider frame: balls at y 0).
        spider: new_mesh(meshes, "tail_spider", |b| {
            b.put(piece("swash/spider_hub"), us);
            let arm = piece("swash/spider_arm");
            let r = horn[0].hypot(horn[2]);
            let arm_mesh = arm.slice().map(|s| arm.sliced([-r / u, s.at[1]])).unwrap_or_else(|| arm.mesh.clone());
            for &(az, _) in &blades {
                let to_ball = arm_turn(az + horn[2].atan2(-horn[0]));
                b.put_mesh(&arm_mesh, to_ball * us);
                b.put(piece("swash/ball16"), arm_turn(az) * Xf::tr([horn[0], 0.0, horn[2]]) * us);
            }
        }),
    };
    Geo { style, blades, e, pin, horn, link, m }
}

pub fn pose(fit: &Fit, g: &Geo, inp: &Input, out: &mut Vec<Placed>) -> Check {
    let hub = Xf::tr([0.0, fit.height, 0.0]) * Xf::rot(Y, inp.azimuth);
    put(out, g.m.shaft, Xf::rot(Y, inp.azimuth), None);
    put(out, g.m.hub, hub, None);
    // Spider: as high over the top tier's unflapped horn at the collective as its link is long
    // (its balls sit over the horns at zero pitch).
    let top = g.blades.iter().map(|b| b.1).fold(f64::MIN, f64::max);
    let h = Xf::rot(X, -inp.collective).p(g.horn);
    let dz = g.horn[2] - h[2];
    let spider = hub * Xf::tr([0.0, top + h[1] + (g.link * g.link - dz * dz).max(0.0).sqrt(), 0.0]);
    put(out, g.m.spider, spider, None);
    // The trunnion's pin axis, skewed from the yoke's z by δ3.
    let skew = Xf::rot(Y, -DELTA3).d(Z);
    let (horn_r, horn_rest) = (g.horn[1].hypot(g.horn[2]), unit_or([0.0, g.horn[1], g.horn[2]], Z));
    let mut worst: f64 = 0.0;
    for (i, &(az, dy)) in g.blades.iter().enumerate() {
        let psi = inp.azimuth + az;
        let bf = hub * Xf::tr([0.0, dy, 0.0]) * Xf::rot(Y, az);
        let (flap, bend) = if teeters(g.style) {
            // Blades 2k and 2k + 1 share a yoke: it rocks by half their flaps' difference, the
            // coning is bend.
            let az0 = g.blades[i & !1].0;
            let p0 = inp.azimuth + az0;
            let t = (0.5 * (inp.flap_at(p0) - inp.flap_at(p0 + PI))).clamp(-STOP, STOP);
            let yoke = hub * Xf::tr([0.0, dy, 0.0]) * Xf::rot(Y, az0) * Xf::about(skew, -t, [0.0, g.pin, 0.0]);
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            if let (0, Some(m)) = (i % 2, g.m.rocker) {
                put(out, m, yoke, None);
            }
            (yoke * Xf::rot(Y, (i % 2) as f64 * PI), inp.flap_at(psi) - side * t)
        } else {
            // The hinge takes the flap the blade does not bend through, so its tip lands where
            // the rotor model puts it (as `hinged`).
            let r = fit.radius;
            let beta = inp.flap_at(psi) - inp.bend;
            let a = ((r * beta.sin()) / (r - g.e)).clamp(-1.0, 1.0).asin();
            let f = bf * Xf::about(Z, -a, [-g.e, 0.0, 0.0]);
            if let Some(m) = g.m.rocker {
                put(out, m, f, Some(i));
            }
            (f, inp.bend)
        };
        // The grip feathers about its span axis to where the horn meets its pitch link: the
        // collective when unflapped, plus the flap's pitch coupling.
        let ball = spider.p(Xf::rot(Y, az).p([g.horn[0], 0.0, g.horn[2]]));
        let link = g.link + top - dy;
        let (end, theta) = lever(flap.p([g.horn[0], 0.0, 0.0]), flap.d(mul(X, -1.0)), flap.d(horn_rest), horn_r, ball, link);
        let grip = flap * Xf::rot(X, -theta);
        put(out, g.m.grip, grip, Some(i));
        out.push(Placed { piece: Piece::Blade(i), xf: grip * fit.blade_scale(), turns: true, blade: Some(i), bend });
        put(out, g.m.link, Xf::rod(end, ball), Some(i));
        worst = worst.max((len(sub(end, ball)) - link).abs());
    }
    Check { link_error: worst, scissors: 0.0 }
}
