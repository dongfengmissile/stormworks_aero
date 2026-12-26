//! Hingeless head after the Bo 105 (references: docs/HUB_MODELS.md): one cross-shaped forging
//! with a thick round arm per blade holding the feathering bearings, the blade-mounting fork on
//! its end (two bolts through the blade root) turning in pitch, the pitch horn under its inner
//! end. No hinges: the blades flap and cone by bending outboard of the fork. The swashplate sits
//! close under the hub.

use super::asset::piece;
use super::m::*;
use super::shape::*;
use super::hinged::{fork_size, horn_for, PITCH_HALF, PITCH_MID};
use super::swash::{End, Swash};
use super::{new_mesh, put, Check, Fit, Input, Piece, Placed};

#[derive(Clone, Debug)]
pub struct Geo {
    horn: V3,
    swash: Swash,
    m: Meshes,
}

#[derive(Clone, Debug)]
struct Meshes {
    mast: usize,
    hub: usize,
    fork: usize,
}

pub fn build(fit: &Fit, meshes: &mut Vec<(&'static str, Mesh)>) -> Geo {
    let a = |name: &str| piece(&format!("hingeless/{name}"));
    let u = fit.unit();
    let us = Xf::scale([u, u, u]);
    let n = fit.blades;
    let mast = a("mast");
    let mast_r = mast.mesh.radius() * u;
    // The head's lowest point over the plate: the fork's corners swung down at full pitch.
    let (horn, under, above) = horn_for(fit, -0.47 * u, -0.08 * u, 0.16 * u);
    let r_link = horn[0].hypot(horn[2]);
    let phase = horn[2].atan2(-horn[0]);
    // The Bo 105's swashplate sits close under the hub.
    let swash = Swash::build(fit, meshes, mast_r, fit.height + horn[1] + horn[2] * (PITCH_MID + fit.grip_pitch()).sin(), 0.42 * u, under, r_link, phase, 2.0 * horn[2] * PITCH_HALF.sin(), a("pitch_link"), above);
    let (fz, fy) = fork_size(fit);
    let m = Meshes {
        mast: new_mesh(meshes, "bo_mast", |b| b.put_mesh(&mast.stretched((fit.height - fit.mast_foot(mast_r)) / u), Xf::tr([0.0, fit.mast_foot(mast_r), 0.0]) * us)),
        hub: new_mesh(meshes, "bo_hub", |b| {
            b.put(a("hub_band"), us);
            let cap = a("hub_cap");
            b.put_mesh(&cap.sliced([cap.slice().map_or(0.08, |s| s.at[0]), if above { 0.09 } else { 0.15 }]), us);
            for k in 0..n {
                b.put(a("arm"), Xf::rot(Y, std::f64::consts::TAU * k as f64 / n as f64) * us);
            }
        }),
        fork: new_mesh(meshes, "bo_fork", |b| {
            // Bearing flange, fork cheeks round the blade root, two bolts, the horn below.
            b.put(a("fork_base"), us);
            let cheek = a("fork_cheek");
            let half = cheek.mesh.bounds().1;
            let half_w = half[2].max(1e-6);
            // The bolted portion stays in the fork instead of swinging through the cheeks
            // when the flexible portion just outside it flaps.
            let g = grip(fit);
            b.put(cheek, Xf::tr([-0.78 * u, 0.0, 0.0]) * Xf::scale([u, g.half_t / half[1].max(1e-6), g.half_w / half_w]));
            for s in [-1.0, 1.0] {
                b.put(cheek, Xf::tr([-0.78 * u, s * fy, 0.0]) * Xf::scale([u, u, fz / half_w]));
            }
            let bolt = a("fork_bolt");
            let bolt_mesh = bolt.sliced([-(fy / u + 0.02), fy / u + 0.02]);
            for x in [0.64, 0.86] {
                b.put_mesh(&bolt_mesh, Xf::tr([-x * u, 0.0, 0.0]) * us);
            }
            // Horn: an arm from the flange out to the ball, ahead of the blade.
            let root = [-0.5 * u, 0.0, 0.05 * u];
            b.put_mesh(&a("horn_arm").stretched(len(sub(horn, root)) / u), B::along(root, horn) * us);
            b.put(a("horn_ball"), Xf::tr(horn) * us);
        }),
    };
    Geo { horn, swash, m }
}

/// Where the fork holds the blade (the cheeks' inner faces).
pub fn grip(fit: &Fit) -> super::blade::Grip {
    let u = fit.unit();
    let (fz, fy) = fork_size(fit);
    super::blade::Grip { x0: 0.95 * u, x1: 0.99 * u, half_w: 0.92 * fz, half_t: fy - 0.022 * u }
}

pub fn pose(g: &Geo, fit: &Fit, inp: &Input, out: &mut Vec<Placed>) -> Check {
    let n = fit.blades;
    let hub = Xf::tr([0.0, fit.height, 0.0]) * Xf::rot(Y, inp.azimuth);
    put(out, g.m.mast, Xf::rot(Y, inp.azimuth), None);
    put(out, g.m.hub, hub, None);
    let mut ends = Vec::with_capacity(n);
    for i in 0..n {
        let bf = hub * Xf::rot(Y, std::f64::consts::TAU * i as f64 / n as f64);
        let psi = inp.psi(i, n);
        let fork = bf * Xf::rot(X, -(inp.pitch_at(psi) + fit.grip_pitch()));
        put(out, g.m.fork, fork, Some(i));
        // Concentrate the once-per-rev flap and lag in the soft root. The root is offset from
        // the shaft, so turn a little further to put the tip on the requested disc plane.
        let tilt = inp.flap_at(psi) - inp.cone;
        let flex = tilt + (fit.cut * tilt.sin() / (fit.radius - fit.cut)).clamp(-1.0, 1.0).asin();
        let pivot = [-fit.cut, 0.0, 0.0];
        let root = bf * Xf::about(Z, -flex, pivot) * Xf::about(Y, -inp.lag_at(psi), pivot) * Xf::rot(X, -(inp.pitch_at(psi) + fit.grip_pitch()));
        out.push(Placed { piece: Piece::Blade(i), xf: root * fit.blade_scale(), turns: true, blade: Some(i), bend: inp.cone });
        let horn = fork.p(g.horn);
        ends.push(End { at: horn, azimuth: g.swash.ball_az(inp.azimuth, i), weight: 1.0 });
    }
    let plate = g.swash.solve(&ends);
    let (link_error, scissors) = g.swash.place(plate, inp, &ends, out);
    Check { link_error, scissors }
}
