//! Fully articulated head after the Puma / S-61 (references: docs/HUB_MODELS.md): a hub drum
//! with a two-plate star, per blade a flap hinge (horizontal pin) at about 3.5 % R, a link
//! carrying the lag hinge (vertical pin), then the pitch sleeve and the fork the blade bolts into.
//! A hydraulic lag damper runs from the hub to each sleeve; a droop stop under each link rests on
//! the lower plate when the rotor is slow. The pitch horn reaches back toward the flap hinge so
//! flapping hardly feathers the blade (δ3 ≈ 0); pitch links go down to the swashplate.
//!
//! The Kamov Ka-32 heads (`Style::Kamov*`, the coaxial hubs) share the hinges: a titanium hub
//! with one forged arm per blade instead of the two plates; the lower head carries a drive
//! collar where the shaft to the upper rotor leaves it (`Fit::port`), the upper one a domed
//! fairing up to the part's top.

use super::asset::piece;
use super::m::*;
use super::shape::*;
use super::swash::{End, Swash};
use super::{new_mesh, put, Check, Fit, Input, Piece, Placed};

/// Which articulated head.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    Puma,
    KamovLower,
    KamovUpper,
}

#[derive(Clone, Debug)]
pub struct Geo {
    /// Flap and lag hinge radii.
    e_flap: f64,
    e_lag: f64,
    horn: V3,
    damp_hub: V3,
    damp_sleeve: V3,
    damp_body: f64,
    swash: Swash,
    m: Meshes,
}

#[derive(Clone, Debug)]
struct Meshes {
    mast: usize,
    hub: usize,
    flap_link: usize,
    housing: usize,
    sleeve: usize,
    damp_body: usize,
    damp_rod: usize,
}

pub fn build(fit: &Fit, meshes: &mut Vec<(&'static str, Mesh)>, style: Style) -> Geo {
    let kamov = style != Style::Puma;
    let a = |name: &str| piece(&format!("hinged/{name}"));
    let u = fit.unit();
    let us = Xf::scale([u, u, u]);
    let n = fit.blades;
    let mast = a(if kamov { "kamov_mast" } else { "mast" });
    let mast_r = mast.mesh.radius() * u;
    // The Kamov heads' wider hub keeps its hinges farther out.
    let e_flap = if kamov { (0.035 * fit.radius).clamp(0.30 * u, 0.34 * u) } else { (0.035 * fit.radius).clamp(0.22 * u, 0.32 * u) };
    let link = a("flap_link");
    let housing = a("lag_housing");
    let e_lag = e_flap - link.mark("lag").map_or(-0.12, |p| p[0]) * u;
    // Horn just outboard of the flap hinge's ears (δ3 stays small).
    // The head's lowest point over the plate: the droop stop ledges (0.1 u under the hub).
    let (horn, under, above) = horn_for(fit, -(e_flap + 0.07 * u), -0.05 * u, 0.105 * u);
    let r_link = horn[0].hypot(horn[2]);
    let phase = horn[2].atan2(-horn[0]);
    let swash = Swash::build(fit, meshes, mast_r, fit.height + horn[1] + horn[2] * (PITCH_MID + fit.grip_pitch()).sin(), 0.6 * u, under, r_link, phase, 2.0 * horn[2] * PITCH_HALF.sin(), a("pitch_link"), above);
    let (fz, fy) = fork_size(fit);
    // Lag damper on the blade's trailing side (the horn leads), from the hub to the lag hinge's
    // housing (it follows lag, not pitch), wide of the flap hinge's ears.
    // The hub lug sits at most 0.6 of the way to the next arm (55° from its own with few blades).
    let lug_az = 55f64.to_radians().min(0.6 * std::f64::consts::TAU / n as f64);
    let damp_hub = [-0.208 * u * lug_az.cos(), 0.0, -0.208 * u * lug_az.sin()];
    let damp_sleeve = add([-e_lag, 0.0, 0.0], mul(housing.mark("damper").unwrap_or([-0.035, 0.0, -0.105]), u));
    let damp_body = 0.6 * len(sub(damp_sleeve, damp_hub));
    let sleeve_start = -e_lag + housing.mark("sleeve").map_or(-0.06, |p| p[0]) * u;
    let m = Meshes {
        mast: new_mesh(meshes, "art_mast", |b| b.put_mesh(&mast.stretched((fit.height - fit.mast_foot(mast_r)) / u), Xf::tr([0.0, fit.mast_foot(mast_r), 0.0]) * us)),
        hub: new_mesh(meshes, "art_hub", |b| {
            b.put(a(if kamov { "kamov_band" } else { "hub_band" }), us);
            match style {
                Style::Puma => {
                    let cap = a("hub_cap");
                    let top = if above { 0.09 } else { 0.155 };
                    b.put_mesh(&cap.sliced([cap.slice().map_or(0.075, |s| s.at[0]), top]), us);
                }
                // Drive collar round the column that leaves the head upward (`Fit::port`).
                Style::KamovLower => b.put(a("kamov_collar"), us),
                // Domed fairing over the hub, up to the part's top where the game draws the
                // connection (or a low dome under a spider above the hub).
                Style::KamovUpper => {
                    if above {
                        b.put(a("kamov_dome_low"), us);
                    } else {
                        let dome = a("kamov_dome");
                        let top = fit.port.map_or(0.2 * u, |y| (y - fit.height - 0.004).clamp(0.1 * u, 0.3 * u));
                        b.put_mesh(&dome.sliced([dome.slice().map_or(0.05, |s| s.at[0]), top / u]), us);
                    }
                }
            }
            // Each blade's arm out to its flap hinge (the arm's zone takes the hinge offset), the
            // damper's hub lug.
            let arm = a(if kamov { "arm_kamov" } else { "arm_puma" });
            let pin = arm.mark("pin").map_or(-0.27, |p| p[0]);
            let arm_mesh = arm.slice().map(|s| arm.sliced([s.at[0] - e_flap / u - pin, s.at[1]])).unwrap_or_else(|| arm.mesh.clone());
            for k in 0..n {
                let turn = Xf::rot(Y, std::f64::consts::TAU * k as f64 / n as f64);
                b.put_mesh(&arm_mesh, turn * us);
                b.put(a("damper_lug"), turn * Xf::tr(damp_hub) * us);
            }
        }),
        flap_link: new_mesh(meshes, "art_flap_link", |b| b.put(link, Xf::tr([-e_flap, 0.0, 0.0]) * us)),
        housing: new_mesh(meshes, "art_lag_housing", |b| b.put(housing, Xf::tr([-e_lag, 0.0, 0.0]) * us)),
        sleeve: new_mesh(meshes, "art_sleeve", |b| {
            // The pitch sleeve from the feathering bearing, the fork round the blade root with
            // two bolts, the pitch horn back toward the flap hinge.
            let sl = a("sleeve");
            b.put_mesh(&sl.slice().map(|s| sl.sliced([s.at[0], sleeve_start / u])).unwrap_or_else(|| sl.mesh.clone()), us);
            let cheek = a("fork_cheek");
            let half_w = cheek.mesh.bounds().1[2].max(1e-6);
            for s in [-1.0, 1.0] {
                b.put(cheek, Xf::tr([-0.92 * u, s * fy, 0.0]) * Xf::scale([u, u, fz / half_w]));
            }
            let bolt = a("fork_bolt");
            let bolt_mesh = bolt.sliced([-(fy / u + 0.01), fy / u + 0.01]);
            for x in [0.87, 0.98] {
                b.put_mesh(&bolt_mesh, Xf::tr([-x * u, 0.0, 0.0]) * us);
            }
            // The arm leaves the sleeve wide of the lag housing (it pitches, the housing does not).
            let root = [-(e_lag + 0.12 * u), 0.0, 0.085 * u];
            b.put_mesh(&a("horn_arm").stretched(len(sub(horn, root)) / u), B::along(root, horn) * us);
            b.put(a("horn_ball"), Xf::tr(horn) * us);
        }),
        damp_body: new_mesh(meshes, "art_damper_body", |b| b.put_mesh(&a("damper_body").stretched(damp_body / u), us)),
        damp_rod: new_mesh(meshes, "art_damper_rod", |b| b.put(a("damper_rod"), Xf::scale([u, 1.0, u]))),
    };
    Geo { e_flap, e_lag, horn, damp_hub, damp_sleeve, damp_body, swash, m }
}

/// Blade angle the links are sized at: the middle of a rotor's collective range, and the swing
/// either side of it the swashplate's travel covers: all of it, so no collective runs a link out
/// of travel. Cyclic tilts the plate on top of that. The range is `model::ROTOR_PITCH_DOWN` below
/// flat to `ROTOR_PITCH_UP` turning forwards and its mirror turning backwards
/// (`model::drawn_pitch`), so the travel covers ±`ROTOR_PITCH_UP` about flat.
pub const PITCH_MID: f64 = 0.0;
pub const PITCH_HALF: f64 = crate::physics::model::ROTOR_PITCH_UP;

/// The pitch horn's ball (grip frame: `x` along the span, `y` under the blade plane, toward the
/// leading edge by up to `z`), the head's lowest point over the swashplate, and whether the
/// controls go above the hub. With little room under the hub (a small part) the horn goes above
/// the blade plane and shortens so the plate's travel still covers ±`PITCH_HALF`; with none,
/// a spider above the hub works the links instead (as the upper rotor of a Kamov coaxial).
pub fn horn_for(fit: &Fit, x: f64, y: f64, low: f64) -> (V3, f64, bool) {
    let u = fit.unit();
    let under = fit.height - low;
    let need = |z: f64| 2.0 * z * PITCH_HALF.sin();
    // The horn reaches no farther sideways than about a third of the way to the next arm.
    let reach = (-x * (0.35 * std::f64::consts::TAU / fit.blades.max(2) as f64).tan()).max(0.08 * u);
    let (lo, hi) = Swash::room(fit, fit.height + y, under);
    if hi - lo >= 0.9 * need(0.08 * u) {
        return ([x, y, ((hi - lo) / need(1.0)).clamp(0.08 * u, 0.2 * u).min(reach)], under, false);
    }
    // A spider above the hub: the horn rides above the blade plane to meet its links.
    let y = 0.07 * u;
    let (lo, hi) = Swash::room_above(fit, fit.height + y);
    ([x, y, ((hi - lo) / need(1.0)).clamp(0.08 * u, 0.15 * u).min(reach)], under, true)
}


/// Where the sleeve's fork holds the blade (the cheeks' inner faces).
pub fn grip(fit: &Fit) -> super::blade::Grip {
    let u = fit.unit();
    let (fz, fy) = fork_size(fit);
    super::blade::Grip { x0: 0.80 * u, x1: 1.05 * u, half_w: 0.92 * fz, half_t: fy - 0.02 * u }
}

/// Half width and half height of a grip's fork round the blade root at the cut.
pub fn fork_size(fit: &Fit) -> (f64, f64) {
    let u = fit.unit();
    // The game's blades start their aerofoil as a narrow strap; a paddle blade (the light rotor)
    // starts wide at once and runs on past the fork's sides.
    ((0.6 * fit.chord).clamp(0.09 * u, 0.14 * u), (0.5 * fit.thick + 0.015 * u).clamp(0.04 * u, 0.07 * u))
}

pub fn pose(g: &Geo, fit: &Fit, inp: &Input, out: &mut Vec<Placed>) -> Check {
    let n = fit.blades;
    let hub = Xf::tr([0.0, fit.height, 0.0]) * Xf::rot(Y, inp.azimuth);
    put(out, g.m.mast, Xf::rot(Y, inp.azimuth), None);
    put(out, g.m.hub, hub, None);
    let mut ends = Vec::with_capacity(n);
    let r = fit.radius;
    for i in 0..n {
        let bf = hub * Xf::rot(Y, std::f64::consts::TAU * i as f64 / n as f64);
        let psi = inp.psi(i, n);
        let theta = inp.pitch_at(psi) + fit.grip_pitch();
        // The hinge takes the flap the blade does not bend through, so its tip lands where the
        // rotor model puts it seen from the shaft.
        let beta = inp.flap_at(psi) - inp.bend;
        let a = ((r * beta.sin()) / (r - g.e_flap)).clamp(-1.0, 1.0).asin();
        let flap = bf * Xf::about(Z, -a, [-g.e_flap, 0.0, 0.0]);
        put(out, g.m.flap_link, flap, Some(i));
        let lag = flap * Xf::about(Y, -inp.lag_at(psi), [-g.e_lag, 0.0, 0.0]);
        put(out, g.m.housing, lag, Some(i));
        let sleeve = lag * Xf::rot(X, -theta);
        put(out, g.m.sleeve, sleeve, Some(i));
        out.push(Placed { piece: Piece::Blade(i), xf: sleeve * fit.blade_scale(), turns: true, blade: Some(i), bend: inp.bend });
        // Lag damper: hub lug to the housing's lug.
        let (a0, a1) = (bf.p(g.damp_hub), lag.p(g.damp_sleeve));
        let d = len(sub(a1, a0)).max(1e-9);
        // Six blades and more leave no room between the arms: lag damping in the elastomeric
        // bearings, as on most such heads.
        if n <= 5 {
            put(out, g.m.damp_body, super::shape::B::along(a0, a1), Some(i));
            put(out, g.m.damp_rod, Xf::rod(lerp(a0, a1, (g.damp_body / d).min(1.0)), a1), Some(i));
        }
        let horn = sleeve.p(g.horn);
        ends.push(End { at: horn, azimuth: g.swash.ball_az(inp.azimuth, i), weight: 1.0 });
    }
    let plate = g.swash.solve(&ends);
    let (link_error, scissors) = g.swash.place(plate, inp, &ends, out);
    Check { link_error, scissors }
}
