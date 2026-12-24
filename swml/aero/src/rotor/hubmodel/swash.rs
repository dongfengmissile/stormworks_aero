//! The swashplate under every head: a stationary ring on three servos, a rotating ring driven by
//! the mast through scissors, pitch links up to the blades. Its plane is fitted to where the links
//! must end (the pitch horns, which the rotor model's blade angles put there), so the links keep
//! their length; it rises with collective and tilts with cyclic as on a real rotor.

use super::asset::{piece, Piece};
use super::m::*;
use super::shape::*;
use super::{dir, elbow, new_mesh, put, put_still, Fit, Placed};

#[derive(Clone, Debug)]
pub struct Swash {
    /// Plate centre height at the reference pitch, and how far it may travel.
    pub y_ref: f64,
    pub y_lo: f64,
    pub y_hi: f64,
    /// Radius of the pitch-link balls on the rotating ring; their height above the plate.
    pub r_link: f64,
    /// The first ball's azimuth from blade 0's; how many balls.
    phase: f64,
    blades: usize,
    pub lug: f64,
    pub link_len: f64,
    /// A spider above the hub (a part with no room under it): the links hang from it.
    pub above: bool,
    /// Servo bottoms (fixed) and their ring radius; their body length.
    servo_az: Vec<f64>,
    r_servo: f64,
    servo_y: f64,
    floor: f64,
    body_len: f64,
    /// Scissors: the rotating pair from a mast collar, the stationary pair from the floor; link
    /// lengths (each pair's two are equal) and the ring radius they reach.
    collar_y: Option<f64>,
    collar_r: f64,
    rot_sc: f64,
    stat_sc: f64,
    /// Radius of the stationary scissors (floor lug under the ring's lug).
    r_sl: f64,
    /// The part (for the mast's lean).
    lean_about: Fit,
    r_sc: f64,
    u: f64,
    ring_t: f64,
    /// How far the servo lugs hang under the stationary ring.
    hang: f64,
    meshes: Meshes,
}

#[derive(Clone, Debug)]
struct Meshes {
    spider: usize,
    stat: usize,
    rot: usize,
    sleeve: usize,
    body: usize,
    rod: usize,
    link: usize,
    scissor: usize,
    collar: usize,
}

/// A plate pose: centre and normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    pub c: V3,
    pub n: V3,
}

impl Plate {
    /// The plate's frame (stationary: x as near the part's x as the tilt allows).
    pub fn frame(&self) -> Xf {
        let x = unit_or(sub(X, mul(self.n, dot(self.n, X))), X);
        Xf::basis(x, self.n, cross(x, self.n), self.c)
    }
}

/// Where a pitch link must end and the azimuth its ball sits at on the rotating ring.
#[derive(Clone, Copy, Debug)]
pub struct End {
    pub at: V3,
    pub azimuth: f64,
    pub weight: f64,
}

impl Swash {
    /// Where the plate's centre may go: above the base's floor (servos), below the head
    /// (`under`: its lowest point over the plate) and far enough under the link ends (`top`).
    pub fn room(fit: &Fit, top: f64, under: f64) -> (f64, f64) {
        let u = fit.unit();
        let (ring_t, lug, hang) = dims(fit);
        // A cramped part's servos sit down in its gearbox. Below the ring hang the servo lugs;
        // the plate's tilt lowers its edge further.
        let servo = if fit.cramped() { 0.005 } else { 0.03 } * u;
        // The mast's lean drops the plate toward the base by its sine times the reach of what is
        // under it: the plate itself (about 0.45 u) or a narrower gearbox inside the mounts.
        let reach = fit.mounts.map_or(0.45 * u, |m| (m.r - 0.01).min(0.45 * u));
        let low = fit.floor + servo + ring_t + hang + reach * fit.mast.abs().sin();
        // Tilt allowance: about 20° at the servos (a teetering head's plate follows its bar).
        let hi = (top - 0.035 * u - lug - ring_t).min(under - 0.02 * u - 2.0 * ring_t);
        // Short of room the tilt allowance shrinks; with none at all the plate sits midway.
        let lo = (low + 0.075 * u).min(hi).max(low);
        if hi < lo {
            let mid = 0.5 * (lo + hi);
            return (mid, mid);
        }
        (lo, hi)
    }

    /// Where a spider above the hub may go: over the link ends (`top`), under the part's top.
    pub fn room_above(fit: &Fit, top: f64) -> (f64, f64) {
        let u = fit.unit();
        let (ring_t, lug, _) = dims(fit);
        let lo = top + 0.035 * u + lug;
        (lo, (fit.ceiling - ring_t - 0.01 * u).max(lo))
    }

    /// `mast_r`: mast radius; `top`: height of the link ends at the reference pitch; `drop`: how
    /// far below them the plate would sit given room; `under`: the head's lowest point over the
    /// plate; `r_link`, `phase`: the links' radius and azimuth from their blade's; `travel`: how
    /// far the ends move over the pitch range; `link`: the head's pitch link (a unit rod along y).
    /// `above`: a spider over the hub instead (`room_above`).
    #[allow(clippy::too_many_arguments)]
    pub fn build(fit: &Fit, meshes: &mut Vec<(&'static str, Mesh)>, mast_r: f64, top: f64, drop: f64, under: f64, r_link: f64, phase: f64, travel: f64, link: &Piece, above: bool) -> Swash {
        let u = fit.unit();
        let blades = fit.blades;
        let (ring_t, lug, hang) = dims(fit);
        // Rings and lugs: thinner in a cramped part (`dims`), radii by the unit.
        let k = ring_t / ring_depth();
        let (us, ks) = (Xf::scale([u, u, u]), Xf::scale([u, k, u]));
        let floor = fit.floor;
        let (y_lo, y_hi) = if above { Swash::room_above(fit, top) } else { Swash::room(fit, top, under) };
        // `drop` from the link ends, kept clear of the ends of its travel (centred if cramped).
        let want = if above { y_lo + 0.5 * travel } else { top - drop };
        let y_ref = if y_hi - y_lo < travel { 0.5 * (y_lo + y_hi) } else { want.clamp(y_lo + 0.5 * travel, y_hi - 0.5 * travel) };
        // On a base with a wall round the plate (no mounts: the large and huge parts' rings) the
        // plate is no wider than 0.4 u at its balls and links to ends farther out lean in; a
        // plate over a gearbox overhangs it freely.
        // The balls keep the ends' sideways offset (a link leaning in past a hub arm stays as wide
        // of it as its horn).
        let end = mul(dir(phase), r_link);
        let r_link = if fit.mounts.is_some() { r_link } else { r_link.min(0.4 * u) };
        let ball_x = end[0].signum() * (r_link * r_link - end[2] * end[2]).max(0.0).sqrt();
        let phase = end[2].atan2(-ball_x);
        let lean_in = (end[0] - ball_x).abs();
        let link_len = if above { y_ref - lug - top } else { top - (y_ref + lug + ring_t) }.max(0.03 * u).hypot(lean_in);
        let spider = new_mesh(meshes, "swash_spider", |b| {
            if !above {
                return;
            }
            b.put(sp("spider_hub"), ks);
            let arm = sp("spider_arm");
            let arm_mesh = arm.slice().map(|s| arm.sliced([-r_link / u, s.at[1]])).unwrap_or_else(|| arm.mesh.clone());
            for kk in 0..blades {
                let a = phase + std::f64::consts::TAU * kk as f64 / blades as f64;
                b.with(Xf::rot(Y, a), |b| {
                    b.put_mesh(&arm_mesh, ks);
                    b.put(sp("spider_lug"), Xf::tr([-r_link, 0.0, 0.0]) * ks);
                    b.put(sp("ball16"), Xf::tr([-r_link, -lug, 0.0]) * us);
                });
            }
        });
        let r_out = r_link + 0.05 * u;
        let r_in = mast_r + 0.04 * u;
        // The stationary scissors' lug under the ring: at its rim, or over the gearbox where the
        // base has mounts (its top is the floor only that far out).
        let r_sl = fit.mounts.map_or(r_out - 0.015 * u, |m| (r_out - 0.015 * u).min(m.r - 0.035));
        // Actuators on the base's mounts (arms out to them), else under the ring.
        let (servo_az, r_servo, servo_y) = match fit.mounts {
            Some(m) => ((0..m.n).map(|k| m.phase + std::f64::consts::TAU * k as f64 / m.n as f64).collect(), m.r, m.y),
            None => (SERVO_AZ.to_vec(), r_out - 0.02 * u, floor),
        };
        let stat = new_mesh(meshes, "swash_stationary", |b| {
            b.put_mesh(&sp("stat_ring").sliced([r_in / u, r_out / u]), ks);
            b.put_mesh(&sp("stat_bearing").sliced([r_in / u - 0.01, r_in / u + 0.03]), ks);
            let arm = sp("servo_arm");
            for &a in &servo_az {
                if r_servo > r_out - 0.01 * u {
                    b.put_mesh(&arm.sliced([-r_servo / u, -(r_out / u - 0.03)]), Xf::rot(Y, a) * ks);
                }
                b.put(sp("servo_lug"), Xf::tr(mul(dir(a), r_servo)) * ks);
            }
            b.put(sp("scissor_lug"), Xf::tr(mul(dir(SCISSOR_AZ), r_sl)) * ks);
        });
        // The rotating scissors' collar between the plate and the head; with no room for it the
        // links drive the rotating ring (`collar_y` None).
        let collar_y = Some((y_ref + travel + 0.1 * u).min(top - 0.04 * u).min(under - 0.03 * u)).filter(|&c| above || c > y_hi + ring_t + 0.06 * u);
        let rot = new_mesh(meshes, "swash_rotating", |b| {
            b.put_mesh(&sp("rot_ring").sliced([r_in / u + 0.005, r_out / u - 0.03]), ks);
            for kk in 0..blades {
                let a = phase + std::f64::consts::TAU * kk as f64 / blades as f64;
                let p = mul(dir(a), r_link);
                b.with(Xf::tr(add_y(p, ring_t)) * Xf::rot(Y, a), |b| {
                    b.put(sp("rot_lug"), ks);
                    b.put(sp("ball18"), Xf::tr([0.0, lug, 0.0]) * us);
                });
            }
            // The rotating scissors' lug, only with the scissors (else nothing attaches to it).
            if collar_y.is_some() {
                let p = mul(dir(DRIVE_AZ_OFF), r_out - 0.035 * u);
                b.put(sp("drive_lug"), Xf::tr(add_y(p, ring_t + 0.012 * u)) * us);
            }
        });
        let sleeve = new_mesh(meshes, "swash_sleeve", |b| b.put_mesh(&sp("swash_sleeve").sliced([mast_r / u + 0.012, mast_r / u + 0.02]), ks));
        let body = sp("servo_body");
        let body_len = body.mesh.bounds().1[1] * u;
        let body = new_mesh(meshes, "servo_body", |b| b.put(body, us));
        let rod = new_mesh(meshes, "servo_rod", |b| b.put(sp("rod"), Xf::scale([u, 1.0, u])));
        let link = new_mesh(meshes, "pitch_link", |b| b.put(link, Xf::scale([u, 1.0, u])));
        let scissor = new_mesh(meshes, "scissor_link", |b| b.put(sp("scissor_link"), Xf::scale([u, 1.0, u])));
        let collar = new_mesh(meshes, "scissor_collar", |b| {
            b.put_mesh(&sp("collar").sliced([mast_r / u + 0.004, mast_r / u + 0.022]), us);
            b.put(sp("collar_lug"), Xf::tr(mul(dir(DRIVE_AZ_OFF), mast_r + 0.03 * u)) * us);
        });
        let r_sc = r_out - 0.035 * u;
        // Each pair reaches its farthest at the end of the plate's travel away from it.
        let collar_r = mast_r + 0.03 * u;
        let rot_sc = 0.56 * (r_sc - collar_r).hypot(collar_y.unwrap_or(0.0) - (y_lo + ring_t));
        // The stationary scissors, straight under their lug: long enough for the plate's highest
        // use (its travel plus tilt), not the whole room.
        let reach = (y_ref + 0.5 * travel + 0.08 * u).min(y_hi + 0.02 * u) - 2.0 * ring_t;
        let stat_sc = 0.56 * (reach - floor).max(0.05 * u);
        Swash {
            y_ref,
            y_lo,
            y_hi,
            r_link,
            phase,
            blades,
            lug: if above { lug } else { lug + ring_t },
            link_len,
            above,
            servo_az,
            r_servo,
            servo_y,
            r_sl,
            lean_about: *fit,
            floor,
            body_len,
            collar_y,
            collar_r,
            rot_sc,
            stat_sc,
            r_sc,
            u,
            ring_t,
            hang,
            meshes: Meshes { spider, stat, rot, sleeve, body, rod, link, scissor, collar },
        }
    }

    /// Azimuth of blade `i`'s ball on the rotating ring (rotor turned to `azimuth`): its pitch
    /// link's lower end, whichever way its upper end has moved.
    pub fn ball_az(&self, azimuth: f64, i: usize) -> f64 {
        azimuth + self.phase + std::f64::consts::TAU * i as f64 / self.blades as f64
    }

    /// Fit the plate to the link ends: its height and tilt (least squares; a light pull toward
    /// level keeps a two-bladed rotor's free direction steady).
    pub fn solve(&self, ends: &[End]) -> Plate {
        let mut a = [[0.0; 3]; 3];
        let mut rhs = [0.0; 3];
        for e in ends {
            let q = mul(dir(e.azimuth), self.r_link);
            let dx = e.at[0] - q[0];
            let dz = e.at[2] - q[2];
            let vert = (self.link_len * self.link_len - dx * dx - dz * dz).max(0.0).sqrt();
            let y = e.at[1] + self.side() * (vert + self.lug);
            let row = [1.0, q[0], q[2]];
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += e.weight * row[i] * row[j];
                }
                rhs[i] += e.weight * row[i] * y;
            }
        }
        let ridge = 1e-4 * self.r_link * self.r_link;
        a[1][1] += ridge;
        a[2][2] += ridge;
        let s = solve3(a, rhs).unwrap_or([self.y_ref, 0.0, 0.0]);
        let yc = s[0].clamp(self.y_lo, self.y_hi);
        Plate { c: [0.0, yc, 0.0], n: unit_or([-s[1], 1.0, -s[2]], Y) }
    }

    /// Place the plate, servos, scissors and the pitch links to `ends` (rotor turned to
    /// `azimuth`); returns the largest link length error.
    pub fn place(&self, plate: Plate, inp: &super::Input, ends: &[End], out: &mut Vec<Placed>) -> (f64, f64) {
        let azimuth = inp.azimuth;
        // Feet on the part's base: where they must be in the shaft's frame for the head's lean
        // (`hubmodel::pose`) to land them there.
        let unlean = self.lean_about.lean(-self.lean_about.mast);
        let mm = &self.meshes;
        let f = plate.frame();
        if self.above {
            // The spider rides a rod up the hollow mast; the mast turns it.
            put(out, mm.spider, f * Xf::rot(Y, azimuth), None);
            put(out, mm.rod, Xf::rod([0.0, plate.c[1] - 0.2 * self.u, 0.0], plate.c), None);
            return (self.links(f, ends, out), 0.0);
        }
        put_still(out, mm.stat, f);
        // The sleeve slides on the mast without tilting (the plate tilts on its ball).
        put_still(out, mm.sleeve, Xf::tr(plate.c));
        let fr = f * Xf::rot(Y, azimuth);
        put(out, mm.rot, fr, None);
        let (u, t) = (self.u, self.ring_t);
        // Servos: fixed bottoms, tops on the stationary ring's lugs.
        for &az in &self.servo_az {
            let bottom = unlean.p(add_y(mul(dir(az), self.r_servo), self.servo_y));
            let top = f.p(add_y(mul(dir(az), self.r_servo), -t - self.hang));
            let d = len(sub(top, bottom)).max(1e-6);
            let body = self.body_len.min(0.5 * d);
            put_still(out, mm.body, super::shape::B::along(bottom, top) * Xf::scale([1.0, body / self.body_len, 1.0]));
            put_still(out, mm.rod, Xf::rod(lerp(bottom, top, body / d), top));
        }
        // Stationary scissors: floor lug to the plate's lug, knee outward.
        let at = mul(dir(SCISSOR_AZ), self.r_sl);
        let base = unlean.p(add_y(at, self.floor));
        let lug = f.p(add_y(at, -2.0 * t));
        let knee = elbow(base, lug, self.stat_sc, self.stat_sc, dir(SCISSOR_AZ));
        // Scissors pulled past their reach would come apart at the knee.
        let mut gap = (len(sub(lug, base)) - 2.0 * self.stat_sc).max(0.0);
        put_still(out, mm.scissor, Xf::rod(base, knee));
        put_still(out, mm.scissor, Xf::rod(knee, lug));
        // Rotating scissors: mast collar to the rotating ring's drive lug, knee outward.
        let Some(collar_y) = self.collar_y else { return (self.links(f, ends, out), gap) };
        let collar = Xf::tr([0.0, collar_y, 0.0]) * Xf::rot(Y, azimuth);
        put(out, mm.collar, collar, None);
        let ca = collar.p(mul(dir(DRIVE_AZ_OFF), self.collar_r));
        let cb = fr.p(add_y(mul(dir(DRIVE_AZ_OFF), self.r_sc), t + 0.012 * u));
        let knee = elbow(ca, cb, self.rot_sc, self.rot_sc, add_y(Xf::rot(Y, azimuth).d(dir(DRIVE_AZ_OFF)), 0.3));
        gap = gap.max(len(sub(cb, ca)) - 2.0 * self.rot_sc);
        put(out, mm.scissor, Xf::rod(ca, knee), None);
        put(out, mm.scissor, Xf::rod(knee, cb), None);
        (self.links(f, ends, out), gap)
    }

    /// +1: the links rise to their ends from under the plate; −1: they hang from a spider.
    fn side(&self) -> f64 {
        if self.above {
            1.0
        } else {
            -1.0
        }
    }

    fn links(&self, f: Xf, ends: &[End], out: &mut Vec<Placed>) -> f64 {
        let mm = &self.meshes;
        let mut worst: f64 = 0.0;
        for e in ends.iter().filter(|e| e.weight >= 1.0) {
            let s = f.p(add_y(mul(dir(e.azimuth), self.r_link), -self.side() * self.lug));
            worst = worst.max((len(sub(e.at, s)) - self.link_len).abs());
            put(out, mm.link, Xf::rod(s, e.at), None);
        }
        worst
    }
}

fn sp(name: &str) -> &'static Piece {
    piece(&format!("swash/{name}"))
}

/// The stationary ring's thickness in the file (u).
fn ring_depth() -> f64 {
    (-sp("stat_ring").mesh.bounds().0[1]).max(1e-6)
}

/// Ring thickness, lug height and the servo lugs' hang, from the files' pieces: thinner in a
/// cramped part.
fn dims(fit: &Fit) -> (f64, f64, f64) {
    let k = fit.unit() * if fit.cramped() { 0.7 } else { 1.0 };
    let ring_t = ring_depth();
    let lug = sp("rot_lug").mesh.bounds().1[1];
    let hang = -sp("servo_lug").mesh.bounds().0[1] - ring_t;
    (ring_t * k, lug * k, hang * k)
}

/// Servo azimuths (front, left, right of the part) and the stationary scissors'.
const SERVO_AZ: [f64; 3] = [0.0, 2.0 * std::f64::consts::FRAC_PI_3, 4.0 * std::f64::consts::FRAC_PI_3];
const SCISSOR_AZ: f64 = std::f64::consts::FRAC_PI_3;
/// Rotating scissors' lug, ahead of blade 0's link.
const DRIVE_AZ_OFF: f64 = 0.6;

pub fn add_y(p: V3, dy: f64) -> V3 {
    [p[0], p[1] + dy, p[2]]
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det(a);
    if d.abs() < 1e-18 {
        return None;
    }
    let mut x = [0.0; 3];
    for (k, xk) in x.iter_mut().enumerate() {
        let mut m = a;
        for i in 0..3 {
            m[i][k] = b[i];
        }
        *xk = det(m) / d;
    }
    Some(x)
}
