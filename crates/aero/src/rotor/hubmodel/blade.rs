//! Rotor blades to go with the heads (docs/HUB_MODELS.md, "Blades"): constant chord, a faceted
//! aerofoil 12% thick (cambered as the Bo 105's 23012), the flight model's twist, a root shaped
//! as each head's reference holds it in straight facets, and the propeller blades' flat-shaded
//! low-poly look and palette. Built in the game blade's mesh frame (scale 1: the span along −x, the
//! leading edge toward +z, y up, the pitch axis on x at the quarter chord), so it takes the game
//! blade's place wherever that is drawn and bent (`bladebend`); the head's `Fit::blade_scale`
//! draws it at the part's size and width.

use super::m::*;
use super::shape::Rgba;
use super::{Fit, Kit, Look};
use crate::marks::{BladeShape, TailStyle};
use crate::rotor::bladebend::{self, Mesh, Sub, Vert};

/// Where a head holds its blade, part metres along the span: the root starts at `x0` inside the
/// grip's fork (the UH-1's jaws), which ends at `x1`; in it the root is at most `half_w` wide
/// either side of the pitch axis and `half_t` thick either side of the blade plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grip {
    pub x0: f64,
    pub x1: f64,
    pub half_w: f64,
    pub half_t: f64,
}

/// The blade, its chord and submesh record from the part's game blade.
pub fn build(kit: &Kit, game: &Mesh) -> Option<Mesh> {
    let span = bladebend::span_of(game)?;
    let (chord, _) = super::section(game, 0.75 * (span.root + span.len))?;
    make(kit, chord, game.subs.first()?)
}

/// The propeller blades' palette (Thales' propellers): dark faces, light edges and tip, orange
/// tip bands.
const BODY: Rgba = [85, 85, 85, 0xFF];
const EDGE: Rgba = [200, 200, 200, 0xFF];
const TIP: Rgba = [255, 125, 0, 0xFF];
/// The orange bands, fractions of the tip radius.
const BANDS: [(f64, f64); 2] = [(0.862, 0.897), (0.931, 1.0)];

/// Section corners per surface, leading edge to trailing edge: chord station, half thickness
/// over the section's (aerofoil, root strap). Blunt leading and trailing edges and a crest at the
/// quarter chord, flat faces between, as the propellers' low-poly aerofoil.
const SEC: [(f64, f64, f64); 3] = [(0.0, 0.5, 0.75), (0.25, 1.0, 1.0), (1.0, 0.3, 0.75)];
/// Thickness over chord: chunkier than a real blade's 12%, as the game's parts.
const TC: f64 = 0.16;

/// NACA 230 mean line (design lift 0.3), over the chord.
fn mean_230(x: f64) -> f64 {
    let (m, k1) = (0.2025, 15.957);
    if x < m {
        k1 / 6.0 * (x.powi(3) - 3.0 * m * x * x + m * m * (3.0 - m) * x)
    } else {
        k1 * m.powi(3) / 6.0 * (1.0 - x)
    }
}

/// A propeller planform at `u` (0 at the shank's start, 1 at the tip): chord (relative), the
/// quarter chord's offset toward the leading edge (chords), and how much of the span the tip's
/// rounding takes.
fn planform(shape: BladeShape, u: f64) -> (f64, f64, f64) {
    use std::f64::consts::PI;
    match shape {
        BladeShape::Tapered => (1.3 - 0.6 * u, 0.0, 0.12),
        BladeShape::Straight => (1.0, 0.0, 0.08),
        // Bf 109 style: nearly full width out of the spinner, widest near mid-span, then a long
        // curved taper to a round tip.
        BladeShape::Paddle => (1.0 + 0.18 * (PI * ramp(0.0, 0.9, u)).sin(), 0.0, 0.4),
        // Widest mid-span, the tip swept back hard along a curve.
        BladeShape::Scimitar => (0.85 + 0.45 * (PI * u).sin(), 0.12 * (PI * u).sin() - 1.1 * ramp(0.45, 1.0, u).powi(2), 0.2),
    }
}

fn ramp(a: f64, b: f64, x: f64) -> f64 {
    ((x - a) / (b - a).max(1e-9)).clamp(0.0, 1.0)
}

/// One cross-section's shape: leading and trailing edge (z), half thickness, how far it is an
/// aerofoil (0: the rounded strap the grip holds, 1: the aerofoil).
#[derive(Clone, Copy, Debug)]
struct Sec {
    le: f64,
    te: f64,
    h: f64,
    foil: f64,
}

/// The planform as each reference has it, part metres. `c` the chord.
struct Plan {
    look: Look,
    g: Grip,
    c: f64,
    radius: f64,
    /// Full chord from here.
    full: f64,
}

impl Plan {
    fn new(look: Look, g: Grip, c: f64, radius: f64, blades: usize) -> Plan {
        // The roots of neighbouring blades must not meet: full chord no nearer the shaft than
        // where the blades are 1.2 chords apart.
        let room = 1.2 * blades as f64 * c / std::f64::consts::TAU;
        let full = match look {
            // UH-1: the trailing edge runs straight to a square shoulder at the grip's jaws.
            Look::Teetering | Look::Tail(TailStyle::Teetering | TailStyle::Scissor) => (g.x1 + 0.1 * c).max(room),
            // Puma / S-61: full chord as soon as the root leaves the fork.
            Look::Hinged | Look::KamovLower | Look::KamovUpper | Look::Tail(TailStyle::Articulated) => (g.x1 + 0.25 * c).max(room),
            // Bo 105: the root strap widens into the aerofoil over almost two chords.
            Look::Hingeless | Look::Tail(TailStyle::Crossbeam) => (g.x1 + 1.8 * c).max(room),
            // Propeller: the round shank flares into the blade over half a chord; the paddle's
            // wide root comes out of the spinner at once.
            Look::Propeller(st) => g.x1 + if st.blade == BladeShape::Paddle { 0.15 } else { 0.5 } * c,
        };
        Plan { look, g, c, radius, full }
    }

    fn at(&self, r: f64) -> Sec {
        let (g, c) = (self.g, self.c);
        let (za, zt) = (0.25 * c, -0.75 * c);
        let h_foil = 0.5 * TC * c;
        let mut s = match self.look {
            Look::Propeller(st) => return self.prop_at(st.blade, r),
            Look::Teetering | Look::Tail(TailStyle::Teetering | TailStyle::Scissor) => Sec {
                le: za - 0.1 * c * (1.0 - ramp(g.x0, g.x0 + 0.25 * c, r)),
                te: -g.half_w + (zt + g.half_w) * ramp(g.x1, self.full, r),
                h: g.half_t + (h_foil - g.half_t) * ramp(g.x1, g.x1 + 0.3 * c, r),
                foil: 1.0,
            },
            Look::Hinged | Look::KamovLower | Look::KamovUpper | Look::Tail(TailStyle::Articulated) => {
                let out = ramp(g.x1, g.x1 + 0.25 * c, r);
                Sec {
                    le: g.half_w + (za - g.half_w) * out,
                    te: -g.half_w + (zt + g.half_w) * ramp(g.x1, self.full, r),
                    h: g.half_t + (h_foil - g.half_t) * out,
                    foil: out,
                }
            }
            Look::Hingeless | Look::Tail(TailStyle::Crossbeam) => Sec {
                le: g.half_w + (za - g.half_w) * ramp(g.x1, g.x1 + 0.6 * c, r),
                te: -g.half_w + (zt + g.half_w) * ramp(g.x1, self.full, r),
                h: g.half_t + (h_foil - g.half_t) * ramp(g.x1, g.x1 + 1.2 * c, r),
                foil: ramp(g.x1, g.x1 + 0.6 * c, r),
            },
        };
        // Tip cap: the leading edge's corner rounded off.
        let q = ramp(self.radius - 0.15 * c, self.radius, r);
        s.le -= 0.12 * c * (1.0 - (1.0 - q * q).sqrt());
        s
    }

    /// Where the root's straight facets meet (the ends of the ramps in `at`).
    fn breaks(&self) -> Vec<f64> {
        let (g, c) = (self.g, self.c);
        match self.look {
            Look::Teetering | Look::Tail(TailStyle::Teetering | TailStyle::Scissor) => vec![g.x0 + 0.25 * c, g.x1, g.x1 + 0.3 * c, self.full],
            Look::Hinged | Look::KamovLower | Look::KamovUpper | Look::Tail(TailStyle::Articulated) => vec![g.x1, g.x1 + 0.25 * c, self.full],
            Look::Hingeless | Look::Tail(TailStyle::Crossbeam) => vec![g.x1, g.x1 + 0.6 * c, g.x1 + 1.2 * c, self.full],
            Look::Propeller(st) => {
                // The tip's rounding in a few facets.
                let tip = self.radius - planform(st.blade, 1.0).2 * (self.radius - g.x0);
                let mut v = vec![g.x1, self.full];
                v.extend([0.0, 0.45, 0.75, 0.92].map(|q| tip + q * (self.radius - tip)));
                v
            }
        }
    }

    /// A propeller blade's section: a round shank from the hub flaring into the planform's
    /// aerofoil, the chord at 0.75 R the game blade's, thinner toward the tip.
    fn prop_at(&self, shape: BladeShape, r: f64) -> Sec {
        let (g, c, rt) = (self.g, self.c, self.radius);
        let u = ramp(g.x0, rt, r);
        // The planform's chord with the tip's rounding, scaled to the game blade's at 0.75 R.
        let width = |u: f64| {
            let (f, _, tip) = planform(shape, u);
            let q = ramp(1.0 - tip, 1.0, u);
            f * (0.3 + 0.7 * (1.0 - q * q).sqrt())
        };
        let sweep = planform(shape, u).1;
        let out = ramp(g.x1, self.full, r);
        let foil_chord = c * width(u) / width(ramp(g.x0, rt, 0.75 * rt));
        let chord = 2.0 * g.half_w + (foil_chord - 2.0 * g.half_w) * out;
        // The pitch axis through the shank's middle, then the aerofoil's quarter chord; the
        // paddle's outline is symmetric about it (Bf 109).
        let axis = if shape == BladeShape::Paddle { 0.5 } else { 0.5 - 0.25 * out };
        let le = sweep * c * out + axis * chord;
        let h_foil = 0.5 * (0.26 - 0.12 * u) * foil_chord;
        Sec { le, te: le - chord, h: g.half_t + (h_foil - g.half_t) * out, foil: out }
    }

    /// Section points (z, y) round the closed contour: upper surface trailing edge to leading
    /// edge, then the lower surface back (`2 SEC.len()` points).
    fn contour(&self, r: f64) -> Vec<[f64; 2]> {
        let s = self.at(r);
        let chord = s.le - s.te;
        let n = SEC.len();
        (0..2 * n)
            .map(|j| {
                let ((xi, foil, strap), up) = if j < n { (SEC[n - 1 - j], 1.0) } else { (SEC[j - n], -1.0) };
                let t = s.h * (strap + (foil - strap) * s.foil);
                let camber = if matches!(self.look, Look::Hingeless | Look::Propeller(_)) { s.foil * chord * mean_230(xi) } else { 0.0 };
                [s.le - xi * chord, camber + up * t]
            })
            .collect()
    }
}

/// The blade, `chord` the game blade's at scale 1.
pub fn make(kit: &Kit, chord: f64, sub0: &Sub) -> Option<Mesh> {
    let fit: &Fit = &kit.fit;
    let c = chord * fit.scale * fit.width;
    let r_tip = fit.radius;
    let plan = Plan::new(kit.look, kit.grip, c, r_tip, fit.blades);
    let g = kit.grip;
    // Twist as the flight model's, the root inside the grip untwisted (the grip turns by
    // `Fit::grip_pitch` more than the 0.75 R angle).
    // Propellers: the flight model's helical twist, the shank turned as the blade's root.
    let twist = |r: f64| match kit.look {
        Look::Propeller(_) => crate::physics::prop::prop_twist(r.max(plan.full), r_tip),
        // Tail rotors: untwisted, the grip turns by the collective alone (`tail`).
        Look::Tail(_) => 0.0,
        _ => crate::physics::prop::rotor_twist(r.max(fit.cut), r_tip, fit.root) - fit.grip_pitch(),
    };
    let bands = BANDS.map(|(a, b)| (a * r_tip, b * r_tip));

    // Stations: the root's corners, R/16 along the span (enough for the bend levels), the tip's
    // chamfer and every colour edge.
    let mut st = vec![g.x0, 0.75 * r_tip, r_tip - 0.15 * c];
    st.extend(plan.breaks());
    let k = ((r_tip - plan.full) / (r_tip / 16.0)).ceil().max(1.0) as usize;
    st.extend((1..=k).map(|i| plan.full + (r_tip - plan.full) * i as f64 / k as f64));
    for b in &bands {
        st.extend([b.0, b.1]);
    }
    st.retain(|&r| r >= g.x0 && r <= r_tip);
    st.sort_by(f64::total_cmp);
    st.dedup_by(|a, b| (*a - *b).abs() < 1e-4 * r_tip);

    let rot = |p: [f64; 2], a: f64| {
        let (sn, cs) = a.sin_cos();
        // (z, y) turned nose up by a about the pitch axis.
        [p[0] * cs - p[1] * sn, p[1] * cs + p[0] * sn]
    };
    // Part metres to the mesh frame (`Fit::blade_scale` undone): points and normals.
    let (sx, sw) = (fit.scale, fit.scale * fit.width);
    let to_mesh = |r: f64, zy: [f64; 2]| [(-r / sx) as f32, (zy[1] / sw) as f32, (zy[0] / sw) as f32];
    let nrm_mesh = |n: V3| {
        let m = unit_or([n[0] * sx, n[1] * sw, n[2] * sw], X);
        m.map(|x| x as f32)
    };

    let rings: Vec<Vec<[f64; 2]>> = st.iter().map(|&r| plan.contour(r).into_iter().map(|p| rot(p, twist(r))).collect()).collect();
    let n = rings[0].len();
    let at3 = |k: usize, j: usize| -> V3 { [-st[k], rings[k][j][1], rings[k][j][0]] };

    let mut verts: Vec<Vert> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    for k in 0..st.len() - 1 {
        let r = 0.5 * (st[k] + st[k + 1]);
        let band = bands.iter().any(|b| r > b.0 && r < b.1);
        for j in 0..n {
            let j1 = (j + 1) % n;
            // Faces n/2 − 1 and n − 1 are the blunt leading and trailing edges.
            let col = if j == n / 2 - 1 || j == n - 1 {
                EDGE
            } else if band {
                TIP
            } else {
                BODY
            };
            // Flat shaded: the face's own corners, its normal across its diagonals.
            let q = [(k, j), (k, j1), (k + 1, j1), (k + 1, j)];
            let nm = nrm_mesh(unit_or(cross(sub(at3(k + 1, j1), at3(k, j)), sub(at3(k, j1), at3(k + 1, j))), Y));
            let base = verts.len() as u32;
            for (kk, jj) in q {
                verts.push(Vert { pos: to_mesh(st[kk], rings[kk][jj]), rgba: col, normal: nm });
            }
            indices.extend([base, base + 2, base + 1, base, base + 3, base + 2]);
        }
    }
    // End caps: the root's toward the shaft, the tip's outward.
    for (k, out) in [(0, 1.0), (st.len() - 1, -1.0)] {
        let col = if k > 0 { EDGE } else { BODY };
        let ring = &rings[k];
        let centre = ring.iter().fold([0.0, 0.0], |s, p| [s[0] + p[0] / n as f64, s[1] + p[1] / n as f64]);
        let nm = nrm_mesh([out, 0.0, 0.0]);
        let base = verts.len() as u32;
        verts.push(Vert { pos: to_mesh(st[k], centre), rgba: col, normal: nm });
        for p in ring {
            verts.push(Vert { pos: to_mesh(st[k], *p), rgba: col, normal: nm });
        }
        for j in 0..n as u32 {
            let (a, b) = (base + 1 + j, base + 1 + (j + 1) % n as u32);
            indices.extend(if out > 0.0 { [base, a, b] } else { [base, b, a] });
        }
    }
    if verts.len() > 65535 {
        return None;
    }
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for v in &verts {
        for i in 0..3 {
            lo[i] = lo[i].min(v.pos[i]);
            hi[i] = hi[i].max(v.pos[i]);
        }
    }
    let count = indices.len() as u32;
    Some(Mesh { verts, indices, subs: vec![Sub { first: 0, count, flags: sub0.flags, aabb: [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]], tail: sub0.tail.clone() }] })
}
