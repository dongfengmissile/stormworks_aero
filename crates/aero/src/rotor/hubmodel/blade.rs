//! Rotor blades to go with the heads (docs/HUB_MODELS.md, "Blades"): constant chord, a NACA
//! section (symmetric 0012, or the Bo 105's cambered 23012), the flight model's twist, a root
//! shaped as each head's reference holds it, a leading-edge abrasion strip, a trim tab and the
//! part's own paint bands. Built in the game blade's mesh frame (scale 1: the span along −x, the
//! leading edge toward +z, y up, the pitch axis on x at the quarter chord), so it takes the game
//! blade's place wherever that is drawn and bent (`bladebend`); the head's `Fit::blade_scale`
//! draws it at the part's size and width.

use super::m::*;
use super::shape::{Rgba, DARK, STEEL};
use super::{Fit, Kit, Look};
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

/// A game blade's paint: its body colour and the bands across its outer half (fractions of its
/// tip radius, colour).
#[derive(Clone, Debug, PartialEq)]
pub struct Paint {
    pub body: Rgba,
    pub bands: Vec<(f64, f64, Rgba)>,
}

/// The paint of a game blade mesh (scale 1).
pub fn paint_of(m: &Mesh) -> Option<Paint> {
    let span = bladebend::span_of(m)?;
    let tip = span.root + span.len;
    let mut body: Vec<(Rgba, f64)> = Vec::new();
    let mut runs: Vec<(f64, f64, Rgba)> = Vec::new();
    for t in m.indices.chunks_exact(3) {
        let v: [&Vert; 3] = std::array::from_fn(|k| &m.verts[t[k] as usize]);
        let p: [V3; 3] = std::array::from_fn(|k| v[k].pos.map(|c| c as f64));
        let r = p.map(|q| span.sign * q[0]);
        let (lo, hi) = (r.iter().copied().fold(f64::MAX, f64::min), r.iter().copied().fold(f64::MIN, f64::max));
        let col = v[0].rgba;
        // The body: the colour covering most of the blade at mid span.
        if lo <= 0.55 * tip && hi >= 0.55 * tip {
            let a = len(cross(sub(p[1], p[0]), sub(p[2], p[0])));
            match body.iter_mut().find(|(c, _)| *c == col) {
                Some(e) => e.1 += a,
                None => body.push((col, a)),
            }
        }
        if hi > 0.45 * tip {
            runs.push((lo.max(0.45 * tip), hi, col));
        }
    }
    let body = body.iter().max_by(|a, b| a.1.total_cmp(&b.1)).map_or(DARK, |b| b.0);
    runs.retain(|r| r.2 != body);
    runs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut bands: Vec<(f64, f64, Rgba)> = Vec::new();
    for (lo, hi, col) in runs {
        match bands.iter_mut().find(|b| b.2 == col && lo <= b.1 + 1e-3 && hi >= b.0 - 1e-3) {
            Some(b) => (b.0, b.1) = (b.0.min(lo), b.1.max(hi)),
            None => bands.push((lo, hi, col)),
        }
    }
    bands.retain(|b| b.1 - b.0 > 0.005 * tip);
    // A band ending at the game blade's raked or rounded tip runs to the tip.
    for b in &mut bands {
        if b.1 > 0.985 * tip {
            b.1 = tip;
        }
    }
    Some(Paint { body, bands: bands.into_iter().map(|(lo, hi, c)| (lo / tip, hi / tip, c)).collect() })
}

/// The blade for a head, its chord, paint and submesh record from the part's game blade.
pub fn build(kit: &Kit, game: &Mesh) -> Option<Mesh> {
    let span = bladebend::span_of(game)?;
    let (chord, _) = super::section(game, 0.75 * (span.root + span.len))?;
    make(kit, chord, &paint_of(game)?, game.subs.first()?)
}

/// Contour stations, leading edge to trailing edge (fractions of the local chord); the abrasion
/// strip covers the first three faces.
const XI: [f64; 11] = [0.0, 0.012, 0.04, 0.1, 0.2, 0.3, 0.42, 0.55, 0.7, 0.85, 1.0];
const STRIP: f64 = 0.1;
/// Thickness over chord (NACA xx12).
const TC: f64 = 0.12;
/// Trim tab: span (fractions of R) and reach behind the trailing edge (chords).
const TAB: (f64, f64, f64) = (0.62, 0.67, 0.07);

/// NACA 4-digit half thickness over its maximum (closed trailing edge).
fn naca(x: f64) -> f64 {
    (0.2969 * x.sqrt() - 0.126 * x - 0.3516 * x * x + 0.2843 * x.powi(3) - 0.1036 * x.powi(4)).max(0.0) / 0.1
}

/// NACA 230 mean line (design lift 0.3), over the chord.
fn mean_230(x: f64) -> f64 {
    let (m, k1) = (0.2025, 15.957);
    if x < m {
        k1 / 6.0 * (x.powi(3) - 3.0 * m * x * x + m * m * (3.0 - m) * x)
    } else {
        k1 * m.powi(3) / 6.0 * (1.0 - x)
    }
}

fn smooth(a: f64, b: f64, x: f64) -> f64 {
    let t = ((x - a) / (b - a).max(1e-9)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn ramp(a: f64, b: f64, x: f64) -> f64 {
    ((x - a) / (b - a).max(1e-9)).clamp(0.0, 1.0)
}

/// One cross-section's shape: leading and trailing edge (z), half thickness, how far it is an
/// aerofoil (0: the rounded strap the grip holds, 1: the aerofoil), and whether it is root fitting.
#[derive(Clone, Copy, Debug)]
struct Sec {
    le: f64,
    te: f64,
    h: f64,
    foil: f64,
    fitting: bool,
}

/// The planform as each reference has it, part metres. `c` the chord.
struct Plan {
    look: Look,
    g: Grip,
    c: f64,
    radius: f64,
    /// Full chord from here; the abrasion strip from `strip`.
    full: f64,
    strip: f64,
    /// Hinged: where the trailing-edge pockets start on the bare spar.
    pockets: f64,
}

impl Plan {
    fn new(look: Look, g: Grip, c: f64, radius: f64, blades: usize) -> Plan {
        // The roots of neighbouring blades must not meet: full chord no nearer the shaft than
        // where the blades are 1.2 chords apart.
        let room = 1.2 * blades as f64 * c / std::f64::consts::TAU;
        let (full, pockets) = match look {
            // UH-1: full chord just past the grip's jaws, the root's trailing edge cut back
            // straight to them (the drag brace runs from the grip to that edge).
            Look::Teetering => ((g.x1 + 0.7 * c).max(room), 0.0),
            // Puma / S-61: a bare spar from the fork, then the trailing-edge pockets.
            Look::Hinged | Look::KamovLower | Look::KamovUpper => {
                let p = (g.x1 + 0.5 * c).max(room - 0.3 * c);
                (p + 0.3 * c, p)
            }
            // Bo 105: the root strap widens into the aerofoil over almost two chords.
            Look::Hingeless => ((g.x1 + 1.8 * c).max(room), 0.0),
        };
        Plan { look, g, c, radius, full, strip: full + 0.5 * c, pockets }
    }

    fn at(&self, r: f64) -> Sec {
        let (g, c) = (self.g, self.c);
        let (za, zt) = (0.25 * c, -0.75 * c);
        let h_foil = 0.5 * TC * c;
        let mut s = match self.look {
            Look::Teetering => Sec {
                le: za - 0.1 * c * (1.0 - smooth(g.x0, g.x0 + 0.25 * c, r)),
                te: -g.half_w + (zt + g.half_w) * ramp(g.x1, self.full, r),
                h: g.half_t + (h_foil - g.half_t) * ramp(g.x1, g.x1 + 0.3 * c, r),
                foil: 1.0,
                fitting: r < g.x1 + 0.5 * c,
            },
            Look::Hinged | Look::KamovLower | Look::KamovUpper => {
                let out = smooth(g.x1, g.x1 + 0.25 * c, r);
                let spar_te = za - 0.42 * c;
                Sec {
                    le: g.half_w + (za - g.half_w) * out,
                    te: -g.half_w + (spar_te + g.half_w) * out + (zt - spar_te) * smooth(self.pockets, self.full, r),
                    h: g.half_t + (h_foil - g.half_t) * out,
                    foil: out,
                    fitting: r < g.x1 + 0.25 * c,
                }
            }
            Look::Hingeless => Sec {
                le: g.half_w + (za - g.half_w) * smooth(g.x1, g.x1 + 0.7 * c, r),
                te: -g.half_w + (zt + g.half_w) * smooth(g.x1, self.full, r),
                h: g.half_t + (h_foil - g.half_t) * smooth(g.x1, g.x1 + 1.2 * c, r),
                foil: smooth(g.x1, g.x1 + 0.6 * c, r),
                fitting: false,
            },
        };
        // Tip cap: the leading edge's corner rounded off.
        let q = ramp(self.radius - 0.15 * c, self.radius, r);
        s.le -= 0.12 * c * (1.0 - (1.0 - q * q).sqrt());
        s
    }

    /// Section points (z, y) round the contour: upper trailing edge, leading edge, lower
    /// trailing edge (`2 XI.len() − 1` points).
    fn contour(&self, r: f64) -> Vec<[f64; 2]> {
        let s = self.at(r);
        let chord = s.le - s.te;
        let n = XI.len();
        (0..2 * n - 1)
            .map(|j| {
                let (xi, up) = if j < n { (XI[n - 1 - j], 1.0) } else { (XI[j - n + 1], -1.0) };
                let strap = (1.0 - (2.0 * xi - 1.0).abs().powi(6)).max(0.0).powf(1.0 / 6.0);
                let t = s.h * (strap + (naca(xi) - strap) * s.foil);
                let camber = if self.look == Look::Hingeless { s.foil * chord * mean_230(xi) } else { 0.0 };
                [s.le - xi * chord, camber + up * t]
            })
            .collect()
    }
}

/// The blade, `chord` the game blade's at scale 1.
pub fn make(kit: &Kit, chord: f64, paint: &Paint, sub0: &Sub) -> Option<Mesh> {
    let fit: &Fit = &kit.fit;
    let c = chord * fit.scale * fit.width;
    let r_tip = fit.radius;
    let plan = Plan::new(kit.look, kit.grip, c, r_tip, fit.blades);
    let g = kit.grip;
    // Twist as the flight model's, the root inside the grip untwisted (the grip turns by
    // `Fit::grip_pitch` more than the 0.75 R angle).
    let twist = |r: f64| crate::physics::prop::rotor_twist(r.max(fit.cut), r_tip, fit.root) - fit.grip_pitch();
    let bands: Vec<(f64, f64, Rgba)> = paint.bands.iter().map(|&(a, b, col)| (a * r_tip, b * r_tip, col)).collect();
    let tab = (TAB.0 * r_tip, TAB.1 * r_tip);

    // Stations: close over the root, about R/32 along the span, and on every colour edge.
    let mut st = Vec::new();
    let root_end = plan.full + 0.3 * c;
    let k = ((root_end - g.x0) / (0.08 * c).min(0.1 * fit.cut)).ceil().max(4.0) as usize;
    st.extend((0..=k).map(|i| g.x0 + (root_end - g.x0) * i as f64 / k as f64));
    let k = ((r_tip - root_end) / (r_tip / 32.0)).ceil().max(1.0) as usize;
    st.extend((1..=k).map(|i| root_end + (r_tip - root_end) * i as f64 / k as f64));
    st.extend([g.x1, plan.pockets, plan.strip, tab.0, tab.1, 0.75 * r_tip]);
    st.extend((0..4).map(|i| r_tip - 0.15 * c * (1.0 - i as f64 / 4.0)));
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
    let normals: Vec<Vec<V3>> = rings
        .iter()
        .map(|ring| {
            (0..n)
                .map(|j| {
                    let (a, b) = (ring[j.saturating_sub(1)], ring[(j + 1).min(n - 1)]);
                    let (dz, dy) = (b[0] - a[0], b[1] - a[1]);
                    unit_or([0.0, dz, -dy], Y)
                })
                .collect()
        })
        .collect();

    let mut verts: Vec<Vert> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut shared: std::collections::HashMap<(usize, usize, Rgba), u32> = std::collections::HashMap::new();
    let mut corner = |k: usize, j: usize, col: Rgba, verts: &mut Vec<Vert>| -> u32 {
        *shared.entry((k, j, col)).or_insert_with(|| {
            verts.push(Vert { pos: to_mesh(st[k], rings[k][j]), rgba: col, normal: nrm_mesh(normals[k][j]) });
            (verts.len() - 1) as u32
        })
    };
    let half = XI.len() - 1;
    for k in 0..st.len() - 1 {
        let r = 0.5 * (st[k] + st[k + 1]);
        let sec = plan.at(r);
        let band = bands.iter().find(|b| r > b.0 && r < b.1).map(|b| b.2);
        for j in 0..n - 1 {
            // The face's chord station: faces j < half are on the upper surface.
            let xi = if j < half { XI[half - j - 1] } else { XI[j - half] };
            let col = if r > plan.strip && xi < STRIP {
                STEEL
            } else if let Some(b) = band {
                b
            } else if sec.fitting {
                STEEL
            } else {
                paint.body
            };
            let a = corner(k, j, col, &mut verts);
            let b = corner(k, j + 1, col, &mut verts);
            let cc = corner(k + 1, j + 1, col, &mut verts);
            let d = corner(k + 1, j, col, &mut verts);
            indices.extend([a, cc, b, a, d, cc]);
        }
    }
    // End caps: the root's toward the shaft, the tip's outward.
    for (k, out) in [(0, 1.0), (st.len() - 1, -1.0)] {
        let col = if k == 0 && plan.at(st[0]).fitting { STEEL } else { bands.iter().find(|b| st[k] >= b.0 && st[k] <= b.1 + 1e-6).map_or(paint.body, |b| b.2) };
        let ring = &rings[k];
        let centre = ring.iter().fold([0.0, 0.0], |s, p| [s[0] + p[0] / n as f64, s[1] + p[1] / n as f64]);
        let nm = nrm_mesh([out, 0.0, 0.0]);
        let base = verts.len() as u32;
        verts.push(Vert { pos: to_mesh(st[k], centre), rgba: col, normal: nm });
        for p in ring {
            verts.push(Vert { pos: to_mesh(st[k], *p), rgba: col, normal: nm });
        }
        for j in 0..n as u32 - 1 {
            if out > 0.0 {
                indices.extend([base, base + 1 + j, base + 2 + j]);
            } else {
                indices.extend([base, base + 2 + j, base + 1 + j]);
            }
        }
    }
    // Trim tab: a thin plate behind the trailing edge.
    {
        let t = 0.004 * c;
        let at = |r: f64| {
            let tw = twist(r);
            let te = plan.at(r).te;
            let p = rot([te, 0.0], tw);
            let aft = rot([-TAB.2 * c, 0.0], tw);
            let up = rot([0.0, t], tw);
            (p, aft, up)
        };
        let (p0, a0, u0) = at(tab.0);
        let (p1, a1, u1) = at(tab.1);
        let add2 = |p: [f64; 2], q: [f64; 2], s: f64| [p[0] + q[0] * s, p[1] + q[1] * s];
        let pts: [(f64, [f64; 2]); 8] = [
            (tab.0, add2(p0, u0, 1.0)),
            (tab.0, add2(add2(p0, a0, 1.0), u0, 1.0)),
            (tab.0, add2(add2(p0, a0, 1.0), u0, -1.0)),
            (tab.0, add2(p0, u0, -1.0)),
            (tab.1, add2(p1, u1, 1.0)),
            (tab.1, add2(add2(p1, a1, 1.0), u1, 1.0)),
            (tab.1, add2(add2(p1, a1, 1.0), u1, -1.0)),
            (tab.1, add2(p1, u1, -1.0)),
        ];
        let p3 = |i: usize| -> V3 { [-pts[i].0, pts[i].1[1], pts[i].1[0]] };
        // Faces as quads of the corners above (a box less its face on the blade).
        for q in [[0, 1, 5, 4], [3, 7, 6, 2], [1, 2, 6, 5], [0, 3, 2, 1], [4, 5, 6, 7]] {
            let nh = unit_or(cross(sub(p3(q[1]), p3(q[0])), sub(p3(q[2]), p3(q[0]))), Y);
            let base = verts.len() as u32;
            for &i in &q {
                verts.push(Vert { pos: to_mesh(pts[i].0, pts[i].1), rgba: paint.body, normal: nrm_mesh(nh) });
            }
            indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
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
