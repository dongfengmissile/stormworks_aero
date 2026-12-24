//! The Aircraft Propeller's head: a spinner in the part's style (shape, size,
//! paint) and rigid blades in their planform (`blade`), all turning with the shaft. Built in the
//! part's mesh frame from the hub mesh's base (`Fit::floor`) up; blades at the blade height.

use super::m::*;
use super::shape::*;
use super::{new_mesh, put, Check, Fit, Input, Piece, Placed};
use crate::marks::{PropStyle, SpinnerMount, SpinnerPaint, SpinnerShape};

#[derive(Clone, Debug)]
pub struct Geo {
    spinner: usize,
    /// The spiral's accent layer (`spiralshader`); empty for other paints.
    accent: usize,
    /// How far the whole head sits back along the shaft (Compact), metres.
    back: f64,
    /// Blade height in the unshifted kit frame (before `back`), metres.
    blade_y: f64,
}

/// The part's back face (its block is centred on the mesh frame's origin).
const BACK: f64 = -0.5 * crate::voxel::VOXEL_M;

/// Faces round the spinner and hub: an octagon, as the game's round parts (and a multiple of 4
/// for the quartered paint).
const SEGMENTS: usize = 8;
/// The spinner's body and accent vertex colours: the game's paint markers 1 and 2, drawn in the
/// part's paint colours 1 and 2, which the paint tool sets by the marker it hits.
pub const PAINT_1: Rgba = [0xFF, 0x7D, 0x00, 0xFF];
pub const PAINT_2: Rgba = [0x9B, 0x7E, 0x00, 0xFF];
/// The blade shank's start and reach (`grip`), part metres at blade scale 1: the vanilla hub's
/// and spinner's radius.
const HUB_R: f64 = 0.075;
const SPINNER_R: f64 = 0.15;

/// The spinner's profile: (fraction of its length, fraction of its radius) from the backplate to
/// the tip, with a ring at half length for the two-tone paint; and its length over its radius.
fn profile(shape: SpinnerShape) -> (&'static [(f64, f64)], f64) {
    match shape {
        SpinnerShape::Bullet => (&[(0.0, 1.0), (0.12, 1.0), (0.3, 0.96), (0.5, 0.84), (0.66, 0.68), (0.8, 0.48), (0.92, 0.25), (1.0, 0.0)], 1.45),
        SpinnerShape::Cone => (&[(0.0, 1.0), (0.08, 1.0), (0.3, 0.761), (0.5, 0.543), (0.7, 0.326), (0.85, 0.163), (1.0, 0.0)], 1.9),
        SpinnerShape::Blunt => (&[(0.0, 1.0), (0.3, 1.0), (0.5, 0.95), (0.7, 0.78), (0.86, 0.52), (0.96, 0.25), (1.0, 0.0)], 0.8),
        // A plain octagonal block up to the front connection (its length is set by that), with
        // rings for the two-tone and tip band paints.
        SpinnerShape::PassThrough => (&[(0.0, 1.0), (0.5, 1.0), (0.75, 1.0), (1.0, 1.0), (1.0, 0.0)], 0.0),
    }
}

/// The spinner's outline, corner `j` of `SEGMENTS`, in units of half its size: its flats on the
/// block's sides, and from 3 blocks its corners cut by whole blocks at 45°, as a fuselage of that
/// size chamfered with wedges (the regular octagon's cut, rounded). Smaller: a regular octagon.
fn corner(j: usize, blocks: u16) -> [f64; 2] {
    let tan = (std::f64::consts::PI / SEGMENTS as f64).tan();
    let h = 0.5 * blocks as f64;
    let q = if blocks < 3 { tan } else { 1.0 - (h * (1.0 - tan)).round() / h };
    let a = std::f64::consts::TAU * (j as f64 - 0.5) / SEGMENTS as f64;
    let (x, z) = (a.cos(), a.sin());
    if x.abs() > z.abs() {
        [x.signum(), q * z.signum()]
    } else {
        [q * x.signum(), z.signum()]
    }
}

/// A flat triangle facing away from `inside`, wound with its normal (the kit's way).
fn tri(m: &mut Mesh, p: [V3; 3], col: Rgba, inside: V3) {
    let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
    if len(n) < 1e-14 {
        return;
    }
    let c = mul(add(add(p[0], p[1]), p[2]), 1.0 / 3.0);
    let (p, n) = if dot(n, sub(c, inside)) < 0.0 { ([p[0], p[2], p[1]], mul(n, -1.0)) } else { (p, n) };
    let n = unit_or(n, Y);
    for v in p {
        m.pos.push(v.map(|x| x as f32));
        m.nrm.push(n.map(|x| x as f32));
        m.col.push(col);
    }
}

/// A surface about y through the profile's (y, r) points, each ring the `outline` (corners, face
/// j between corners j and j+1) scaled by r; `col(k, j, centre)` colours each triangle of face j
/// between rings k and k+1 (centre: the triangle's). `inside`: a point within the shape.
fn lathe(m: &mut Mesh, prof: &[(f64, f64)], outline: &[[f64; 2]], inside: V3, col: impl Fn(usize, usize, V3) -> Rgba) {
    let n = outline.len();
    let at = |k: usize, j: usize| {
        let ([x, z], (y, r)) = (outline[j % n], prof[k]);
        [r * x, y, r * z]
    };
    for k in 0..prof.len() - 1 {
        for j in 0..n {
            let (a, b, c1, d) = (at(k, j), at(k, j + 1), at(k + 1, j + 1), at(k + 1, j));
            let centre = |p: [V3; 3]| mul(add(add(p[0], p[1]), p[2]), 1.0 / 3.0);
            if prof[k].1 > 1e-9 {
                tri(m, [a, b, d], col(k, j, centre([a, b, d])), inside);
            }
            if prof[k + 1].1 > 1e-9 {
                tri(m, [b, c1, d], col(k, j, centre([b, c1, d])), inside);
            }
        }
    }
}

/// A flat plate at height `y`, the `outline` scaled by `r`, facing `-y` (the spinner's backplate).
fn disc(m: &mut Mesh, y: f64, r: f64, outline: &[[f64; 2]], col: Rgba) {
    let n = outline.len();
    let at = |j: usize| {
        let [x, z] = outline[j % n];
        [r * x, y, r * z]
    };
    for j in 0..n {
        tri(m, [[0.0, y, 0.0], at(j), at(j + 1)], col, [0.0, y + 1.0, 0.0]);
    }
}

/// The profile resampled into `n` equal steps of its length (a spiral's twisted faces need
/// short rings to stay smooth).
fn resample(prof: &[(f64, f64)], n: usize) -> Vec<(f64, f64)> {
    (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let k = prof.windows(2).position(|w| t <= w[1].0).unwrap_or(prof.len() - 2);
            let (a, b) = (prof[k], prof[k + 1]);
            (t, a.1 + (b.1 - a.1) * ((t - a.0) / (b.0 - a.0).max(1e-9)).clamp(0.0, 1.0))
        })
        .collect()
}

pub fn build(fit: &Fit, style: PropStyle, meshes: &mut Vec<(&'static str, Mesh)>) -> Geo {
    build_with(fit, style, crate::rotor::spiralshader::live(), meshes)
}

/// `live`: the game's shader is patched (`spiralshader`).
pub(super) fn build_with(fit: &Fit, style: PropStyle, live: bool, meshes: &mut Vec<(&'static str, Mesh)>) -> Geo {
    // The size is across the flats; `r` reaches them.
    let r = 0.5 * style.spinner_size as f64 * crate::voxel::VOXEL_M;
    let outline: Vec<[f64; 2]> = (0..SEGMENTS).map(|j| corner(j, style.spinner_size)).collect();
    let (nose, ratio) = profile(style.spinner);
    // Full: from the back face, a full-width skirt over the block, then the nose from the hub.
    // Compact: no skirt, the whole head moved back by it (a pass-through one keeps its length to
    // the front connection, so it is always Full).
    let full = style.mount == SpinnerMount::Full || style.pass();
    let back = if full { 0.0 } else { BACK - fit.floor };
    let y0 = if full { BACK } else { fit.floor };
    let skirt = fit.floor - y0;
    // A pass-through spinner's flat top stops just short of its front connection, under the
    // propeller stacked on it. On Compact, enforce a minimum length so a 1-block Blunt spinner
    // still houses the blade shank without poking out the tip.
    let l = if style.pass() {
        (fit.port.unwrap_or(crate::rotor::propport::PORT_Y) - 0.004 - y0).max(0.01)
    } else if full {
        skirt + ratio * r
    } else {
        (ratio * r).max(0.18)
    };
    let blade_frac = match style.spinner {
        SpinnerShape::Bullet => 0.55,
        SpinnerShape::Cone => 0.45,
        SpinnerShape::Blunt => 0.55,
        SpinnerShape::PassThrough => 0.5,
    };
    let blade_y = if full { fit.height } else { y0 + blade_frac * l };
    let shape: Vec<(f64, f64)> = if style.pass() || !full {
        nose.to_vec()
    } else {
        let k = skirt / l;
        std::iter::once((0.0, 1.0)).chain(nose.iter().map(|&(t, f)| (k + t * (1.0 - k), f))).collect()
    };
    let shape = &shape[..];
    let (main, accent) = (PAINT_1, PAINT_2);
    let spiral = style.paint == SpinnerPaint::Spiral;
    // With the game's shader patched the spiral is two layers drawn per pixel, the spinner once in
    // each colour, t (0 at the backplate, 1 at the tip) in their normals' length.
    let layered = spiral && live;
    let layer = |b: &mut B, col: Rgba, accent: bool| {
        let prof: Vec<(f64, f64)> = shape.iter().map(|&(t, f)| (y0 + t * l, f * r)).collect();
        lathe(b.m, &prof, &outline, [0.0, y0 + 0.3 * l, 0.0], |_, _, _| col);
        disc(b.m, y0, r, &outline, col);
        for (p, n) in b.m.pos.iter().zip(b.m.nrm.iter_mut()) {
            let k = crate::rotor::spiralshader::normal_len(accent, (p[1] as f64 - y0) / l.max(1e-9)) as f32;
            *n = n.map(|c| c * k);
        }
    };
    if layered {
        let spinner = new_mesh(meshes, "prop_spinner", |b| layer(b, main, false));
        let accent = new_mesh(meshes, "prop_spinner_accent", |b| layer(b, accent, true));
        return Geo { spinner, accent, back, blade_y };
    }
    let spinner = new_mesh(meshes, "prop_spinner", |b| {
        // Without the patched shader the spiral is painted triangle by triangle, on finer rings.
        let rings = if spiral { resample(shape, 16) } else { shape.to_vec() };
        let n = SEGMENTS;
        let prof: Vec<(f64, f64)> = rings.iter().map(|&(t, f)| (y0 + t * l, f * r)).collect();
        let mid = |k: usize| 0.5 * (rings[k].0 + rings[k + 1].0);
        let turn = |c: V3| c[2].atan2(c[0]).rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU;
        lathe(b.m, &prof, &outline, [0.0, y0 + 0.3 * l, 0.0], |k, j, c| {
            let on = match style.paint {
                SpinnerPaint::Plain => false,
                // A quarter-wide band, one turn from the backplate to the tip.
                SpinnerPaint::Spiral => crate::rotor::spiralshader::in_band(turn(c), (c[1] - y0) / l),
                SpinnerPaint::Quartered => 4 * j / n % 2 == 1,
                SpinnerPaint::Halves => mid(k) > 0.5,
                SpinnerPaint::Band => mid(k) > 0.75,
            };
            if on {
                accent
            } else {
                main
            }
        });
        disc(b.m, y0, r, &outline, main);
    });
    let accent = new_mesh(meshes, "prop_spinner_accent", |_| {});
    Geo { spinner, accent, back, blade_y }
}

/// Where the hub holds the blade: a round shank from inside the barrel out past the spinner.
pub fn grip(fit: &Fit) -> super::blade::Grip {
    let hub_r = HUB_R * fit.scale;
    let half = (0.13 * fit.chord).min(0.55 * hub_r);
    super::blade::Grip { x0: 0.6 * hub_r, x1: 1.1 * SPINNER_R * fit.scale, half_w: half, half_t: half }
}

pub fn pose(g: &Geo, fit: &Fit, inp: &Input, out: &mut Vec<Placed>) -> Check {
    let back = Xf::tr([0.0, g.back, 0.0]);
    let turn = back * Xf::rot(Y, inp.azimuth);
    put(out, g.spinner, turn, None);
    put(out, g.accent, turn, None); // may be empty (`hubdraw` skips empty pieces)
    // Rigid blades: all of the pitch at the hub, nose up about the span (`Input::collective`).
    let n = fit.blades;
    for i in 0..n {
        let xf = back * Xf::tr([0.0, g.blade_y, 0.0]) * Xf::rot(Y, inp.psi(i, n)) * Xf::rot(X, -inp.collective);
        out.push(Placed { piece: Piece::Blade(i), xf: xf * fit.blade_scale(), turns: true, blade: Some(i), bend: 0.0 });
    }
    Check::default()
}
