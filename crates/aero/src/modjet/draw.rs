//! Runtime custom-mesh renderer for selectable modular jet intakes & nozzles and workbench
//! editor previews of rotating modular jet parts (`aj_fan_*`, `aj_compressor_*`, `aj_turbine_*`,
//! `aj_pto_*`).
//!
//! Hooks `lua_world_draw` (called for every scripted vehicle component in both the workbench
//! editor and flight) to draw canonical `3x3` `.mesh` kits scaled to `1x1` / `3x3` / `5x5`
//! via `draw_def_mesh1` and `bentblades::with_variant`, matching the selected `JetMark` style
//! immediately in the workbench editor and animating smoothly in flight.

use super::catalog::SizeClass;
#[cfg(any(windows, test))]
use crate::marks::{JetIntakeType, JetNozzleStyle, JetTvcStyle};
use crate::rotor::bladebend;

/// Anchor Y coordinate shared by all modular jet part definitions (inlet face, metres).
pub const ANCHOR_Y: f32 = -0.125;

/// 16-byte aligned 4x4 row-vector transform matrix matching Stormworks' draw routines.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat16(pub [f64; 16]);

/// Row-vector 4x4 matrix composition: applies `local` first, then `part` (`v * local * part`).
pub fn mul4(local: &[f64; 16], part: &[f64; 16]) -> Mat16 {
    let mut out = [0.0f64; 16];
    for i in 0..4 {
        for j in 0..4 {
            out[4 * i + j] = (0..4).map(|k| local[4 * i + k] * part[4 * k + j]).sum();
        }
    }
    Mat16(out)
}

pub fn mat_ident() -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

pub fn mat_translate(tx: f64, ty: f64, tz: f64) -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        tx, ty, tz, 1.0,
    ]
}

pub fn mat_scale_xz(s: f64) -> [f64; 16] {
    [
        s, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, s, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

pub fn mat_scale_z(s: f64) -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, s, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Right-handed rotation about `+X` (row-vector convention: `v' = v * Rx`).
pub fn mat_rot_x(a: f64) -> [f64; 16] {
    let (s, c) = a.sin_cos();
    [
        1.0, 0.0, 0.0, 0.0,
        0.0, c, s, 0.0,
        0.0, -s, c, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Right-handed rotation about `+Y` (row-vector convention: `v' = v * Ry`).
pub fn mat_rot_y(a: f64) -> [f64; 16] {
    let (s, c) = a.sin_cos();
    [
        c, 0.0, -s, 0.0,
        0.0, 1.0, 0.0, 0.0,
        s, 0.0, c, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Right-handed rotation about `+Z` (row-vector convention: `v' = v * Rz`).
pub fn mat_rot_z(a: f64) -> [f64; 16] {
    let (s, c) = a.sin_cos();
    [
        c, s, 0.0, 0.0,
        -s, c, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Rodrigues rotation about a unit axis, transposed for row vectors.
pub fn mat_rot_axis([x, y, z]: [f64; 3], angle: f64) -> [f64; 16] {
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    [
        c + t*x*x, t*x*y + s*z, t*x*z - s*y, 0.0,
        t*x*y - s*z, c + t*y*y, t*y*z + s*x, 0.0,
        t*x*z + s*y, t*y*z - s*x, c + t*z*z, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

fn transform_pt(p: [f64; 3], m: &[f64; 16]) -> [f64; 3] {
    std::array::from_fn(|i| p[0] * m[i] + p[1] * m[4 + i] + p[2] * m[8 + i] + m[12 + i])
}

fn nozzle_scales_w(width_voxels: u8) -> (f64, f64) {
    let sx = width_voxels as f64 / 3.0;
    (sx, (1.0 + sx) * 0.5)
}

#[cfg(test)]
fn nozzle_scales(size: SizeClass) -> (f64, f64) {
    nozzle_scales_w(size.width_voxels() as u8)
}

const Y_B1: f64 = 0.065;
const Y_EXIT: f64 = 0.625;
const ALPHA: f64 = std::f64::consts::FRAC_PI_8;

struct Swivel {
    sx: f64,
    b1: f64,
    exit: f64,
}

impl Swivel {
    fn new(sx: f64, sy: f64) -> Self {
        let min_b1 = ANCHOR_Y as f64 + 0.06;
        let raw_exit = ANCHOR_Y as f64 + (Y_EXIT - ANCHOR_Y as f64) * sy;
        let b1 = (raw_exit - (Y_EXIT - Y_B1) * sx).max(min_b1);
        let exit = b1 + (Y_EXIT - Y_B1) * sx;
        Self { sx, b1, exit }
    }

    #[cfg(any(windows, test))]
    fn scale_mesh(&self, raw: &[u8], moving: bool) -> Option<Vec<u8>> {
        // Only the fixed shroud can stretch axially. All tilted joints must remain circular.
        let sx = self.sx as f32;
        if moving {
            scale_translate_mesh_v7(raw, sx, sx, Y_B1 as f32, (self.b1 - Y_B1) as f32)
        } else {
            let sy = (self.b1 - ANCHOR_Y as f64) / (Y_B1 - ANCHOR_Y as f64);
            scale_mesh_v7(raw, sx, sy as f32, ANCHOR_Y)
        }
    }

    fn centers(&self) -> [[f64; 3]; 3] {
        [0.0, 0.115, 0.325].map(|dy| [0.0, self.b1 + dy * self.sx, 0.0])
    }

    fn angles(pitch: f64, yaw: f64) -> (f64, f64) {
        use std::f64::consts::{FRAC_PI_2, PI};
        let (sp, cp) = pitch.clamp(-FRAC_PI_2, FRAC_PI_2).sin_cos();
        let (sy, cy) = yaw.sin_cos();
        let delta = (cp * cy).clamp(0.0, 1.0).acos();
        if delta < 1e-9 {
            return (0.0, 0.0);
        }
        // Opposed bevel rotations cancel the Y component of their combined rotation axis.
        // Thus sin(delta / 4) = sin(alpha) * sin(phi / 2), monotonic over the full stroke.
        let target = (0.25 * delta).sin() / ALPHA.sin();
        let (mut lo, mut hi) = (0.0, PI);
        for _ in 0..20 {
            let mid = 0.5 * (lo + hi);
            if (0.5 * mid).sin() < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let phi = 0.5 * (lo + hi);
        let (s, c) = (0.5 * phi).sin_cos();
        let t1_pitch = -(ALPHA.cos() * s).atan2(c);
        (t1_pitch + (sy * cp).atan2(sp), phi)
    }

    fn rings(&self, pitch: f64, yaw: f64) -> [[f64; 16]; 3] {
        let (t1, phi) = Self::angles(pitch, yaw);
        let (s, c) = ALPHA.sin_cos();
        let [p1, p2, p3] = self.centers();
        let m0 = mat_about_pivot(p1, &mat_rot_y(t1));
        let m1 = mul4(&mat_about_pivot(p2, &mat_rot_axis([s, c, 0.0], phi)), &m0).0;
        let m2 = mul4(&mat_about_pivot(p3, &mat_rot_axis([-s, c, 0.0], -phi)), &m1).0;
        [m0, m1, m2]
    }

    #[cfg(any(windows, test))]
    fn poses(&self, pitch: f64, yaw: f64, iris: f64) -> [[f64; 16]; 4] {
        let [m0, m1, m2] = self.rings(pitch, yaw);
        // XZ scaling fixes every point on the unbent iris centerline.
        let m3 = mul4(&mat_scale_xz(0.82 + 0.18 * iris.clamp(0.0, 1.0)), &m2).0;
        [m0, m1, m2, m3]
    }
}

/// Local center of the swiveled exit plane, shared by thrust and exhaust effects.
pub fn f135_exit(width_voxels: u8, pitch: f64, yaw: f64) -> [f64; 3] {
    let (sx, sy) = nozzle_scales_w(width_voxels);
    let duct = Swivel::new(sx, sy);
    transform_pt([0.0, duct.exit, 0.0], &duct.rings(pitch, yaw)[2])
}

/// Transform a local point by row-vector 4x4 matrix `m`.
pub fn transform_point(p: [f64; 3], m: &[f64; 16]) -> [f64; 3] {
    transform_pt(p, m)
}

/// Transform a local direction vector by the upper 3x3 of row-vector 4x4 matrix `m`.
pub fn transform_dir(d: [f64; 3], m: &[f64; 16]) -> [f64; 3] {
    std::array::from_fn(|i| d[0] * m[i] + d[1] * m[4 + i] + d[2] * m[8 + i])
}

/// Mirror sign vector `[±1.0; 3]` for definition mirror bitmask `mirror & 7`.
pub fn mirror_signs_from_bits(mirror: i32) -> [f64; 3] {
    [1, 2, 4].map(|b| if mirror & b != 0 { -1.0 } else { 1.0 })
}

/// Transform a nozzle exit point and exhaust direction through `mount` and Stormworks'
/// component mirror conjugation (`diag(s) * mount * diag(s)`), matching the drawn mesh.
pub fn nozzle_local_exit_and_dir(
    exit_raw: [f64; 3],
    raw_dir: [f64; 3],
    mount: &[f64; 16],
    mirror: i32,
) -> ([f64; 3], [f64; 3]) {
    let s = mirror_signs_from_bits(mirror);
    let p0 = [s[0] * exit_raw[0], s[1] * exit_raw[1], s[2] * exit_raw[2]];
    let p1 = transform_point(p0, mount);
    let p2 = [s[0] * p1[0], s[1] * p1[1], s[2] * p1[2]];
    let d0 = [s[0] * raw_dir[0], s[1] * raw_dir[1], s[2] * raw_dir[2]];
    let d1 = transform_dir(d0, mount);
    let d2 = [s[0] * d1[0], s[1] * d1[1], s[2] * d1[2]];
    (p2, d2)
}

/// Local mount transform for nozzle fine offset (`m`) and pitch/yaw cant (`rad`),
/// pivoting the cant around the nozzle inlet flange (`ANCHOR_Y`) before translating.
pub fn nozzle_mount_mat(offset: [f64; 3], cant_pitch_rad: f64, cant_yaw_rad: f64) -> [f64; 16] {
    if offset == [0.0; 3] && cant_pitch_rad.abs() < 1e-12 && cant_yaw_rad.abs() < 1e-12 {
        return mat_ident();
    }
    let cant = mul4(&mat_rot_x(cant_pitch_rad), &mat_rot_z(-cant_yaw_rad)).0;
    let pivoted = mat_about_pivot([0.0, ANCHOR_Y as f64, 0.0], &cant);
    mul4(&pivoted, &mat_translate(offset[0], offset[1], offset[2])).0
}

fn v_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn v_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn v_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn v_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn v_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn v_norm(a: [f64; 3]) -> [f64; 3] {
    let l = v_dot(a, a).sqrt();
    if l > 1e-12 { v_scale(a, 1.0 / l) } else { [0.0, 1.0, 0.0] }
}

/// Desired bellows segment count for a flexible duct span `dist` and size class.
pub fn flex_tunnel_segment_count(dist: f64, size: SizeClass) -> usize {
    if !(0.04..=super::graph::FLEX_DUCT_MAX_DIST_M).contains(&dist) {
        return 0;
    }
    let sx = (size.width_voxels() as f64 / 3.0).max(0.55);
    let step = 0.15 * sx;
    ((dist / step).ceil() as usize).clamp(5, 44)
}

/// Build `count` world-space row-vector transforms for ribbed bellows rings along a cubic
/// Hermite curve from collar A's coupling face (`end_a`, outward `dir_a`) to collar B's (`end_b`, `dir_b`).
/// Cross-section planes stay flush with the collar faces at both ends (shearing along the segment
/// axis on tight out-of-plane offsets so rings never leave wedge gaps against the collars).
/// Set `flip_x` when rendering through an odd-mirrored definition variant to preserve culling.
pub fn flex_tunnel_segments(
    end_a: [f64; 3],
    dir_a: [f64; 3],
    ref_x: [f64; 3],
    end_b: [f64; 3],
    dir_b: [f64; 3],
    count: usize,
    flip_x: bool,
) -> Vec<[f64; 16]> {
    if count == 0 {
        return Vec::new();
    }
    let diff = v_sub(end_b, end_a);
    let dist = v_dot(diff, diff).sqrt();
    if !(0.04..=super::graph::FLEX_DUCT_MAX_DIST_M).contains(&dist) {
        return Vec::new();
    }
    let mut da = v_norm(dir_a);
    let mut db = v_norm(dir_b);
    // Keep both Hermite endpoint tangents in the chord hemisphere so misaligned or same-direction
    // collars never overshoot past the partner collar or flip segments sideways.
    if v_dot(da, diff) < 0.0 {
        da = v_scale(da, -1.0);
    }
    if v_dot(db, diff) > 0.0 {
        db = v_scale(db, -1.0);
    }
    let nb = v_scale(db, -1.0);
    let handle = (dist * 0.45).min(1.5);
    let t0 = v_scale(da, handle);
    let t1 = v_scale(nb, handle);

    let eval = |t: f64| -> [f64; 3] {
        let t2 = t * t;
        let t3 = t2 * t;
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        v_add(
            v_add(v_scale(end_a, h00), v_scale(t0, h10)),
            v_add(v_scale(end_b, h01), v_scale(t1, h11)),
        )
    };

    // Initial transverse axis orthogonal to `da` for twist-free parallel transport.
    let mut fx = v_sub(ref_x, v_scale(da, v_dot(ref_x, da)));
    if v_dot(fx, fx) < 1e-6 {
        let fallback = if da[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 0.0, 1.0] };
        fx = v_sub(fallback, v_scale(da, v_dot(fallback, da)));
    }
    fx = v_norm(fx);

    let mut out = Vec::with_capacity(count);
    let mut prev_p = end_a;
    let mut prev_n = da;
    for k in 0..count {
        let next_p = eval((k + 1) as f64 / count as f64);
        let seg = v_sub(next_p, prev_p);
        let seg_len = v_dot(seg, seg).sqrt();
        let fy = if seg_len > 1e-6 { v_scale(seg, 1.0 / seg_len) } else { da };
        let t = (k as f64 + 0.5) / count as f64;
        let s = 0.5 * t + 0.5 * t * t * (3.0 - 2.0 * t);
        let n_blend = v_add(v_scale(da, 1.0 - s), v_scale(nb, s));
        let n_end = if v_dot(n_blend, n_blend) > 1e-6 { v_norm(n_blend) } else { fy };
        let cos_sh = v_dot(n_end, fy);
        // Lock ring planes flush to collar faces near ends; gently relax mid-span only on steep shear.
        let end_lock = (1.0 - t.min(1.0 - t) * 4.0).max(0.0);
        let n_seg = if cos_sh < 0.72 {
            let relax = ((0.72 - cos_sh) / 0.72).clamp(0.0, 1.0) * (1.0 - end_lock) * 0.65;
            let mixed = v_add(v_scale(n_end, 1.0 - relax), v_scale(fy, relax));
            if v_dot(mixed, mixed) > 1e-6 { v_norm(mixed) } else { fy }
        } else {
            n_end
        };
        let n_seg = if v_dot(n_seg, fy) < 0.35 { fy } else { n_seg };
        fx = v_sub(fx, v_scale(n_seg, v_dot(fx, n_seg)));
        if v_dot(fx, fx) < 1e-6 {
            let fallback = if n_seg[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 0.0, 1.0] };
            fx = v_sub(fallback, v_scale(n_seg, v_dot(fallback, n_seg)));
        }
        fx = v_norm(fx);
        let fz = v_norm(v_cross(fx, n_seg));
        let draw_x = if flip_x { v_scale(fx, -1.0) } else { fx };
        let bend_gap = (1.0 - v_dot(prev_n, n_seg).clamp(-1.0, 1.0)).max(0.0);
        let overlap = (1.08 + 0.45 * bend_gap).clamp(1.08, 1.35);
        let draw_y = v_scale(seg, overlap / 0.25);
        let center = v_scale(v_add(prev_p, next_p), 0.5);
        out.push([
            draw_x[0], draw_x[1], draw_x[2], 0.0,
            draw_y[0], draw_y[1], draw_y[2], 0.0,
            fz[0], fz[1], fz[2], 0.0,
            center[0], center[1], center[2], 1.0,
        ]);
        prev_p = next_p;
        prev_n = n_seg;
    }
    out
}

/// Apply rotation/linear transform `r` about local pivot `[px, py, pz]`.
pub fn mat_about_pivot(pivot: [f64; 3], r: &[f64; 16]) -> [f64; 16] {
    let t_neg = mat_translate(-pivot[0], -pivot[1], -pivot[2]);
    let t_pos = mat_translate(pivot[0], pivot[1], pivot[2]);
    mul4(&mul4(&t_neg, r).0, &t_pos).0
}

/// Scale a Stormworks v7 `.mesh` blob non-uniformly: `(x, z)` by `sx`, `y` about `anchor_y`
/// by `sy`, renormalizing vertex normals `(nx/sx, ny/sy, nz/sx)` and updating submesh AABBs
/// while preserving the original Stormworks clockwise triangle winding.
pub fn scale_mesh_v7(raw: &[u8], sx: f32, sy: f32, anchor_y: f32) -> Option<Vec<u8>> {
    scale_translate_mesh_v7(raw, sx, sy, anchor_y, 0.0)
}

fn scale_translate_mesh_v7(raw: &[u8], sx: f32, sy: f32, anchor_y: f32, dy: f32) -> Option<Vec<u8>> {
    if !sx.is_finite() || !sy.is_finite() || !anchor_y.is_finite() || !dy.is_finite() || sx <= 1e-4 || sy <= 1e-4 {
        return None;
    }
    if (sx - 1.0).abs() < 1e-6 && (sy - 1.0).abs() < 1e-6 && dy.abs() < 1e-6 {
        return Some(raw.to_vec());
    }
    let mut mesh = bladebend::parse(raw)?;
    for v in &mut mesh.verts {
        v.pos[0] *= sx;
        v.pos[1] = anchor_y + (v.pos[1] - anchor_y) * sy + dy;
        v.pos[2] *= sx;
        let nx = v.normal[0] / sx;
        let ny = v.normal[1] / sy;
        let nz = v.normal[2] / sx;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len > 1e-7 {
            v.normal = [nx / len, ny / len, nz / len];
        }
    }
    for sub in &mut mesh.subs {
        let first = sub.first as usize;
        let end = first.saturating_add(sub.count as usize).min(mesh.indices.len());
        if first < end {
            let mut lo = [f32::MAX; 3];
            let mut hi = [f32::MIN; 3];
            for &idx in &mesh.indices[first..end] {
                let p = mesh.verts[idx as usize].pos;
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            sub.aabb = [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]];
        } else {
            sub.aabb = [
                sub.aabb[0] * sx,
                anchor_y + (sub.aabb[1] - anchor_y) * sy + dy,
                sub.aabb[2] * sx,
                sub.aabb[3] * sx,
                anchor_y + (sub.aabb[4] - anchor_y) * sy + dy,
                sub.aabb[5] * sx,
            ];
        }
    }
    bladebend::write(&mesh)
}

#[cfg(any(windows, test))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum StyleKey {
    Intake(JetIntakeType),
    Nozzle(JetNozzleStyle),
    Tvc(JetTvcStyle),
}

#[cfg(any(windows, test))]
fn style_files(style: StyleKey) -> (&'static str, [Option<&'static str>; 4]) {
    match style {
        StyleKey::Intake(JetIntakeType::Pitot) => ("intake_pitot", [Some("intake_pitot_m0"), None, None, None]),
        StyleKey::Intake(JetIntakeType::ShockCone) => ("intake_cone", [Some("intake_cone_m0"), None, None, None]),
        StyleKey::Intake(JetIntakeType::VariableRamp) => ("intake_ramp", [Some("intake_ramp_m0"), None, None, None]),
        StyleKey::Intake(JetIntakeType::Dsi) => ("intake_dsi", [None, None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::F100) => ("nozzle_f100", [Some("nozzle_f100_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::F100Feathered) => ("nozzle_f100f", [Some("nozzle_f100f_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::F110) => ("nozzle_f110", [Some("nozzle_f110_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::F404) => ("nozzle_f404", [Some("nozzle_f404_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::Tf30) => ("nozzle_tf30", [Some("nozzle_tf30_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::Ej200) => ("nozzle_ej200", [Some("nozzle_ej200_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::J79) => ("nozzle_j79", [Some("nozzle_j79_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::Reverser) => ("nozzle_rev", [Some("nozzle_rev_m0"), Some("nozzle_rev_m1"), None, None]),
        StyleKey::Tvc(JetTvcStyle::Al31) => ("nozzle_al31", [Some("nozzle_al31_m0"), Some("nozzle_al31_m1"), None, None]),
        StyleKey::Tvc(JetTvcStyle::F119) => ("nozzle_f119", [Some("nozzle_f119_m0"), Some("nozzle_f119_m1"), None, None]),
        StyleKey::Tvc(JetTvcStyle::F135) => ("nozzle_f135", [Some("nozzle_f135_m0"), Some("nozzle_f135_m1"), Some("nozzle_f135_m2"), Some("nozzle_f135_m3")]),
        StyleKey::Nozzle(JetNozzleStyle::Rd33) => ("nozzle_rd33", [Some("nozzle_rd33_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::R25) => ("nozzle_r25", [Some("nozzle_r25_m0"), None, None, None]),
        StyleKey::Nozzle(JetNozzleStyle::D30f6) => ("nozzle_d30f6", [Some("nozzle_d30f6_m0"), None, None, None]),
        StyleKey::Tvc(JetTvcStyle::Iz30) => ("nozzle_iz30", [Some("nozzle_iz30_m0"), Some("nozzle_iz30_m1"), None, None]),
    }
}

#[cfg(any(windows, test))]
fn size_scales(style: StyleKey, width_voxels: u8) -> (f64, f64) {
    let (sx, sy) = nozzle_scales_w(width_voxels);
    match style {
        StyleKey::Intake(_) => (sx, (1.0 + width_voxels as f64) / 4.0),
        _ => (sx, sy),
    }
}

#[cfg(any(windows, test))]
fn compute_poses(style: StyleKey, sx: f64, sy: f64, anim: Option<[f64; 4]>) -> [[f64; 16]; 4] {
    let id = mat_ident();
    let (m0, m1) = match style {
        StyleKey::Intake(JetIntakeType::Pitot) => {
            let angle = anim.map_or(0.0, |a| a[0]);
            (mat_rot_y(angle), id)
        }
        StyleKey::Intake(JetIntakeType::ShockCone) => {
            let travel = anim.map_or(0.0, |a| a[0].clamp(0.0, 1.0));
            (mat_translate(0.0, travel * 0.10 * sy, 0.0), id)
        }
        StyleKey::Intake(JetIntakeType::VariableRamp) => {
            let ramp = anim.map_or(0.0, |a| a[0].clamp(0.0, 1.0));
            let pivot = [0.0, ANCHOR_Y as f64 + 0.18 * sy, 0.0];
            (mat_about_pivot(pivot, &mat_rot_x(-ramp * 0.18)), id)
        }
        StyleKey::Intake(JetIntakeType::Dsi) => (id, id),
        StyleKey::Nozzle(JetNozzleStyle::Reverser) => {
            let (iris, rev) = anim.map_or((0.55, 0.0), |a| (a[0].clamp(0.0, 1.0), a[1].clamp(0.0, 1.0)));
            let m0 = mat_scale_xz(0.78 + 0.22 * iris);
            let m1 = mat_translate(0.0, rev * 0.14 * sy, 0.0);
            (m0, m1)
        }
        StyleKey::Nozzle(_) => {
            let iris = anim.map_or(0.55, |a| a[0].clamp(0.0, 1.0));
            (mat_scale_xz(0.78 + 0.22 * iris), id)
        }
        StyleKey::Tvc(JetTvcStyle::F135) => {
            let [pitch, yaw, iris, _] = anim.unwrap_or([0.0, 0.0, 0.55, 0.0]);
            return Swivel::new(sx, sy).poses(pitch, yaw, iris);
        }
        StyleKey::Tvc(JetTvcStyle::Al31 | JetTvcStyle::Iz30) => {
            let (pitch, yaw, iris) = anim.map_or((0.0, 0.0, 0.55), |a| (a[0], a[1], a[2].clamp(0.0, 1.0)));
            let y_p = -0.125 + (0.05 + 0.125) * sy;
            let rot = mul4(&mat_rot_x(pitch), &mat_rot_z(-yaw)).0;
            let m0 = mat_about_pivot([0.0, y_p, 0.0], &rot);
            let m1 = mul4(&mat_scale_xz(0.82 + 0.18 * iris), &m0).0;
            (m0, m1)
        }
        StyleKey::Tvc(JetTvcStyle::F119) => {
            let (pitch, iris) = anim.map_or((0.0, 0.55), |a| (a[0], a[2].clamp(0.0, 1.0)));
            let y_p = -0.125 + (0.05 + 0.125) * sy;
            let m0 = mat_about_pivot([0.0, y_p, 0.0], &mat_rot_x(pitch));
            let m1 = mul4(&mat_scale_z(0.72 + 0.28 * iris), &m0).0;
            (m0, m1)
        }
    };
    [m0, m1, id, id]
}

#[cfg(any(windows, test))]
fn nozzle_cap_pose(style: StyleKey, sx: f64, sy: f64, poses: &[[f64; 16]; 4]) -> Option<[f64; 16]> {
    let y_scaled = |y_canon: f64| ANCHOR_Y as f64 + (y_canon - ANCHOR_Y as f64) * sy;
    let id = mat_ident();
    let (parent, y_pos, rx, rz): (&[f64; 16], f64, f64, f64) = match style {
        StyleKey::Intake(_) => return None,
        StyleKey::Nozzle(JetNozzleStyle::F100) => (&poses[0], y_scaled(0.28), 0.472, 0.472),
        StyleKey::Nozzle(JetNozzleStyle::F100Feathered) => (&poses[0], y_scaled(0.29), 0.66, 0.66),
        StyleKey::Nozzle(JetNozzleStyle::F110) => (&poses[0], y_scaled(0.315), 0.66, 0.66),
        StyleKey::Nozzle(JetNozzleStyle::F404) => (&poses[0], y_scaled(0.356), 0.62, 0.62),
        StyleKey::Nozzle(JetNozzleStyle::Tf30) => (&poses[0], y_scaled(0.49), 0.53, 0.53),
        StyleKey::Nozzle(JetNozzleStyle::Ej200) => (&poses[0], y_scaled(0.30), 0.64, 0.64),
        StyleKey::Nozzle(JetNozzleStyle::J79) => (&poses[0], y_scaled(0.42), 0.68, 0.68),
        StyleKey::Nozzle(JetNozzleStyle::Rd33) => (&poses[0], y_scaled(0.336), 0.60, 0.60),
        StyleKey::Nozzle(JetNozzleStyle::R25) => (&poses[0], y_scaled(0.49), 0.51, 0.51),
        StyleKey::Nozzle(JetNozzleStyle::D30f6) => (&poses[0], y_scaled(0.357), 0.70, 0.70),
        StyleKey::Nozzle(JetNozzleStyle::Reverser) => (&id, y_scaled(0.06), 0.74, 0.74),
        StyleKey::Tvc(JetTvcStyle::Al31) => (&poses[1], y_scaled(0.334), 0.60, 0.60),
        StyleKey::Tvc(JetTvcStyle::Iz30) => (&poses[1], y_scaled(0.351), 0.60, 0.60),
        StyleKey::Tvc(JetTvcStyle::F119) => (&poses[1], y_scaled(0.455), 0.96, 0.45),
        StyleKey::Tvc(JetTvcStyle::F135) => {
            let sw = Swivel::new(sx, sy);
            (&poses[2], sw.b1 + (0.505 - 0.065) * sx, 0.625, 0.625)
        }
    };
    let local = [
        rx, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, rz, 0.0,
        0.0, y_pos, 0.0, 1.0,
    ];
    Some(mul4(&local, parent).0)
}

#[cfg(any(windows, test))]
fn scale_piece(raw: &[u8], style: StyleKey, sx: f64, sy: f64, moving: bool) -> Option<Vec<u8>> {
    if style == StyleKey::Tvc(JetTvcStyle::F135) {
        Swivel::new(sx, sy).scale_mesh(raw, moving)
    } else {
        scale_mesh_v7(raw, sx as f32, sy as f32, ANCHOR_Y)
    }
}

#[cfg(windows)]
pub(crate) use hooks::{drawn_nozzle_anchor, install, on_render_frame, on_world_reset, DrawnNozzleAnchor};

#[cfg(windows)]
mod hooks {
    use std::cell::RefCell;
    use std::collections::HashMap;
    #[cfg(feature = "standalone")]
    use std::ffi::c_void;
    use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
    use std::sync::{Arc, LazyLock, Mutex};

    use stormworks_core::hook::{get_orig, Original};
    use stormworks_core::memory::{readable, PTR_MIN};

    use super::{
        compute_poses, flex_tunnel_segment_count, flex_tunnel_segments, mat_ident, mul4,
        nozzle_cap_pose, nozzle_mount_mat, scale_mesh_v7, scale_piece, size_scales, style_files,
        transform_dir, transform_point, v_norm, Mat16, StyleKey, Swivel,
    };
    use crate::marks::JetTvcStyle;
    use crate::math::{v3, V3};
    use crate::game::editor::{
        def_name, editor_active, editor_vehicle, ptr_ok, ring, vehicle_bodies, vehicle_rope_links,
    };
    use crate::logging::log_line;
    use crate::memory::{read_u32_at, read_usize_at};
    use crate::modjet::{bridge, snap};
    use crate::modjet::catalog::{lookup, PartKind, PartSpec, SizeClass};
    use crate::offsets::{
        OFF_BODY_COMPONENTS, OFF_COMP_BODY, OFF_COMP_DEF, OFF_COMP_POS, OFF_DEF_MESH1,
        OFF_DEF_MIRROR,
    };
    use crate::rotor::bentblades::{load_block, loader_ok, uploaded, with_variant, OBJ_EVQ};
    use crate::rotor::blur::{Mesh1Draw, ORIGINAL_MESH0, ORIGINAL_MESH1};
    use crate::state::MODULE_BASE;

    const OFF_DEF_MESH_DATA: usize = 0x3A0;
    const OFF_DEF_MESH0: usize = 0x4E0;

    type LuaWorldDraw = unsafe extern "system" fn(
        usize, usize, usize, usize, usize, usize, usize, usize, usize, usize,
    ) -> usize;
    type EditorRopeCompat = unsafe extern "system" fn(usize, usize) -> u8;

    static ORIGINAL_LUA_WORLD_DRAW: Original<LuaWorldDraw> = Original::new();
    static ORIGINAL_ROPE_COMPAT: Original<EditorRopeCompat> = Original::new();

    struct MeshObj {
        block: usize,
        ready: AtomicBool,
    }

    impl MeshObj {
        unsafe fn load(scaled: &[u8], evq: usize) -> Option<Self> {
            let block = load_block(scaled, evq);
            (block >= PTR_MIN).then(|| Self { block, ready: AtomicBool::new(false) })
        }

        unsafe fn is_ready(&self) -> bool {
            if self.ready.load(Ordering::Relaxed) {
                return true;
            }
            if uploaded(self.block + OFF_DEF_MESH1) {
                self.ready.store(true, Ordering::Relaxed);
                return true;
            }
            false
        }
    }

    struct Kit {
        shroud: MeshObj,
        moving: [Option<MeshObj>; 4],
    }

    impl Kit {
        unsafe fn is_ready(&self) -> bool {
            self.shroud.is_ready() && self.moving.iter().flatten().all(|obj| obj.is_ready())
        }
    }

    #[derive(Clone, Copy)]
    struct PendingFlex {
        comp: usize,
        pa: [f64; 16],
        pb: [f64; 16],
        s: [f64; 3],
        epoch: u64,
        seen_ms: u64,
    }

    #[derive(Clone, Copy)]
    pub(crate) struct DrawnNozzleAnchor {
        pub body: usize,
        pub local_pos: V3,
        pub local_dir: V3,
        pub world_cur: V3,
        pub world_prev: V3,
        pub dir_cur: V3,
        pub dir_prev: V3,
        pub seen_ms: u64,
    }

    static LAST_EVQ: AtomicUsize = AtomicUsize::new(0);
    static FLEX_FRAME_EPOCH: AtomicU64 = AtomicU64::new(0);
    static KITS: LazyLock<Mutex<HashMap<(usize, StyleKey, u8), Option<Arc<Kit>>>>> =
        LazyLock::new(Default::default);
    static NOZZLE_CAPS: LazyLock<Mutex<HashMap<(usize, u8), Option<Arc<MeshObj>>>>> =
        LazyLock::new(Default::default);
    static FLEX_SEGS: LazyLock<Mutex<HashMap<(usize, SizeClass), Option<Arc<MeshObj>>>>> =
        LazyLock::new(Default::default);
    /// Same-frame handshake for Flex Duct pairs `(lo, hi)` so both ends always share one pass/tick.
    static FLEX_PENDING: LazyLock<Mutex<HashMap<(usize, usize), PendingFlex>>> =
        LazyLock::new(Default::default);
    /// Exact body-local + world `(cur, prev)` nozzle exit anchors captured during `lua_world_draw`.
    static DRAWN_NOZZLES: LazyLock<Mutex<HashMap<usize, DrawnNozzleAnchor>>> =
        LazyLock::new(Default::default);
    /// Cached workbench Flex Duct rope pairings `(veh, link_count, marks_gen, ts, map[comp -> (other, size, show)])`.
    static EDITOR_FLEX_CACHE: LazyLock<
        Mutex<(usize, usize, u64, u64, HashMap<usize, (usize, SizeClass, bool)>)>,
    > = LazyLock::new(|| Mutex::new((0, 0, 0, 0, HashMap::new())));

    pub(crate) fn on_render_frame() {
        FLEX_FRAME_EPOCH.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn drawn_nozzle_anchor(comp: usize) -> Option<DrawnNozzleAnchor> {
        let now = snap::now_ms();
        DRAWN_NOZZLES
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(&comp)
            .copied()
            .filter(|e| now.saturating_sub(e.seen_ms) <= 250)
    }

    fn to_body_local(m: &[f64; 16], d: V3) -> V3 {
        let r0 = v3(m[0], m[1], m[2]);
        let r1 = v3(m[4], m[5], m[6]);
        let r2 = v3(m[8], m[9], m[10]);
        v3(
            d.dot(r0) / r0.dot(r0).max(1e-12),
            d.dot(r1) / r1.dot(r1).max(1e-12),
            d.dot(r2) / r2.dot(r2).max(1e-12),
        )
    }

    unsafe fn record_drawn_nozzle(
        comp: usize,
        pos_cur: [f64; 3],
        dir_cur: [f64; 3],
        pos_prev: [f64; 3],
        dir_prev: [f64; 3],
    ) {
        let world_cur = v3(pos_cur[0], pos_cur[1], pos_cur[2]);
        let world_prev = v3(pos_prev[0], pos_prev[1], pos_prev[2]);
        let dc = v3(dir_cur[0], dir_cur[1], dir_cur[2]).norm();
        let dp = v3(dir_prev[0], dir_prev[1], dir_prev[2]).norm();
        if !world_cur.len().is_finite() || !dc.len().is_finite() || dc.len() < 1e-4 {
            return;
        }
        let body = if readable(comp + OFF_COMP_BODY, 8) { read_usize_at(comp + OFF_COMP_BODY) } else { 0 };
        let (anchor_body, local_pos, local_dir) = if body >= PTR_MIN {
            if let Some(m) = crate::game::flight::body_render_matrix(body) {
                let lp = to_body_local(&m, world_cur - v3(m[12], m[13], m[14]));
                let ld = to_body_local(&m, dc).norm();
                if lp.len().is_finite() && ld.len().is_finite() && ld.len() > 1e-4 {
                    (body, lp, ld)
                } else {
                    (0, V3::ZERO, V3::ZERO)
                }
            } else {
                (0, V3::ZERO, V3::ZERO)
            }
        } else {
            (0, V3::ZERO, V3::ZERO)
        };
        let now = snap::now_ms();
        let mut map = DRAWN_NOZZLES.lock().unwrap_or_else(|e| e.into_inner());
        if map.len() > 256 {
            map.retain(|_, v| now.saturating_sub(v.seen_ms) <= 1000);
        }
        map.insert(
            comp,
            DrawnNozzleAnchor {
                body: anchor_body,
                local_pos,
                local_dir,
                world_cur,
                world_prev,
                dir_cur: dc,
                dir_prev: dp,
                seen_ms: now,
            },
        );
    }

    pub(crate) fn on_world_reset() {
        LAST_EVQ.store(0, Ordering::Relaxed);
        FLEX_FRAME_EPOCH.store(0, Ordering::Relaxed);
        KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        FLEX_PENDING.lock().unwrap_or_else(|p| p.into_inner()).clear();
        DRAWN_NOZZLES.lock().unwrap_or_else(|p| p.into_inner()).clear();
        EDITOR_FLEX_CACHE.lock().unwrap_or_else(|p| p.into_inner()).4.clear();
    }

    #[cfg(feature = "standalone")]
    fn embedded_mesh(name: &str) -> Option<&'static [u8]> {
        Some(match name {
            "intake_pitot" => include_bytes!("../../assets/modjet/intake_pitot.mesh"),
            "intake_pitot_m0" => include_bytes!("../../assets/modjet/intake_pitot_m0.mesh"),
            "intake_cone" => include_bytes!("../../assets/modjet/intake_cone.mesh"),
            "intake_cone_m0" => include_bytes!("../../assets/modjet/intake_cone_m0.mesh"),
            "intake_ramp" => include_bytes!("../../assets/modjet/intake_ramp.mesh"),
            "intake_ramp_m0" => include_bytes!("../../assets/modjet/intake_ramp_m0.mesh"),
            "intake_dsi" => include_bytes!("../../assets/modjet/intake_dsi.mesh"),
            "nozzle_f100" => include_bytes!("../../assets/modjet/nozzle_f100.mesh"),
            "nozzle_f100_m0" => include_bytes!("../../assets/modjet/nozzle_f100_m0.mesh"),
            "nozzle_f100f" => include_bytes!("../../assets/modjet/nozzle_f100f.mesh"),
            "nozzle_f100f_m0" => include_bytes!("../../assets/modjet/nozzle_f100f_m0.mesh"),
            "nozzle_f110" => include_bytes!("../../assets/modjet/nozzle_f110.mesh"),
            "nozzle_f110_m0" => include_bytes!("../../assets/modjet/nozzle_f110_m0.mesh"),
            "nozzle_f404" => include_bytes!("../../assets/modjet/nozzle_f404.mesh"),
            "nozzle_f404_m0" => include_bytes!("../../assets/modjet/nozzle_f404_m0.mesh"),
            "nozzle_tf30" => include_bytes!("../../assets/modjet/nozzle_tf30.mesh"),
            "nozzle_tf30_m0" => include_bytes!("../../assets/modjet/nozzle_tf30_m0.mesh"),
            "nozzle_ej200" => include_bytes!("../../assets/modjet/nozzle_ej200.mesh"),
            "nozzle_ej200_m0" => include_bytes!("../../assets/modjet/nozzle_ej200_m0.mesh"),
            "nozzle_j79" => include_bytes!("../../assets/modjet/nozzle_j79.mesh"),
            "nozzle_j79_m0" => include_bytes!("../../assets/modjet/nozzle_j79_m0.mesh"),
            "nozzle_rev" => include_bytes!("../../assets/modjet/nozzle_rev.mesh"),
            "nozzle_rev_m0" => include_bytes!("../../assets/modjet/nozzle_rev_m0.mesh"),
            "nozzle_rev_m1" => include_bytes!("../../assets/modjet/nozzle_rev_m1.mesh"),
            "nozzle_al31" => include_bytes!("../../assets/modjet/nozzle_al31.mesh"),
            "nozzle_al31_m0" => include_bytes!("../../assets/modjet/nozzle_al31_m0.mesh"),
            "nozzle_al31_m1" => include_bytes!("../../assets/modjet/nozzle_al31_m1.mesh"),
            "nozzle_f119" => include_bytes!("../../assets/modjet/nozzle_f119.mesh"),
            "nozzle_f119_m0" => include_bytes!("../../assets/modjet/nozzle_f119_m0.mesh"),
            "nozzle_f119_m1" => include_bytes!("../../assets/modjet/nozzle_f119_m1.mesh"),
            "nozzle_f135" => include_bytes!("../../assets/modjet/nozzle_f135.mesh"),
            "nozzle_f135_m0" => include_bytes!("../../assets/modjet/nozzle_f135_m0.mesh"),
            "nozzle_f135_m1" => include_bytes!("../../assets/modjet/nozzle_f135_m1.mesh"),
            "nozzle_rd33" => include_bytes!("../../assets/modjet/nozzle_rd33.mesh"),
            "nozzle_rd33_m0" => include_bytes!("../../assets/modjet/nozzle_rd33_m0.mesh"),
            "nozzle_r25" => include_bytes!("../../assets/modjet/nozzle_r25.mesh"),
            "nozzle_r25_m0" => include_bytes!("../../assets/modjet/nozzle_r25_m0.mesh"),
            "nozzle_d30f6" => include_bytes!("../../assets/modjet/nozzle_d30f6.mesh"),
            "nozzle_d30f6_m0" => include_bytes!("../../assets/modjet/nozzle_d30f6_m0.mesh"),
            "nozzle_iz30" => include_bytes!("../../assets/modjet/nozzle_iz30.mesh"),
            "nozzle_iz30_m0" => include_bytes!("../../assets/modjet/nozzle_iz30_m0.mesh"),
            "nozzle_iz30_m1" => include_bytes!("../../assets/modjet/nozzle_iz30_m1.mesh"),
            "nozzle_f135_m2" => include_bytes!("../../assets/modjet/nozzle_f135_m2.mesh"),
            "nozzle_f135_m3" => include_bytes!("../../assets/modjet/nozzle_f135_m3.mesh"),
            "flex_duct_seg" => include_bytes!("../../assets/modjet/flex_duct_seg.mesh"),
            "nozzle_cap" => include_bytes!("../../assets/modjet/nozzle_cap.mesh"),
            _ => return None,
        })
    }

    fn read_asset(name: &str) -> Option<Vec<u8>> {
        #[cfg(feature = "standalone")]
        {
            embedded_mesh(name).map(|b| b.to_vec())
        }
        #[cfg(not(feature = "standalone"))]
        {
            swml::assets::read(&format!("modjet/{name}.mesh"))
        }
    }

    thread_local! {
        static DEF_SPEC_CACHE: RefCell<HashMap<usize, Option<&'static PartSpec>>> = RefCell::new(HashMap::new());
    }

    // Definitions are immutable. Cache negative lookups too, but retry failed memory reads.
    unsafe fn def_spec(variant: usize) -> Option<&'static PartSpec> {
        if variant < PTR_MIN {
            return None;
        }
        DEF_SPEC_CACHE.with(|cache| {
            if let Some(&spec) = cache.borrow().get(&variant) {
                return spec;
            }
            if !readable(variant, 8) {
                return None;
            }
            let spec = lookup(&def_name(variant)?);
            let mut cache = cache.borrow_mut();
            if cache.len() >= 4096 {
                cache.clear();
            }
            cache.insert(variant, spec);
            spec
        })
    }

    unsafe fn def_evq(base: usize) -> Option<usize> {
        for off in [OFF_DEF_MESH0 + OBJ_EVQ, OFF_DEF_MESH_DATA + OBJ_EVQ] {
            if readable(base + off, 8) {
                let evq = read_usize_at(base + off);
                if evq >= PTR_MIN {
                    return Some(evq);
                }
            }
        }
        None
    }

    unsafe fn get_or_load_kit(evq: usize, style: StyleKey, width_voxels: u8) -> Option<Arc<Kit>> {
        let prev = LAST_EVQ.load(Ordering::Relaxed);
        if prev != evq {
            LAST_EVQ.store(evq, Ordering::Relaxed);
            KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        if let Some(entry) = KITS.lock().unwrap_or_else(|p| p.into_inner()).get(&(evq, style, width_voxels)) {
            return entry.clone();
        }
        if !loader_ok() {
            return None;
        }
        let (sx, sy) = size_scales(style, width_voxels);
        let (f_shroud, files) = style_files(style);
        let built = (|| -> Option<Arc<Kit>> {
            let load = |name: &str, moving: bool| {
                let raw = read_asset(name)?;
                let scaled = scale_piece(&raw, style, sx, sy, moving)?;
                MeshObj::load(&scaled, evq)
            };
            let shroud = load(f_shroud, false)?;
            let mut moving = [None, None, None, None];
            for (slot, file) in moving.iter_mut().zip(files) {
                if let Some(name) = file {
                    *slot = Some(load(name, true)?);
                }
            }
            Some(Arc::new(Kit { shroud, moving }))
        })();
        if built.is_none() {
            log_line(&format!("modjet draw: failed to load kit {style:?} w={width_voxels}"));
        }
        KITS.lock().unwrap_or_else(|p| p.into_inner()).insert((evq, style, width_voxels), built.clone());
        built
    }

    unsafe fn get_or_load_nozzle_cap(evq: usize, width_voxels: u8) -> Option<Arc<MeshObj>> {
        let prev = LAST_EVQ.load(Ordering::Relaxed);
        if prev != evq {
            LAST_EVQ.store(evq, Ordering::Relaxed);
            KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        if let Some(entry) = NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).get(&(evq, width_voxels)) {
            return entry.clone();
        }
        if !loader_ok() {
            return None;
        }
        let sx = width_voxels as f32 / 3.0;
        let built = (|| -> Option<Arc<MeshObj>> {
            let raw = read_asset("nozzle_cap")?;
            let scaled = scale_mesh_v7(&raw, sx, sx.min(1.0), 0.0)?;
            Some(Arc::new(MeshObj::load(&scaled, evq)?))
        })();
        NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).insert((evq, width_voxels), built.clone());
        built
    }

    unsafe fn get_or_load_flex_seg(evq: usize, size: SizeClass) -> Option<Arc<MeshObj>> {
        let prev = LAST_EVQ.load(Ordering::Relaxed);
        if prev != evq {
            LAST_EVQ.store(evq, Ordering::Relaxed);
            KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            NOZZLE_CAPS.lock().unwrap_or_else(|p| p.into_inner()).clear();
            FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        if let Some(entry) = FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).get(&(evq, size)) {
            return entry.clone();
        }
        if !loader_ok() {
            return None;
        }
        let sx = size.width_voxels() as f32 / 3.0;
        let built = (|| -> Option<Arc<MeshObj>> {
            let raw = read_asset("flex_duct_seg")?;
            let scaled = scale_mesh_v7(&raw, sx, 1.0, 0.0)?;
            Some(Arc::new(MeshObj::load(&scaled, evq)?))
        })();
        FLEX_SEGS.lock().unwrap_or_else(|p| p.into_inner()).insert((evq, size), built.clone());
        built
    }

    /// Look up workbench Flex Duct pairing for primary endpoint `comp_a` (refreshed every ~200 ms or on marks change).
    unsafe fn editor_flex_link_for(comp_a: usize) -> Option<(usize, SizeClass, bool)> {
        let veh = editor_vehicle();
        if veh == 0 {
            return None;
        }
        let now = snap::now_ms();
        let marks_gen = crate::marks::GEN.load(Ordering::Relaxed);
        let links = vehicle_rope_links(veh);
        let link_n = links.len();
        {
            let cache = EDITOR_FLEX_CACHE.lock().unwrap_or_else(|p| p.into_inner());
            if cache.0 == veh && cache.1 == link_n && cache.2 == marks_gen && now.saturating_sub(cache.3) < 200 {
                return cache.4.get(&comp_a).copied();
            }
        }
        let mut by_pos: HashMap<[i32; 3], Vec<(usize, SizeClass, bool)>> = HashMap::new();
        if let Some(bodies) = vehicle_bodies(veh) {
            for body in bodies {
                let Some(comps) = ring(body + OFF_BODY_COMPONENTS, 1 << 20) else { continue };
                for c in comps {
                    if !ptr_ok(c, OFF_COMP_DEF + 8) {
                        continue;
                    }
                    let def = read_usize_at(c + OFF_COMP_DEF);
                    let Some(spec) = def_spec(def) else { continue };
                    if spec.kind != PartKind::FlexDuct {
                        continue;
                    }
                    let p = |o: usize| read_u32_at(c + o) as i32;
                    let pos = [p(OFF_COMP_POS), p(OFF_COMP_POS + 4), p(OFF_COMP_POS + 8)];
                    let hide = crate::marks::get(c).and_then(|m| m.jet).is_some_and(|j| j.hide_tunnel);
                    by_pos.entry(pos).or_default().push((c, spec.size, !hide));
                }
            }
        }
        let mut used = std::collections::HashSet::new();
        let mut map = HashMap::new();
        for (p0, p1) in links {
            let (Some(l0), Some(l1)) = (by_pos.get(&p0), by_pos.get(&p1)) else { continue };
            let Some(&(a, sa, show_a)) = l0.iter().find(|&&(c, _, _)| !used.contains(&c)) else { continue };
            let Some(&(b, sb, show_b)) = l1.iter().find(|&&(c, _, _)| c != a && !used.contains(&c)) else { continue };
            if sa != sb {
                continue;
            }
            used.insert(a);
            used.insert(b);
            let show = show_a && show_b;
            map.insert(a, (b, sa, show));
            map.insert(b, (a, sa, show));
        }
        let res = map.get(&comp_a).copied();
        *EDITOR_FLEX_CACHE.lock().unwrap_or_else(|p| p.into_inner()) = (veh, link_n, marks_gen, now, map);
        res
    }

    fn collar_pose(m: &[f64; 16], s: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let dir_y = [m[4] * s[1], m[5] * s[1], m[6] * s[1]];
        let ly = (dir_y[0] * dir_y[0] + dir_y[1] * dir_y[1] + dir_y[2] * dir_y[2]).sqrt();
        let dy = if ly > 1e-12 { [dir_y[0] / ly, dir_y[1] / ly, dir_y[2] / ly] } else { [0.0, 1.0, 0.0] };
        let center = [m[12], m[13], m[14]];
        let rx = [m[0] * s[0], m[1] * s[0], m[2] * s[0]];
        (center, dy, rx)
    }

    fn facing_end(center: [f64; 3], axis: [f64; 3], sign: f64) -> ([f64; 3], [f64; 3]) {
        let d = [axis[0] * sign, axis[1] * sign, axis[2] * sign];
        // Tuck 2 cm inside the 0.125 m collar rim so the end bellows ring seats flush without gaps.
        ([center[0] + d[0] * 0.105, center[1] + d[1] * 0.105, center[2] + d[2] * 0.105], d)
    }

    unsafe fn mesh1_fn() -> Option<Mesh1Draw> {
        if let Some(f) = get_orig(&ORIGINAL_MESH1) {
            return Some(f);
        }
        let rva = stormworks_core::addrs::get().draw_def_mesh1?;
        let base = MODULE_BASE.load(Ordering::Relaxed);
        (base != 0).then(|| std::mem::transmute::<usize, Mesh1Draw>(base + rva))
    }

    unsafe fn mesh0_fn() -> Option<Mesh1Draw> {
        if let Some(f) = get_orig(&ORIGINAL_MESH0) {
            return Some(f);
        }
        let rva = stormworks_core::addrs::get().draw_def_mesh0?;
        let base = MODULE_BASE.load(Ordering::Relaxed);
        (base != 0).then(|| std::mem::transmute::<usize, Mesh1Draw>(base + rva))
    }

    /// Mirror signs `[sx, sy, sz]` (`±1.0`) from `variant + OFF_DEF_MIRROR`.
    unsafe fn mirror_signs(variant: usize) -> [f64; 3] {
        if !readable(variant + OFF_DEF_MIRROR, 1) {
            return [1.0, 1.0, 1.0];
        }
        let bits = *((variant + OFF_DEF_MIRROR) as *const u8);
        [1u8, 2, 4].map(|b| if bits & b != 0 { -1.0 } else { 1.0 })
    }

    fn mirrored(m: &[f64; 16], s: [f64; 3]) -> [f64; 16] {
        std::array::from_fn(|k| if k < 12 { m[k] * s[k / 4] } else { m[k] })
    }

    fn placed(local: &[f64; 16], part: &[f64; 16], s: [f64; 3]) -> Mat16 {
        if s == [1.0, 1.0, 1.0] {
            mul4(local, part)
        } else {
            let p_m = mirrored(part, s);
            let w = mul4(local, &p_m).0;
            Mat16(mirrored(&w, s))
        }
    }

    #[allow(clippy::too_many_arguments)]
    unsafe fn handle_draw(
        c: usize,
        ctx: usize,
        ma: usize,
        mb: usize,
        a8: usize,
        a10: usize,
    ) -> Option<usize> {
        if c < PTR_MIN || ctx < PTR_MIN || ma < PTR_MIN || mb < PTR_MIN {
            return None;
        }
        // The draw callback supplies a live component. Reject unrelated definitions before probing matrices.
        let variant = read_usize_at(c + OFF_COMP_DEF);
        let spec = def_spec(variant)?;
        let _cache = crate::memory::RegionCacheScope::new();
        if !readable(c + 8, 0x64) || !readable(ma, 128) || !readable(mb, 128) {
            return None;
        }

        let q = ctx + 8;
        let ov = a10 as u32;
        let (p5, p6, p7) = if (a8 & 0xFF) != 0 {
            let p = (&ov as *const u32) as usize;
            (p, p, p)
        } else {
            (c + 0x60, c + 0x64, c + 0x68)
        };
        let a9_flag = usize::from(read_u32_at(c + 8) > read_u32_at(c + 12));

        match spec.kind {
            PartKind::Intake | PartKind::NozzleVar | PartKind::NozzleTvc => {
                let mark = crate::marks::get(c).and_then(|m| m.jet).unwrap_or_default();
                let style = match spec.kind {
                    PartKind::Intake => StyleKey::Intake(mark.intake),
                    PartKind::NozzleVar => StyleKey::Nozzle(mark.nozzle_style),
                    PartKind::NozzleTvc => StyleKey::Tvc(mark.tvc_style),
                    _ => unreachable!(),
                };
                let width_voxels = if spec.kind.is_nozzle() {
                    spec.size.nozzle_width_voxels(mark.nozzle_size_extra)
                } else {
                    spec.size.width_voxels() as u8
                };
                let base = read_usize_at(variant);
                let evq = if base >= PTR_MIN { def_evq(base) } else { None };
                let kit = evq.and_then(|e| get_or_load_kit(e, style, width_voxels));
                if let Some(kit) = kit.filter(|k| k.is_ready()) {
                    let draw1 = mesh1_fn()?;
                    let pa = (ma as *const [f64; 16]).read_unaligned();
                    let pb = (mb as *const [f64; 16]).read_unaligned();
                    let s = mirror_signs(variant);
                    let (sx, sy) = size_scales(style, width_voxels);
                    let anim = if editor_active() { None } else { bridge::part_anim_live(c) };
                    let poses = compute_poses(style, sx, sy, anim);
                    let mount = if spec.kind.is_nozzle() {
                        let off = mark.nozzle_offset_m();
                        nozzle_mount_mat(
                            [off[0] as f64, off[1] as f64, off[2] as f64],
                            (mark.nozzle_cant_pitch_deg() as f64).to_radians(),
                            (mark.nozzle_cant_yaw_deg() as f64).to_radians(),
                        )
                    } else {
                        mat_ident()
                    };

                    let draw_piece = |obj: &MeshObj, loc: &[f64; 16]| {
                        let loc_m = mul4(loc, &mount).0;
                        let wa = placed(&loc_m, &pa, s);
                        let wb = placed(&loc_m, &pb, s);
                        let _ = with_variant(variant, obj.block, |v| {
                            draw1(
                                v,
                                q,
                                (&wa as *const Mat16) as usize,
                                (&wb as *const Mat16) as usize,
                                p5,
                                p6,
                                p7,
                                0,
                                a9_flag,
                            )
                        });
                    };

                    draw_piece(&kit.shroud, &mat_ident());
                    for (piece, pose) in kit.moving.iter().zip(&poses) {
                        if let Some(obj) = piece {
                            draw_piece(obj, pose);
                        }
                    }
                    if spec.kind.is_nozzle() && mark.nozzle_cap_enabled() {
                        if let Some(cap_pose) = nozzle_cap_pose(style, sx, sy, &poses) {
                            if let Some(cap) = evq.and_then(|e| get_or_load_nozzle_cap(e, width_voxels)).filter(|c| c.is_ready()) {
                                draw_piece(&cap, &cap_pose);
                            }
                        }
                    }
                    if spec.kind.is_nozzle() && !editor_active() {
                        let (exit_y, exit_loc) = match style {
                            StyleKey::Tvc(JetTvcStyle::F135) => (Swivel::new(sx, sy).exit, poses[2]),
                            StyleKey::Tvc(_) => (SizeClass::nozzle_exit_y_for_width(width_voxels), poses[0]),
                            _ => (SizeClass::nozzle_exit_y_for_width(width_voxels), mat_ident()),
                        };
                        let loc_m = mul4(&exit_loc, &mount).0;
                        let wa = placed(&loc_m, &pa, s).0;
                        let wb = placed(&loc_m, &pb, s).0;
                        let exit_pt = [0.0, exit_y, 0.0];
                        record_drawn_nozzle(
                            c,
                            transform_point(exit_pt, &wa),
                            v_norm(transform_dir([0.0, 1.0, 0.0], &wa)),
                            transform_point(exit_pt, &wb),
                            v_norm(transform_dir([0.0, 1.0, 0.0], &wb)),
                        );
                    }
                    return Some(0);
                }
                // While uploading (first 1-2 frames): draw preview mesh_0 in editor, else let orig run.
                if editor_active() {
                    let draw0 = mesh0_fn()?;
                    draw0(variant, q, ma, mb, p5, p6, p7, 0, a9_flag);
                    return Some(0);
                }
                None
            }
            PartKind::FlexDuct => {
                let pa = (ma as *const [f64; 16]).read_unaligned();
                let pb = (mb as *const [f64; 16]).read_unaligned();
                let s = mirror_signs(variant);
                let now = snap::now_ms();
                let in_editor = editor_active();
                let partner = if in_editor {
                    editor_flex_link_for(c)
                } else {
                    snap::local_tunnel_partner(c)
                };
                // Draw on whichever collar arrives second in the same render frame/pass so both
                // ends always come from the exact same simulation tick (zero velocity stretch).
                let other_pose = partner.and_then(|(other, _, show)| {
                    if !show {
                        return None;
                    }
                    let key = if c <= other { (c, other) } else { (other, c) };
                    let epoch = FLEX_FRAME_EPOCH.load(Ordering::Relaxed);
                    let mut pending = FLEX_PENDING.lock().unwrap_or_else(|p| p.into_inner());
                    if pending.len() > 512 {
                        pending.retain(|_, v| now.saturating_sub(v.seen_ms) <= 500);
                    }
                    let ready = pending.get(&key).is_some_and(|e| {
                        e.comp == other && (in_editor || e.epoch == epoch) && now.saturating_sub(e.seen_ms) <= 100
                    });
                    if ready {
                        pending.remove(&key)
                    } else {
                        pending.insert(key, PendingFlex { comp: c, pa, pb, s, epoch, seen_ms: now });
                        None
                    }
                });
                if let (Some((_, size, true)), Some(other)) = (partner, other_pose) {
                    let (pa_b, pb_b, s_b) = (other.pa, other.pb, other.s);
                    let base = read_usize_at(variant);
                    let evq = if base >= PTR_MIN { def_evq(base) } else { None };
                    if let (Some(seg), Some(draw1)) = (evq.and_then(|e| get_or_load_flex_seg(e, size)), mesh1_fn()) {
                        if seg.is_ready() {
                            let (ca0, ya0, rx_a0) = collar_pose(&pa, s);
                            let (cb0, yb0, _) = collar_pose(&pa_b, s_b);
                            let (ca1, ya1, rx_a1) = collar_pose(&pb, s);
                            let (cb1, yb1, _) = collar_pose(&pb_b, s_b);
                            let chord = [cb1[0] - ca1[0], cb1[1] - ca1[1], cb1[2] - ca1[2]];
                            let sa_dir = if ya1[0] * chord[0] + ya1[1] * chord[1] + ya1[2] * chord[2] >= 0.0 { 1.0 } else { -1.0 };
                            let sb_dir = if yb1[0] * chord[0] + yb1[1] * chord[1] + yb1[2] * chord[2] <= 0.0 { 1.0 } else { -1.0 };
                            let (end_a0, dir_a0) = facing_end(ca0, ya0, sa_dir);
                            let (end_b0, dir_b0) = facing_end(cb0, yb0, sb_dir);
                            let (end_a1, dir_a1) = facing_end(ca1, ya1, sa_dir);
                            let (end_b1, dir_b1) = facing_end(cb1, yb1, sb_dir);
                            let d1 = [end_b1[0] - end_a1[0], end_b1[1] - end_a1[1], end_b1[2] - end_a1[2]];
                            let dist = (d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2]).sqrt();
                            let n = flex_tunnel_segment_count(dist, size);
                            let flip_x = s[0] * s[1] * s[2] < 0.0;
                            let segs_a = flex_tunnel_segments(end_a0, dir_a0, rx_a0, end_b0, dir_b0, n, flip_x);
                            let segs_b = flex_tunnel_segments(end_a1, dir_a1, rx_a1, end_b1, dir_b1, n, flip_x);
                            for (ma_seg, mb_seg) in segs_a.into_iter().zip(segs_b) {
                                let wa = Mat16(ma_seg);
                                let wb = Mat16(mb_seg);
                                let _ = with_variant(variant, seg.block, |v| {
                                    draw1(
                                        v,
                                        q,
                                        (&wa as *const Mat16) as usize,
                                        (&wb as *const Mat16) as usize,
                                        p5,
                                        p6,
                                        p7,
                                        0,
                                        a9_flag,
                                    )
                                });
                            }
                        }
                    }
                }
                // Let the game still draw the Flex Duct collar itself.
                None
            }
            PartKind::Fan | PartKind::Compressor | PartKind::Turbine | PartKind::Pto => {
                // In the workbench editor, `lua_world_draw` skips `onRender()`, so draw native `mesh_0`.
                if editor_active() {
                    let draw0 = mesh0_fn()?;
                    draw0(variant, q, ma, mb, p5, p6, p7, 0, a9_flag);
                    return Some(0);
                }
                None
            }
            _ => None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    unsafe extern "system" fn lua_world_draw_detour(
        c: usize,
        ctx: usize,
        ma: usize,
        mb: usize,
        a5: usize,
        a6: usize,
        a7: usize,
        a8: usize,
        a9: usize,
        a10: usize,
    ) -> usize {
        if let Ok(Some(ret)) = std::panic::catch_unwind(|| handle_draw(c, ctx, ma, mb, a8, a10)) {
            return ret;
        }
        match get_orig(&ORIGINAL_LUA_WORLD_DRAW) {
            Some(orig) => orig(c, ctx, ma, mb, a5, a6, a7, a8, a9, a10),
            None => 0,
        }
    }

    unsafe fn flex_duct_size(comp: usize) -> Option<SizeClass> {
        if comp < PTR_MIN || !readable(comp + OFF_COMP_DEF, 8) {
            return None;
        }
        let spec = def_spec(read_usize_at(comp + OFF_COMP_DEF))?;
        (spec.kind == PartKind::FlexDuct).then_some(spec.size)
    }

    /// Allow workbench Rope (`type == 8`) links strictly between two Flex Ducts of the same size.
    unsafe extern "system" fn editor_rope_compat_detour(comp_a: usize, comp_b: usize) -> u8 {
        if comp_a == 0 || comp_b == 0 || comp_a == comp_b {
            return 0;
        }
        let pair = std::panic::catch_unwind(|| (flex_duct_size(comp_a), flex_duct_size(comp_b)));
        if let Ok((sa, sb)) = pair {
            if sa.is_some() || sb.is_some() {
                return u8::from(sa == sb);
            }
        }
        match get_orig(&ORIGINAL_ROPE_COMPAT) {
            Some(orig) => orig(comp_a, comp_b),
            None => 0,
        }
    }

    pub(crate) unsafe fn install(base: usize) {
        if let Some(rva) = stormworks_core::addrs::get().editor_rope_compat {
            #[cfg(feature = "standalone")]
            {
                match crate::hook::install_rva(
                    "editor_rope_compat",
                    base,
                    Some(rva),
                    editor_rope_compat_detour as *mut c_void,
                    &ORIGINAL_ROPE_COMPAT,
                ) {
                    Ok(at) => log_line(&format!("modjet flex rope compat hook installed ({at:#x})")),
                    Err(e) => log_line(&format!("modjet flex rope compat: {e}")),
                }
            }
            #[cfg(not(feature = "standalone"))]
            {
                let at = base + rva;
                if crate::hook::verify(at, &[])
                    && swml::hook_address!(at, editor_rope_compat_detour, ORIGINAL_ROPE_COMPAT)
                {
                    log_line(&format!("modjet flex rope compat hook installed ({at:#x})"));
                } else {
                    log_line(&format!("modjet flex rope compat: SWML hook failed at {at:#x}"));
                }
            }
        } else {
            log_line("modjet flex rope compat: editor_rope_compat not resolved; Flex Duct Rope linking disabled");
        }

        let Some(rva) = stormworks_core::addrs::get().lua_world_draw else {
            log_line("modjet draw: lua_world_draw not resolved; custom intake/nozzle styles disabled");
            return;
        };
        #[cfg(feature = "standalone")]
        {
            match crate::hook::install_rva(
                "lua_world_draw",
                base,
                Some(rva),
                lua_world_draw_detour as *mut c_void,
                &ORIGINAL_LUA_WORLD_DRAW,
            ) {
                Ok(at) => log_line(&format!("modjet draw hook installed ({at:#x})")),
                Err(e) => log_line(&format!("modjet draw: {e}")),
            }
        }
        #[cfg(not(feature = "standalone"))]
        {
            let at = base + rva;
            if crate::hook::verify(at, &[])
                && swml::hook_address!(at, lua_world_draw_detour, ORIGINAL_LUA_WORLD_DRAW)
            {
                log_line(&format!("modjet draw hook installed ({at:#x})"));
            } else {
                log_line(&format!("modjet draw: SWML hook failed at {at:#x}"));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rotor::bladebend::{Mesh, Sub, Vert};

    fn near(a: [f64; 3], b: [f64; 3], tol: f64) {
        let dist = (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt();
        assert!(dist < tol, "{a:?} vs {b:?}: distance {dist}");
    }

    #[test]
    fn axis_rotations_match_row_vector_convention() {
        for a in [-1.4, 0.0, 0.7] {
            for (axis, expected) in [
                ([1.0, 0.0, 0.0], mat_rot_x(a)),
                ([0.0, 1.0, 0.0], mat_rot_y(a)),
                ([0.0, 0.0, 1.0], mat_rot_z(a)),
            ] {
                near(transform_pt([1.0, 2.0, 3.0], &mat_rot_axis(axis, a)),
                     transform_pt([1.0, 2.0, 3.0], &expected), 1e-12);
            }
        }
    }

    const SIZES: [SizeClass; 3] = [SizeClass::Small, SizeClass::Medium, SizeClass::Large];

    #[test]
    fn swivel_scaling_preserves_circular_bearings_exit_and_bounds() {
        let (s, c) = (ALPHA as f32).sin_cos();
        let b1 = Y_B1 as f32;
        let positions = [
            [0.0, b1, 0.0], [0.0, Y_EXIT as f32, 0.0], [0.0, 0.18, 0.3],
            [0.3 * c, 0.18 - 0.3 * s, 0.0], [-0.3 * c, 0.18 + 0.3 * s, 0.0],
            [0.0, ANCHOR_Y, 0.0],
        ];
        let raw = bladebend::write(&Mesh {
            verts: positions.map(|pos| Vert { pos, rgba: [255; 4], normal: [0.0, 1.0, 0.0] }).to_vec(),
            indices: vec![0, 1, 2, 0, 3, 4, 0, 2, 5],
            subs: vec![Sub { first: 0, count: 9, flags: [0, 0], aabb: [-0.3*c, ANCHOR_Y, 0.0, 0.3*c, Y_EXIT as f32, 0.3], tail: vec![0; 16] }],
        }).unwrap();
        for (size, exit) in SIZES.into_iter().zip([0.375, 0.625, 0.875]) {
            let (sx, sy) = nozzle_scales(size);
            let duct = Swivel::new(sx, sy);
            let shroud = bladebend::parse(&duct.scale_mesh(&raw, false).unwrap()).unwrap();
            let rings = bladebend::parse(&duct.scale_mesh(&raw, true).unwrap()).unwrap();
            assert_eq!(shroud.verts[5].pos[1], ANCHOR_Y);
            assert!((shroud.verts[0].pos[1] as f64 - duct.b1).abs() < 1e-6);
            assert!((rings.verts[0].pos[1] as f64 - duct.b1).abs() < 1e-6);
            assert!((rings.verts[1].pos[1] - exit).abs() < 1e-6);
            assert!((rings.subs[0].aabb[4] - exit).abs() < 1e-6);
            let center = duct.centers()[1];
            for v in &rings.verts[2..5] {
                let r = (0..3).map(|i| (v.pos[i] as f64 - center[i]).powi(2)).sum::<f64>().sqrt();
                assert!((r - 0.30 * sx).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn swivel_bearing_circles_coincide_throughout_travel() {
        for size in SIZES {
            let (sx, sy) = nozzle_scales(size);
            let duct = Swivel::new(sx, sy);
            for deg in [-90.0_f64, -30.0, 0.0, 30.0, 45.0, 60.0, 90.0] {
                for yaw in [-0.35_f64, 0.0, 0.25] {
                    let pitch = deg.to_radians();
                    let (t1, phi) = Swivel::angles(pitch, yaw);
                    let [m0, m1, m2] = duct.rings(pitch, yaw);
                    let [p1, p2, p3] = duct.centers();
                    for (center, tilt, angle, outer, inner) in [
                        (p1, 0.0, t1, mat_ident(), m0),
                        (p2, ALPHA, phi, m0, m1),
                        (p3, -ALPHA, -phi, m1, m2),
                    ] {
                        near(transform_pt(center, &inner), transform_pt(center, &outer), 1e-9);
                        let (s, c) = tilt.sin_cos();
                        let radius = 0.32 * sx;
                        let circle = |a: f64| {
                            let (sin, cos) = a.sin_cos();
                            [radius * cos * c, center[1] - radius * cos * s, -radius * sin]
                        };
                        // Material points slide along the common circle by the relative bearing angle.
                        for i in 0..64 {
                            let a = std::f64::consts::TAU * i as f64 / 64.0;
                            near(transform_pt(circle(a), &inner), transform_pt(circle(a + angle), &outer), 1e-9);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn swivel_points_iris_and_plume_along_commanded_direction() {
        for w in 1u8..=7 {
            let (sx, sy) = nozzle_scales_w(w);
            let duct = Swivel::new(sx, sy);
            near(f135_exit(w, 0.0, 0.0), [0.0, duct.exit, 0.0], 1e-12);
            for deg in [-90.0_f64, -30.0, 0.0, 30.0, 45.0, 60.0, 90.0] {
                for yaw in [-0.35_f64, 0.0, 0.25] {
                    let pitch = deg.to_radians();
                    let (sp, cp) = pitch.sin_cos();
                    let [_, _, m2, iris] = compute_poses(
                        StyleKey::Tvc(JetTvcStyle::F135), sx, sy, Some([pitch, yaw, 0.5, 0.0]),
                    );
                    let dir = [m2[4], m2[5], m2[6]];
                    near(dir, [yaw.sin() * cp, yaw.cos() * cp, sp], 1e-5);
                    let exit = f135_exit(w, pitch, yaw);
                    near(transform_pt([0.0, duct.exit, 0.0], &iris), exit, 1e-9);
                    near(transform_pt([0.1, duct.exit, 0.0], &iris),
                         transform_pt([0.091, duct.exit, 0.0], &m2), 1e-9);
                    if deg == 90.0 {
                        assert!(exit[2] > 0.20 * sx && exit[1] < duct.exit);
                    }
                }
            }
        }
    }

    #[test]
    fn scale_mesh_v7_scales_about_anchor_and_renormalizes() {
        let m = Mesh {
            verts: vec![
                Vert { pos: [0.3, -0.125, 0.0], rgba: [255; 4], normal: [0.6, 0.8, 0.0] },
                Vert { pos: [0.0, 0.625, 0.3], rgba: [255; 4], normal: [0.0, 0.0, 1.0] },
                Vert { pos: [-0.3, 0.25, -0.3], rgba: [255; 4], normal: [0.0, 1.0, 0.0] },
            ],
            indices: vec![0, 1, 2],
            subs: vec![Sub {
                first: 0,
                count: 3,
                flags: [0, 0],
                aabb: [-0.3, -0.125, -0.3, 0.3, 0.625, 0.3],
                tail: vec![0; 16],
            }],
        };
        let raw = bladebend::write(&m).unwrap();
        let scaled = scale_mesh_v7(&raw, 1.0 / 3.0, 2.0 / 3.0, ANCHOR_Y).unwrap();
        let parsed = bladebend::parse(&scaled).unwrap();
        // Vertex at anchor_y stays pinned at -0.125; exit 0.625 maps to -0.125 + 0.75*(2/3) = 0.375.
        assert!((parsed.verts[0].pos[0] - 0.1).abs() < 1e-5);
        assert!((parsed.verts[0].pos[1] - ANCHOR_Y).abs() < 1e-5);
        assert!((parsed.verts[1].pos[1] - 0.375).abs() < 1e-5);
        assert!((parsed.verts[1].pos[2] - 0.1).abs() < 1e-5);
        // Normal length stays 1.0 and winding (indices) is preserved untouched.
        let n0 = parsed.verts[0].normal;
        let len0 = (n0[0] * n0[0] + n0[1] * n0[1] + n0[2] * n0[2]).sqrt();
        assert!((len0 - 1.0).abs() < 1e-5);
        assert_eq!(parsed.indices, vec![0, 1, 2]);
        assert!((parsed.subs[0].aabb[4] - 0.375).abs() < 1e-5);
    }

    #[test]
    fn tvc_and_ramp_pivot_matrices_match_expected_directions() {
        let pivot = [0.0, ANCHOR_Y as f64 + 0.18, 0.0];
        let ramp_m = compute_poses(
            StyleKey::Intake(JetIntakeType::VariableRamp), 1.0, 1.0, Some([1.0, 0.0, 0.0, 0.0]),
        )[0];
        assert_eq!(style_files(StyleKey::Intake(JetIntakeType::Dsi)).1, [None; 4]);
        let p_piv = transform_pt(pivot, &ramp_m);
        for k in 0..3 {
            assert!((p_piv[k] - pivot[k]).abs() < 1e-12);
        }
        let aft = transform_pt([0.0, 0.245, 0.0], &ramp_m);
        assert!(aft[2] < -0.03, "ramp aft edge should swing downward (-Z), got {aft:?}");

        // TVC pitch + yaw: Rx(pitch) * Rz(-yaw) maps (0, 1, 0) to (sin(yaw)*cos(pitch), cos(yaw)*cos(pitch), sin(pitch)).
        let (pitch, yaw) = (0.3_f64, -0.25_f64);
        let anim = Some([pitch, yaw, 0.5, 0.0]);
        let poses = compute_poses(StyleKey::Tvc(JetTvcStyle::Iz30), 1.0, 1.0, anim);
        assert_eq!(poses, compute_poses(StyleKey::Tvc(JetTvcStyle::Al31), 1.0, 1.0, anim));
        let dir = [poses[0][4], poses[0][5], poses[0][6]];
        let (sp, cp) = pitch.sin_cos();
        let (sy, cy) = yaw.sin_cos();
        assert!((dir[0] - sy * cp).abs() < 1e-12);
        assert!((dir[1] - cy * cp).abs() < 1e-12);
        assert!((dir[2] - sp).abs() < 1e-12);
    }

    #[test]
    fn all_44_canonical_modjet_assets_parse_and_scale_for_all_sizes() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/modjet");
        let styles = JetIntakeType::ALL.iter().copied().map(StyleKey::Intake)
            .chain(JetNozzleStyle::ALL.iter().copied().map(StyleKey::Nozzle))
            .chain(JetTvcStyle::ALL.iter().copied().map(StyleKey::Tvc));
        let mut assets = std::collections::HashSet::new();
        for style in styles {
            let (shroud, files) = style_files(style);
            for name in std::iter::once(shroud).chain(files.into_iter().flatten()) {
                assert!(assets.insert(name), "duplicate asset: {name}");
                let raw = std::fs::read(dir.join(format!("{name}.mesh"))).expect(name);
                for size in SIZES {
                    let max_e = if matches!(style, StyleKey::Intake(_)) { 0 } else { size.max_nozzle_extra() };
                    for extra in 0..=max_e {
                        let (sx, sy) = size_scales(style, size.nozzle_width_voxels(extra));
                        let scaled = scale_piece(&raw, style, sx, sy, name != shroud).expect(name);
                        let parsed = bladebend::parse(&scaled).expect(name);
                        assert!(!parsed.verts.is_empty() && !parsed.indices.is_empty(), "{name}");
                    }
                }
            }
        }
        assert_eq!(assets.len(), 44);
        let seg_raw = std::fs::read(dir.join("flex_duct_seg.mesh")).expect("flex_duct_seg.mesh");
        for size in SIZES {
            let sx = size.width_voxels() as f32 / 3.0;
            let scaled = scale_mesh_v7(&seg_raw, sx, 1.0, 0.0).expect("scale flex_duct_seg");
            let parsed = bladebend::parse(&scaled).expect("parse flex_duct_seg");
            assert!(!parsed.verts.is_empty() && !parsed.indices.is_empty());
        }
        let cap_raw = std::fs::read(dir.join("nozzle_cap.mesh")).expect("nozzle_cap.mesh");
        for w in 1u8..=7 {
            let sx = w as f32 / 3.0;
            let scaled = scale_mesh_v7(&cap_raw, sx, sx.min(1.0), 0.0).expect("scale nozzle_cap");
            let parsed = bladebend::parse(&scaled).expect("parse nozzle_cap");
            assert!(!parsed.verts.is_empty() && !parsed.indices.is_empty());
        }
        for style in JetNozzleStyle::ALL.iter().copied().map(StyleKey::Nozzle)
            .chain(JetTvcStyle::ALL.iter().copied().map(StyleKey::Tvc))
        {
            let (sx, sy) = size_scales(style, 4);
            let poses = compute_poses(style, sx, sy, Some([0.2, -0.15, 0.55, 0.0]));
            let m = nozzle_cap_pose(style, sx, sy, &poses).expect("nozzle cap pose");
            assert!(m.iter().all(|v| v.is_finite()));
        }
    }

    #[test]
    fn nozzle_mount_offset_cant_and_flex_tunnel_segments() {
        let m = nozzle_mount_mat([0.125, -0.25, 0.0], 10.0_f64.to_radians(), -5.0_f64.to_radians());
        // Inlet flange anchor (0, ANCHOR_Y, 0) translates cleanly by exact offset.
        let p0 = transform_point([0.0, ANCHOR_Y as f64, 0.0], &m);
        near(p0, [0.125, ANCHOR_Y as f64 - 0.25, 0.0], 1e-12);
        // Cant direction matches Rx(pitch) * Rz(-yaw) on (0, 1, 0).
        let d = transform_dir([0.0, 1.0, 0.0], &m);
        let (sp, cp) = 10.0_f64.to_radians().sin_cos();
        let (sy, cy) = (-5.0_f64).to_radians().sin_cos();
        near(d, [sy * cp, cy * cp, sp], 1e-12);

        // Curved 90-degree flex tunnel over ~2.0 m produces finite, non-degenerate rings.
        let n = flex_tunnel_segment_count(2.0, SizeClass::Medium);
        assert!((5..=44).contains(&n));
        let segs = flex_tunnel_segments([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [1.4, 1.4, 0.0], [-1.0, 0.0, 0.0], n, false);
        assert_eq!(segs.len(), n);
        for s in &segs {
            assert!(s.iter().all(|v| v.is_finite()));
            let lx = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            let lz = (s[8] * s[8] + s[9] * s[9] + s[10] * s[10]).sqrt();
            assert!((lx - 1.0).abs() < 1e-6 && (lz - 1.0).abs() < 1e-6);
            // Positive determinant guarantees unflipped winding on non-mirrored variants.
            let rx = [s[0], s[1], s[2]];
            let ry = [s[4], s[5], s[6]];
            let rz = [s[8], s[9], s[10]];
            assert!(v_dot(rx, v_cross(ry, rz)) > 0.1);
        }
        // Short out-of-plane parallel offset keeps end rings flush with collar planes (zero wedge gap).
        let n_tight = flex_tunnel_segment_count(0.65, SizeClass::Medium);
        let segs_tight = flex_tunnel_segments(
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
            [0.54, -0.35, 0.0], [1.0, 0.0, 0.0], n_tight, false,
        );
        assert_eq!(segs_tight.len(), n_tight);
        let plane_n = |s: &[f64; 16]| v_norm(v_cross([s[8], s[9], s[10]], [s[0], s[1], s[2]]));
        assert!(v_dot(plane_n(&segs_tight[0]), [1.0, 0.0, 0.0]) > 0.999);
        assert!(v_dot(plane_n(&segs_tight[n_tight - 1]), [1.0, 0.0, 0.0]) > 0.999);
        // Same-direction slightly out-of-plane collars must stay monotonic (no overshoot or 90-deg flip).
        let n_off = flex_tunnel_segment_count(2.26, SizeClass::Medium);
        let segs_off = flex_tunnel_segments(
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
            [2.25, 0.25, 0.0], [1.0, 0.0, 0.0], n_off, false,
        );
        assert_eq!(segs_off.len(), n_off);
        for s in &segs_off {
            let fy = v_norm([s[4], s[5], s[6]]);
            assert!(fy[0] > 0.85, "segment flipped sideways: fy={fy:?}");
            assert!(s[12] >= -1e-6 && s[12] <= 2.25 + 1e-6, "segment overshot collar B: x={}", s[12]);
        }
        // Beyond 6 m max span produces no segments.
        assert_eq!(flex_tunnel_segment_count(6.5, SizeClass::Medium), 0);
    }
}
