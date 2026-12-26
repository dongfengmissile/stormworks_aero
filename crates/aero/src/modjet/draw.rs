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

fn nozzle_scales(size: SizeClass) -> (f64, f64) {
    let sx = size.width_voxels() as f64 / 3.0;
    (sx, (1.0 + sx) * 0.5)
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
        let exit = ANCHOR_Y as f64 + (Y_EXIT - ANCHOR_Y as f64) * sy;
        Self { sx, b1: exit - (Y_EXIT - Y_B1) * sx, exit }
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
pub fn f135_exit(size: SizeClass, pitch: f64, yaw: f64) -> [f64; 3] {
    let (sx, sy) = nozzle_scales(size);
    let duct = Swivel::new(sx, sy);
    transform_pt([0.0, duct.exit, 0.0], &duct.rings(pitch, yaw)[2])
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
fn size_scales(style: StyleKey, size: SizeClass) -> (f64, f64) {
    let (sx, sy) = nozzle_scales(size);
    match style {
        StyleKey::Intake(_) => (sx, (1.0 + size.width_voxels() as f64) / 4.0),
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
fn scale_piece(raw: &[u8], style: StyleKey, sx: f64, sy: f64, moving: bool) -> Option<Vec<u8>> {
    if style == StyleKey::Tvc(JetTvcStyle::F135) {
        Swivel::new(sx, sy).scale_mesh(raw, moving)
    } else {
        scale_mesh_v7(raw, sx as f32, sy as f32, ANCHOR_Y)
    }
}

#[cfg(windows)]
pub(crate) use hooks::{install, on_world_reset};

#[cfg(windows)]
mod hooks {
    use std::collections::HashMap;
    #[cfg(feature = "standalone")]
    use std::ffi::c_void;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::{Arc, LazyLock, Mutex};

    use stormworks_core::hook::{get_orig, Original};
    use stormworks_core::memory::{readable, PTR_MIN};

    use super::{compute_poses, mat_ident, mul4, scale_piece, size_scales, style_files, Mat16, StyleKey};
    use crate::game::editor::{def_name, editor_active};
    use crate::logging::log_line;
    use crate::memory::{read_u32_at, read_usize_at};
    use crate::modjet::bridge;
    use crate::modjet::catalog::{lookup, PartKind, SizeClass};
    use crate::offsets::{OFF_COMP_DEF, OFF_DEF_MESH1, OFF_DEF_MIRROR};
    use crate::rotor::bentblades::{load_block, loader_ok, uploaded, with_variant, OBJ_EVQ};
    use crate::rotor::blur::{Mesh1Draw, ORIGINAL_MESH0, ORIGINAL_MESH1};
    use crate::state::MODULE_BASE;

    const OFF_DEF_MESH_DATA: usize = 0x3A0;
    const OFF_DEF_MESH0: usize = 0x4E0;

    type LuaWorldDraw = unsafe extern "system" fn(
        usize, usize, usize, usize, usize, usize, usize, usize, usize, usize,
    ) -> usize;

    static ORIGINAL_LUA_WORLD_DRAW: Original<LuaWorldDraw> = Original::new();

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

    static LAST_EVQ: AtomicUsize = AtomicUsize::new(0);
    static KITS: LazyLock<Mutex<HashMap<(usize, StyleKey, SizeClass), Option<Arc<Kit>>>>> =
        LazyLock::new(Default::default);

    pub(crate) fn on_world_reset() {
        LAST_EVQ.store(0, Ordering::Relaxed);
        KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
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

    unsafe fn get_or_load_kit(evq: usize, style: StyleKey, size: SizeClass) -> Option<Arc<Kit>> {
        let prev = LAST_EVQ.load(Ordering::Relaxed);
        if prev != evq {
            LAST_EVQ.store(evq, Ordering::Relaxed);
            KITS.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        if let Some(entry) = KITS.lock().unwrap_or_else(|p| p.into_inner()).get(&(evq, style, size)) {
            return entry.clone();
        }
        if !loader_ok() {
            return None;
        }
        let (sx, sy) = size_scales(style, size);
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
            log_line(&format!("modjet draw: failed to load kit {style:?} {size:?}"));
        }
        KITS.lock().unwrap_or_else(|p| p.into_inner()).insert((evq, style, size), built.clone());
        built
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
        if c < PTR_MIN
            || ctx < PTR_MIN
            || ma < PTR_MIN
            || mb < PTR_MIN
            || !readable(c + OFF_COMP_DEF, 8)
            || !readable(c + 0x68, 4)
            || !readable(c + 8, 8)
            || !readable(ma, 128)
            || !readable(mb, 128)
        {
            return None;
        }
        let variant = read_usize_at(c + OFF_COMP_DEF);
        if variant < PTR_MIN || !readable(variant, 8) {
            return None;
        }
        let name = def_name(variant)?;
        let spec = lookup(&name)?;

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
                let base = read_usize_at(variant);
                let evq = if base >= PTR_MIN { def_evq(base) } else { None };
                let kit = evq.and_then(|e| get_or_load_kit(e, style, spec.size));
                if let Some(kit) = kit.filter(|k| k.is_ready()) {
                    let draw1 = mesh1_fn()?;
                    let pa = (ma as *const [f64; 16]).read_unaligned();
                    let pb = (mb as *const [f64; 16]).read_unaligned();
                    let s = mirror_signs(variant);
                    let (sx, sy) = size_scales(style, spec.size);
                    let anim = if editor_active() { None } else { bridge::part_anim_live(c) };
                    let poses = compute_poses(style, sx, sy, anim);

                    let draw_piece = |obj: &MeshObj, loc: &[f64; 16]| {
                        let wa = placed(loc, &pa, s);
                        let wb = placed(loc, &pb, s);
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

    pub(crate) unsafe fn install(base: usize) {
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
        for size in SIZES {
            let (sx, sy) = nozzle_scales(size);
            let duct = Swivel::new(sx, sy);
            near(f135_exit(size, 0.0, 0.0), [0.0, duct.exit, 0.0], 1e-12);
            for deg in [-90.0_f64, -30.0, 0.0, 30.0, 45.0, 60.0, 90.0] {
                for yaw in [-0.35_f64, 0.0, 0.25] {
                    let pitch = deg.to_radians();
                    let (sp, cp) = pitch.sin_cos();
                    let [_, _, m2, iris] = compute_poses(
                        StyleKey::Tvc(JetTvcStyle::F135), sx, sy, Some([pitch, yaw, 0.5, 0.0]),
                    );
                    let dir = [m2[4], m2[5], m2[6]];
                    near(dir, [yaw.sin() * cp, yaw.cos() * cp, sp], 1e-5);
                    let exit = f135_exit(size, pitch, yaw);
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
                    let (sx, sy) = size_scales(style, size);
                    let scaled = scale_piece(&raw, style, sx, sy, name != shroud).expect(name);
                    let parsed = bladebend::parse(&scaled).expect(name);
                    assert!(!parsed.verts.is_empty() && !parsed.indices.is_empty(), "{name}");
                }
            }
        }
        assert_eq!(assets.len(), 44);
    }
}
