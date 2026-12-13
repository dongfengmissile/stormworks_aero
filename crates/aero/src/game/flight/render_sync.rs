//! Sim state, camera focus/viewproj, frame snapshots, and body render matrices.

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{LazyLock, Mutex, OnceLock};

use crate::game::editor::ptr_ok;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;

pub(super) static SIM_STATE: AtomicUsize = AtomicUsize::new(0);
static SIM_STATE_MS: AtomicU64 = AtomicU64::new(0);

/// The simulation game state the render thread last drew (`G`), or 0.
pub(crate) fn sim_state() -> usize {
    SIM_STATE.load(Ordering::Relaxed)
}

pub(crate) fn note_sim_state(g: usize) {
    SIM_STATE.store(g, Ordering::Relaxed);
    SIM_STATE_MS.store(crate::game::editor::now_ms(), Ordering::Relaxed);
}

pub(crate) fn debug_focus() -> Option<V3> {
    let vp = main_viewproj()?;
    let c = SIM_STATE.load(Ordering::Relaxed) + crate::game::watch::OFF_SIM_CAMERA_CTRL;
    unsafe {
        // Camera controller (knowledge/camera.md): A pose row 3 at +0x60, free cam flags +0x1A4/+0x1A5.
        if ptr_ok(c, 0x1A8) && *((c + 0x1A4) as *const u8) == 0 && *((c + 0x1A5) as *const u8) == 0 {
            let p: [f64; 3] = std::array::from_fn(|k| f64::from_bits(read_usize_at(c + 0x60 + 8 * k) as u64));
            if p.iter().all(|v| v.is_finite()) {
                return Some(v3(p[0], p[1], p[2]));
            }
        }
    }
    crate::math::camera_eye(&vp)
}

/// Main in-game camera viewproj (world f64, row vectors p·M), if the simulation drew this moment.
pub(crate) fn main_viewproj() -> Option<[f64; 16]> {
    if crate::game::editor::now_ms().saturating_sub(SIM_STATE_MS.load(Ordering::Relaxed)) > 250 {
        return None; // menu or workbench: the simulation is not drawing
    }
    let g = SIM_STATE.load(Ordering::Relaxed);
    let base = crate::state::MODULE_BASE.load(Ordering::Relaxed);
    let sim_vt = base + stormworks_core::addrs::get().sim_state_vtable?;
    let m = g + OFF_SIM_MAIN_CAMERA + OFF_CAM_VIEWPROJ_F64;
    unsafe {
        if !crate::game::editor::ptr_ok(g, 8) || read_usize_at(g) != sim_vt || !crate::game::editor::ptr_ok(m, 128) {
            return None;
        }
        let vp: [f64; 16] = std::array::from_fn(|k| f64::from_bits(read_usize_at(m + 8 * k) as u64));
        // w comes from column 3: all zero means an unset camera.
        (vp.iter().all(|v| v.is_finite()) && [vp[3], vp[7], vp[11], vp[15]].iter().any(|&w| w != 0.0)).then_some(vp)
    }
}

/// What the game drew this render frame with: alpha, the build it interpolated toward, the camera.
#[derive(Clone, Copy)]
pub(crate) struct FrameSnap {
    pub alpha: f32,
    pub ts: u64,
    pub vp: [f64; 16],
}
static FRAME_SNAP: Mutex<Option<(FrameSnap, u64)>> = Mutex::new(None);

/// Build time of the frame the game is about to draw (call before the original slot 7).
pub(crate) fn frame_build_ts(g: usize) -> Option<u64> {
    unsafe {
        let frame = read_usize_at(g + OFF_SIM_FRAME);
        crate::game::editor::ptr_ok(frame, OFF_FRAME_BUILD_NS + 8).then(|| read_usize_at(frame + OFF_FRAME_BUILD_NS) as u64)
    }
}

/// After the game drew the frame (slot 7 returned): keep its alpha, build time and camera. All read
/// now: slot 7 swaps in a newly arrived build before drawing, so a build time read before it went
/// with the wrong alpha in those frames (arrows a tick behind the vehicle).
pub(crate) fn note_sim_frame() {
    let (Some((alpha, ts)), Some(vp)) = (render_frame(), main_viewproj()) else {
        return;
    };
    *FRAME_SNAP.lock().unwrap_or_else(|p| p.into_inner()) = Some((FrameSnap { alpha, ts, vp }, crate::game::editor::now_ms()));
}

/// The last drawn frame's snapshot, if the simulation is drawing.
pub(crate) fn frame_snap() -> Option<FrameSnap> {
    let g = FRAME_SNAP.lock().unwrap_or_else(|p| p.into_inner());
    g.filter(|(_, ms)| crate::game::editor::now_ms().saturating_sub(*ms) < 250).map(|(f, _)| f)
}

/// Per body: the last few frame builds (build time, built pose), recorded on the update thread where
/// the game's build runs, so time and pose always belong together.
pub(crate) static BUILT_HISTORY: LazyLock<Mutex<HashMap<usize, Vec<(u64, [f64; 16])>>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

pub(crate) type MatrixInterp = crate::game::drawcap::MatrixInterp;
/// The game's own per-frame draw interpolation (rotation blend + linear translation).
pub(crate) static MATRIX_INTERP: OnceLock<MatrixInterp> = OnceLock::new();

/// This render frame's interpolation alpha and the time of the last frame build.
pub(crate) fn render_frame() -> Option<(f32, u64)> {
    let g = SIM_STATE.load(Ordering::Relaxed);
    unsafe {
        let frame = read_usize_at(g + OFF_SIM_FRAME);
        // ptr_ok wants 8-byte alignment: check the frame base over the whole 0xEE0-byte struct.
        if !crate::game::editor::ptr_ok(frame, OFF_FRAME_BUILD_NS + 8) {
            return None;
        }
        let alpha = f32::from_bits(read_u32_at(frame + OFF_FRAME_ALPHA));
        alpha.is_finite().then_some((alpha.clamp(0.0, 1.0), read_usize_at(frame + OFF_FRAME_BUILD_NS) as u64))
    }
}

/// Body render transform in world space at the last physics tick: `body+0x2C8` (f32, body -> vehicle) · `vehicle+0x190`
/// (f64, vehicle -> world), as in the workbench view. Row vectors: world = grid_m·M.
pub(crate) fn body_render_matrix(body: usize) -> Option<[f64; 16]> {
    body_matrix(body, OFF_BODY_RENDER, OFF_VEHICLE_WORLD)
}

/// The same pose as of the last frame build (`body+0x308` · `vehicle+0x210`): what the renderer interpolates toward.
pub(crate) fn body_built_matrix(body: usize) -> Option<[f64; 16]> {
    body_matrix(body, OFF_BODY_RENDER_BUILT, OFF_VEHICLE_WORLD_BUILT)
}

fn body_matrix(body: usize, off_body: usize, off_vehicle: usize) -> Option<[f64; 16]> {
    use crate::game::editor::ptr_ok;
    unsafe {
        if !ptr_ok(body + OFF_BODY_VEHICLE, 8) || !ptr_ok(body + off_body, 64) {
            return None;
        }
        let vehicle = read_usize_at(body + OFF_BODY_VEHICLE);
        if !ptr_ok(vehicle + off_vehicle, 128) {
            return None;
        }
        let b: [f64; 16] = std::array::from_fn(|k| f32::from_bits(read_u32_at(body + off_body + 4 * k)) as f64);
        let v: [f64; 16] = std::array::from_fn(|k| f64::from_bits(read_usize_at(vehicle + off_vehicle + 8 * k) as u64));
        let m: [f64; 16] = std::array::from_fn(|k| (0..4).map(|j| b[k / 4 * 4 + j] * v[j * 4 + k % 4]).sum());
        m.iter().all(|x| x.is_finite()).then_some(m)
    }
}

/// Same thread as the game's frame build, so `frame+0xED0` and `body+0x308` are from one build.
pub(super) fn record_builds(bodies: impl Iterator<Item = usize>) {
    let Some(ts) = frame_build_ts(SIM_STATE.load(Ordering::Relaxed)) else {
        return;
    };
    let mut map = BUILT_HISTORY.lock().unwrap_or_else(|p| p.into_inner());
    let mut keep = HashSet::new();
    for b in bodies {
        keep.insert(b);
        let h = map.entry(b).or_default();
        if h.last().is_some_and(|(t, _)| *t == ts) {
            continue;
        }
        let Some(m) = body_built_matrix(b) else {
            continue;
        };
        h.push((ts, m));
        if h.len() > 4 {
            h.remove(0);
        }
    }
    map.retain(|b, _| keep.contains(b));
}
