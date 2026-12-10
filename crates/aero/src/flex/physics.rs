//! Physics-side wing flex: wheel suspension raycast alignment (`advanced_wheel_tick` detour)
//! and one-shot static wing pre-bend deformation of Bullet `btCompoundShape` child transforms.

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::sync::atomic::Ordering;
use std::sync::{LazyLock, Mutex, OnceLock};

use super::{
    bloom_ptr_idx, find_component_wing, mul_row4, tls_flex_snap, wing_local_flex_mat, AlignedVec4, FlexBody, FLEX_ACTIVE, FLEX_PHYS_BITS, FLEX_WHEEL_DYNAMIC,
    FLEX_WORLD_GEN,
};
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, RegionCacheScope, PTR_MIN};
use crate::offsets::{OFF_BODY_ORIGIN, OFF_BODY_PHYS_OBJ, OFF_COMP_POS, OFF_OBJ_WORLD};

/// `btCompoundShape*` on `mm_physics_scene_object_compound_shape` (1.15.28 / `ef7b6b1e688d` [high]).
const OFF_OBJ_COMPOUND_SHAPE: usize = 0x160;
const RVA_BT_COMPOUND_SHAPE_VTABLE: usize = 0x00ba_5af8;
/// `advanced_wheel_tick(comp, a2, a3, a4, phys_obj, body_origin, dt, physics_scene, ...)` (25 args,
/// 1.15.28 / `ef7b6b1e688d` [high]): raycasts suspension and applies tire forces using `phys_obj + OFF_OBJ_WORLD`.
const RVA_WHEEL_TICK: usize = 0x0040_d230;
const WHEEL_TICK_PROLOGUE: [u8; 31] = [
    0x48, 0x8b, 0xc4, 0x48, 0x89, 0x58, 0x10, 0x48, 0x89, 0x70, 0x18, 0x48, 0x89, 0x78, 0x20, 0x55, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8d,
    0xa8, 0xd8, 0xfb, 0xff, 0xff,
];

type WheelTick = unsafe extern "system" fn(
    usize,
    usize,
    usize,
    usize,
    usize,
    *const f32,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
    usize,
) -> usize;
static ORIGINAL_WHEEL_TICK: OnceLock<WheelTick> = OnceLock::new();

pub(super) unsafe fn install(base: usize) {
    let at = base + RVA_WHEEL_TICK;
    if crate::hook::verify(at, &WHEEL_TICK_PROLOGUE) {
        match crate::hook::install("wheel raycast flex", at, &[], wheel_tick_detour as *mut std::ffi::c_void, &ORIGINAL_WHEEL_TICK) {
            Ok(()) => log_line(&format!("wheel raycast flex hook installed ({at:#x})")),
            Err(e) => log_line(&e),
        }
    } else {
        log_line(&format!("advanced_wheel_tick prologue mismatch at {at:#x}; wheel raycasts unbent"));
    }
}

/// Bullet `btCompoundShape` pointers whose child transforms already received static wing pre-bend.
static PREBENT_COMPOUNDS: LazyLock<Mutex<HashSet<usize>>> = LazyLock::new(Default::default);

thread_local! {
    /// Cached `comp -> Option<wing_idx>` per `(phys_obj, geom_key)` for `wheel_tick_detour`.
    static WHEEL_WING_CACHE: RefCell<(u64, HashMap<(usize, u64), HashMap<usize, Option<u16>>>)> = RefCell::new((0, HashMap::new()));
}

pub(super) fn clear_prebent() {
    PREBENT_COMPOUNDS.lock().unwrap_or_else(|p| p.into_inner()).clear();
}

/// Shift a grid-space row-vector transform `m_grid` (`g -> g'`) into CoM-relative space
/// (`(g - o) -> (g' - o)`) where `o` is `body_origin` (grid metres).
#[inline]
fn grid_flex_to_com(m_grid: &[f64; 16], o: [f64; 3]) -> [f64; 16] {
    let mut out = *m_grid;
    for c in 0..3 {
        out[12 + c] = o[0] * m_grid[c] + o[1] * m_grid[4 + c] + o[2] * m_grid[8 + c] + m_grid[12 + c] - o[c];
    }
    out
}

/// Convert Bullet `btTransform` (16 doubles: 3×3 column-vector Basis + origin) <-> Stormworks row-vector f64[16].
#[inline]
fn bt_to_row4(bt: &[f64; 16]) -> [f64; 16] {
    [
        bt[0], bt[4], bt[8], 0.0,
        bt[1], bt[5], bt[9], 0.0,
        bt[2], bt[6], bt[10], 0.0,
        bt[12], bt[13], bt[14], 1.0,
    ]
}

#[inline]
fn row4_to_bt(m: &[f64; 16]) -> [f64; 16] {
    [
        m[0], m[4], m[8], 0.0,
        m[1], m[5], m[9], 0.0,
        m[2], m[6], m[10], 0.0,
        m[12], m[13], m[14], 0.0,
    ]
}

/// RAII guard restoring `phys_obj + OFF_OBJ_WORLD` after `advanced_wheel_tick` even on unwind.
struct WorldMatGuard {
    at: *mut [f64; 16],
    orig: [f64; 16],
}
impl Drop for WorldMatGuard {
    fn drop(&mut self) {
        unsafe { self.at.write_unaligned(self.orig) };
    }
}

/// Detour of `advanced_wheel_tick` (`RVA_WHEEL_TICK`, update thread, 25-arg component tick): aligns
/// the wheel's suspension raycast and ground-contact force point with wing flex / pre-bend and sub-grid rides.
#[allow(clippy::too_many_arguments)]
unsafe extern "system" fn wheel_tick_detour(
    comp: usize,
    a2: usize,
    a3: usize,
    a4: usize,
    phys_obj: usize,
    body_origin: *const f32,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
    a11: usize,
    a12: usize,
    a13: usize,
    a14: usize,
    a15: usize,
    a16: usize,
    a17: usize,
    a18: usize,
    a19: usize,
    a20: usize,
    a21: usize,
    a22: usize,
    a23: usize,
    a24: usize,
    a25: usize,
) -> usize {
    let Some(&orig) = ORIGINAL_WHEEL_TICK.get() else { return 0 };
    if stormworks_core::unload::STOP.load(Ordering::Relaxed)
        || !FLEX_ACTIVE[0].load(Ordering::Relaxed)
        || comp < PTR_MIN
        || phys_obj < PTR_MIN
        || body_origin.is_null()
    {
        return orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25);
    }
    let (pw, pb) = bloom_ptr_idx(phys_obj);
    if FLEX_PHYS_BITS[pw].load(Ordering::Relaxed) & pb == 0 {
        return orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25);
    }
    let adjusted = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let snap = tls_flex_snap(0)?;
        let &body = snap.phys_to_body.get(&phys_obj)?;
        let fb = snap.by_body.get(&body)?;

        let dyn_wheel = FLEX_WHEEL_DYNAMIC.load(Ordering::Relaxed);
        let pos = [
            read_u32_at(comp + OFF_COMP_POS) as i32,
            read_u32_at(comp + OFF_COMP_POS + 4) as i32,
            read_u32_at(comp + OFF_COMP_POS + 8) as i32,
        ];
        let p = [pos[0] as f32 * 0.25, pos[1] as f32 * 0.25, pos[2] as f32 * 0.25];
        let gen = FLEX_WORLD_GEN.load(Ordering::Relaxed);
        let wing_idx = WHEEL_WING_CACHE.with(|c| {
            let mut c = c.borrow_mut();
            if c.0 != gen || c.1.len() > 1024 {
                c.0 = gen;
                c.1.clear();
            }
            let map = c.1.entry((phys_obj, fb.geom_key)).or_default();
            *map.entry(comp).or_insert_with(|| find_component_wing(pos, p, &fb.wings).map(|wi| wi as u16))
        });
        let wing_m = wing_idx.and_then(|wi| {
            let w = fb.wings.get(wi as usize)?;
            let (th, ta) = if dyn_wheel { (w.tip_h, w.tip_alpha) } else { (w.static_h, 0.0) };
            (th.abs() > 1e-4 || ta.abs() > 1e-4).then(|| wing_local_flex_mat(w, p, th, ta))
        });
        let ride_m = (if dyn_wheel { fb.ride } else { fb.static_ride }).map(|r| r.map(|v| v as f64));
        let flex_grid = match (wing_m, ride_m) {
            (Some(wm), Some(rm)) => Some(mul_row4(&wm, &rm)),
            (Some(wm), None) => Some(wm),
            (None, Some(rm)) => Some(rm),
            (None, None) => None,
        }?;

        let o_f32 = [body_origin.read_unaligned(), body_origin.add(1).read_unaligned(), body_origin.add(2).read_unaligned()];
        let o = [o_f32[0] as f64, o_f32[1] as f64, o_f32[2] as f64];
        let world_ptr = (phys_obj + OFF_OBJ_WORLD) as *mut [f64; 16];
        let orig_world = world_ptr.read_unaligned();
        let flex_world = mul_row4(&grid_flex_to_com(&flex_grid, o), &orig_world);
        flex_world.iter().all(|v| v.is_finite()).then_some((world_ptr, orig_world, flex_world))
    }))
    .ok()
    .flatten();
    if let Some((world_ptr, orig_world, flex_world)) = adjusted {
        let _guard = WorldMatGuard { at: world_ptr, orig: orig_world };
        world_ptr.write_unaligned(flex_world);
        orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25)
    } else {
        orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25)
    }
}

/// Apply static wing pre-bend ONCE to each body's Bullet `btCompoundShape` child transforms
/// (game thread, on vehicle spawn) so pre-bent wings and ridden sub-grids collide where they are
/// drawn, then rebuild Bullet's `m_dynamicAabbTree` + local AABBs via `setLocalScaling(1, 1, 1)`.
/// Returns the number of Bullet child shapes deformed.
pub(crate) unsafe fn apply_static_prebend_collision(body_flex: &HashMap<usize, FlexBody>) -> usize {
    let _cache = RegionCacheScope::new();
    let expected_vt = crate::state::MODULE_BASE.load(Ordering::SeqCst) + RVA_BT_COMPOUND_SHAPE_VTABLE;
    let mut prebent = PREBENT_COMPOUNDS.lock().unwrap_or_else(|p| p.into_inner());
    if prebent.len() > 4096 {
        prebent.clear();
    }
    let mut total_moved = 0usize;
    for (&body, fb) in body_flex {
        if body < PTR_MIN || (fb.wings.is_empty() && fb.ride.is_none()) {
            continue;
        }
        if !readable(body + OFF_BODY_PHYS_OBJ, 20) {
            continue;
        }
        let obj = read_usize_at(body + OFF_BODY_PHYS_OBJ);
        if obj < PTR_MIN || !readable(obj + OFF_OBJ_COMPOUND_SHAPE, 8) {
            continue;
        }
        let compound = read_usize_at(obj + OFF_OBJ_COMPOUND_SHAPE);
        if compound < PTR_MIN || !readable(compound, 0xC0) || read_usize_at(compound) != expected_vt || prebent.contains(&compound) {
            continue;
        }
        let n_children = read_u32_at(compound + 0x24) as i32;
        let children_ptr = read_usize_at(compound + 0x30);
        if n_children <= 0 || n_children > 32768 || children_ptr < PTR_MIN || !readable(children_ptr, n_children as usize * 160) {
            continue;
        }
        let o = [
            f32::from_bits(read_u32_at(body + OFF_BODY_ORIGIN)) as f64,
            f32::from_bits(read_u32_at(body + OFF_BODY_ORIGIN + 4)) as f64,
            f32::from_bits(read_u32_at(body + OFF_BODY_ORIGIN + 8)) as f64,
        ];
        let ride_m = fb.ride.map(|r| r.map(|v| v as f64));
        let mut body_moved = 0usize;
        for i in 0..n_children as usize {
            let child_ea = children_ptr + i * 160;
            let bt_ptr = child_ea as *mut [f64; 16];
            let bt = bt_ptr.read_unaligned();
            let child_m = bt_to_row4(&bt);
            let p_grid = [
                (child_m[12] + o[0]) as f32,
                (child_m[13] + o[1]) as f32,
                (child_m[14] + o[2]) as f32,
            ];
            let vox = [(p_grid[0] / 0.25).round() as i32, (p_grid[1] / 0.25).round() as i32, (p_grid[2] / 0.25).round() as i32];
            let wing_m = find_component_wing(vox, p_grid, &fb.wings).and_then(|wi| {
                let w = &fb.wings[wi];
                (w.tip_h.abs() > 1e-4 || w.tip_alpha.abs() > 1e-4).then(|| wing_local_flex_mat(w, p_grid, w.tip_h, w.tip_alpha))
            });
            let flex_grid = match (wing_m, ride_m) {
                (Some(wm), Some(rm)) => Some(mul_row4(&wm, &rm)),
                (Some(wm), None) => Some(wm),
                (None, Some(rm)) => Some(rm),
                (None, None) => None,
            };
            let Some(flex_grid) = flex_grid else { continue };
            let next_m = mul_row4(&child_m, &grid_flex_to_com(&flex_grid, o));
            if !next_m.iter().all(|v| v.is_finite()) {
                continue;
            }
            bt_ptr.write_unaligned(row4_to_bt(&next_m));
            body_moved += 1;
        }
        if body_moved > 0 && readable(expected_vt + 0x28, 8) {
            let set_scaling_ptr = read_usize_at(expected_vt + 0x28);
            if set_scaling_ptr >= PTR_MIN {
                let set_scaling: unsafe extern "system" fn(usize, *const f64) = std::mem::transmute(set_scaling_ptr);
                let one = AlignedVec4([1.0, 1.0, 1.0, 0.0]);
                set_scaling(compound, one.0.as_ptr());
                prebent.insert(compound);
                total_moved += body_moved;
            }
        }
    }
    total_moved
}
