//! Physics-side wing flex: wheel suspension raycast alignment (`advanced_wheel_tick` detour).

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::atomic::Ordering;

use super::{bloom_ptr_idx, find_component_wing, mul_row4, tls_flex_snap, wing_local_flex_mat, FLEX_ACTIVE, FLEX_PHYS_BITS, FLEX_WHEEL_DYNAMIC, FLEX_WORLD_GEN};
use crate::logging::log_line;
use crate::memory::{read_u32_at, PTR_MIN};
use crate::offsets::{OFF_COMP_POS, OFF_OBJ_WORLD};

/// `advanced_wheel_tick(comp, a2, a3, a4, phys_obj, body_origin, dt, physics_scene, ...)` (25 args):
/// raycasts suspension and applies tire forces using `phys_obj + OFF_OBJ_WORLD`.
#[cfg(feature = "standalone")]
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
#[cfg(feature = "standalone")]
static ORIGINAL_WHEEL_TICK: stormworks_core::hook::Original<WheelTick> = stormworks_core::hook::Original::new();

#[cfg(not(feature = "standalone"))]
extern "C" {
    fn aero_shim_install_wheel_tick(
        live: usize,
        enter: unsafe extern "C" fn(usize, usize, *const f32, *mut usize, *mut f64) -> u8,
        leave: unsafe extern "C" fn(usize, *const f64),
    ) -> bool;
}

pub(super) unsafe fn install(base: usize) {
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("wheel raycast flex", base, stormworks_core::addrs::get().wheel_tick, wheel_tick_detour as *mut std::ffi::c_void, &ORIGINAL_WHEEL_TICK) {
        Ok(at) => log_line(&format!("wheel raycast flex hook installed ({at:#x})")),
        Err(e) => log_line(&format!("{e}; wheel raycasts unbent")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = stormworks_core::addrs::get().wheel_tick {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && aero_shim_install_wheel_tick(at, wheel_tick_enter, wheel_tick_leave) {
                log_line(&format!("wheel raycast flex hook installed ({at:#x})"));
                return;
            }
        }
        log_line("wheel raycast flex hook failed; wheel raycasts unbent");
    }
}

thread_local! {
    /// Cached `comp -> Option<wing_idx>` per `(phys_obj, geom_key)` for `wheel_tick_detour`.
    static WHEEL_WING_CACHE: RefCell<(u64, HashMap<(usize, u64), HashMap<usize, Option<u16>>>)> = RefCell::new((0, HashMap::new()));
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

/// RAII guard restoring `phys_obj + OFF_OBJ_WORLD` after `advanced_wheel_tick` even on unwind.
#[cfg(feature = "standalone")]
struct WorldMatGuard {
    at: *mut [f64; 16],
    orig: [f64; 16],
}
#[cfg(feature = "standalone")]
impl Drop for WorldMatGuard {
    fn drop(&mut self) {
        unsafe { self.at.write_unaligned(self.orig) };
    }
}

unsafe fn compute_wheel_flex(comp: usize, phys_obj: usize, body_origin: *const f32) -> Option<(*mut [f64; 16], [f64; 16], [f64; 16])> {
    if stormworks_core::unload::STOP.load(Ordering::Relaxed)
        || !FLEX_ACTIVE[0].load(Ordering::Relaxed)
        || !FLEX_WHEEL_DYNAMIC.load(Ordering::Relaxed)
        || comp < PTR_MIN
        || phys_obj < PTR_MIN
        || body_origin.is_null()
    {
        return None;
    }
    let (pw, pb) = bloom_ptr_idx(phys_obj);
    if FLEX_PHYS_BITS[pw].load(Ordering::Relaxed) & pb == 0 {
        return None;
    }
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let snap = tls_flex_snap(0)?;
        let &body = snap.phys_to_body.get(&phys_obj)?;
        let fb = snap.by_body.get(&body)?;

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
            (w.tip_h.abs() > 1e-4 || w.tip_alpha.abs() > 1e-4).then(|| wing_local_flex_mat(w, p, w.tip_h, w.tip_alpha))
        });
        let ride_m = fb.ride.map(|r| r.map(|v| v as f64));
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
    .flatten()
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn wheel_tick_enter(comp: usize, phys_obj: usize, body_origin: *const f32, out_ptr: *mut usize, out_orig: *mut f64) -> u8 {
    let Some((world_ptr, orig_world, flex_world)) = compute_wheel_flex(comp, phys_obj, body_origin) else {
        return 0;
    };
    *out_ptr = world_ptr as usize;
    std::ptr::copy_nonoverlapping(orig_world.as_ptr(), out_orig, 16);
    world_ptr.write_unaligned(flex_world);
    1
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn wheel_tick_leave(world_ptr: usize, orig_world: *const f64) {
    if world_ptr != 0 && !orig_world.is_null() {
        let mut m = [0.0f64; 16];
        std::ptr::copy_nonoverlapping(orig_world, m.as_mut_ptr(), 16);
        (world_ptr as *mut [f64; 16]).write_unaligned(m);
    }
}

/// Detour of `advanced_wheel_tick` (update thread, 25-arg component tick): aligns
/// the wheel's suspension raycast and ground-contact force point with wing flex and sub-grid rides.
#[cfg(feature = "standalone")]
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
    let Some(orig) = ORIGINAL_WHEEL_TICK.get() else { return 0 };
    if let Some((world_ptr, orig_world, flex_world)) = compute_wheel_flex(comp, phys_obj, body_origin) {
        let _guard = WorldMatGuard { at: world_ptr, orig: orig_world };
        world_ptr.write_unaligned(flex_world);
        orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25)
    } else {
        orig(comp, a2, a3, a4, phys_obj, body_origin, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25)
    }
}
