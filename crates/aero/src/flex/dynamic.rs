//! Game-thread dynamic component mesh flex (`body_draw_dynamic` detour): transforms moving
//! component meshes (wheel tires, brakes, propellers, rudders, lights, doors) to match both
//! sub-grid `ride` matrices and local wing flex curves.

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::atomic::Ordering;

use super::{
    bloom_ptr_idx, find_component_wing, mul_row4, tls_flex_snap, wing_local_flex_mat, AlignedMat4, FLEX_ACTIVE, FLEX_BODY_BITS,
    FLEX_VISUAL, FLEX_WORLD_GEN,
};
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, RegionCacheScope, PTR_MIN};
use crate::offsets::{OFF_BODY_NO_FORCE, OFF_COMP_POS, OFF_COMP_ROT};
use crate::paint::ClassDraw;

/// Dynamic-draw components ring on `body` (build `ef7b6b1e688d` [high]).
const OFF_BODY_DYNAMIC_COMPONENTS: usize = 0x3B0;
/// Component vtable draw slots called by `body_draw_dynamic` (shifted -0x10 in 1.15.28 / `ef7b6b1e688d` [high]).
const OFF_COMP_VTBL_HAS_DRAW: usize = 0x450;
const OFF_COMP_VTBL_LOD_SKIP: usize = 0x458;
const OFF_COMP_VTBL_COMP_DRAW: usize = 0x460;
const OFF_COMP_VTBL_EXTRA_DRAW: usize = 0x468;

type BodyDrawDynamic = unsafe extern "system" fn(usize, usize, *const [f64; 16], *const [f64; 16], usize, usize, usize, usize, usize, usize) -> usize;
static ORIGINAL_BODY_DRAW: stormworks_core::hook::Original<BodyDrawDynamic> = stormworks_core::hook::Original::new();
type BodyDrawPipes = unsafe extern "system" fn(usize, usize, *const [f64; 16], *const [f64; 16]);

/// `body_draw_dynamic(body, queue, mat_cur_f64, mat_prev_f64, a5, a6, a7, a8, a9, a10)`; the detour
/// redraws the body itself, calling `body_draw_pipes` (ropes/pipes/decals) as the original does.
pub(super) unsafe fn install(base: usize) {
    let a = stormworks_core::addrs::get();
    if a.body_draw_pipes.is_none() {
        log_line("body_draw_pipes: address not resolved; moving meshes unbent");
        return;
    }
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("body dynamic mesh flex", base, a.body_draw_dynamic, body_draw_dynamic_detour as *mut std::ffi::c_void, &ORIGINAL_BODY_DRAW) {
        Ok(at) => log_line(&format!("body dynamic mesh flex hook installed ({at:#x})")),
        Err(e) => log_line(&format!("{e}; moving meshes unbent")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = a.body_draw_dynamic {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, body_draw_dynamic_detour, ORIGINAL_BODY_DRAW) {
                log_line(&format!("body dynamic mesh flex hook installed ({at:#x})"));
                return;
            }
        }
        log_line("body dynamic mesh flex hook failed; moving meshes unbent");
    }
}

thread_local! {
    /// Cached `comp -> Option<wing_idx>` per `(body, geom_key)` for `body_draw_dynamic_detour`.
    static COMP_WING_CACHE: RefCell<(u64, HashMap<(usize, u64), HashMap<usize, Option<u16>>>)> = RefCell::new((0, HashMap::new()));
}

#[allow(clippy::too_many_arguments)]
unsafe extern "system" fn body_draw_dynamic_detour(
    body: usize,
    queue: usize,
    mat_cur: *const [f64; 16],
    mat_prev: *const [f64; 16],
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_BODY_DRAW) else { return 0 };
    if stormworks_core::unload::STOP.load(Ordering::Relaxed) || body < PTR_MIN || mat_cur.is_null() || mat_prev.is_null() {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    }
    let slot = usize::from(crate::game::editor::editor_active());
    if !FLEX_ACTIVE[slot].load(Ordering::Relaxed) {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    }
    if slot == 0 && !FLEX_VISUAL.load(Ordering::Relaxed) {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    }
    let (bw, bb) = bloom_ptr_idx(body);
    if FLEX_BODY_BITS[slot][bw].load(Ordering::Relaxed) & bb == 0 {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    }
    let mut drew = false;
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        body_draw_dynamic_inner(orig, body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10, slot, &mut drew)
    })) {
        Ok(r) => r,
        Err(_) if !drew => orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10),
        Err(_) => 0,
    }
}

#[allow(clippy::too_many_arguments)]
unsafe fn body_draw_dynamic_inner(
    orig: BodyDrawDynamic,
    body: usize,
    queue: usize,
    mat_cur: *const [f64; 16],
    mat_prev: *const [f64; 16],
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
    slot: usize,
    drew: &mut bool,
) -> usize {
    let Some(snap) = tls_flex_snap(slot) else {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    };
    let Some(fb) = snap.by_body.get(&body) else {
        return orig(body, queue, mat_cur, mat_prev, a5, a6, a7, a8, a9, a10);
    };

    let m_cur = mat_cur.read_unaligned();
    let m_prev = mat_prev.read_unaligned();
    let cur_base = AlignedMat4(match fb.ride {
        Some(r) => mul_row4(&r.map(|v| v as f64), &m_cur),
        None => m_cur,
    });
    let prev_base = AlignedMat4(match fb.prev_ride.or(fb.ride) {
        Some(r) => mul_row4(&r.map(|v| v as f64), &m_prev),
        None => m_prev,
    });

    // Fast path: ridden sub-grid without its own flexing wing panels (e.g. landing gear leg, pylon, pod).
    let has_wing_bend = fb
        .wings
        .iter()
        .any(|w| w.tip_h.abs() > 1e-5 || w.tip_alpha.abs() > 1e-5 || w.prev_tip_h.abs() > 1e-5 || w.prev_tip_alpha.abs() > 1e-5);
    if !has_wing_bend {
        *drew = true;
        return orig(body, queue, &cur_base.0, &prev_base.0, a5, a6, a7, a8, a9, a10);
    }

    let _cache = RegionCacheScope::new();
    // Checked in `install`: the hook is only placed when `body_draw_pipes` resolved.
    let Some(pipes_rva) = stormworks_core::addrs::get().body_draw_pipes else { return orig(body, queue, &cur_base.0, &prev_base.0, a5, a6, a7, a8, a9, a10) };
    let pipes_addr = crate::state::MODULE_BASE.load(Ordering::SeqCst) + pipes_rva;
    let draw_pipes: BodyDrawPipes = std::mem::transmute(pipes_addr);
    *drew = true;
    draw_pipes(body, queue, &cur_base.0, &prev_base.0);

    // Iterate the dynamic-components ring buffer in-place without heap allocation.
    let ring_base = body + OFF_BODY_DYNAMIC_COMPONENTS;
    if !readable(ring_base, 0x14) {
        return 0;
    }
    let items_ptr = read_usize_at(ring_base);
    let cap = read_u32_at(ring_base + 8);
    let head = read_u32_at(ring_base + 0xC);
    let count = read_u32_at(ring_base + 0x10);
    if items_ptr < PTR_MIN || cap == 0 || cap > (1 << 20) || count > cap || !readable(items_ptr, cap as usize * 8) {
        return 0;
    }
    let no_force = if readable(body + OFF_BODY_NO_FORCE, 1) {
        *((body + OFF_BODY_NO_FORCE) as *const u8) as usize
    } else {
        0
    };
    let gen = FLEX_WORLD_GEN.load(Ordering::Relaxed);
    let cache_key = (body, fb.geom_key);

    for i in 0..count as usize {
        let idx = (head as usize + i) % cap as usize;
        let comp = read_usize_at(items_ptr + idx * 8);
        if comp < PTR_MIN || !readable(comp, 0x54) {
            continue;
        }
        let vtbl = read_usize_at(comp);
        if vtbl < PTR_MIN || !readable(vtbl + OFF_COMP_VTBL_HAS_DRAW, 0x20) {
            continue;
        }
        let has_draw_ptr = read_usize_at(vtbl + OFF_COMP_VTBL_HAS_DRAW);
        let lod_skip_ptr = read_usize_at(vtbl + OFF_COMP_VTBL_LOD_SKIP);
        let comp_draw_ptr = read_usize_at(vtbl + OFF_COMP_VTBL_COMP_DRAW);
        let extra_draw_ptr = read_usize_at(vtbl + OFF_COMP_VTBL_EXTRA_DRAW);
        if has_draw_ptr < PTR_MIN || lod_skip_ptr < PTR_MIN {
            continue;
        }
        let has_draw: unsafe extern "system" fn(usize) -> u8 = std::mem::transmute(has_draw_ptr);
        let lod_skip: unsafe extern "system" fn(usize) -> u8 = std::mem::transmute(lod_skip_ptr);
        let do_main = comp_draw_ptr >= PTR_MIN && has_draw(comp) != 0 && ((a7 as u8) != 0 || lod_skip(comp) == 0);
        let do_extra = (a6 as u8) != 0 && extra_draw_ptr >= PTR_MIN;
        if !do_main && !do_extra {
            continue;
        }
        let pos = [
            read_u32_at(comp + OFF_COMP_POS) as i32,
            read_u32_at(comp + OFF_COMP_POS + 4) as i32,
            read_u32_at(comp + OFF_COMP_POS + 8) as i32,
        ];
        let p = [pos[0] as f32 * 0.25, pos[1] as f32 * 0.25, pos[2] as f32 * 0.25];
        let wing_idx = COMP_WING_CACHE.with(|c| {
            let mut c = c.borrow_mut();
            if c.0 != gen || c.1.len() > 1024 {
                c.0 = gen;
                c.1.clear();
            }
            let map = c.1.entry(cache_key).or_default();
            *map.entry(comp).or_insert_with(|| find_component_wing(pos, p, &fb.wings).map(|wi| wi as u16))
        });
        let wing = wing_idx.and_then(|wi| fb.wings.get(wi as usize));

        if do_main {
            let r = |k: usize| read_u32_at(comp + OFF_COMP_ROT + k * 4) as i32 as f64;
            let local: [f64; 16] = [
                r(0), r(1), r(2), 0.0,
                r(3), r(4), r(5), 0.0,
                r(6), r(7), r(8), 0.0,
                p[0] as f64, p[1] as f64, p[2] as f64, 1.0,
            ];
            let (cur, prev) = match wing {
                Some(w) => {
                    let (th, ta, pth, pta) = (w.tip_h, w.tip_alpha, w.prev_tip_h, w.prev_tip_alpha);
                    if th.abs() > 1e-5 || ta.abs() > 1e-5 || pth.abs() > 1e-5 || pta.abs() > 1e-5 {
                        let f_cur = wing_local_flex_mat(w, p, th, ta);
                        let f_prev = wing_local_flex_mat(w, p, pth, pta);
                        (
                            AlignedMat4(mul_row4(&mul_row4(&local, &f_cur), &cur_base.0)),
                            AlignedMat4(mul_row4(&mul_row4(&local, &f_prev), &prev_base.0)),
                        )
                    } else {
                        (AlignedMat4(mul_row4(&local, &cur_base.0)), AlignedMat4(mul_row4(&local, &prev_base.0)))
                    }
                }
                None => (AlignedMat4(mul_row4(&local, &cur_base.0)), AlignedMat4(mul_row4(&local, &prev_base.0))),
            };
            let comp_draw: ClassDraw = std::mem::transmute(comp_draw_ptr);
            comp_draw(
                comp,
                queue,
                (&cur.0 as *const [f64; 16]) as usize,
                (&prev.0 as *const [f64; 16]) as usize,
                no_force,
                a5 & 0xFF,
                a7 & 0xFF,
                a8 & 0xFF,
                a9 & 0xFF,
                a10,
            );
        }
        if do_extra {
            let extra_draw: unsafe extern "system" fn(usize, usize, *const [f64; 16]) = std::mem::transmute(extra_draw_ptr);
            let extra_m = AlignedMat4(match wing {
                Some(w) => {
                    let (th, ta) = (w.tip_h, w.tip_alpha);
                    if th.abs() > 1e-5 || ta.abs() > 1e-5 {
                        mul_row4(&wing_local_flex_mat(w, p, th, ta), &cur_base.0)
                    } else {
                        cur_base.0
                    }
                }
                None => cur_base.0,
            });
            extra_draw(comp, queue + 8, &extra_m.0);
        }
    }
    count as usize
}
