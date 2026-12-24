//! The workbench paint tool on the Aircraft Propeller's modelled head (`hubdraw`).
//!
//! The tool picks a colour slot by the paint marker of the mesh triangle it hits, testing only
//! parts whose block the ray crosses, against the game's own meshes. So: a click on a drawn
//! spinner makes its part the first candidate (`vehicle_raycast_voxels`), that part's mesh_0
//! test hits the drawn head instead of the game's hub and reports the marker under the click
//! (body: colour 1, accent: colour 2), and a newly placed propeller's colour 2 starts black.
//! Addresses: build `ef7b6b1e688d`.

#[cfg(feature = "standalone")]
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::OnceLock;

use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};

/// Component: voxel position (i32 ×3), body, definition variant, paint colour 2 (RGBA8).
const OFF_COMP_VOXEL: usize = 0x18;
const OFF_COMP_BODY: usize = 0x28;
const OFF_COMP_COLOUR_2: usize = 0x64;
/// Body: its vehicle. Hit ring {entries, u32 cap, u32 head, u32 count} of 72-byte hits {voxel,
/// body, voxel + face normal, body, comp, f32 distance, f32 point[3]}.
const OFF_BODY_VEHICLE: usize = 0x1F8;
const HIT_SIZE: usize = 72;
const BLACK: u32 = u32::from_le_bytes([0, 0, 0, 0xFF]);

#[cfg(feature = "standalone")]
type Raycast = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
#[cfg(feature = "standalone")]
type Voxels = unsafe extern "system" fn(usize, usize, usize, usize, usize) -> usize;
type RingGrow = unsafe extern "system" fn(usize, u32);
type Place = unsafe extern "system" fn(usize, usize, usize, usize) -> usize;
type SetColours = unsafe extern "system" fn(usize, u32) -> usize;
#[cfg(feature = "standalone")]
static ORIGINAL_RAYCAST: stormworks_core::hook::Original<Raycast> = stormworks_core::hook::Original::new();
#[cfg(feature = "standalone")]
static ORIGINAL_VOXELS: stormworks_core::hook::Original<Voxels> = stormworks_core::hook::Original::new();
static RING_GROW: OnceLock<RingGrow> = OnceLock::new();
static ORIGINAL_PLACE: stormworks_core::hook::Original<Place> = stormworks_core::hook::Original::new();
static ORIGINAL_SET_COLOURS: stormworks_core::hook::Original<SetColours> = stormworks_core::hook::Original::new();
static RET_MESH0: AtomicUsize = AtomicUsize::new(usize::MAX);
static RET_PAINT: AtomicUsize = AtomicUsize::new(usize::MAX);
/// Caller and r14 of the current raycast, stored by the naked shims (the editor's click runs on
/// one thread; a call from elsewhere only ever sees a return address that is not ours).
#[cfg(feature = "standalone")]
static RAY_RET: AtomicUsize = AtomicUsize::new(0);
#[cfg(feature = "standalone")]
static RAY_R14: AtomicUsize = AtomicUsize::new(0);
#[cfg(feature = "standalone")]
static VOXELS_RET: AtomicUsize = AtomicUsize::new(0);
static PLACING: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "standalone")]
#[unsafe(naked)]
unsafe extern "system" fn raycast_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "mov [rip + {r14}], r14", "jmp {detour}", ret = sym RAY_RET, r14 = sym RAY_R14, detour = sym raycast_detour);
}
#[cfg(feature = "standalone")]
#[unsafe(naked)]
unsafe extern "system" fn voxels_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym VOXELS_RET, detour = sym voxels_detour);
}

#[cfg(not(feature = "standalone"))]
extern "C" {
    fn aero_shim_install_raycast(
        live: usize,
        cb: unsafe extern "C" fn(usize, usize, usize, usize, usize, usize, usize) -> usize,
    ) -> bool;
    fn aero_shim_call_raycast(obj: usize, ray: usize, m: usize, dist: usize, flip: usize, colour: usize) -> usize;
    fn aero_shim_install_voxels(
        live: usize,
        cb: unsafe extern "C" fn(usize, usize, usize, usize, usize, usize) -> usize,
    ) -> bool;
    fn aero_shim_call_voxels(vehicle: usize, seg: usize, ring: usize, a4: usize, a5: usize) -> usize;
}

fn is_prop(comp: usize) -> bool {
    unsafe { comp >= PTR_MIN && readable(comp + 0x58, 8) && crate::game::editor::def_name(read_usize_at(comp + 0x58)).is_some_and(|n| crate::marks::aircraft_propeller(&n)) }
}

#[cfg(feature = "standalone")]
unsafe extern "system" fn raycast_detour(obj: usize, ray: usize, m: usize, dist: usize, flip: usize, colour: usize) -> usize {
    let Some(orig) = ORIGINAL_RAYCAST.get() else { return 0 };
    if RAY_RET.load(Ordering::Relaxed) == RET_MESH0.load(Ordering::Relaxed) {
        let comp = RAY_R14.load(Ordering::Relaxed);
        let picked = std::panic::catch_unwind(|| {
            if !readable(ray, 0x24) || !readable(m, 128) {
                return None;
            }
            let o: [f64; 3] = (ray as *const [f64; 3]).read_unaligned();
            let d: [f32; 3] = ((ray + 0x18) as *const [f32; 3]).read_unaligned();
            crate::rotor::hubdraw::paint_pick(comp, Some((m as *const [f64; 16]).read_unaligned()), o, d.map(|c| c as f64))
        });
        if let Ok(Some(hit)) = picked {
            let Some((t, rgba)) = hit else { return 0 };
            if dist >= PTR_MIN {
                *(dist as *mut f32) = t as f32;
            }
            if colour >= PTR_MIN {
                *(colour as *mut u32) = u32::from_le_bytes(rgba);
            }
            return 1;
        }
    }
    orig(obj, ray, m, dist, flip, colour)
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn raycast_swml(ret: usize, obj: usize, ray: usize, m: usize, dist: usize, flip: usize, colour: usize) -> usize {
    if ret == RET_MESH0.load(Ordering::Relaxed) {
        let picked = std::panic::catch_unwind(|| {
            if !readable(ray, 0x24) || !readable(m, 128) {
                return None;
            }
            let o: [f64; 3] = (ray as *const [f64; 3]).read_unaligned();
            let d: [f32; 3] = ((ray + 0x18) as *const [f32; 3]).read_unaligned();
            crate::rotor::hubdraw::paint_pick_by_matrix((m as *const [f64; 16]).read_unaligned(), o, d.map(|c| c as f64))
        });
        if let Ok(Some(hit)) = picked {
            let Some((t, rgba)) = hit else { return 0 };
            if dist >= PTR_MIN {
                *(dist as *mut f32) = t as f32;
            }
            if colour >= PTR_MIN {
                *(colour as *mut u32) = u32::from_le_bytes(rgba);
            }
            return 1;
        }
    }
    aero_shim_call_raycast(obj, ray, m, dist, flip, colour)
}

/// The paint click: a drawn spinner the segment hits puts its part first in the hit ring.
#[cfg(feature = "standalone")]
unsafe extern "system" fn voxels_detour(vehicle: usize, seg: usize, ring: usize, a4: usize, a5: usize) -> usize {
    let Some(orig) = ORIGINAL_VOXELS.get() else { return 0 };
    let r = orig(vehicle, seg, ring, a4, a5);
    if VOXELS_RET.load(Ordering::Relaxed) != RET_PAINT.load(Ordering::Relaxed) {
        return r;
    }
    if std::panic::catch_unwind(|| put_first(vehicle, seg, ring)).unwrap_or(false) {
        1
    } else {
        r
    }
}

#[cfg(not(feature = "standalone"))]
unsafe extern "C" fn voxels_swml(ret: usize, vehicle: usize, seg: usize, ring: usize, a4: usize, a5: usize) -> usize {
    let r = aero_shim_call_voxels(vehicle, seg, ring, a4, a5);
    if ret != RET_PAINT.load(Ordering::Relaxed) {
        return r;
    }
    if std::panic::catch_unwind(|| put_first(vehicle, seg, ring)).unwrap_or(false) {
        1
    } else {
        r
    }
}

unsafe fn put_first(vehicle: usize, seg: usize, ring: usize) -> bool {
    if !readable(seg, 48) || !readable(ring, 20) {
        return false;
    }
    let s: [f64; 6] = (seg as *const [f64; 6]).read_unaligned();
    let o = [s[0], s[1], s[2]];
    let d = [s[3] - s[0], s[4] - s[1], s[5] - s[2]];
    let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if len.is_nan() || len <= 1e-9 {
        return false;
    }
    let dir = d.map(|c| c / len);
    // The nearest drawn spinner of this vehicle on the segment.
    let mut best: Option<(f64, usize)> = None;
    for c in crate::rotor::hubdraw::paint_candidates() {
        if !readable(c + OFF_COMP_BODY, 8) || !readable(c + OFF_COMP_VOXEL, 12) {
            continue;
        }
        let body = read_usize_at(c + OFF_COMP_BODY);
        if body < PTR_MIN || !readable(body + OFF_BODY_VEHICLE, 8) || read_usize_at(body + OFF_BODY_VEHICLE) != vehicle {
            continue;
        }
        if let Some(Some((t, _))) = crate::rotor::hubdraw::paint_pick(c, None, o, dir) {
            if t <= len && best.is_none_or(|b| t < b.0) {
                best = Some((t, c));
            }
        }
    }
    let Some((t, comp)) = best else { return false };
    let Some(grow) = RING_GROW.get() else { return false };
    let (cap, count) = (read_u32_at(ring + 8), read_u32_at(ring + 16));
    if count >= cap {
        grow(ring, (2 * cap).max(32));
    }
    let (ptr, cap, head) = (read_usize_at(ring), read_u32_at(ring + 8), read_u32_at(ring + 12));
    if ptr < PTR_MIN || cap <= read_u32_at(ring + 16) {
        return false;
    }
    let head = (head + cap - 1) % cap;
    let e = ptr + HIT_SIZE * head as usize;
    std::ptr::write_bytes(e as *mut u8, 0, HIT_SIZE);
    // At the part's own voxel, no face normal: the click goes on to its mesh tests.
    let voxel: [i32; 3] = ((comp + OFF_COMP_VOXEL) as *const [i32; 3]).read_unaligned();
    let body = read_usize_at(comp + OFF_COMP_BODY);
    ((e) as *mut [i32; 3]).write_unaligned(voxel);
    ((e + 16) as *mut usize).write_unaligned(body);
    ((e + 24) as *mut [i32; 3]).write_unaligned(voxel);
    ((e + 40) as *mut usize).write_unaligned(body);
    ((e + 48) as *mut usize).write_unaligned(comp);
    ((e + 60) as *mut [f32; 3]).write_unaligned(std::array::from_fn(|k| (o[k] + dir[k] * t) as f32));
    *((ring + 12) as *mut u32) = head;
    *((ring + 16) as *mut u32) += 1;
    true
}

unsafe extern "system" fn place_detour(editor: usize, variant: usize, a3: usize, spec: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_PLACE) else { return 0 };
    PLACING.store(true, Ordering::Relaxed);
    let r = orig(editor, variant, a3, spec);
    PLACING.store(false, Ordering::Relaxed);
    r
}

/// A propeller placed from the inventory (and its mirror twin): its spinner accent starts black
/// and its blade pitch offset starts at 0.
unsafe extern "system" fn set_colours_detour(comp: usize, colour: u32) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_SET_COLOURS) else { return 0 };
    let r = orig(comp, colour);
    if PLACING.load(Ordering::Relaxed) && std::panic::catch_unwind(|| is_prop(comp)).unwrap_or(false) {
        *((comp + OFF_COMP_COLOUR_2) as *mut u32) = BLACK;
        if readable(comp + crate::offsets::OFF_PROP_PITCH, 4) {
            *((comp + crate::offsets::OFF_PROP_PITCH) as *mut i32) = 0;
        }
    }
    r
}

#[cfg(feature = "standalone")]
unsafe fn hook<T: Copy>(base: usize, rva: Option<usize>, detour: *mut c_void, what: &str, slot: &'static stormworks_core::hook::Original<T>) -> bool {
    match stormworks_core::hook::install_rva(what, base, rva, detour, slot) {
        Ok(_) => true,
        Err(e) => {
            log_line(&format!("paint pick: {e}"));
            false
        }
    }
}

/// Install the hooks (under `hook::Exclusive`, at startup).
pub(crate) unsafe fn install(base: usize) {
    let a = stormworks_core::addrs::get();
    if let Some(r) = a.ret_mesh0 {
        RET_MESH0.store(base + r, Ordering::Relaxed);
    }
    if let Some(r) = a.ret_paint {
        RET_PAINT.store(base + r, Ordering::Relaxed);
    }
    #[cfg(feature = "standalone")]
    {
        if hook(base, a.place, place_detour as *mut c_void, "placement", &ORIGINAL_PLACE)
            && hook(base, a.set_colours, set_colours_detour as *mut c_void, "set colours", &ORIGINAL_SET_COLOURS)
        {
            log_line("paint pick: new propellers get a black spinner accent and zero blade pitch");
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        let place_ok = a.place.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, place_detour, ORIGINAL_PLACE));
        let colours_ok = place_ok && a.set_colours.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, set_colours_detour, ORIGINAL_SET_COLOURS));
        if colours_ok {
            log_line("paint pick: new propellers get a black spinner accent and zero blade pitch");
        }
    }
    let Some(r_grow) = a.ring_grow else {
        log_line("paint pick: hit ring grow not resolved; spinners not paintable");
        return;
    };
    let _ = RING_GROW.set(std::mem::transmute::<usize, RingGrow>(base + r_grow));
    if a.ret_mesh0.is_none() {
        log_line("paint pick: mesh raycast return site not resolved; spinners not paintable");
        return;
    }
    #[cfg(feature = "standalone")]
    {
        if !hook(base, a.raycast, raycast_shim as *mut c_void, "mesh raycast", &ORIGINAL_RAYCAST) {
            return;
        }
        if a.ret_paint.is_some() && hook(base, a.voxels, voxels_shim as *mut c_void, "voxel raycast", &ORIGINAL_VOXELS) {
            log_line("paint pick: spinners paintable (body colour 1, accent colour 2)");
            return;
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        if !a.raycast.is_some_and(|r| crate::hook::verify(base + r, &[]) && aero_shim_install_raycast(base + r, raycast_swml)) {
            log_line("paint pick: mesh raycast hook failed");
            return;
        }
        if a.ret_paint.is_some() && a.voxels.is_some_and(|r| crate::hook::verify(base + r, &[]) && aero_shim_install_voxels(base + r, voxels_swml)) {
            log_line("paint pick: spinners paintable (body colour 1, accent colour 2)");
            return;
        }
    }
    log_line("paint pick: spinners paintable only where the click crosses the part's block");
}
