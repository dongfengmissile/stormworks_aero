//! The workbench paint tool on the Aircraft Propeller's modelled head (`hubdraw`).
//!
//! The tool picks a colour slot by the paint marker of the mesh triangle it hits, testing only
//! parts whose block the ray crosses, against the game's own meshes. So: a click on a drawn
//! spinner makes its part the first candidate (`vehicle_raycast_voxels`), that part's mesh_0
//! test hits the drawn head instead of the game's hub and reports the marker under the click
//! (body: colour 1, accent: colour 2), and a newly placed propeller's colour 2 starts black.
//! Addresses: build `ef7b6b1e688d`.

use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::OnceLock;

use crate::logging::log_line;
use crate::memory::{bytes_match, read_u32_at, read_usize_at, readable, PTR_MIN};

/// `mesh_obj_raycast_cpu(obj, ray {f64 origin[3], f32 dir[3]}, f64 mesh_to_world[16], f32* dist,
/// u8 flip, u32* colour) -> u8 hit`, and its mesh_0 call in the editor's click (component in r14).
const RVA_RAYCAST: usize = 0x32DEA0;
const RAYCAST_PROLOGUE: [u8; 32] = [
    0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x08, 0x55, 0x56, 0x57, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8D, 0xA8, 0x18, 0xFF, 0xFF, 0xFF, 0x48, 0x81, 0xEC, 0xB0, 0x01, 0x00, 0x00,
];
const RVA_RET_MESH0: usize = 0x838777;
/// `vehicle_raycast_voxels(vehicle, f64 seg[6], hit ring*, ?, u8) -> u8`: the parts whose blocks
/// a segment crosses, nearest first; its paint tool call returns to `RVA_RET_PAINT`.
const RVA_VOXELS: usize = 0x522680;
const VOXELS_PROLOGUE: [u8; 32] = [
    0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x10, 0x55, 0x56, 0x57, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8D, 0xA8, 0x98, 0xFD, 0xFF, 0xFF, 0x48, 0x81, 0xEC, 0x30, 0x03, 0x00, 0x00,
];
const RVA_RET_PAINT: usize = 0x837F9E;
/// `hitlist_ring_grow(ring*, new_cap)`: the game's own allocation (the caller frees the ring).
const RVA_RING_GROW: usize = 0x942B90;
const RING_GROW_PROLOGUE: [u8; 8] = [0x40, 0x56, 0x57, 0x48, 0x83, 0xEC, 0x28, 0x48];
/// `editor_place_new_component(editor, variant, ?, spec) -> comp` and the components' shared
/// `set_colours(comp, u32)` (vtable slot 2), which it calls for the part and its mirror twin.
const RVA_PLACE: usize = 0x85C610;
const PLACE_PROLOGUE: [u8; 29] = [0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x6C, 0x24, 0x18, 0x48, 0x89, 0x74, 0x24, 0x20, 0x57, 0x48, 0x83, 0xEC, 0x50, 0x49, 0x8B, 0xE8, 0x4C, 0x8B, 0xD2, 0x48, 0x8B, 0xF1];
const RVA_SET_COLOURS: usize = 0x389610;
const SET_COLOURS_PROLOGUE: [u8; 26] = [0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0x01, 0x8B, 0xDA, 0x48, 0x8B, 0xF9, 0x89, 0x51, 0x60];

/// Component: voxel position (i32 ×3), body, definition variant, paint colour 2 (RGBA8).
const OFF_COMP_VOXEL: usize = 0x18;
const OFF_COMP_BODY: usize = 0x28;
const OFF_COMP_COLOUR_2: usize = 0x64;
/// Body: its vehicle. Hit ring {entries, u32 cap, u32 head, u32 count} of 72-byte hits {voxel,
/// body, voxel + face normal, body, comp, f32 distance, f32 point[3]}.
const OFF_BODY_VEHICLE: usize = 0x1F8;
const HIT_SIZE: usize = 72;
const BLACK: u32 = u32::from_le_bytes([0, 0, 0, 0xFF]);

type Raycast = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
type Voxels = unsafe extern "system" fn(usize, usize, usize, usize, usize) -> usize;
type RingGrow = unsafe extern "system" fn(usize, u32);
type Place = unsafe extern "system" fn(usize, usize, usize, usize) -> usize;
type SetColours = unsafe extern "system" fn(usize, u32) -> usize;
static ORIGINAL_RAYCAST: OnceLock<Raycast> = OnceLock::new();
static ORIGINAL_VOXELS: OnceLock<Voxels> = OnceLock::new();
static RING_GROW: OnceLock<RingGrow> = OnceLock::new();
static ORIGINAL_PLACE: OnceLock<Place> = OnceLock::new();
static ORIGINAL_SET_COLOURS: OnceLock<SetColours> = OnceLock::new();
static BASE: AtomicUsize = AtomicUsize::new(0);
/// Caller and r14 of the current raycast, stored by the naked shims (the editor's click runs on
/// one thread; a call from elsewhere only ever sees a return address that is not ours).
static RAY_RET: AtomicUsize = AtomicUsize::new(0);
static RAY_R14: AtomicUsize = AtomicUsize::new(0);
static VOXELS_RET: AtomicUsize = AtomicUsize::new(0);
static PLACING: AtomicBool = AtomicBool::new(false);

#[unsafe(naked)]
unsafe extern "system" fn raycast_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "mov [rip + {r14}], r14", "jmp {detour}", ret = sym RAY_RET, r14 = sym RAY_R14, detour = sym raycast_detour);
}
#[unsafe(naked)]
unsafe extern "system" fn voxels_shim() {
    core::arch::naked_asm!("mov rax, [rsp]", "mov [rip + {ret}], rax", "jmp {detour}", ret = sym VOXELS_RET, detour = sym voxels_detour);
}

fn is_prop(comp: usize) -> bool {
    unsafe { comp >= PTR_MIN && readable(comp + 0x58, 8) && crate::game::editor::def_name(read_usize_at(comp + 0x58)).is_some_and(|n| crate::marks::aircraft_propeller(&n)) }
}

unsafe extern "system" fn raycast_detour(obj: usize, ray: usize, m: usize, dist: usize, flip: usize, colour: usize) -> usize {
    let Some(orig) = ORIGINAL_RAYCAST.get() else { return 0 };
    if RAY_RET.load(Ordering::Relaxed) == BASE.load(Ordering::Relaxed) + RVA_RET_MESH0 {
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

/// The paint click: a drawn spinner the segment hits puts its part first in the hit ring.
unsafe extern "system" fn voxels_detour(vehicle: usize, seg: usize, ring: usize, a4: usize, a5: usize) -> usize {
    let Some(orig) = ORIGINAL_VOXELS.get() else { return 0 };
    let r = orig(vehicle, seg, ring, a4, a5);
    if VOXELS_RET.load(Ordering::Relaxed) != BASE.load(Ordering::Relaxed) + RVA_RET_PAINT {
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
    let Some(orig) = ORIGINAL_PLACE.get() else { return 0 };
    PLACING.store(true, Ordering::Relaxed);
    let r = orig(editor, variant, a3, spec);
    PLACING.store(false, Ordering::Relaxed);
    r
}

/// A propeller placed from the inventory (and its mirror twin): its spinner accent starts black.
unsafe extern "system" fn set_colours_detour(comp: usize, colour: u32) -> usize {
    let Some(orig) = ORIGINAL_SET_COLOURS.get() else { return 0 };
    let r = orig(comp, colour);
    if PLACING.load(Ordering::Relaxed) && std::panic::catch_unwind(|| is_prop(comp)).unwrap_or(false) {
        *((comp + OFF_COMP_COLOUR_2) as *mut u32) = BLACK;
    }
    r
}

unsafe fn hook(base: usize, rva: usize, prologue: &[u8], detour: *mut c_void, what: &str) -> Option<*mut c_void> {
    use minhook::MinHook;
    let at = (base + rva) as *mut c_void;
    if !bytes_match(at as usize, prologue) {
        log_line(&format!("paint pick: {what} not the known one"));
        return None;
    }
    match MinHook::create_hook(at, detour).and_then(|o| MinHook::enable_hook(at).map(|()| o)) {
        Ok(o) => Some(o),
        Err(e) => {
            log_line(&format!("paint pick: {what}: {e:?}"));
            None
        }
    }
}

/// Install the three hooks (under `hook::Exclusive`, at startup).
pub(crate) unsafe fn install(base: usize) {
    BASE.store(base, Ordering::Relaxed);
    if let Some(o) = hook(base, RVA_PLACE, &PLACE_PROLOGUE, place_detour as *mut c_void, "placement") {
        let _ = ORIGINAL_PLACE.set(std::mem::transmute::<*mut c_void, Place>(o));
        if let Some(o) = hook(base, RVA_SET_COLOURS, &SET_COLOURS_PROLOGUE, set_colours_detour as *mut c_void, "set colours") {
            let _ = ORIGINAL_SET_COLOURS.set(std::mem::transmute::<*mut c_void, SetColours>(o));
            log_line("paint pick: new propellers get a black spinner accent");
        }
    }
    if !bytes_match(base + RVA_RING_GROW, &RING_GROW_PROLOGUE) {
        log_line("paint pick: hit ring grow not the known one; spinners not paintable");
        return;
    }
    let _ = RING_GROW.set(std::mem::transmute::<usize, RingGrow>(base + RVA_RING_GROW));
    let Some(o) = hook(base, RVA_RAYCAST, &RAYCAST_PROLOGUE, raycast_shim as *mut c_void, "mesh raycast") else { return };
    let _ = ORIGINAL_RAYCAST.set(std::mem::transmute::<*mut c_void, Raycast>(o));
    if let Some(o) = hook(base, RVA_VOXELS, &VOXELS_PROLOGUE, voxels_shim as *mut c_void, "voxel raycast") {
        let _ = ORIGINAL_VOXELS.set(std::mem::transmute::<*mut c_void, Voxels>(o));
        log_line("paint pick: spinners paintable (body colour 1, accent colour 2)");
    } else {
        log_line("paint pick: spinners paintable only where the click crosses the part's block");
    }
}
