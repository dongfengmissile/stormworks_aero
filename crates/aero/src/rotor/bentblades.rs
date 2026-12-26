//! Bent blades drawn by the game. As a world loads, the plugin has the game load bent copies of
//! each blade mesh (`bladebend`) as mesh objects of its own, beside the definition's (knowledge/
//! rendering.md, "Definition mesh objects and loading a mesh at runtime"); `blur::mesh1_detour`
//! draws the copy nearest a blade's bend through the game's own blade draw, which then pushes the
//! copy's items in every colour set and the shadow and depth passes as it does the blade's own.
//!
//! The copies live as long as the plugin: each sits in a block laid out like a definition up to
//! its mesh_1 object (`OFF_DEF_MESH1`), so a stand-in definition variant pointing at the block
//! draws it. A new world re-creates every definition and its own copies; the last world's are
//! left alone (their game resources went with it).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard};

use crate::rotor::bladebend::{self, Mesh, Sub, Vert};
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::offsets::{OFF_DEF_CLASS, OFF_DEF_MESH1, OFF_DEF_PROP_FLAGS};
use crate::state::MODULE_BASE;

/// `definition_finalize_variant(def, fs, evq, ?, u8, embedded table*)`, on the thread that
/// loads the world's definitions.
pub(crate) type Finalize = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
pub(crate) static ORIGINAL_FINALIZE: stormworks_core::hook::Original<Finalize> = stormworks_core::hook::Original::new();

pub(crate) unsafe fn install(base: usize, rva: usize) -> Result<(), String> {
    #[cfg(feature = "standalone")]
    {
        crate::hook::install_rva("definition_finalize_variant", base, Some(rva), finalize_detour as *mut std::ffi::c_void, &ORIGINAL_FINALIZE).map(|_| ())
    }
    #[cfg(not(feature = "standalone"))]
    {
        let at = base + rva;
        if crate::hook::verify(at, &[]) && swml::hook_address!(at, finalize_detour, ORIGINAL_FINALIZE) {
            Ok(())
        } else {
            Err(format!("definition_finalize_variant hook failed at {at:#x}"))
        }
    }
}

/// Mesh object: loaded flag, u16 index copy and count, vertex copy (28 B each) and count, the
/// queue it was loaded on, its GPU holder, and per shader a ring of submeshes.
const MESH_OBJ_LEN: usize = 0xA0;
const OBJ_INDICES: usize = 0x08;
const OBJ_VERTS: usize = 0x18;
pub(crate) const OBJ_EVQ: usize = 0x28;
pub(crate) const OBJ_HOLDER: usize = 0x30;
const OBJ_RINGS: usize = 0x40;
/// `draw_def_mesh1` reads only the variant's base (offset 0) and its mirror matrix and flip byte.
const OFF_VARIANT_MIRROR: usize = 0x7B0;
const MIRROR_LEN: usize = 0x48;
const TYPE_FORCE_EMITTER: u32 = 2;

/// Bend levels: the tip's angle above the unbent blade seen from the hub, degrees (0: the
/// game's own mesh). 1° apart, so the hub's turn that makes up the rest stays under half a degree.
const LEVELS_DEG: [f64; 12] = [-4.0, -3.0, -2.0, -1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
/// Pieces each blade is cut into along its span (`bladebend::subdivide`).
const PIECES: usize = 24;

struct Level {
    /// The tip's angle above the unbent blade, rad (`bladebend::tip_angle`).
    angle: f64,
    curve: Arc<bladebend::Bend>,
    /// The block: a stand-in definition whose mesh_1 object is the copy.
    block: usize,
    ready: AtomicBool,
}

struct Bent {
    evq: usize,
    levels: Vec<Level>,
    cut: Mesh,
    /// Non-stock widths, keyed by bend level and hundredths of the stock chord.
    widened: Mutex<HashMap<(usize, u8), usize>>,
}

/// By base definition (`*variant`), for the world that loaded it.
static TABLE: LazyLock<Mutex<HashMap<usize, Arc<Bent>>>> = LazyLock::new(Default::default);

fn table() -> MutexGuard<'static, HashMap<usize, Arc<Bent>>> {
    TABLE.lock().unwrap_or_else(|p| p.into_inner())
}

#[repr(C)]
struct Blob {
    data: *const u8,
    len: u32,
}

#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn finalize_detour(def: usize, fs: usize, evq: usize, a4: usize, a5: usize, a6: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_FINALIZE) else { return 0 };
    let r = orig(def, fs, evq, a4, a5, a6);
    let _ = std::panic::catch_unwind(|| crate::rotor::blur::forget_def(def));
    let _ = std::panic::catch_unwind(|| build(def, evq));
    let _ = std::panic::catch_unwind(|| crate::rotor::hubdraw::strip_base(def, evq));
    let _ = std::panic::catch_unwind(|| crate::rotor::hubdraw::replace_default_meshes(def, evq));
    r
}

/// A loaded mesh object's CPU copy as a mesh (the colours already remapped, so loading it again
/// leaves them as they are).
pub(crate) unsafe fn read_mesh(obj: usize) -> Option<Mesh> {
    let (ip, ic) = (read_usize_at(obj + OBJ_INDICES), read_u32_at(obj + OBJ_INDICES + 8) as usize);
    let (vp, vc) = (read_usize_at(obj + OBJ_VERTS), read_u32_at(obj + OBJ_VERTS + 8) as usize);
    if ip < PTR_MIN || vp < PTR_MIN || ic == 0 || vc == 0 || ic > 1 << 20 || vc > 65535 || !readable(ip, 2 * ic) || !readable(vp, 28 * vc) {
        return None;
    }
    let vb = std::slice::from_raw_parts(vp as *const u8, 28 * vc);
    let f = |b: &[u8]| f32::from_le_bytes(b.try_into().unwrap());
    let verts = vb
        .chunks_exact(28)
        .map(|v| Vert { pos: [f(&v[0..4]), f(&v[4..8]), f(&v[8..12])], rgba: v[12..16].try_into().unwrap(), normal: [f(&v[16..20]), f(&v[20..24]), f(&v[24..28])] })
        .collect();
    let indices: Vec<u32> = std::slice::from_raw_parts(ip as *const u16, ic).iter().map(|&i| i as u32).collect();
    if indices.iter().any(|&i| i as usize >= vc) {
        return None;
    }
    // Submeshes: per shader a ring {entries, cap, off, count} of {u16 first, u16 count, pad, f64 box[6]}.
    let mut subs = Vec::new();
    for shader in 0..3u16 {
        let ring = obj + OBJ_RINGS + 0x18 * shader as usize;
        let (base, cap, off, count) = (read_usize_at(ring), read_u32_at(ring + 8), read_u32_at(ring + 0xC), read_u32_at(ring + 0x10));
        if count == 0 {
            continue;
        }
        if base < PTR_MIN || cap == 0 || count > cap || !readable(base, 56 * cap as usize) {
            return None;
        }
        for i in 0..count {
            let e = base + 56 * ((off + i) % cap) as usize;
            let (first, n) = (*(e as *const u16) as u32, *((e + 2) as *const u16) as u32);
            let b: [f64; 6] = std::array::from_fn(|k| ((e + 8 + 8 * k) as *const f64).read_unaligned());
            if (first + n) as usize > ic {
                return None;
            }
            // Two empty strings and three floats: what the loader reads past the box and drops.
            subs.push(Sub { first, count: n, flags: [0, shader], aabb: b.map(|x| x as f32), tail: vec![0; 16] });
        }
    }
    (!subs.is_empty()).then_some(Mesh { verts, indices, subs })
}

/// The game's mesh loader is resolved.
pub(crate) unsafe fn loader_ok() -> bool {
    let a = stormworks_core::addrs::get();
    a.mesh_ctor.is_some() && a.mesh_load.is_some()
}

/// A `.mesh` file loaded into a new block laid out like a definition up to its mesh_1 object, on
/// `evq` (only from the thread that pushes onto it: the definition loader or the update thread).
/// Never freed: the game's draw items point into it.
pub(crate) unsafe fn load_block(file: &[u8], evq: usize) -> usize {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let a = stormworks_core::addrs::get();
    let (Some(r_ctor), Some(r_load)) = (a.mesh_ctor, a.mesh_load) else { return 0 };
    let ctor: unsafe extern "system" fn(usize) = std::mem::transmute(base + r_ctor);
    let load: unsafe extern "system" fn(usize, *const Blob, usize) = std::mem::transmute(base + r_load);
    let block = Box::leak(vec![0u128; (OFF_DEF_MESH1 + MESH_OBJ_LEN).div_ceil(16)].into_boxed_slice()).as_mut_ptr() as usize;
    ctor(block + OFF_DEF_MESH1);
    load(block + OFF_DEF_MESH1, &Blob { data: file.as_ptr(), len: file.len() as u32 }, evq);
    block
}

/// Load `file` into the existing mesh object `obj` (the loader resets it first: its old geometry
/// is released on `evq`, which must be the one it was loaded with), on `evq`'s producer thread.
pub(crate) unsafe fn reload(obj: usize, file: &[u8], evq: usize) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let Some(r_load) = stormworks_core::addrs::get().mesh_load else { return };
    let load: unsafe extern "system" fn(usize, *const Blob, usize) = std::mem::transmute(base + r_load);
    load(obj, &Blob { data: file.as_ptr(), len: file.len() as u32 }, evq);
}

/// After a definition loads: its bent blade copies, if it is a part with air blades.
unsafe fn build(def: usize, evq: usize) {
    table().remove(&def);
    if !readable(def, OFF_DEF_MESH1 + MESH_OBJ_LEN) || read_usize_at(def + 0x40) != 0 || evq < PTR_MIN {
        return;
    }
    if read_u32_at(def + OFF_DEF_CLASS) != TYPE_FORCE_EMITTER || read_u32_at(def + OFF_DEF_PROP_FLAGS) & 2 != 0 {
        return;
    }
    let obj = def + OFF_DEF_MESH1;
    if *(obj as *const u8) != 1 || read_u32_at(obj + OBJ_INDICES + 8) == 0 {
        return;
    }
    if !loader_ok() {
        static ONCE: AtomicBool = AtomicBool::new(false);
        if !ONCE.swap(true, Ordering::Relaxed) {
            log_line("bent blades: mesh loader prologue mismatch, blades drawn straight");
        }
        return;
    }
    let Some(mesh) = read_mesh(obj) else {
        log_line(&format!("bent blades: def {def:#x}: blade mesh unreadable"));
        return;
    };
    let Some(span) = bladebend::span_of(&mesh) else { return };
    let cut = bladebend::subdivide(&mesh, span, &bladebend::stations(span, PIECES));
    if cut.verts.len() > 65000 || cut.indices.len() > 65000 {
        log_line(&format!("bent blades: def {def:#x}: {} vertices cut, too many", cut.verts.len()));
        return;
    }
    let mut levels = Vec::with_capacity(LEVELS_DEG.len());
    for deg in LEVELS_DEG {
        let lift = bladebend::lift_for(span, deg.to_radians());
        let curve = Arc::new(bladebend::Bend::new(span, lift));
        let Some(file) = bladebend::write(&curve.mesh(&cut, 1.0)) else { continue };
        let block = load_block(&file, evq);
        levels.push(Level { angle: deg.to_radians(), curve, block, ready: AtomicBool::new(false) });
    }
    log_line(&format!("bent blades: def {def:#x}: {} levels, {} -> {} vertices, span {:.2} m", levels.len(), mesh.verts.len(), cut.verts.len(), span.len));
    table().insert(def, Arc::new(Bent { evq, levels, cut, widened: Mutex::default() }));
}

/// The copy's GPU mesh is up (the dispatcher reads these without null checks).
pub(crate) unsafe fn uploaded(obj: usize) -> bool {
    let h = read_usize_at(obj + OBJ_HOLDER);
    if h < PTR_MIN || !readable(h, 16) {
        return false;
    }
    let g = read_usize_at(h + 8);
    g >= PTR_MIN && readable(g, 0x68) && read_u32_at(g + 0x5C) != 0 && read_u32_at(g + 0x60) != 0 && read_u32_at(g + 0x64) != 0
}

/// The copy to draw for a blade of definition variant `variant` that should bend `want` rad
/// (toward its mesh +y). Called on the update thread, the resource queue's producer.
/// The returned block includes the width; None leaves the game's straight blade to be scaled.
pub(crate) unsafe fn pick(variant: usize, want: f64, width: f64) -> Option<(usize, f64, Arc<bladebend::Bend>)> {
    if !want.is_finite() || !readable(variant, 8) {
        return None;
    }
    let def = read_usize_at(variant);
    let bent = table().get(&def).cloned()?;
    let (index, l) = bent.levels.iter().enumerate().min_by(|(_, a), (_, b)| (a.angle - want).abs().total_cmp(&(b.angle - want).abs()))?;
    if want.abs() <= (l.angle - want).abs() || !readable(def + OFF_DEF_MESH1, MESH_OBJ_LEN) || read_usize_at(def + OFF_DEF_MESH1 + OBJ_EVQ) != bent.evq {
        return None;
    }
    let w = (width * 100.0).round() as u8;
    if w != 100 {
        // Only upload variants actually drawn. Like head kits, these blocks outlive draw items;
        // cap the cache rather than continually allocating as the width slider moves.
        let mut copies = bent.widened.lock().unwrap_or_else(|p| p.into_inner());
        let block = if let Some(&block) = copies.get(&(index, w)) {
            block
        } else {
            if copies.len() >= 128 || w == 0 {
                return None;
            }
            let file = bladebend::write(&l.curve.mesh(&bent.cut, w as f64 / 100.0))?;
            let block = load_block(&file, bent.evq);
            copies.insert((index, w), block);
            block
        };
        return (block != 0 && uploaded(block + OFF_DEF_MESH1)).then(|| (block, l.angle, l.curve.clone()));
    }
    if !l.ready.load(Ordering::Relaxed) {
        if !uploaded(l.block + OFF_DEF_MESH1) {
            return None;
        }
        l.ready.store(true, Ordering::Relaxed);
    }
    Some((l.block, l.angle, l.curve.clone()))
}

/// Runs `draw` with a stand-in for definition variant `variant` that draws `block`'s copy.
pub(crate) unsafe fn with_variant<R>(variant: usize, block: usize, draw: impl FnOnce(usize) -> R) -> Option<R> {
    if !readable(variant + OFF_VARIANT_MIRROR, MIRROR_LEN) {
        return None;
    }
    let mut v = [0u64; (OFF_VARIANT_MIRROR + MIRROR_LEN).div_ceil(8)];
    v[0] = block as u64;
    std::ptr::copy_nonoverlapping((variant + OFF_VARIANT_MIRROR) as *const u8, (v.as_mut_ptr() as *mut u8).add(OFF_VARIANT_MIRROR), MIRROR_LEN);
    Some(draw(v.as_ptr() as usize))
}

/// `holder` (a pushed item's mesh holder) is one of base definition `def`'s bent copies.
pub(crate) fn holds(def: usize, holder: usize) -> bool {
    let matches = |block| block != 0 && unsafe { read_usize_at(block + OFF_DEF_MESH1 + OBJ_HOLDER) } == holder;
    holder != 0 && table().get(&def).is_some_and(|b| {
        b.levels.iter().any(|l| matches(l.block)) || b.widened.lock().unwrap_or_else(|p| p.into_inner()).values().copied().any(matches)
    })
}
