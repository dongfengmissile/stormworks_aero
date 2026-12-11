//! A coaxial rotor part's top power connection only where its head drives a rotor stacked on it
//! (docs/HUB_MODELS.md, "Coaxial hubs"): on a part flown as a rotor only "Coaxial (lower)" keeps
//! it, every other hub (the default Hingeless too) hides its octagon; parts flown as propellers
//! keep it. The face is a definition surface (orientation 2 = +y, shape 3) the
//! chunk mesh builders emit per component (knowledge/rendering.md, "coax-port RE"): a mid-function
//! hook in each builder's surface loop skips it for those parts, and the workbench rebuilds a
//! body's chunks when one of its parts changes (`editor_tick`). The workbench finds the face's power
//! node (hover, tooltip, click, placement) only through the component's surface lookup, so a hook
//! there returns no surface for a hidden face. The torque link through it is left alone: the game
//! builds it from both parts' surfaces, and only one side's site is known.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;

use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::game::midhook::{Asm, Site};
use crate::offsets::*;
use crate::physics::prop::Hub;

/// Chunk mesh builder pass A (0x4A6D70) at its shape-0 test, pass B (0x4A5A10) where it loads the
/// surface; both keep the component in r15 and the surface in rsi (build `22e792753489`).
const RVA_PASS_A: usize = 0x506a7b;
const PASS_A_BYTES: [u8; 10] = [0x83, 0x7E, 0x38, 0x00, 0x0F, 0x84, 0xB2, 0x0A, 0x00, 0x00];
const RVA_PASS_A_NEXT: usize = 0x507537;
const RVA_PASS_A_BACK: usize = 0x506a85;
const RVA_PASS_B: usize = 0x50571f;
const PASS_B_BYTES: [u8; 8] = [0x48, 0x8B, 0x34, 0xD0, 0x44, 0x8B, 0x46, 0x08];
const RVA_PASS_B_NEXT: usize = 0x5061ff;
const RVA_PASS_B_BACK: usize = 0x505727;
/// `body_rebuild_dirty_chunks(body, ctx, grid)` (the workbench's grid toggle, editor event 68).
const RVA_REBUILD: usize = 0x505090;
const REBUILD_PROLOGUE: [u8; 24] = [0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x55, 0x57, 0x41, 0x54, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8B, 0xEC, 0x48, 0x83, 0xEC];
/// `component_surface_at(comp, int3* local cell, body direction) -> surface*` (vtable slot 77,
/// shared by every class but the microprocessor; editor callers only), installed build
/// `ef7b6b1e688d`. Its prologue is checked around a rip displacement (bytes 39..43).
const RVA_SURFACE_AT: usize = 0x38c440;
const SURFACE_AT_HEAD: [u8; 39] = [
    0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x4C, 0x8B, 0xDA, 0x48, 0x8B, 0xF9, 0x41, 0xBA, 0x01, 0x00, 0x00, 0x00, 0x41, 0x83, 0xF8, 0x05, 0x77, 0x53, 0x49, 0x63, 0xC0, 0x48, 0x8D, 0x0D,
];
const SURFACE_AT_TAIL: [u8; 8] = [0x44, 0x8B, 0x84, 0x81, 0xB8, 0xC5, 0x38, 0x00];
type SurfaceAt = unsafe extern "system" fn(usize, usize, u32) -> usize;
static ORIGINAL_SURFACE_AT: std::sync::OnceLock<SurfaceAt> = std::sync::OnceLock::new();

/// A hidden face has no surface for the workbench, so its power node can't be hovered or used.
unsafe extern "system" fn surface_at_detour(comp: usize, cell: usize, dir: u32) -> usize {
    let Some(orig) = ORIGINAL_SURFACE_AT.get() else { return 0 };
    let s = orig(comp, cell, dir);
    if s != 0 && std::panic::catch_unwind(|| hidden(comp, s)).unwrap_or(false) {
        return 0;
    }
    s
}

unsafe fn install_surface_hook(base: usize) {
    use minhook::MinHook;
    let at = base + RVA_SURFACE_AT;
    if !crate::memory::bytes_match(at, &SURFACE_AT_HEAD) || !crate::memory::bytes_match(at + 43, &SURFACE_AT_TAIL) {
        log_line("coaxial top connection: surface lookup not the known one; hidden faces keep their node in the workbench");
        return;
    }
    let hooked = MinHook::create_hook(at as *mut std::ffi::c_void, surface_at_detour as *mut std::ffi::c_void).and_then(|orig| {
        let _ = ORIGINAL_SURFACE_AT.set(std::mem::transmute::<*mut std::ffi::c_void, SurfaceAt>(orig));
        MinHook::enable_hook(at as *mut std::ffi::c_void)
    });
    match hooked {
        Ok(()) => log_line("coaxial top connection: surface lookup hooked (hidden faces have no node)"),
        Err(e) => log_line(&format!("coaxial top connection: surface lookup hook: {e:?}; hidden faces keep their node in the workbench")),
    }
}

/// Editor: build context (`E+8`), grid-lines setting byte pointer (`E+0xE38`).
const OFF_EDITOR_CTX: usize = 0x8;
const OFF_EDITOR_GRID: usize = 0xe70;
/// Surface record: orientation, shape.
const OFF_SURF_ORIENT: usize = 0xC;
const OFF_SURF_SHAPE: usize = 0x38;
const DEF_FLAG_COAXIAL: u32 = 0x4000_0000;

/// Whether a rotor's top connection shows, by its hub setting.
pub(crate) fn keeps_top(hub: Option<Hub>) -> bool {
    hub == Some(Hub::CoaxialLower)
}

/// A live coaxial part (`Some`), and whether it keeps its top connection with these marks: flown
/// as a propeller (`marks` shape, else its definition's), or a rotor with the lower coaxial head.
/// An Aircraft Propeller with the front connection (`propport`) keeps it with Pass-through on.
unsafe fn keeps(comp: usize, m: Option<&crate::marks::Mark>) -> Option<bool> {
    if comp < PTR_MIN || !readable(comp + 0x58, 8) {
        return None;
    }
    let v = read_usize_at(comp + 0x58);
    if v < PTR_MIN || !readable(v + OFF_DEF_PROP_FLAGS, 4) {
        return None;
    }
    if crate::rotor::propport::hooks::live() && crate::game::editor::def_name(v).is_some_and(|n| crate::marks::aircraft_propeller(&n)) {
        return Some(m.and_then(|m| m.prop).is_some_and(|p| p.pass()));
    }
    let flags = read_u32_at(v + OFF_DEF_PROP_FLAGS);
    if flags & DEF_FLAG_COAXIAL == 0 {
        return None;
    }
    let rotor = flags & 4 == 0;
    Some(!rotor || keeps_top(m.and_then(|m| m.hub)))
}

/// Predicate of both builder hooks: skip this surface of this component.
unsafe extern "system" fn hide_face(comp: usize, surf: usize) -> bool {
    std::panic::catch_unwind(|| hidden(comp, surf)).unwrap_or(false)
}

unsafe fn hidden(comp: usize, surf: usize) -> bool {
    if surf < PTR_MIN || comp < PTR_MIN || read_u32_at(surf + OFF_SURF_SHAPE) != 3 || !readable(comp + 0x58, 8) {
        return false;
    }
    // The +y face; a variant mirrored in y has it facing -y (the back connection then faces +y).
    let v = read_usize_at(comp + 0x58);
    let mirrored_y = v >= PTR_MIN && readable(v + OFF_DEF_MIRROR, 1) && *((v + OFF_DEF_MIRROR) as *const u8) & 2 != 0;
    let front = if mirrored_y && crate::game::editor::def_name(v).is_some_and(|n| crate::marks::aircraft_propeller(&n)) { 3 } else { 2 };
    read_u32_at(surf + OFF_SURF_ORIENT) == front && keeps(comp, crate::marks::get(comp).as_ref()) == Some(false)
}

/// Install both builder hooks (under `hook::Exclusive`, at startup).
pub(crate) unsafe fn install(base: usize) {
    let mut a = Asm::default();
    a.b(&PASS_A_BYTES[..4]).jcc_abs(4, base + RVA_PASS_A_NEXT).jmp_abs(base + RVA_PASS_A_BACK);
    let mut b = Asm::default();
    b.b(&PASS_B_BYTES[4..]).jmp_abs(base + RVA_PASS_B_BACK);
    // rcx = r15 (component), rdx = rsi (surface).
    const ARGS: [u8; 6] = [0x4C, 0x89, 0xF9, 0x48, 0x89, 0xF2];
    let sites = [
        Site { name: "chunk pass A", at: base + RVA_PASS_A, expect: &PASS_A_BYTES, pre: &[], args: &ARGS, orig: a, skip: base + RVA_PASS_A_NEXT, pred: hide_face },
        Site { name: "chunk pass B", at: base + RVA_PASS_B, expect: &PASS_B_BYTES, pre: &PASS_B_BYTES[..4], args: &ARGS, orig: b, skip: base + RVA_PASS_B_NEXT, pred: hide_face },
    ];
    for s in &sites {
        if !crate::memory::bytes_match(s.at, s.expect) {
            log_line(&format!("coaxial top connection: {} bytes at {:#x} are not the known ones; the octagon shows on every coaxial part", s.name, s.at));
            return;
        }
    }
    let mut installed = false;
    for s in sites {
        let name = s.name;
        match crate::game::midhook::install(s) {
            Ok(()) => {
                installed = true;
                log_line(&format!("coaxial top connection: {name} hooked"));
            }
            Err(e) => {
                if installed {
                    crate::game::midhook::restore_all();
                }
                log_line(&format!("coaxial top connection: {e}; the octagon shows on every coaxial part"));
                return;
            }
        }
    }
    // Only with the faces hidden: a node without its face would be worse than both showing.
    install_surface_hook(base);
}

/// Each part's top-connection state as last baked, by component, for the workbench vehicle
/// `BAKED.0`.
static BAKED: Mutex<Option<(usize, HashMap<usize, bool>)>> = Mutex::new(None);
static SEEN_GEN: AtomicU64 = AtomicU64::new(u64::MAX);

/// Workbench tick: when the marks change, rebuild the chunks of every body of the workbench
/// vehicle whose coaxial part changed whether its top connection shows (also after a vehicle
/// loads, its marks read after the build).
///
/// Only the live workbench vehicle's parts and bodies, read from the vehicle this tick. This
/// once walked the whole marks table instead: it keeps the pointers of parts long freed (any
/// vehicle, flown or despawned), and a freed part whose memory read as a coaxial one had its
/// "body" rebuilt, which crashed inside the game's chunk builder (issue #9, moving a vehicle to
/// the workbench: the marks change then).
pub(crate) unsafe fn editor_tick(editor: usize) {
    let gen = crate::marks::GEN.load(Ordering::Relaxed);
    if SEEN_GEN.swap(gen, Ordering::Relaxed) == gen || editor < PTR_MIN || !readable(editor + OFF_EDITOR_GRID, 8) {
        return;
    }
    let vehicle = read_usize_at(editor + stormworks_core::offsets::OFF_EDITOR_VEHICLE);
    let (Some((raw, ptrs)), Some(bodies)) = (stormworks_core::editor::read_raw(editor), stormworks_core::editor::vehicle_bodies(vehicle)) else {
        return;
    };
    let mut baked = BAKED.lock().unwrap_or_else(|p| p.into_inner());
    // Another vehicle: its chunks were built before its marks were read, as without marks.
    if baked.as_ref().is_none_or(|b| b.0 != vehicle) {
        *baked = Some((vehicle, HashMap::new()));
    }
    let Some((_, baked)) = baked.as_mut() else { return };
    let mut now: HashMap<usize, bool> = HashMap::new();
    let mut stale: Vec<usize> = Vec::new();
    for (r, &comp) in raw.iter().zip(&ptrs) {
        let Some(keep) = keeps(comp, crate::marks::get(comp).as_ref()) else { continue };
        now.insert(comp, keep);
        if baked.get(&comp).copied().or_else(|| keeps(comp, None)) != Some(keep) {
            if let Some(&body) = bodies.get(r.3 as usize) {
                if !stale.contains(&body) {
                    stale.push(body);
                }
            }
        }
    }
    *baked = now;
    if stale.is_empty() {
        return;
    }
    let base = stormworks_core::state::MODULE_BASE.load(Ordering::Relaxed);
    if !crate::memory::bytes_match(base + RVA_REBUILD, &REBUILD_PROLOGUE) {
        return;
    }
    let rebuild: unsafe extern "system" fn(usize, usize, u8) = std::mem::transmute(base + RVA_REBUILD);
    let ctx = read_usize_at(editor + OFF_EDITOR_CTX);
    let grid = read_usize_at(editor + OFF_EDITOR_GRID);
    if ctx < PTR_MIN || grid < PTR_MIN || !readable(grid, 1) {
        return;
    }
    let done = stale;
    for &body in &done {
        rebuild(body, ctx, *(grid as *const u8));
    }
    if !done.is_empty() {
        log_line(&format!("coaxial top connection: {} bodies rebuilt", done.len()));
    }
}
