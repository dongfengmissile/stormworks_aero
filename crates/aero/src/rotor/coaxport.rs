//! A coaxial rotor part's top power connection only where its head drives a rotor stacked on it
//! (docs/HUB_MODELS.md, "Coaxial hubs"): on a part flown as a rotor only "Coaxial (lower)" keeps
//! it, every other hub (the default Hingeless too) hides its octagon; parts flown as propellers
//! keep it. The face is a definition surface (orientation 2 = +y, shape 3) the
//! chunk mesh builders emit per component (knowledge/rendering.md, "coax-port RE"): a mid-function
//! hook in each builder's surface loop skips it for those parts, and the workbench rebuilds a
//! body's chunks when one of its parts changes (`editor_tick`). The torque link through it is left
//! alone: the game builds it from both parts' surfaces, and only one side's site is known.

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
const RVA_PASS_A: usize = 0x004A_703B;
const PASS_A_BYTES: [u8; 10] = [0x83, 0x7E, 0x38, 0x00, 0x0F, 0x84, 0xB2, 0x0A, 0x00, 0x00];
const RVA_PASS_A_NEXT: usize = 0x004A_7AF7;
const RVA_PASS_A_BACK: usize = 0x004A_7045;
const RVA_PASS_B: usize = 0x004A_5CDF;
const PASS_B_BYTES: [u8; 8] = [0x48, 0x8B, 0x34, 0xD0, 0x44, 0x8B, 0x46, 0x08];
const RVA_PASS_B_NEXT: usize = 0x004A_67BD;
const RVA_PASS_B_BACK: usize = 0x004A_5CE7;
/// `body_rebuild_dirty_chunks(body, ctx, grid)` (the workbench's grid toggle, editor event 68).
const RVA_REBUILD: usize = 0x004A_5650;
const REBUILD_PROLOGUE: [u8; 24] = [0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x55, 0x57, 0x41, 0x54, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8B, 0xEC, 0x48, 0x83, 0xEC];
/// Editor: build context (`E+8`), grid-lines setting byte pointer (`E+0xE38`).
const OFF_EDITOR_CTX: usize = 0x8;
const OFF_EDITOR_GRID: usize = 0xE38;
const OFF_COMP_BODY: usize = 0x28;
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
unsafe fn keeps(comp: usize, m: Option<&crate::marks::Mark>) -> Option<bool> {
    if comp < PTR_MIN || !readable(comp + 0x58, 8) {
        return None;
    }
    let v = read_usize_at(comp + 0x58);
    if v < PTR_MIN || !readable(v + OFF_DEF_PROP_FLAGS, 4) {
        return None;
    }
    let flags = read_u32_at(v + OFF_DEF_PROP_FLAGS);
    if flags & DEF_FLAG_COAXIAL == 0 {
        return None;
    }
    let rotor = m.and_then(|m| m.airscrew).map_or(flags & 4 == 0, |a| !a);
    Some(!rotor || keeps_top(m.and_then(|m| m.hub)))
}

/// Predicate of both builder hooks: skip this surface of this component.
unsafe extern "system" fn hide_face(comp: usize, surf: usize) -> bool {
    std::panic::catch_unwind(|| hidden(comp, surf)).unwrap_or(false)
}

unsafe fn hidden(comp: usize, surf: usize) -> bool {
    if surf < PTR_MIN || comp < PTR_MIN || read_u32_at(surf + OFF_SURF_ORIENT) != 2 || read_u32_at(surf + OFF_SURF_SHAPE) != 3 {
        return false;
    }
    keeps(comp, crate::marks::get(comp).as_ref()) == Some(false)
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
    for s in sites {
        let name = s.name;
        match crate::game::midhook::install(s) {
            Ok(()) => log_line(&format!("coaxial top connection: {name} hooked")),
            Err(e) => {
                log_line(&format!("coaxial top connection: {e}; the octagon shows on every coaxial part"));
                return;
            }
        }
    }
}

/// Each part's top-connection state as last baked, by component.
static BAKED: Mutex<Option<HashMap<usize, bool>>> = Mutex::new(None);
static SEEN_GEN: AtomicU64 = AtomicU64::new(u64::MAX);

/// Workbench tick: when the marks change, rebuild the chunks of every body whose coaxial part
/// changed whether its top connection shows (also after a vehicle loads, its marks read after
/// the build).
pub(crate) unsafe fn editor_tick(editor: usize) {
    let gen = crate::marks::GEN.load(Ordering::Relaxed);
    if SEEN_GEN.swap(gen, Ordering::Relaxed) == gen || editor < PTR_MIN || !readable(editor + OFF_EDITOR_GRID, 8) {
        return;
    }
    let mut baked = BAKED.lock().unwrap_or_else(|p| p.into_inner());
    let baked = baked.get_or_insert_with(HashMap::new);
    // Marked coaxial parts; a part without marks was built as `keeps(comp, None)`.
    let marked: Vec<(usize, String)> = stormworks_core::marks::table().iter().map(|(c, t)| (*c, t.clone())).collect();
    let mut now: HashMap<usize, bool> = HashMap::new();
    for (comp, text) in &marked {
        if let Some(k) = keeps(*comp, Some(&crate::marks::Mark::decode(text))) {
            now.insert(*comp, k);
        }
    }
    let mut bodies: Vec<usize> = Vec::new();
    for (&comp, &keep) in &now {
        if baked.get(&comp).copied().or_else(|| keeps(comp, None)) != Some(keep) {
            bodies.push(comp);
        }
    }
    for (&comp, &keep) in baked.iter() {
        if !now.contains_key(&comp) && keeps(comp, None).is_some_and(|k| k != keep) {
            bodies.push(comp);
        }
    }
    *baked = now;
    if bodies.is_empty() {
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
    let mut done = Vec::new();
    for comp in bodies {
        // Only live coaxial parts (a stale pointer's def no longer reads as one).
        if !readable(comp + 0x58, 8) || !readable(comp + OFF_COMP_BODY, 8) {
            continue;
        }
        let v = read_usize_at(comp + 0x58);
        if !readable(v + OFF_DEF_PROP_FLAGS, 4) || read_u32_at(v + OFF_DEF_PROP_FLAGS) & DEF_FLAG_COAXIAL == 0 {
            continue;
        }
        let body = read_usize_at(comp + OFF_COMP_BODY);
        if body < PTR_MIN || done.contains(&body) {
            continue;
        }
        done.push(body);
        rebuild(body, ctx, *(grid as *const u8));
    }
    if !done.is_empty() {
        log_line(&format!("coaxial top connection: {} bodies rebuilt", done.len()));
    }
}
