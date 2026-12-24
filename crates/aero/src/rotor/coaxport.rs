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
#[cfg(feature = "standalone")]
use crate::game::midhook::{Asm, Site};
use crate::offsets::*;
use crate::physics::prop::Hub;

/// Chunk mesh builder pass A at its shape-0 test (`cmp dword [rsi+0x38], 0; jz next`), pass B
/// where it loads the surface (`mov rsi, [rax+rdx*8]; mov r8d, [rsi+8]`); both keep the component
/// in r15 and the surface in rsi.
#[cfg(feature = "standalone")]
const PASS_A_HEAD: [u8; 6] = [0x83, 0x7E, 0x38, 0x00, 0x0F, 0x84];
#[cfg(feature = "standalone")]
const PASS_B_BYTES: [u8; 8] = [0x48, 0x8B, 0x34, 0xD0, 0x44, 0x8B, 0x46, 0x08];
type SurfaceAt = unsafe extern "system" fn(usize, usize, u32) -> usize;
static ORIGINAL_SURFACE_AT: stormworks_core::hook::Original<SurfaceAt> = stormworks_core::hook::Original::new();

/// A hidden face has no surface for the workbench, so its power node can't be hovered or used.
unsafe extern "system" fn surface_at_detour(comp: usize, cell: usize, dir: u32) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_SURFACE_AT) else { return 0 };
    let s = orig(comp, cell, dir);
    if s != 0 && std::panic::catch_unwind(|| hidden(comp, s)).unwrap_or(false) {
        return 0;
    }
    s
}

unsafe fn install_surface_hook(base: usize) {
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("surface lookup", base, stormworks_core::addrs::get().surface_at, surface_at_detour as *mut std::ffi::c_void, &ORIGINAL_SURFACE_AT) {
        Ok(_) => log_line("coaxial top connection: surface lookup hooked (hidden faces have no node)"),
        Err(e) => log_line(&format!("coaxial top connection: {e}; hidden faces keep their node in the workbench")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = stormworks_core::addrs::get().surface_at {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, surface_at_detour, ORIGINAL_SURFACE_AT) {
                log_line("coaxial top connection: surface lookup hooked (hidden faces have no node)");
                return;
            }
        }
        log_line("coaxial top connection: surface lookup hook failed; hidden faces keep their node in the workbench");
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

unsafe fn hidden_on_variant(v: usize, surf: usize) -> bool {
    if surf < PTR_MIN || v < PTR_MIN || read_u32_at(surf + OFF_SURF_SHAPE) != 3 {
        return false;
    }
    // The +y face; a variant mirrored in y has it facing -y (the back connection then faces +y).
    let mirrored_y = readable(v + OFF_DEF_MIRROR, 1) && *((v + OFF_DEF_MIRROR) as *const u8) & 2 != 0;
    let front = if mirrored_y && crate::game::editor::def_name(v).is_some_and(|n| crate::marks::aircraft_propeller(&n)) { 3 } else { 2 };
    read_u32_at(surf + OFF_SURF_ORIENT) == front
}

unsafe fn hidden(comp: usize, surf: usize) -> bool {
    if comp < PTR_MIN || !readable(comp + 0x58, 8) {
        return false;
    }
    let v = read_usize_at(comp + 0x58);
    hidden_on_variant(v, surf) && keeps(comp, crate::marks::get(comp).as_ref()) == Some(false)
}

/// Whether a definition variant hides its top/front port by default (used for placement ghosts
/// where no component instance exists yet).
unsafe fn default_hides_variant(v: usize) -> bool {
    if v < PTR_MIN || !readable(v + OFF_DEF_PROP_FLAGS, 4) {
        return false;
    }
    if crate::rotor::propport::hooks::live() && crate::game::editor::def_name(v).is_some_and(|n| crate::marks::aircraft_propeller(&n)) {
        return true;
    }
    let flags = read_u32_at(v + OFF_DEF_PROP_FLAGS);
    flags & DEF_FLAG_COAXIAL != 0 && flags & 4 == 0
}

thread_local! {
    static EDITOR_COMP: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Sets the component currently being drawn by `force_emitter_editor_draw` so `draw_def_surfaces`
/// can filter its hidden port surface.
pub(crate) fn with_editor_comp<R>(comp: usize, f: impl FnOnce() -> R) -> R {
    struct Reset(usize);
    impl Drop for Reset {
        fn drop(&mut self) {
            EDITOR_COMP.with(|c| c.set(self.0));
        }
    }
    let prev = EDITOR_COMP.with(|c| c.replace(comp));
    let _reset = Reset(prev);
    f()
}

type DrawDefSurfaces = unsafe extern "system" fn(usize, usize, usize, usize, u8, u32, u32, u32, u8) -> usize;
static ORIGINAL_DRAW_SURFACES: stormworks_core::hook::Original<DrawDefSurfaces> = stormworks_core::hook::Original::new();

#[allow(clippy::too_many_arguments)]
unsafe extern "system" fn draw_def_surfaces_detour(variant: usize, a2: usize, a3: usize, a4: usize, a5: u8, c1: u32, c2: u32, c3: u32, a9: u8) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_DRAW_SURFACES) else { return 0 };
    let handled = std::panic::catch_unwind(|| {
        if a9 != 0 || variant < PTR_MIN || !readable(variant, 8) {
            return None;
        }
        let comp = EDITOR_COMP.with(|c| c.get());
        let should_hide = if comp != 0 {
            readable(comp + 0x58, 8) && read_usize_at(comp + 0x58) == variant && keeps(comp, crate::marks::get(comp).as_ref()) == Some(false)
        } else {
            default_hides_variant(variant)
        };
        if !should_hide {
            return None;
        }
        let base_def = read_usize_at(variant);
        if base_def < PTR_MIN {
            return None;
        }
        let surfs = stormworks_core::editor::ring(base_def + 0x48, 4096)?;
        let filtered: Vec<usize> = surfs.iter().copied().filter(|&s| !hidden_on_variant(variant, s)).collect();
        if filtered.len() == surfs.len() {
            return None;
        }
        if filtered.is_empty() {
            return Some(0);
        }
        let mut fake_base = [0u64; 12];
        fake_base[9] = filtered.as_ptr() as u64; // +0x48: ring ptr
        fake_base[10] = filtered.len() as u64; // +0x50: cap (low u32), head = 0 (high u32)
        fake_base[11] = filtered.len() as u64; // +0x58: count (low u32)
        crate::rotor::bentblades::with_variant(variant, fake_base.as_ptr() as usize, |v| orig(v, a2, a3, a4, a5, c1, c2, c3, a9))
    })
    .ok()
    .flatten();
    handled.unwrap_or_else(|| orig(variant, a2, a3, a4, a5, c1, c2, c3, a9))
}

unsafe fn install_draw_surfaces_hook(base: usize) {
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("draw def surfaces", base, stormworks_core::addrs::get().draw_def_surfaces, draw_def_surfaces_detour as *mut std::ffi::c_void, &ORIGINAL_DRAW_SURFACES) {
        Ok(_) => log_line("coaxial top connection: draw_def_surfaces hooked (hidden faces omitted in editor highlights and ghosts)"),
        Err(e) => log_line(&format!("coaxial top connection: {e}; hidden faces still show in editor highlights")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = stormworks_core::addrs::get().draw_def_surfaces {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, draw_def_surfaces_detour, ORIGINAL_DRAW_SURFACES) {
                log_line("coaxial top connection: draw_def_surfaces hooked (hidden faces omitted in editor highlights and ghosts)");
                return;
            }
        }
        log_line("coaxial top connection: draw_def_surfaces hook failed; hidden faces still show in editor highlights");
    }
}

#[cfg(not(feature = "standalone"))]
extern "C" fn pass_a_mid(r: &mut swml::patch::Registers) {
    if unsafe { hide_face(r.r15 as usize, r.rsi as usize) } {
        // Set ZF so the following `jz next_surface` skips this surface.
        r.flags |= 0x40;
    }
}

#[cfg(not(feature = "standalone"))]
extern "C" fn pass_b_mid(r: &mut swml::patch::Registers) {
    if unsafe { hide_face(r.r15 as usize, r.rsi as usize) } {
        let b = r.r12 as usize;
        if b >= PTR_MIN && readable(b, 24) {
            let bounds: [i32; 6] = unsafe { (b as *const [i32; 6]).read_unaligned() };
            // The following box test jumps to next_surface when lo <= (ecx, edx, r11d) < hi.
            if bounds[3] < bounds[0] && bounds[4] < bounds[1] && bounds[5] < bounds[2] {
                r.rcx = bounds[3] as u32 as u64;
                r.rdx = bounds[4] as u32 as u64;
                r.r11 = bounds[5] as u32 as u64;
            }
        }
    }
}

/// Install both builder hooks (under `hook::Exclusive`, at startup).
pub(crate) unsafe fn install(base: usize) {
    let addrs = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    {
        let (Some((pa_site, pa_next, pa_back)), Some((pb_site, pb_next, pb_back))) = (addrs.pass_a, addrs.pass_b) else {
            log_line("coaxial top connection: chunk pass sites not resolved; the octagon shows on every coaxial part");
            return;
        };
        static PASS_A_EXPECT: std::sync::OnceLock<[u8; 10]> = std::sync::OnceLock::new();
        let pass_a_expect = PASS_A_EXPECT.get_or_init(|| {
            let rel = (pa_next.wrapping_sub(pa_back) as i32).to_le_bytes();
            [PASS_A_HEAD[0], PASS_A_HEAD[1], PASS_A_HEAD[2], PASS_A_HEAD[3], PASS_A_HEAD[4], PASS_A_HEAD[5], rel[0], rel[1], rel[2], rel[3]]
        });
        let mut a = Asm::default();
        a.b(&PASS_A_HEAD[..4]).jcc_abs(4, base + pa_next).jmp_abs(base + pa_back);
        let mut b = Asm::default();
        b.b(&PASS_B_BYTES[4..]).jmp_abs(base + pb_back);
        // rcx = r15 (component), rdx = rsi (surface).
        const ARGS: [u8; 6] = [0x4C, 0x89, 0xF9, 0x48, 0x89, 0xF2];
        let sites = [
            Site { name: "chunk pass A", at: base + pa_site, expect: pass_a_expect, pre: &[], args: &ARGS, orig: a, skip: base + pa_next, pred: hide_face },
            Site { name: "chunk pass B", at: base + pb_site, expect: &PASS_B_BYTES, pre: &PASS_B_BYTES[..4], args: &ARGS, orig: b, skip: base + pb_next, pred: hide_face },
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
    }
    #[cfg(not(feature = "standalone"))]
    {
        let (Some((pa_site, _, _)), Some(pb_cmp)) = (addrs.pass_a, addrs.pass_b_cmp) else {
            log_line("coaxial top connection: chunk pass sites not resolved; the octagon shows on every coaxial part");
            return;
        };
        let pa_at = (base + pa_site).saturating_sub(5);
        let pb_at = base + pb_cmp;
        const PA_BYTES: [u8; 9] = [0x48, 0x89, 0x74, 0x24, 0x28, 0x83, 0x7E, 0x38, 0x00];
        const PB_BYTES: [u8; 7] = [0x41, 0x03, 0xC9, 0x41, 0x03, 0x4F, 0x18];
        if !crate::memory::bytes_match(pa_at, &PA_BYTES) || !crate::memory::bytes_match(pb_at, &PB_BYTES) {
            log_line("coaxial top connection: chunk pass bytes are not the known ones; the octagon shows on every coaxial part");
            return;
        }
        if !swml::mid_hook!(pa_at, [0x48, 0x89, 0x74, 0x24, 0x28, 0x83, 0x7E, 0x38, 0x00], pass_a_mid) {
            log_line("coaxial top connection: chunk pass A mid-hook failed; the octagon shows on every coaxial part");
            return;
        }
        if !swml::mid_hook!(pb_at, [0x41, 0x03, 0xC9, 0x41, 0x03, 0x4F, 0x18], pass_b_mid) {
            log_line("coaxial top connection: chunk pass B mid-hook failed");
        } else {
            log_line("coaxial top connection: chunk pass A and B mid-hooked");
        }
    }
    // Only with the faces hidden: a node without its face would be worse than both showing.
    install_surface_hook(base);
    install_draw_surfaces_hook(base);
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
    let Some(rva_rebuild) = stormworks_core::addrs::get().rebuild else {
        return;
    };
    let rebuild: unsafe extern "system" fn(usize, usize, u8) = std::mem::transmute(base + rva_rebuild);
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
