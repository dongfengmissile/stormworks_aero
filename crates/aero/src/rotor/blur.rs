//! Motion-blurred propeller and rotor blades: a fast blade is drawn as several screen-door
//! (dithered) copies spread over the angle it sweeps in about 1/20 s, like a camera or the eye
//! sees it, instead of one sharp blade. The game has no alpha blending for vehicle meshes, so
//! the copies go through its dithered opaque pass (lit, depth-tested; knowledge/rendering.md
//! "Translucent draws / rotor blur").
//!
//! `force_emitter_draw` is called once more as usual ("keep": hub drawn, blades dropped) and N
//! times rotated about the shaft ("copy": blades only). The calls only queue 352-byte items, so
//! each call tags its colours with a magic carrying a table index; the item reaches
//! `push_render_item_232` later on the same thread, where the tag picks the route.

use std::cell::{Cell, RefCell};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::collections::HashMap;
use std::sync::{Arc, LazyLock, Mutex, OnceLock};

use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::rotor::bladebend::Bend;
use crate::rotor::bladepose::{blade_ring, game_input, plugin_pitch, unclamped, unit, CyclicFit, Flap, Lean, Pitch};
use crate::memory::{read_u32_at, read_usize_at, readable};
use crate::offsets::*;

/// Settings tab switch.
pub(crate) static ENABLED: AtomicBool = AtomicBool::new(true);

pub(crate) use crate::paint::ClassDraw;
pub(crate) type Push232 =
    unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
pub(crate) type PushShadow = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
type PushDither = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;

pub(crate) static ORIGINAL_DRAW: stormworks_core::hook::Original<ClassDraw> = stormworks_core::hook::Original::new();
pub(crate) type Mesh1Draw = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
pub(crate) static ORIGINAL_MESH1: stormworks_core::hook::Original<Mesh1Draw> = stormworks_core::hook::Original::new();
/// `draw_def_mesh0`: same arguments as `draw_def_mesh1`.
pub(crate) static ORIGINAL_MESH0: stormworks_core::hook::Original<Mesh1Draw> = stormworks_core::hook::Original::new();
pub(crate) type EditorDraw = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
pub(crate) static ORIGINAL_EDITOR_DRAW: stormworks_core::hook::Original<EditorDraw> = stormworks_core::hook::Original::new();
pub(crate) static ORIGINAL_232: stormworks_core::hook::Original<Push232> = stormworks_core::hook::Original::new();
pub(crate) static ORIGINAL_SHADOW_A: stormworks_core::hook::Original<PushShadow> = stormworks_core::hook::Original::new();
pub(crate) static ORIGINAL_SHADOW_B: stormworks_core::hook::Original<PushShadow> = stormworks_core::hook::Original::new();
pub(crate) static PUSH_DITHER: OnceLock<PushDither> = OnceLock::new();
/// 14 arguments (a8 light factor, a9 colour, a14 dither opacity read from the stack), plus two
/// spare forwarded unread: a detour that passes fewer leaves the opacity as stack garbage.
pub(crate) type DitherDraw = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
pub(crate) static ORIGINAL_DITHER_DRAW: stormworks_core::hook::Original<DitherDraw> = stormworks_core::hook::Original::new();
/// `render_scene_with_cameras`' trampoline, for `render_scene_shim` / `render_scene_detour`.
#[cfg(feature = "standalone")]
pub(crate) static ORIGINAL_RENDER_SCENE: std::sync::atomic::AtomicPtr<std::ffi::c_void> = std::sync::atomic::AtomicPtr::new(std::ptr::null_mut());
#[cfg(not(feature = "standalone"))]
type RenderScene = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
#[cfg(not(feature = "standalone"))]
static ORIGINAL_RENDER_SCENE: stormworks_core::hook::Original<RenderScene> = stormworks_core::hook::Original::new();
/// The frame state of the view being drawn (render thread).
static RENDER_VIEW: AtomicUsize = AtomicUsize::new(0);

/// `render_scene_with_cameras` entry: note its view (r8), then on to the original, arguments untouched.
#[cfg(feature = "standalone")]
#[unsafe(naked)]
pub(crate) unsafe extern "system" fn render_scene_shim() {
    core::arch::naked_asm!("mov [rip + {view}], r8", "jmp qword ptr [rip + {orig}]", view = sym RENDER_VIEW, orig = sym ORIGINAL_RENDER_SCENE);
}

#[cfg(not(feature = "standalone"))]
#[allow(clippy::too_many_arguments)]
unsafe extern "system" fn render_scene_detour(
    a1: usize,
    a2: usize,
    view: usize,
    a4: usize,
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
) -> usize {
    RENDER_VIEW.store(view, Ordering::Relaxed);
    stormworks_core::hook::get_orig(&ORIGINAL_RENDER_SCENE).map_or(0, |o| o(a1, a2, view, a4, a5, a6, a7, a8))
}

/// Rotor blur: the three pushes first (they route tagged items), the draw last, all or nothing,
/// since tagged colours reaching an unhooked push would draw wrong.
pub(crate) unsafe fn install_blur_hooks(base: usize) {
    let a = stormworks_core::addrs::get();
    let (Some(r_push232), Some(r_sh_a), Some(r_sh_b), Some(r_push_dither), Some(r_fe_draw)) =
        (a.push_232, a.push_shadow_a, a.push_shadow_b, a.push_dither, a.force_emitter_draw)
    else {
        log_line("rotor blur: addresses not resolved, blades drawn sharp");
        return;
    };
    let _ = PUSH_DITHER.set(std::mem::transmute::<usize, _>(base + r_push_dither));
    // Core blur hooks (3 pushes + force_emitter_draw): create all 4 before enabling any, rolling back
    // if one fails so tagged colours never reach an unhooked push.
    #[cfg(feature = "standalone")]
    {
        use std::ffi::c_void;
        let core_targets: [stormworks_core::hook::Target<'_>; 4] = [
            ("rotor blur push232", Some(r_push232), push232_detour as *mut c_void, ORIGINAL_232.slot()),
            ("rotor blur shadow_a", Some(r_sh_a), shadow_a_detour as *mut c_void, ORIGINAL_SHADOW_A.slot()),
            ("rotor blur shadow_b", Some(r_sh_b), shadow_b_detour as *mut c_void, ORIGINAL_SHADOW_B.slot()),
            ("rotor blur draw", Some(r_fe_draw), draw_detour as *mut c_void, ORIGINAL_DRAW.slot()),
        ];
        if let Err(e) = stormworks_core::hook::install_group(base, &core_targets) {
            log_line(&format!("rotor blur: {e}"));
            return;
        }
        if let (Some(r_dither), Some(r_render)) = (a.dither_draw, a.render_scene) {
            if let Err(e) = stormworks_core::hook::install_raw(
                "rotor blur render scene",
                base + r_render,
                &[],
                render_scene_shim as *mut c_void,
                &ORIGINAL_RENDER_SCENE,
            ) {
                log_line(&format!("rotor blur: {e}"));
            } else if let Err(e) = crate::hook::install_rva("rotor blur dither draw", base, Some(r_dither), dither_draw_detour as *mut c_void, &ORIGINAL_DITHER_DRAW) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("rotor blur: dither draw not resolved; blurred blades lead the vehicle by up to a tick");
        }
        if let Some(r_pp) = a.prop_panel {
            if let Err(e) = crate::gui::toolbar::install_prop_panel(base, r_pp) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("force emitter config panel not resolved: no Blade Width row");
        }
        if let Some(r_m1) = a.draw_def_mesh1 {
            if let Err(e) = crate::hook::install_rva("draw_def_mesh1", base, Some(r_m1), mesh1_detour as *mut c_void, &ORIGINAL_MESH1) {
                log_line(&format!("rotor blur: {e}"));
            } else if let Some(r_ed) = a.force_emitter_editor_draw {
                if let Err(e) = crate::hook::install_rva("force_emitter_editor_draw", base, Some(r_ed), editor_draw_detour as *mut c_void, &ORIGINAL_EDITOR_DRAW) {
                    log_line(&format!("rotor blur: {e}"));
                }
            }
        } else {
            log_line("draw_def_mesh1 not resolved: blades drawn at their own width");
        }
        if let Some(r_fin) = a.finalize {
            if let Err(e) = crate::rotor::bentblades::install(base, r_fin) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("definition_finalize_variant not resolved: blades drawn straight");
        }
        if let Some(r_m0) = a.draw_def_mesh0 {
            if let Err(e) = crate::hook::install_rva("draw_def_mesh0", base, Some(r_m0), mesh0_detour as *mut c_void, &ORIGINAL_MESH0) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("draw_def_mesh0 not resolved: a tilted mast's hub is drawn upright");
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        let (a_232, a_sha, a_shb, a_draw) = (base + r_push232, base + r_sh_a, base + r_sh_b, base + r_fe_draw);
        if !(crate::hook::verify(a_232, &[]) && crate::hook::verify(a_sha, &[]) && crate::hook::verify(a_shb, &[]) && crate::hook::verify(a_draw, &[])) {
            log_line("rotor blur: invalid core hook address");
            return;
        }
        if !swml::hook_address!(a_232, push232_detour, ORIGINAL_232) {
            log_line("rotor blur: push232 hook failed");
            return;
        }
        if !swml::hook_address!(a_sha, shadow_a_detour, ORIGINAL_SHADOW_A) {
            let _ = swml::hooks::unhook(a_232);
            log_line("rotor blur: shadow_a hook failed");
            return;
        }
        if !swml::hook_address!(a_shb, shadow_b_detour, ORIGINAL_SHADOW_B) {
            let _ = swml::hooks::unhook(a_sha);
            let _ = swml::hooks::unhook(a_232);
            log_line("rotor blur: shadow_b hook failed");
            return;
        }
        if !swml::hook_address!(a_draw, draw_detour, ORIGINAL_DRAW) {
            let _ = swml::hooks::unhook(a_shb);
            let _ = swml::hooks::unhook(a_sha);
            let _ = swml::hooks::unhook(a_232);
            log_line("rotor blur: draw hook failed");
            return;
        }
        if let (Some(r_dither), Some(r_render)) = (a.dither_draw, a.render_scene) {
            if !(crate::hook::verify(base + r_render, &[]) && swml::hook_address!(base + r_render, render_scene_detour, ORIGINAL_RENDER_SCENE)) {
                log_line("rotor blur: render_scene hook failed");
            } else if !(crate::hook::verify(base + r_dither, &[]) && swml::hook_address!(base + r_dither, dither_draw_detour, ORIGINAL_DITHER_DRAW)) {
                log_line("rotor blur: dither_draw hook failed");
            }
        } else {
            log_line("rotor blur: dither draw not resolved; blurred blades lead the vehicle by up to a tick");
        }
        if let Some(r_pp) = a.prop_panel {
            if let Err(e) = crate::gui::toolbar::install_prop_panel(base, r_pp) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("force emitter config panel not resolved: no Blade Width row");
        }
        if let Some(r_m1) = a.draw_def_mesh1 {
            if !(crate::hook::verify(base + r_m1, &[]) && swml::hook_address!(base + r_m1, mesh1_detour, ORIGINAL_MESH1)) {
                log_line("rotor blur: draw_def_mesh1 hook failed");
            } else if let Some(r_ed) = a.force_emitter_editor_draw {
                if !(crate::hook::verify(base + r_ed, &[]) && swml::hook_address!(base + r_ed, editor_draw_detour, ORIGINAL_EDITOR_DRAW)) {
                    log_line("rotor blur: force_emitter_editor_draw hook failed");
                }
            }
        } else {
            log_line("draw_def_mesh1 not resolved: blades drawn at their own width");
        }
        if let Some(r_fin) = a.finalize {
            if let Err(e) = crate::rotor::bentblades::install(base, r_fin) {
                log_line(&format!("rotor blur: {e}"));
            }
        } else {
            log_line("definition_finalize_variant not resolved: blades drawn straight");
        }
        if let Some(r_m0) = a.draw_def_mesh0 {
            if !(crate::hook::verify(base + r_m0, &[]) && swml::hook_address!(base + r_m0, mesh0_detour, ORIGINAL_MESH0)) {
                log_line("rotor blur: draw_def_mesh0 hook failed");
            }
        } else {
            log_line("draw_def_mesh0 not resolved: a tilted mast's hub is drawn upright");
        }
    }
    log_line("rotor blur hooks installed");
}

/// `opaque_dither_draw_item`: the game draws dither items at their current matrix, up to one physics
/// tick ahead of the vehicle, which is drawn between its last two poses. Move them back by the
/// view's alpha, translation only: the blade copies turn far between ticks and may be scaled
/// unevenly (`FLAT`), which the game's rotation blend (`matrix_interp_prev_cur`) is not made for
/// (with it the disc showed only in some frames).
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn dither_draw_detour(
    a1: usize,
    a2: usize,
    a3: usize,
    a4: usize,
    a5: usize,
    a6: usize,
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
) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_DITHER_DRAW) else { return 0 };
    if let Ok(Some(out)) = std::panic::catch_unwind(|| {
        sync_tls_world();
        let view = RENDER_VIEW.load(Ordering::Relaxed);
        // Checked once per view (the pointer is stable), not per item.
        let ok = view != 0 && CHECKED_VIEW.with(|c| c.get() == view || (readable(view + OFF_FRAME_ALPHA, 4) && { c.set(view); true }));
        if ok && a5 != 0 && a6 != 0 {
            let alpha = f32::from_bits(read_u32_at(view + OFF_FRAME_ALPHA));
            if (0.0..1.0).contains(&alpha) {
                let (prev, mut out) = ((a6 as *const [f32; 16]).read_unaligned(), (a5 as *const [f32; 16]).read_unaligned());
                for i in 12..15 {
                    out[i] = prev[i] + (out[i] - prev[i]) * alpha;
                }
                return Some(out);
            }
        }
        None
    }) {
        let p = out.as_ptr() as usize;
        return orig(a1, a2, a3, a4, p, a6, p, a8, a9, a10, a11, a12, a13, a14, a15, a16);
    }
    orig(a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16)
}

/// Colour tag: alpha 0xB1 (game colours have 0xFF, paint tints 0x5A), bit 23 copy/keep,
/// bits 8..23 table index, low byte dither opacity.
const MAGIC: u32 = 0xB100_0000;
const COPY: u32 = 0x0080_0000;
const SLOTS: usize = 1 << 15;
/// Sweep shown as one blurred blade, s (between a camera shutter and the eye's persistence).
const EXPOSURE: f64 = 1.0 / 20.0;
/// Sweep below which a blade is drawn sharp, rad.
const MIN_SWEEP: f64 = 0.15;
/// A blade's angular width (rad) for its smeared opacity, and the copy spacing.
const BLADE_WIDTH: f64 = 0.12;
/// Least pixels of each 4x4 the disc covers. The copies share one screen-fixed Bayer pattern
/// (`opaque.glslf`: drawn where `k/17 <= opacity`), so the disc shows at this density however
/// many overlap; the blade's true share of its sweep (under 0.1 for a fast rotor) left it hard
/// to see. Only 4, 8 and 12 of 16 make an even 2-pixel grid (8: a checkerboard); the others
/// leave a coarse 4-pixel pattern of dots.
const MIN_PIXELS: f64 = 8.0;
const STEP: f64 = 0.05;
const MAX_COPIES: usize = 40;
/// Sweep (rad) at which a propeller is a disc alone (its sharp blades dropped), or a little under
/// the angle between blades if that is less; the disc fades in from `MIN_SWEEP`.
const DISC_FULL_SWEEP: f64 = 0.6;
/// One side of a disc for the shader (`fx::glsl::DISC_FRAGMENT`), per ring: linear colour and the
/// share one blade covers; the blades' face normal there (across the ring, along the disc's up,
/// along the turn).
pub(crate) type DiscRings = [[f32; 4]; crate::defs::DISC_BANDS];

/// A blurred propeller drawn as a see-through disc (`fx::draw`), placed on its body where the game
/// draws that body. Its fixed frame: `up` (the blade mesh's +y) and `ref` across it; angles turn
/// from `ref` towards `up × ref`.
#[derive(Clone, Copy)]
pub(crate) struct Disc {
    pub body: usize,
    /// Hub centre (in the blades' plane), up and ref in the body's frame (`math::xf_point` rows).
    pub local: V3,
    pub up_local: V3,
    pub ref_local: V3,
    /// The same in the world, the hub at the last build and this one: used when the body is not placed.
    pub world: (V3, V3),
    pub up_world: V3,
    pub ref_world: V3,
    /// The first blade's angle at the last build and this one (rad).
    pub phase: (f64, f64),
    /// Angle the blades smear over (rad, the way they turn), the angle between them, fade-in 0..1.
    pub sweep: f64,
    pub period: f64,
    /// Blade slots still on (bit i: `period · i` past `phase`'s blade) of `total_blades`.
    pub mask: u8,
    pub total_blades: u8,
    pub fade: f32,
    pub radius: f64,
    /// Seen from the up side, then from below: colours and cover, normals.
    pub rings: [DiscRings; 2],
    pub normals: [DiscRings; 2],
    /// Per ring, tip radii: how deep the blades reach along the shaft (pitch and thickness) and
    /// the middle of that from the hub point; the slab all of them fill (bottom, top).
    pub slabs: DiscRings,
    pub slab: (f32, f32),
    pub ms: u64,
}

/// A blade's matrices as `mesh1_detour` gets them: this build's and the last.
type BladePair = ([f64; 16], [f64; 16]);

/// The sharp blade, after posing. Stock disc bands need the width applied separately;
/// a custom head's bands are already sampled from the widened mesh.
struct DrawnBlade {
    matrix: [f64; 16],
    curve: Option<Arc<Bend>>,
    width: f64,
}

pub(crate) unsafe fn capture_blade(def: usize, matrix: &[f64; 16], curve: Option<&Arc<Bend>>, width: f64) {
    CAPTURE.with(|x| {
        let mut x = x.borrow_mut();
        if x.0 == def && x.2.is_none() {
            let mut matrix = *matrix;
            for (i, sign) in mirror_signs(def).unwrap_or([1.0; 3]).into_iter().enumerate() {
                for v in &mut matrix[4 * i..4 * i + 3] {
                    *v *= sign;
                }
            }
            x.2 = Some(DrawnBlade { matrix, curve: curve.cloned(), width });
        }
    });
}

/// The discs by part, from the latest frame builds (update thread), drawn by `fx::draw`.
static DISCS: LazyLock<Mutex<HashMap<usize, Disc>>> = LazyLock::new(Default::default);
/// Largest move (mm) of a disc's hub within its body between frame builds since the last log: 0
/// when the hub and body poses read at the build are of one moment.
pub(crate) static DISC_DRIFT_MM: AtomicU64 = AtomicU64::new(0);

/// A disc's shape (`defs::PropDef`): tip radius at scale 1, rings seen from mesh +y and −y.
pub(crate) type DiscShape = (f64, [Vec<crate::defs::DiscBand>; 2]);

fn row(m: &[f64; 16], i: usize) -> V3 {
    v3(m[4 * i], m[4 * i + 1], m[4 * i + 2])
}

/// A world direction in a body's frame (rows of its matrix).
fn to_local(m: &[f64; 16], d: V3) -> V3 {
    v3(d.dot(row(m, 0)) / row(m, 0).dot(row(m, 0)), d.dot(row(m, 1)) / row(m, 1).dot(row(m, 1)), d.dot(row(m, 2)) / row(m, 2).dot(row(m, 2)))
}

/// The part's blade slots and the ones still on (`OFF_PROP_ACTIVE`).
unsafe fn blade_mask(comp: usize) -> (u32, u32) {
    let total = read_u32_at(comp + OFF_PROP_BLADES).clamp(1, 8);
    (total, read_u32_at(comp + OFF_PROP_ACTIVE) & ((1u32 << total) - 1))
}

/// The widest angle (rad) between neighbouring blades still on of `total` evenly spaced slots.
fn max_blade_gap(total: u32, mask: u32) -> f64 {
    let slots: Vec<u32> = (0..total).filter(|i| mask & (1 << i) != 0).collect();
    if slots.len() <= 1 {
        return std::f64::consts::TAU;
    }
    let widest = slots.windows(2).map(|w| w[1] - w[0]).chain([slots[0] + total - slots[slots.len() - 1]]).max().unwrap_or(1);
    std::f64::consts::TAU * widest as f64 / total as f64
}

/// From the first blade's matrices (`captured[0]`: this build, the last; `mesh1_detour`): where the
/// disc is and how it turns; the other blades drawn (`captured`) tell which of `total` slots are
/// on. `up`: the part's y (the blade mesh's +y) in the world, or the plane the tips ride in when
/// the blades flap. The sharp blade's pose supplies both the grip turn and elastic bow.
#[allow(clippy::too_many_arguments)]
fn note_disc(comp: usize, captured: &[BladePair], up: V3, blade: Option<&DrawnBlade>, shape: &DiscShape, active: u32, total: u32, paint: [u32; 3], forced: bool, fade: f32, sweep: f64) {
    let Some((ba, bb)) = captured.first() else { return };
    let body = unsafe { read_usize_at(comp + 0x28) };
    // The poses the blade matrices were made from (submit: matA = `body+0x2C8` · `vehicle+0x190`,
    // matB = `body+0x308` · `vehicle+0x210`, which still holds the last build here).
    let Some(m) = crate::game::flight::body_render_matrix(body) else { return };
    let mp = crate::game::flight::body_built_matrix(body).unwrap_or(m);
    let (cur, prev) = (v3(ba[12], ba[13], ba[14]), v3(bb[12], bb[13], bb[14]));
    let local = to_local(&m, cur - v3(m[12], m[13], m[14]));
    let up_local = to_local(&m, up).norm();
    // The body axis most across the shaft: a reference fixed to the part.
    let flat = |d: V3| d - up_local * d.dot(up_local);
    let ref_local = [v3(1.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), v3(0.0, 1.0, 0.0)].map(flat).into_iter().max_by(|a, b| a.len().total_cmp(&b.len())).unwrap_or(v3(1.0, 0.0, 0.0)).norm();
    let side_local = up_local.cross(ref_local);
    // The first blade points along its mesh −x.
    let angle = |body_m: &[f64; 16], blade: &[f64; 16]| {
        let e = flat(to_local(body_m, -row(blade, 0)));
        e.dot(side_local).atan2(e.dot(ref_local))
    };
    let phase = (angle(&mp, bb), angle(&m, ba));
    let turn = (phase.1 - phase.0 + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    let total = total.clamp(1, 8);
    let period = std::f64::consts::TAU / total as f64;
    // Blades lost: which slots the drawn ones sit in, counted from the first drawn one.
    let rot_mask = if active >= total {
        (1u32 << total) - 1
    } else {
        captured.iter().fold(1u32, |m_acc, (b, _)| {
            let delta = (angle(&m, b) - phase.1).rem_euclid(std::f64::consts::TAU);
            m_acc | 1 << (((delta / period).round() as u32) % total)
        })
    };
    let world_dir = |d: V3| (row(&m, 0) * d.x + row(&m, 1) * d.y + row(&m, 2) * d.z).norm();
    // Ring normals in the blade's own frame (across, up, along the turn): the same at every angle.
    let e1 = (-row(ba, 0) - up * (-row(ba, 0)).dot(up)).norm();
    let e3 = up.cross(e1);
    let matrix = blade.map_or(ba, |b| &b.matrix);
    let curve = blade.and_then(|b| b.curve.as_deref());
    let width = blade.map_or(1.0, |b| b.width);
    let axes = [0, 1, 2].map(|i| row(matrix, i).norm());
    let scale = row(matrix, 0).len().max(1e-6);
    let offset = (row(matrix, 3) - cur) * (1.0 / scale);
    let lin = |c: u32| {
        let b = c.to_le_bytes();
        [b[0], b[1], b[2]].map(|v| (v as f32 / 255.0).powf(2.2))
    };
    let paint = paint.map(lin);
    let n = crate::defs::DISC_BANDS;
    // Each ring is a section of the same arc-length trace as the drawn blade. Project the
    // shortened tip onto the disc and express heights and section dimensions in those radii.
    let radius = curve.map_or(shape.0, Bend::radius).max(1e-3);
    let tip = (offset + blade_ring(curve, radius, axes).0).reject(up).len().max(1e-3);
    let mut frames = [axes; crate::defs::DISC_BANDS];
    let section_normal = |normal: [f32; 3]| v3(normal[0] as f64 * width, normal[1] as f64, normal[2] as f64).norm();
    let mut slabs = [[0.0f32; 4]; crate::defs::DISC_BANDS];
    let mut cover = [0.0f32; crate::defs::DISC_BANDS];
    let mut slab = (f32::MAX, f32::MIN);
    for k in 0..n {
        let (Some(top), Some(bottom)) = (shape.1[0].get(k), shape.1[1].get(k)) else { continue };
        let r = (k as f64 + 0.5) / n as f64;
        let footprint = std::f64::consts::TAU * r * top.cover.max(bottom.cover) as f64 * width * shape.0 / tip;
        if footprint <= 0.0 {
            continue;
        }
        // The bands are equally spaced in projected radius, not arc length. Correct the
        // station for the small radial contraction from bending and the offset of the grip.
        let station = r * radius;
        let projected = (offset + blade_ring(curve, station, axes).0).reject(up).len();
        let (centre, rot) = blade_ring(curve, station + (r * tip - projected), axes);
        frames[k] = rot;
        let face = section_normal(top.normal);
        let cos_a = if face.len() > 0.5 { face.y.abs().max(0.2) } else { 1.0 };
        let thick = ((top.height - bottom.height).max(0.0) as f64 * width / tip) * cos_a;
        let chord = footprint / cos_a;
        let drawn = rot[0] * face.x + rot[1] * face.y + rot[2] * face.z;
        let cos_d = if face.len() > 0.5 { drawn.dot(up).abs().min(1.0) } else { 1.0 };
        let sin_d = (1.0 - cos_d * cos_d).sqrt();
        cover[k] = ((chord * cos_d + thick * sin_d) / (std::f64::consts::TAU * r)) as f32;
        let depth = (chord * sin_d + thick * cos_d).max(0.002);
        let section = rot[1] * (0.5 * (top.height + bottom.height)) as f64 + rot[2] * top.across as f64;
        let mid = (offset + centre + section * width).dot(up) / tip;
        slabs[k] = [depth as f32, mid as f32, 0.0, 0.0];
        slab = (slab.0.min((mid - 0.75 * depth) as f32), slab.1.max((mid + 0.75 * depth) as f32));
    }
    if slab.0 > slab.1 {
        return;
    }
    let side = |bands: &[crate::defs::DiscBand]| -> (DiscRings, DiscRings) {
        let mut rings = [[0.0; 4]; crate::defs::DISC_BANDS];
        let mut normals = [[0.0; 4]; crate::defs::DISC_BANDS];
        for (k, b) in bands.iter().enumerate().take(crate::defs::DISC_BANDS) {
            let rgb: [f32; 3] = if forced { paint[0] } else { std::array::from_fn(|c| b.rgb[c] + (0..3).map(|s| b.paint[s] * paint[s][c]).sum::<f32>()) };
            rings[k] = [rgb[0], rgb[1], rgb[2], cover[k]];
            let rot = frames[k];
            let normal = section_normal(b.normal);
            let n = rot[0] * normal.x + rot[1] * normal.y + rot[2] * normal.z;
            normals[k] = [n.dot(e1) as f32, n.dot(up) as f32, n.dot(e3) as f32, 0.0];
        }
        (rings, normals)
    };
    let ((r0, n0), (r1, n1)) = (side(&shape.1[0]), side(&shape.1[1]));
    let ms = crate::game::editor::now_ms();
    let disc = Disc {
        body,
        local,
        up_local,
        ref_local,
        world: (prev, cur),
        up_world: up,
        ref_world: world_dir(ref_local),
        phase,
        sweep: if turn < 0.0 { -sweep } else { sweep },
        period,
        mask: rot_mask as u8,
        total_blades: total as u8,
        fade,
        radius: tip * scale,
        rings: [r0, r1],
        normals: [n0, n1],
        slabs,
        slab,
        ms,
    };
    let mut discs = DISCS.lock().unwrap_or_else(|p| p.into_inner());
    if let Some(old) = discs.get(&comp).filter(|o| o.body == body && ms.saturating_sub(o.ms) < 200) {
        DISC_DRIFT_MM.fetch_max(((local - old.local).len() * 1000.0) as u64, Ordering::Relaxed);
    }
    if discs.len() > 256 {
        discs.retain(|_, d| ms.saturating_sub(d.ms) < 1000);
    }
    discs.insert(comp, disc);
}

/// The discs drawn in the last 150 ms.
pub(crate) fn live_discs() -> Vec<Disc> {
    if !ENABLED.load(Ordering::Relaxed) {
        return Vec::new();
    }
    let ms = crate::game::editor::now_ms();
    DISCS.lock().map(|d| d.values().filter(|d| ms.saturating_sub(d.ms) < 150).copied().collect()).unwrap_or_default()
}

/// What the draw takes from a propeller definition's files (`defs::PropDef`).
pub(crate) struct PropInfo {
    /// The disc (`defs::PropDef::disc`) and tip radius at scale 1, if the blades have colours.
    disc: Option<Arc<DiscShape>>,
    /// Where its mast starts, up the mesh's y (`defs::PropDef::mast_base`).
    pub(crate) mast_base: f64,
    /// Propeller blades by default (`defs::PropDef::airscrew`).
    pub(crate) airscrew: bool,
    /// Blade height (`defs::PropDef::blade_height`); a heavy rotor (its dome hides any head).
    pub(crate) blade_height: f64,
    pub(crate) heavy: bool,
}

type PropInfos = HashMap<usize, (u64, Option<Arc<PropInfo>>)>;
static PROP_INFOS: LazyLock<Mutex<PropInfos>> = LazyLock::new(Default::default);
static PROP_INFO_GEN: AtomicU64 = AtomicU64::new(1);

/// Forget cached draw data for an earlier definition at `def` (`bentblades::finalize_detour`).
pub(crate) fn forget_def(def: usize) {
    PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner()).remove(&def);
}

/// World reload / scene swap: drop cached per-part and per-def state so reused component or
/// definition pointers in the new world never inherit stale spin flips or disc shapes.
static WORLD_GEN: AtomicU64 = AtomicU64::new(0);
pub(crate) fn on_world_reset() {
    WORLD_GEN.fetch_add(1, Ordering::Relaxed);
    HINGE_EXTRA.lock().unwrap_or_else(|p| p.into_inner()).clear();
    DISCS.lock().unwrap_or_else(|p| p.into_inner()).clear();
    PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner()).clear();
}

fn sync_tls_world() {
    let g = WORLD_GEN.load(Ordering::Relaxed);
    TLS_WORLD_GEN.with(|cur| {
        if cur.get() != g {
            cur.set(g);
            CYCLIC_FITS.with(|f| f.borrow_mut().clear());
            CHECKED_VIEW.with(|c| c.set(0));
        }
    });
}

struct Reset<F: FnOnce()>(Option<F>);
impl<F: FnOnce()> Drop for Reset<F> {
    fn drop(&mut self) {
        if let Some(f) = self.0.take() {
            f();
        }
    }
}

static PROP_LIB: OnceLock<Option<Mutex<crate::defs::Library>>> = OnceLock::new();

fn load_prop_info(name: &str) -> Option<Arc<PropInfo>> {
    let heavy = name.rsplit(['/', '\\']).next().is_some_and(|n| n.starts_with("heavy"));
    let lib = PROP_LIB.get_or_init(|| crate::game::flight::PATHS.get().map(|(g, a)| Mutex::new(crate::defs::Library::new(g, a))));
    let prop = lib.as_ref().and_then(|l| l.lock().unwrap_or_else(|p| p.into_inner()).get(name)).and_then(|d| d.prop.clone());
    prop.map(|p| {
        let airscrew = p.airscrew;
        let disc = (p.radius > 0.05 && p.disc.iter().all(|s| !s.is_empty())).then(|| Arc::new((p.radius, p.disc.clone())));
        let text = disc.as_ref().map_or("no blade colours, drawn as blade copies".into(), |s| {
            let cover: Vec<String> = s.1[0].iter().step_by(8).map(|b| format!("{:.2}", b.cover)).collect();
            format!("disc, tip {:.2} m at scale 1, one blade covers {} (hub to tip)", s.0, cover.join(" "))
        });
        log_line(&format!("rotor blur: {name}: {text}; mast from {:.2} m", p.mast_base));
        Arc::new(PropInfo { disc, mast_base: p.mast_base, airscrew, blade_height: p.blade_height, heavy })
    })
}

/// Synchronous version of [`prop_info`] for definition-load hooks.
pub(crate) fn prop_info_sync(def: usize) -> Option<Arc<PropInfo>> {
    if let Some((_, s)) = PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner()).get(&def) {
        if s.is_some() {
            return s.clone();
        }
    }
    let name = unsafe { crate::game::editor::def_name(def) }?;
    let info = load_prop_info(&name);
    let gen = PROP_INFO_GEN.fetch_add(1, Ordering::Relaxed);
    PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner()).insert(def, (gen, info.clone()));
    info
}

/// A propeller definition's draw data, read from its files on a worker thread the first time:
/// None until then, or if it is not a propeller with blades.
pub(crate) fn prop_info(def: usize) -> Option<Arc<PropInfo>> {
    let mut infos = PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner());
    if let Some((_, s)) = infos.get(&def) {
        return s.clone();
    }
    let gen = PROP_INFO_GEN.fetch_add(1, Ordering::Relaxed);
    infos.insert(def, (gen, None));
    drop(infos);
    let name = unsafe { crate::game::editor::def_name(def) }?;
    let _ = std::thread::Builder::new().name("aero-disc".into()).spawn(move || {
        let info = load_prop_info(&name);
        let mut infos = PROP_INFOS.lock().unwrap_or_else(|p| p.into_inner());
        if infos.get(&def).is_some_and(|(g, _)| *g == gen) {
            infos.insert(def, (gen, info));
        }
    });
    None
}

fn disc_shape(def: usize) -> Option<Arc<DiscShape>> {
    prop_info(def)?.disc.clone()
}

/// The part's matrices turned by `phi` about its shaft (hinged rotors).
fn ka_kb(m_a: &[f64; 16], m_b: &[f64; 16], axis: [f64; 3], phi: f64) -> ([f64; 16], [f64; 16]) {
    (crate::math::rotated4(m_a, axis, phi), crate::math::rotated4(m_b, axis, phi))
}

/// Sweep (rad) from which a blurred blade's copies are flattened the most (`FLAT`).
const FLAT_SWEEP: f64 = 0.6;
/// Share of the blade angle a fully flattened copy keeps: some, so the disc keeps depth seen from
/// the side.
const FLAT_PITCH: f64 = 0.3;

/// Hinged rotors (`comp+0x2F0`): the hub is drawn at the hinge's physical angle, which turns
/// slower than the blades' real speed. Per part: last hinge angle, and the extra drawn angle (rad)
/// that makes the drawn hub advance by the real step each tick, in the hinge's direction, and
/// whether the hinge turns against the shaft speed's sign (the model's default spin).
/// The hinge carries the blades' collision, so the extra bleeds back to zero (`HINGE_CATCH_UP`)
/// whenever the hinge keeps up: slow or stopped, the blades are drawn where they can be hit.
static HINGE_EXTRA: LazyLock<Mutex<HashMap<usize, (f64, f64, bool, u32)>>> = LazyLock::new(Default::default);

/// Bleeding off the hinge's extra drawn angle: a share of the blades' real travel per tick, and
/// at least this many rad per tick (0.48 rad/s, a stopped rotor's drift back onto its hinge).
const HINGE_CATCH_UP: (f64, f64) = (0.25, 0.008);

fn wrap_pi(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// After a prop tick (sim thread): `true_step` = this tick's unwrapped real blade travel, rad.
pub(crate) unsafe fn track_hinge(comp: usize, true_step: f64) {
    let hinge = read_usize_at(comp + OFF_PROP_HINGE);
    let def = read_usize_at(comp + 0x58);
    if hinge == 0 || !readable(hinge + OFF_HINGE_ANGLE, 4) || !readable(def + OFF_DEF_MIRROR, 1) {
        return;
    }
    // Drawn hub angle = −hinge angle · sy (air props).
    let sy = if *((def + OFF_DEF_MIRROR) as *const u8) & 2 != 0 { -1.0 } else { 1.0 };
    let h = -(f32::from_bits(read_u32_at(hinge + OFF_HINGE_ANGLE)) as f64) * sy;
    let mut m = HINGE_EXTRA.lock().unwrap_or_else(|p| p.into_inner());
    if m.len() > 4096 {
        m.clear(); // dead parts
    }
    let e = m.entry(comp).or_insert((h, 0.0, false, 0));
    let dh = wrap_pi(h - e.0);
    e.0 = h;
    if dh.abs() > 1e-6 && true_step.is_finite() {
        e.1 = (e.1 + dh.signum() * true_step.abs() - dh).rem_euclid(std::f64::consts::TAU);
        // The model turns the way comp+0x148 does (part frame, before the part's own mirroring).
        // Use unwrapped `true_step` so >30 rev/s (>π rad/tick) never aliases backwards, and ignore
        // hinge steps near Nyquist where `wrap_pi(dh)` itself could alias.
        let against = dh.signum() != true_step.signum();
        // Spin-up and spin-down jitter: switch only after half a second of steady turning.
        e.3 = if against != e.2 && dh.abs() > 0.01 && dh.abs() < 2.5 && true_step.abs() > 0.01 { e.3 + 1 } else { 0 };
        if e.3 >= 30 {
            (e.2, e.3) = (against, 0);
            log_line(&format!("rotor {comp:#x}: hinge turns {} the shaft speed's spin; the model follows the hinge", if against { "against" } else { "with" }));
        }
    }
    // The hinge keeps up (slow, or stopped): drift the drawn blades back onto it. Before (2026-12)
    // the extra a fast spin left stayed for good, and a stopped rotor's blades were drawn turned
    // away from their collision.
    let ts = if true_step.is_finite() { true_step.abs() } else { 0.0 };
    if (dh.abs() - ts).abs() <= 0.1 * dh.abs().max(ts) + 1e-4 {
        let x = wrap_pi(e.1);
        e.1 = (x - x.signum() * x.abs().min((HINGE_CATCH_UP.0 * ts).max(HINGE_CATCH_UP.1))).rem_euclid(std::f64::consts::TAU);
    }
}

/// The hinge drives this rotor the other way from its shaft speed's sign: the model flips its spin.
pub(crate) fn hinge_against(comp: usize) -> bool {
    HINGE_EXTRA.lock().unwrap_or_else(|p| p.into_inner()).get(&comp).is_some_and(|e| e.2)
}

fn hinge_extra(comp: usize) -> f64 {
    HINGE_EXTRA.lock().unwrap_or_else(|p| p.into_inner()).get(&comp).map_or(0.0, |e| e.1)
}

/// Where a flapping rotor's blades ride, for this frame's and the last frame's matrix (`a`, `b`),
/// the definition's x and y mirrors (±1), and how far the blades bend (rad, toward the mesh's +y:
/// `bentblades`).
#[derive(Clone, Copy)]
struct BladeFlex {
    a: Flap,
    b: Flap,
    sx: f64,
    sy: f64,
    bend: f64,
}

#[derive(Clone, Copy, Default)]
struct Slot {
    blade: usize,
    /// The part's base definition, whose bent copies (`bentblades`) are blades too.
    base: usize,
    colours: [u32; 3],
}

thread_local! {
    static SLOTS_T: RefCell<Vec<Slot>> = const { RefCell::new(Vec::new()) };
    static NEXT: Cell<usize> = const { Cell::new(0) };
    /// matA pointer of the item whose shadow pushes are dropped (blur copies, hidden blades).
    static SWALLOW: Cell<usize> = const { Cell::new(0) };
    /// While a propeller part draws: its definition and blade width (x the mesh's own).
    static WIDEN: Cell<(usize, f64)> = const { Cell::new((0, 1.0)) };
    /// While a propeller the plugin flies draws: its definition and the part's spin axis (world,
    /// this frame's and the previous frame's matrix), for `mesh1_detour` to set the blade angle.
    static PITCH: Cell<(usize, [f64; 3], [f64; 3], Pitch)> = const { Cell::new((0, [0.0; 3], [0.0; 3], Pitch { collective: 0.0, cyclic: 0.0, airscrew: false, back: false })) };
    /// While a pitched part draws: the part, its x axis (world, this frame) for the rotor-plane
    /// basis of its `CyclicFit`, and whether its blades go to `mesh1_detour` at the game's own
    /// azimuth (no blur copies, no hinge lead), so their read-back cyclic may feed the fit.
    static CYCLIC: Cell<(usize, [f64; 3], bool)> = const { Cell::new((0, [0.0; 3], false)) };
    /// Per part: the fitted cyclic (`bladepose::CyclicFit`).
    static CYCLIC_FITS: RefCell<HashMap<usize, CyclicFit>> = RefCell::new(HashMap::new());
    /// While a blurred part draws its copies: its definition, how flat (0..1) and its spin axis
    /// (world, both matrices). Pitched, lit copies each show a bright leading edge, so a disc of
    /// them read as a turbine of a hundred blades; nearer the disc plane they shade more alike
    /// and merge into one disc (`FLAT_PITCH`).
    static CHECKED_VIEW: Cell<usize> = const { Cell::new(0) };
    /// Definition, stock blade slots for phase and the first posed blade for the ring profile.
    static CAPTURE: RefCell<(usize, Vec<BladePair>, Option<DrawnBlade>)> = const { RefCell::new((0, Vec::new(), None)) };
    static FLAT: Cell<(usize, f64, [f64; 3], [f64; 3])> = const { Cell::new((0, 0.0, [0.0; 3], [0.0; 3])) };
    /// While a rotor with a tilted mast draws: its definition and the lean for each matrix (this
    /// frame's, the last), for the hub (`mesh0_detour`) and the blades (`mesh1_detour`).
    static TILT: Cell<(usize, Option<(Lean, Lean)>)> = const { Cell::new((0, None)) };
    /// While a flapping rotor the plugin flies draws: its definition, where its blades ride for
    /// each matrix, and its x mirror (±1).
    static FLEX: Cell<(usize, Option<BladeFlex>)> = const { Cell::new((0, None)) };
    static TLS_WORLD_GEN: Cell<u64> = const { Cell::new(0) };
}

/// Diagnostics: copy items routed as blade / dropped as hub.
static N_BLADE: AtomicU64 = AtomicU64::new(0);
static N_HUB: AtomicU64 = AtomicU64::new(0);
static LOGGED: AtomicBool = AtomicBool::new(false);
static PITCH_MISFIT: AtomicBool = AtomicBool::new(false);

fn new_slot(s: Slot) -> u32 {
    let i = NEXT.with(|n| {
        let i = n.get();
        n.set((i + 1) % SLOTS);
        i
    });
    SLOTS_T.with(|t| {
        let mut t = t.borrow_mut();
        if t.len() < SLOTS {
            t.resize(SLOTS, Slot::default());
        }
        t[i] = s;
    });
    i as u32
}

/// Paint colour 3 for a piece drawn with colour 3 `c3`: a blur tag becomes a tag whose colours
/// have `colour` third (the push puts a tag's colours back), anything else becomes `colour`.
pub(crate) fn with_colour3(c3: u32, colour: u32) -> u32 {
    if c3 & 0xFF00_0000 != MAGIC {
        return colour;
    }
    let mut s = slot((c3 >> 8) & 0x7FFF);
    s.colours[2] = colour;
    (c3 & !(0x7FFF << 8)) | new_slot(s) << 8
}

fn slot(i: u32) -> Slot {
    SLOTS_T.with(|t| t.borrow().get(i as usize).copied().unwrap_or_default())
}

/// The blur this draw: (blade mesh holder, shaft axis, sweep rad, copies, opacity), or None.
unsafe fn blur_of(comp: usize) -> Option<(usize, [f64; 3], f64, usize, f32)> {
    if !ENABLED.load(Ordering::Relaxed) || !readable(comp, OFF_PROP_ACTIVE + 4) {
        return None;
    }
    let def = read_usize_at(comp + 0x58);
    if !readable(def + OFF_DEF_PROP_FLAGS, 4) || read_u32_at(def + OFF_DEF_PROP_FLAGS) & 2 != 0 || !readable(def + OFF_DEF_FORCE_DIR, 12) {
        return None;
    }
    if *((comp + OFF_PROP_FOLDED) as *const u8) != 0 {
        return None;
    }
    let base = read_usize_at(def);
    if !readable(base + OFF_DEF_MESH1 + 0x30, 8) {
        return None;
    }
    // The pushes' a2 is the holder itself: `*(mesh_obj + 0x30)` (push_block_items 0x2CDF84).
    let blade = read_usize_at(base + OFF_DEF_MESH1 + 0x30);
    if blade == 0 || !readable(blade, 16) {
        return None;
    }
    let f = |o: usize| f32::from_bits(read_u32_at(comp + o)) as f64;
    let tau = std::f64::consts::TAU;
    let d = (f(OFF_PROP_ANGLE) - f(OFF_PROP_ANGLE + 4) + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI;
    let (total, mask) = blade_mask(comp);
    if mask.count_ones() == 0 {
        return None;
    }
    // d is one 60 Hz tick of travel.
    let sweep = (d.abs() * 60.0 * EXPOSURE).min(max_blade_gap(total, mask));
    if !(sweep > MIN_SWEEP) {
        return None;
    }
    let axis = force_dir(comp)?;
    let copies = ((sweep / STEP).ceil() as usize).clamp(2, MAX_COPIES);
    // Square root: thinner as the sweep grows, but kept visible; snapped to a 2-pixel grid level.
    let pixels = (((BLADE_WIDTH / sweep).sqrt() * 4.0).round() * 4.0).clamp(MIN_PIXELS, 16.0);
    let opacity = ((pixels + 0.5) / 17.0) as f32;
    Some((blade, axis, sweep, copies, opacity))
}

/// The part's spin axis (def `force_dir`), unit length.
unsafe fn force_dir(comp: usize) -> Option<[f64; 3]> {
    let def = read_usize_at(comp + 0x58);
    if !readable(def + OFF_DEF_FORCE_DIR, 12) {
        return None;
    }
    let a: [f64; 3] = std::array::from_fn(|k| f32::from_bits(read_u32_at(def + OFF_DEF_FORCE_DIR + 4 * k)) as f64);
    let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    (n > 0.5).then(|| a.map(|v| v / n))
}

#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn draw_detour(c: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize, a10: usize) -> usize {
    std::panic::catch_unwind(|| {
        sync_tls_world();
        let head = flown(c);
        crate::rotor::hubdraw::headed(c, ma, mb, head, false, || tilted(c, ma, mb, || flexing(c, ma, mb, || pitched(c, ma, mb, || widened(c, || draw_part(c, q, ma, mb, a5, a6, a7, a8, a9, a10))))))
    })
    .unwrap_or_else(|_| stormworks_core::hook::get_orig(&ORIGINAL_DRAW).map_or(0, |orig| orig(c, q, ma, mb, a5, a6, a7, a8, a9, a10)))
}

/// A part definition's mirror signs (x, y, z: ±1), `def+0x40`.
unsafe fn mirror_signs(def: usize) -> Option<[f64; 3]> {
    readable(def + OFF_DEF_MIRROR, 1).then(|| {
        let m = *((def + OFF_DEF_MIRROR) as *const u8);
        [1, 2, 4].map(|b| if m & b != 0 { -1.0 } else { 1.0 })
    })
}

/// The plugin flies this part (or, on the workbench, would).
unsafe fn flown(c: usize) -> bool {
    crate::game::flight::prop_modeled(c) || crate::game::flight::rotor_pose(c).is_some() || (crate::game::editor::editor_active() && crate::game::flight::props_on_by_default())
}

/// Run a rotor's draw with its mast tilt (`marks` `mt:`) set for `mesh0_detour` and
/// `mesh1_detour`: the mast (the hub mesh) and the blades lean about the mast's base, as
/// `bladepose::mast_lean` and `mast_hub` place the shaft the plugin flies. The part's base block
/// (`mesh_data`) stays as built.
unsafe fn tilted(c: usize, ma: usize, mb: usize, draw: impl FnOnce() -> usize) -> usize {
    let deg = crate::marks::get(c).and_then(|m| m.mast_tilt).unwrap_or(0.0) as f64;
    if deg == 0.0 || !readable(c + 0x58, 8) || !readable(ma, 128) || !readable(mb, 128) || !flown(c) {
        return draw();
    }
    let def = read_usize_at(c + 0x58);
    // Rotors (`PropDef::rotor`) and the tail rotor (its cant).
    if !readable(def + OFF_DEF_PROP_FLAGS, 4) || !(read_u32_at(def + OFF_DEF_PROP_FLAGS) & 4 == 0 || crate::game::editor::def_name(def).is_some_and(|n| crate::marks::tail_rotor(&n))) {
        return draw();
    }
    // Drawn upright until the definition's files are read (a frame or two).
    let (Some(info), Some([_, sy, sz])) = (prop_info(def), mirror_signs(def)) else { return draw() };
    let lean = |p: usize| Lean::of_part(&(p as *const [f64; 16]).read_unaligned(), deg, info.mast_base, sy, sz);
    let (Some(la), Some(lb)) = (lean(ma), lean(mb)) else { return draw() };
    TILT.with(|x| x.set((def, Some((la, lb)))));
    let _reset = Reset(Some(|| TILT.with(|x| x.set((0, None)))));
    draw()
}

/// The mast lean set for this definition's draw (`tilted`).
fn lean_of(def: usize) -> Option<(Lean, Lean)> {
    let (d, lean) = TILT.with(|x| x.get());
    lean.filter(|_| def != 0 && d == def)
}

/// Run a flapping rotor's draw with where its blades ride set for `mesh1_detour`: coned, and
/// flapped into the tip-path plane the rotor model flies them in (`flight::rotor_pose`).
unsafe fn flexing(c: usize, ma: usize, mb: usize, draw: impl FnOnce() -> usize) -> usize {
    let Some(pose) = crate::game::flight::rotor_pose(c) else { return draw() };
    if !readable(c + 0x58, 8) || !readable(ma, 128) || !readable(mb, 128) {
        return draw();
    }
    let def = read_usize_at(c + 0x58);
    let Some([sx, sy, sz]) = mirror_signs(def) else { return draw() };
    let lean = lean_of(def);
    // The mesh's axes in the world (the part's, mirrored, on the leaned mast); the blades turn about
    // the part's own y, which `force_emitter_draw` lifts them along whatever the mirror.
    let flap = |p: usize, lean: Option<Lean>| -> Option<Flap> {
        let m = (p as *const [f64; 16]).read_unaligned();
        let axis = |i: usize, sign: f64| unit([m[4 * i], m[4 * i + 1], m[4 * i + 2]]).map(|r| r.map(|v| v * sign)).map(|r| lean.map_or(r, |l| l.dir(r)));
        let (x, y, z, up) = (axis(0, sx)?, axis(1, sy)?, axis(2, sz)?, axis(1, 1.0)?);
        let n: [f64; 3] = std::array::from_fn(|k| pose.disc[0] * x[k] + pose.disc[1] * y[k] + pose.disc[2] * z[k]);
        let flip = if n[0] * up[0] + n[1] * up[1] + n[2] * up[2] < 0.0 { -1.0 } else { 1.0 };
        Some(Flap { up, disc: unit(n.map(|v| v * flip))?, cone: pose.cone * sy })
    };
    let (Some(fa), Some(fb)) = (flap(ma, lean.map(|l| l.0)), flap(mb, lean.map(|l| l.1))) else { return draw() };
    FLEX.with(|x| x.set((def, Some(BladeFlex { a: fa, b: fb, sx, sy, bend: pose.bend }))));
    let _reset = Reset(Some(|| FLEX.with(|x| x.set((0, None)))));
    draw()
}

/// The hub and mast (`draw_def_mesh0`): leaned with the mast while a tilted rotor draws.
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn mesh0_detour(def: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_MESH0) else { return 0 };
    // A modelled head draws in the hub's place (`hubdraw`).
    match std::panic::catch_unwind(|| crate::rotor::hubdraw::draw_hub(def, q, ma, mb, a5, a6, a7, a8, a9)) {
        Ok(Some(r)) => return r,
        Ok(None) => {}
        Err(_) => {
            static ONCE: AtomicBool = AtomicBool::new(false);
            if !ONCE.swap(true, Ordering::Relaxed) {
                log_line("rotor head: the head's draw panicked: hub drawn as the game's");
            }
        }
    }
    match lean_of(def) {
        Some((la, lb)) if readable(ma, 128) && readable(mb, 128) => {
            let (a, b) = (la.matrix(&(ma as *const [f64; 16]).read_unaligned()), lb.matrix(&(mb as *const [f64; 16]).read_unaligned()));
            orig(def, q, a.as_ptr() as usize, b.as_ptr() as usize, a5, a6, a7, a8, a9)
        }
        _ => orig(def, q, ma, mb, a5, a6, a7, a8, a9),
    }
}

/// Whether the read-back blade angle is the game's φ (+1) or −φ (−1): checked in game against
/// the collective with the cyclic centred, where the game's angle in input units is the collective.
static PITCH_SIGN: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(1);

/// The read-back angle's sign as last seen (`pitch_sign`).
pub(crate) fn pitch_sign_now() -> f64 {
    PITCH_SIGN.load(Ordering::Relaxed) as f64
}

/// A part's fitted cyclic: k = w · r (`bladepose::CyclicFit`), on the thread that draws it.
pub(crate) fn cyclic_weights(comp: usize) -> Option<[f64; 2]> {
    sync_tls_world();
    CYCLIC_FITS.with(|f| f.borrow().get(&comp).and_then(|f| f.weights()))
}

fn pitch_sign(phi: f64, p: Pitch, v88: f64) -> f64 {
    let c = p.collective;
    if p.cyclic < 0.01 && (0.05..0.95).contains(&c.abs()) {
        let u = phi / (-0.75 * v88);
        let seen = if (u - c).abs() < 0.02 { 1 } else if (u + c).abs() < 0.02 { -1 } else { 0 };
        if seen != 0 && PITCH_SIGN.swap(seen, Ordering::Relaxed) != seen {
            log_line(&format!("blade pitch: read-back angle sign {seen} (collective {c:.2}, game input {u:.2})"));
        }
    }
    PITCH_SIGN.load(Ordering::Relaxed) as f64
}

/// Run a part's draw with its spin axis set for `mesh1_detour`, if the plugin flies it (or, on
/// the workbench, would). `ma`/`mb`: the part's matrices (row vectors; row 1 is the part's y, the
/// spin axis of every blade `force_emitter_draw` places).
unsafe fn pitched(c: usize, ma: usize, mb: usize, draw: impl FnOnce() -> usize) -> usize {
    if !flown(c) || !readable(c + 0x58, 8) || !readable(ma, 128) || !readable(mb, 128) {
        return draw();
    }
    let row1 = |p: usize| {
        let m = (p as *const [f64; 16]).read_unaligned();
        let n = (m[4] * m[4] + m[5] * m[5] + m[6] * m[6]).sqrt();
        [m[4] / n, m[5] / n, m[6] / n]
    };
    let f = |o: usize| f32::from_bits(read_u32_at(c + o)) as f64;
    // The part's blade shape, from its definition.
    let def = read_usize_at(c + 0x58);
    let airscrew = prop_info(def).is_some_and(|i| i.airscrew);
    let p = Pitch { collective: read_u32_at(c + OFF_PROP_PITCH) as i32 as f64 + f(OFF_PROP_COLLECTIVE), cyclic: f(OFF_PROP_CYCLIC).hypot(f(OFF_PROP_CYCLIC + 4)), airscrew, back: crate::game::flight::prop_shaft_speed(c) < 0.0 };
    let p = if p.collective.is_finite() && p.cyclic.is_finite() { p } else { Pitch { collective: 0.0, cyclic: 0.0, airscrew: false, back: false } };
    PITCH.with(|x| x.set((read_usize_at(c + 0x58), row1(ma), row1(mb), p)));
    let m = (ma as *const [f64; 16]).read_unaligned();
    CYCLIC.with(|x| x.set((c, [m[0], m[1], m[2]], false)));
    let _reset = Reset(Some(|| {
        PITCH.with(|x| x.set((0, [0.0; 3], [0.0; 3], Pitch { collective: 0.0, cyclic: 0.0, airscrew: false, back: false })));
        CYCLIC.with(|x| x.set((0, [0.0; 3], false)));
    }));
    draw()
}

/// A blade matrix turned about its span (mesh x) to `to(φ)`, φ the game's blade angle. The
/// game's angle is read back from the matrix: rows 1 and 2 are the spin axis `r1` and the chord
/// turned by it, `s·(cos φ r1 + sin φ r2)` and `s·(−sin φ r1 + cos φ r2)`. None if the rows do
/// not fit that.
fn repitched(m: &[f64; 16], r1: [f64; 3], to: impl Fn(f64, [f64; 3]) -> f64) -> Option<[f64; 16]> {
    let dot = |i: usize| (0..3).map(|k| m[4 * i + k] * r1[k]).sum::<f64>();
    let s = (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).sqrt();
    let (c, sn) = (dot(1), -dot(2));
    if !(s > 1e-6) || ((c * c + sn * sn).sqrt() / s - 1.0).abs() > 0.02 || dot(0).abs() > 0.02 * s {
        return None;
    }
    let phi = sn.atan2(c);
    Some(crate::math::rotated4(m, [1.0, 0.0, 0.0], to(phi, [m[0] / s, m[1] / s, m[2] / s]) - phi))
}

/// The editor's highlight copy (Select tool): the modelled head in the game's hub and blades'
/// place, or widened and its mast tilted like the part itself (`a4`: the part's matrix, for hub
/// and blades alike).
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn editor_draw_detour(c: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, a7: usize, a8: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_EDITOR_DRAW) else { return 0 };
    std::panic::catch_unwind(|| {
        sync_tls_world();
        crate::rotor::coaxport::with_editor_comp(c, || {
            crate::rotor::hubdraw::headed(c, a4, a4, flown(c), true, || tilted(c, a4, a4, || widened(c, || orig(c, a2, a3, a4, a5, a6, a7, a8))))
        })
    })
    .unwrap_or_else(|_| orig(c, a2, a3, a4, a5, a6, a7, a8))
}

/// Run a part's draw with its blade width set for `mesh1_detour`.
unsafe fn widened(c: usize, draw: impl FnOnce() -> usize) -> usize {
    let w = crate::marks::get(c).and_then(|m| m.blade_width).map_or(1.0, |w| w as f64);
    if w == 1.0 || !readable(c + 0x58, 8) {
        return draw();
    }
    WIDEN.with(|x| x.set((read_usize_at(c + 0x58), w)));
    let _reset = Reset(Some(|| WIDEN.with(|x| x.set((0, 1.0)))));
    draw()
}

/// One blade (`draw_def_mesh1`): widened across its span while a part with a blade width draws.
/// The blade mesh spans along x (`force_emitter_draw`: Pre = S·P·RotY·R_hub), so scaling the
/// mesh's y and z (rows 1 and 2 of the row-vector matrix) widens chord and thickness together
/// and keeps the twist.
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn mesh1_detour(def: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_MESH1) else { return 0 };
    std::panic::catch_unwind(|| mesh1_inner(orig, def, q, ma, mb, a5, a6, a7, a8, a9))
        .unwrap_or_else(|_| orig(def, q, ma, mb, a5, a6, a7, a8, a9))
}

#[allow(clippy::too_many_arguments)]
unsafe fn mesh1_inner(orig: Mesh1Draw, def: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    let read = |p: usize| (p as *const [f64; 16]).read_unaligned();
    // A tilted mast (`tilted`): the blade carried with it about the mast's base.
    let lean = lean_of(def).filter(|_| readable(ma, 128) && readable(mb, 128));
    let tilt = lean.map(|(la, lb)| (la.matrix(&read(ma)), lb.matrix(&read(mb))));
    CAPTURE.with(|x| {
        let mut x = x.borrow_mut();
        if x.0 == def && x.1.len() < 8 && readable(ma, 128) && readable(mb, 128) {
            x.1.push(tilt.unwrap_or_else(|| (read(ma), read(mb))));
        }
    });
    let (d, w) = WIDEN.with(|x| x.get());
    let (pd, mut r1a, mut r1b, inputs) = PITCH.with(|x| x.get());
    let (fd, flat, fa, fb) = FLAT.with(|x| x.get());
    let flat = if fd == def { flat } else { 0.0 };
    if flat > 0.0 {
        (r1a, r1b) = (fa, fb);
    }
    if let Some((la, lb)) = lean {
        (r1a, r1b) = (la.dir(r1a), lb.dir(r1b));
    }
    // Flapping blades (`flexing`): coned and in the tip-path plane, after everything else.
    let flex = FLEX.with(|x| x.get());
    let flex = flex.1.filter(|_| flex.0 == def && def != 0);
    // A modelled head draws its own blades: the game's are read for pitch only.
    let headed = crate::rotor::hubdraw::active(def);
    let width = if d == def { w } else { 1.0 };
    let bent = flex.filter(|_| !headed).and_then(|f| crate::rotor::bentblades::pick(def, f.bend, width));
    // Only straight meshes can take a width scale after posing. Bent copies bake it into
    // each section and the hub turns through just the remaining angle.
    let (widen, pitch) = (width != 1.0 && bent.is_none(), pd == def);
    let flex = flex.map(|f| match &bent {
        Some((_, angle, _)) => {
            let rise = f.sy * angle;
            BladeFlex { a: Flap { cone: f.a.cone - rise, ..f.a }, b: Flap { cone: f.b.cone - rise, ..f.b }, ..f }
        }
        None => f,
    });
    let draw = |a: usize, b: usize| {
        if headed {
            return 0;
        }
        capture_blade(def, &read(a), bent.as_ref().map(|b| &b.2), width);
        bent.as_ref().and_then(|(block, _, _)| crate::rotor::bentblades::with_variant(def, *block, |v| orig(v, q, a, b, a5, a6, a7, a8, a9)))
            .unwrap_or_else(|| orig(def, q, a, b, a5, a6, a7, a8, a9))
    };
    // Other parts' meshes (14 callers): straight through, no memory checks.
    if !(tilt.is_some() || flex.is_some() || widen || pitch || flat > 0.0) || !readable(ma, 128) || !readable(mb, 128) {
        return if headed { 0 } else { orig(def, q, ma, mb, a5, a6, a7, a8, a9) };
    }
    if !(widen || pitch || flat > 0.0) {
        let pair = match (tilt, flex) {
            (_, Some(f)) => {
                let (ta, tb) = tilt.unwrap_or_else(|| (read(ma), read(mb)));
                Some((f.a.blade(&ta, f.sx), f.b.blade(&tb, f.sx)))
            }
            (t, None) => t,
        };
        return match pair {
            Some((ta, tb)) => draw(ta.as_ptr() as usize, tb.as_ptr() as usize),
            None => draw(ma, mb),
        };
    }
    // The blade angle (the plugin's, laid flat as the blur grows) and thickness first, then the
    // width across the turned blade's own chord.
    let keep = 1.0 - (1.0 - FLAT_PITCH) * flat;
    let v88 = mirror_signs(def).map_or(1.0, |[_, sy, sz]| if sy * sz < 0.0 { -1.0 } else { 1.0 });
    let (cyc_comp, part_x, straight) = CYCLIC.with(|x| x.get());
    // The blade's cyclic share (input units): read back where the game did not clamp it and the
    // blade sits at the game's azimuth (and fitted from those), else from the part's fit.
    let to = |phi: f64, span: [f64; 3], r1: [f64; 3], current: bool| {
        if !pitch {
            return phi * keep;
        }
        let sign = pitch_sign(phi, inputs, v88);
        let u = game_input(phi, v88, sign);
        let read = u - inputs.collective.clamp(-1.0, 1.0);
        // Rotor-plane basis: the part's x off the spin axis, and the axis across it.
        let d = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let ex = unit(std::array::from_fn(|k| part_x[k] - d(part_x, r1) * r1[k]));
        let r = ex.map(|ex| {
            let ey = [r1[1] * ex[2] - r1[2] * ex[1], r1[2] * ex[0] - r1[0] * ex[2], r1[0] * ex[1] - r1[1] * ex[0]];
            [d(span, ex), d(span, ey)]
        });
        let k = match r.filter(|_| cyc_comp != 0) {
            Some(r) => CYCLIC_FITS.with(|f| {
                let mut f = f.borrow_mut();
                if f.len() > 4096 {
                    f.clear(); // dead parts
                }
                let fit = f.entry(cyc_comp).or_default();
                if straight && unclamped(u) {
                    if current {
                        fit.add(r, read);
                    }
                    read
                } else {
                    fit.predict(r).unwrap_or(read)
                }
            }),
            None => read,
        };
        plugin_pitch(k, inputs, v88, sign) * keep
    };
    let fix = |mut m: [f64; 16], r1: [f64; 3], current: bool| {
        if pitch || keep != 1.0 {
            match repitched(&m, r1, |phi, span| to(phi, span, r1, current)) {
                Some(t) => m = t,
                None if !PITCH_MISFIT.swap(true, Ordering::Relaxed) => log_line("blade matrix does not fit the spin axis: drawn at the game's blade angle"),
                None => {}
            }
        }
        if widen {
            for x in &mut m[4..12] {
                *x *= w;
            }
        }
        m
    };
    let (ma0, mb0) = tilt.unwrap_or_else(|| (read(ma), read(mb)));
    let (mut wa, mut wb) = (fix(ma0, r1a, true), fix(mb0, r1b, false));
    if let Some(f) = flex {
        (wa, wb) = (f.a.blade(&wa, f.sx), f.b.blade(&wb, f.sx));
    }
    draw(wa.as_ptr() as usize, wb.as_ptr() as usize)
}

#[allow(clippy::too_many_arguments)]
unsafe fn draw_part(c: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize, a10: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_DRAW) else { return 0 };
    let blur = std::panic::catch_unwind(|| blur_of(c)).ok().flatten();
    let phi = hinge_extra(c);
    if (blur.is_none() && phi == 0.0) || !readable(ma, 128) || !readable(mb, 128) {
        // No blades left: no disc for them.
        if blur.is_none() && readable(c, OFF_PROP_ACTIVE + 4) && blade_mask(c).1 == 0 {
            DISCS.lock().unwrap_or_else(|p| p.into_inner()).remove(&c);
        }
        // The blades go at the game's own azimuth: their read-back cyclic may feed the fit.
        CYCLIC.with(|x| {
            if x.get().0 == c {
                x.set((c, x.get().1, true));
            }
        });
        return orig(c, q, ma, mb, a5, a6, a7, a8, a9, a10);
    }
    let (m_a, m_b) = ((ma as *const [f64; 16]).read_unaligned(), (mb as *const [f64; 16]).read_unaligned());
    let Some((blade, axis, sweep, copies, opacity)) = blur else {
        // A slow hinged rotor: sharp, at its real angle.
        let Some(axis) = force_dir(c) else { return orig(c, q, ma, mb, a5, a6, a7, a8, a9, a10) };
        let (ra, rb) = (crate::math::rotated4(&m_a, axis, phi), crate::math::rotated4(&m_b, axis, phi));
        return orig(c, q, ra.as_ptr() as usize, rb.as_ptr() as usize, a5, a6, a7, a8, a9, a10);
    };
    // Hub in its own colours (or the caller's override), blades dropped.
    let colours = if a8 & 0xFF != 0 { [a10 as u32; 3] } else { [read_u32_at(c + 0x60), read_u32_at(c + 0x64), read_u32_at(c + 0x68)] };
    let def = read_usize_at(c + 0x58);
    let base = read_usize_at(def);
    if let Some(shape) = crate::fx::draw::INSTALLED.load(Ordering::Relaxed).then(|| crate::rotor::hubdraw::active_disc().or_else(|| disc_shape(def))).flatten() {
        // A see-through disc (`fx::draw`), fading in over the sharp blades, then alone.
        let (total, mask) = blade_mask(c);
        let active = mask.count_ones();
        let full = (0.9 * max_blade_gap(total, mask)).min(DISC_FULL_SWEEP);
        let t = ((sweep - MIN_SWEEP) / (full - MIN_SWEEP)).clamp(0.0, 1.0);
        CAPTURE.with(|x| *x.borrow_mut() = (def, Vec::new(), None));
        let (ra, rb) = ka_kb(&m_a, &m_b, axis, phi);
        let r = if t >= 1.0 {
            let keep = MAGIC | new_slot(Slot { blade, base, colours }) << 8;
            orig(c, q, ra.as_ptr() as usize, rb.as_ptr() as usize, a5, a6, a7, 1, a9, keep as usize)
        } else {
            orig(c, q, ra.as_ptr() as usize, rb.as_ptr() as usize, a5, a6, a7, a8, a9, a10)
        };
        let (_, captured, drawn) = CAPTURE.with(|x| std::mem::take(&mut *x.borrow_mut()));
        if active == 0 {
            DISCS.lock().unwrap_or_else(|p| p.into_inner()).remove(&c);
        } else if !captured.is_empty() {
            // The disc lies where the blades ride: on the leaned shaft, or on the tip-path plane and coned.
            let mut up: [f64; 3] = std::array::from_fn(|j| m_a[4 + j]);
            if let Some((la, _)) = lean_of(def) {
                up = la.dir(up);
            }
            let flex = FLEX.with(|x| x.get());
            let up = flex.1.filter(|_| flex.0 == def).map_or(up, |f| f.a.disc);
            note_disc(c, &captured, v3(up[0], up[1], up[2]).norm(), drawn.as_ref(), &shape, active, total, colours, a8 & 0xFF != 0, t as f32, sweep);
        }
        return r;
    }
    let keep = MAGIC | new_slot(Slot { blade, base, colours }) << 8;
    let (ka, kb) = (crate::math::rotated4(&m_a, axis, phi), crate::math::rotated4(&m_b, axis, phi));
    let r = orig(c, q, ka.as_ptr() as usize, kb.as_ptr() as usize, a5, a6, a7, 1, a9, keep as usize);
    let tag = MAGIC | COPY | new_slot(Slot { blade, base, colours }) << 8 | (opacity * 255.0).round().clamp(1.0, 255.0) as u32;
    // The spin axis in the world: the part's axis through its matrix (rows: the part's x, y, z).
    let world_axis = |m: &[f64; 16]| {
        let v: [f64; 3] = std::array::from_fn(|j| (0..3).map(|k| axis[k] * m[4 * k + j]).sum());
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
        v.map(|x| x / n)
    };
    let flat = ((sweep - MIN_SWEEP) / (FLAT_SWEEP - MIN_SWEEP)).clamp(0.0, 1.0);
    FLAT.with(|x| x.set((read_usize_at(c + 0x58), flat, world_axis(&m_a), world_axis(&m_b))));
    let _reset = Reset(Some(|| FLAT.with(|x| x.set((0, 0.0, [0.0; 3], [0.0; 3])))));
    for k in 0..copies {
        let delta = phi + sweep * (k as f64 / (copies - 1) as f64 - 0.5);
        let (ra, rb) = (crate::math::rotated4(&m_a, axis, delta), crate::math::rotated4(&m_b, axis, delta));
        orig(c, q, ra.as_ptr() as usize, rb.as_ptr() as usize, a5, a6, a7, 1, a9, tag as usize);
    }
    r
}

#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn push232_detour(
    a1: usize,
    a2: usize,
    a3: usize,
    a4: usize,
    ma: usize,
    mb: usize,
    bounds: usize,
    light: usize,
    c1: usize,
    c2: usize,
    c3: usize,
    a12: usize,
    a13: usize,
    a14: usize,
    a15: usize,
    a16: usize,
) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_232) else { return 0 };
    std::panic::catch_unwind(|| push232_inner(orig, a1, a2, a3, a4, ma, mb, bounds, light, c1, c2, c3, a12, a13, a14, a15, a16))
        .unwrap_or_else(|_| orig(a1, a2, a3, a4, ma, mb, bounds, light, c1, c2, c3, a12, a13, a14, a15, a16))
}

#[allow(clippy::too_many_arguments)]
unsafe fn push232_inner(
    orig: Push232,
    a1: usize,
    a2: usize,
    a3: usize,
    a4: usize,
    ma: usize,
    mb: usize,
    bounds: usize,
    light: usize,
    c1: usize,
    c2: usize,
    c3: usize,
    a12: usize,
    a13: usize,
    a14: usize,
    a15: usize,
    a16: usize,
) -> usize {
    SWALLOW.with(|s| s.set(0));
    let tag = c3 as u32;
    if tag & 0xFF00_0000 != MAGIC {
        return orig(a1, a2, a3, a4, ma, mb, bounds, light, c1, c2, c3, a12, a13, a14, a15, a16);
    }
    let s = slot((tag >> 8) & 0x7FFF);
    let is_blade = a2 == s.blade || crate::rotor::bentblades::holds(s.base, a2) || crate::rotor::hubdraw::holds_blade(s.base, a2);
    if tag & COPY == 0 {
        if is_blade {
            return 0; // the sharp blade, replaced by the copies (its shadow stays)
        }
        let [k1, k2, k3] = s.colours.map(|c| c as usize);
        return orig(a1, a2, a3, a4, ma, mb, bounds, light, k1, k2, k3, a12, a13, a14, a15, a16);
    }
    SWALLOW.with(|s| s.set(ma));
    if !is_blade {
        // A blade holder that never matches leaves the sharp blades (kept as "hub"): say so once.
        if N_HUB.fetch_add(1, Ordering::Relaxed) == 5000 && N_BLADE.load(Ordering::Relaxed) == 0 && !LOGGED.swap(true, Ordering::Relaxed) {
            log_line("rotor blur: blade mesh never matched (OFF_DEF_MESH1 holder); blades stay sharp");
        }
        return 0;
    }
    let n = N_BLADE.fetch_add(1, Ordering::Relaxed);
    if n == 1000 && !LOGGED.swap(true, Ordering::Relaxed) {
        log_line(&format!("rotor blur: {} blade copies drawn, {} hub copies dropped", n, N_HUB.load(Ordering::Relaxed)));
    }
    let Some(dither) = PUSH_DITHER.get() else { return 0 };
    let opacity = (tag & 0xFF) as f32 / 255.0;
    let r = dither(a1, a2, 0, 0, ma, mb, bounds, 1.0f32.to_bits() as usize, s.colours[0] as usize, 0, 0, 0, opacity.to_bits() as usize);
    // Mirrored parts cull front faces: the new item takes the original's flag.
    let ring = a1 + OFF_QUEUE_DITHER_RING;
    let (base, cap, off, count) = (read_usize_at(ring), read_u32_at(ring + 8), read_u32_at(ring + 0xC), read_u32_at(ring + 0x10));
    if base != 0 && cap != 0 && count != 0 {
        let item = base + 240 * ((count - 1 + off) % cap) as usize;
        *((item + 0xDC) as *mut u8) = a14 as u8;
    }
    r
}

#[allow(clippy::too_many_arguments)]
unsafe fn shadow(orig: Option<PushShadow>, a1: usize, a2: usize, a3: usize, a4: usize, ma: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    let Some(orig) = orig else { return 0 };
    if std::panic::catch_unwind(|| ma != 0 && SWALLOW.with(|s| s.get()) == ma).unwrap_or(false) {
        return 0;
    }
    orig(a1, a2, a3, a4, ma, a6, a7, a8, a9)
}

#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn shadow_a_detour(a1: usize, a2: usize, a3: usize, a4: usize, ma: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    shadow(stormworks_core::hook::get_orig(&ORIGINAL_SHADOW_A), a1, a2, a3, a4, ma, a6, a7, a8, a9)
}
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe extern "system" fn shadow_b_detour(a1: usize, a2: usize, a3: usize, a4: usize, ma: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> usize {
    shadow(stormworks_core::hook::get_orig(&ORIGINAL_SHADOW_B), a1, a2, a3, a4, ma, a6, a7, a8, a9)
}


#[cfg(test)]
mod tests {
    use super::max_blade_gap;
    use std::f64::consts::TAU;

    #[test]
    fn blade_gap_is_the_widest_between_blades_still_on() {
        assert_eq!(max_blade_gap(4, 0b1111), TAU / 4.0);
        assert_eq!(max_blade_gap(4, 0b0101), TAU / 2.0);
        assert_eq!(max_blade_gap(4, 0b0111), TAU / 2.0);
        assert_eq!(max_blade_gap(5, 0b10001), 4.0 * TAU / 5.0);
        assert_eq!(max_blade_gap(2, 0b01), TAU);
        assert_eq!(max_blade_gap(3, 0), TAU);
    }
}
