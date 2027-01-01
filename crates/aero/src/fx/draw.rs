//! Draws the aerodynamic effects (`fx`) into the main view's lit scene, before TAA, bloom and the
//! tonemap. A detour on `gl_set_depth_test_mask` acts on two call sites only, both with the scene
//! colour target bound: right before the game's glass pass in `render_scene_with_cameras` (most
//! effects, so glass is drawn over them) and right after it (the dust puffs nearer than the
//! nearest propeller disc, so it is not hidden behind the vehicle's own glass).

use std::ffi::{c_void, CStr, CString};
#[cfg(feature = "standalone")]
use std::sync::atomic::{AtomicPtr, AtomicUsize};
use std::sync::atomic::Ordering;
use std::sync::{Mutex, OnceLock};

use crate::fx::Head;
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at};

/// Return addresses of the pre-glass and post-glass calls the detour acts on; the trampoline to the original.
#[cfg(feature = "standalone")]
static RET_SITE: AtomicUsize = AtomicUsize::new(usize::MAX);
#[cfg(feature = "standalone")]
static RET_SITE_POST: AtomicUsize = AtomicUsize::new(usize::MAX);
/// Snapshots drawn, how many placed by the exact drawn pose, and how many of those a step or more
/// off the timing model (logged every 10 s in verbose builds).
#[cfg(feature = "logging")]
static DRAWN: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
#[cfg(feature = "logging")]
static EXACT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
#[cfg(feature = "logging")]
static AHEAD: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
#[cfg(feature = "logging")]
static AHEAD_LOG_MS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
#[cfg(feature = "standalone")]
static ORIGINAL: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());

// At both calls r12 = render target set, r15 = view state, r13 = renderer (non-volatile, still the
// caller's on entry). Draw with them, then go on to the original with its arguments untouched.
#[cfg(feature = "standalone")]
std::arch::global_asm!(
    ".globl aero_fx_depth_mask_detour",
    "aero_fx_depth_mask_detour:",
    "mov rax, [rsp]",
    "cmp rax, qword ptr [rip + {ret}]",
    "je 1f",
    "cmp rax, qword ptr [rip + {ret_post}]",
    "je 2f",
    "jmp qword ptr [rip + {orig}]",
    "1:",
    "push rcx",
    "push rdx",
    "push r8",
    "sub rsp, 0x20",
    "mov rcx, r12",
    "mov rdx, r15",
    "mov r8, r13",
    "call {pre}",
    "add rsp, 0x20",
    "pop r8",
    "pop rdx",
    "pop rcx",
    "jmp qword ptr [rip + {orig}]",
    "2:",
    "push rcx",
    "push rdx",
    "push r8",
    "sub rsp, 0x20",
    "mov rcx, r12",
    "mov rdx, r15",
    "mov r8, r13",
    "call {post}",
    "add rsp, 0x20",
    "pop r8",
    "pop rdx",
    "pop rcx",
    "jmp qword ptr [rip + {orig}]",
    ret = sym RET_SITE,
    ret_post = sym RET_SITE_POST,
    pre = sym pre_glass,
    post = sym post_glass,
    orig = sym ORIGINAL,
);
#[cfg(feature = "standalone")]
extern "system" {
    fn aero_fx_depth_mask_detour();
}

#[cfg(not(feature = "standalone"))]
extern "C" fn pre_glass_mid(r: &mut swml::patch::Registers) {
    pre_glass(r.r12 as usize, r.r15 as usize, r.r13 as usize);
}

#[cfg(not(feature = "standalone"))]
extern "C" fn post_glass_mid(r: &mut swml::patch::Registers) {
    post_glass(r.r12 as usize, r.r15 as usize, r.r13 as usize);
}

/// Hooks `gl_set_depth_test_mask` for the effects. `Err`: the log line.
/// The pass is hooked in (and its shaders not known to have failed): propeller discs can be drawn.
pub(crate) static INSTALLED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub(crate) unsafe fn install(base: usize) -> Result<(), String> {
    let a = stormworks_core::addrs::get();
    let (Some(rva_gl), Some(rva_site)) = (a.gl_set_depth_test_mask, a.fx_call_site) else {
        return Err("effects: gl_set_depth_test_mask or its call site not resolved; no effects drawn".to_string());
    };
    let (at, site) = (base + rva_gl, base + rva_site);
    let post = a.fx_call_site_post.map(|p| base + p);
    #[cfg(feature = "standalone")]
    {
        // `45 33 C0 B2 01 49 8B CE E8 <rel32>` is 13 bytes; return address is right after the call.
        RET_SITE.store(site + 13, Ordering::SeqCst);
        // Without the post-glass site the near dust is never drawn; everything else still is.
        if let Some(p) = post {
            RET_SITE_POST.store(p + 13, Ordering::SeqCst);
        }
        stormworks_core::hook::install_raw("aero fx depth mask", at, &[], aero_fx_depth_mask_detour as *mut c_void, &ORIGINAL)
            .map_err(|e| format!("effects: {e}"))?;
    }
    #[cfg(not(feature = "standalone"))]
    {
        let _ = at;
        if !swml::mid_hook!(site, [0x45, 0x33, 0xC0, 0xB2, 0x01, 0x49, 0x8B, 0xCE], pre_glass_mid) {
            return Err(format!("effects: pre-glass mid-hook failed at {site:#x}"));
        }
        if let Some(p) = post {
            if !swml::mid_hook!(p, [0x45, 0x33, 0xC0, 0xB2, 0x01, 0x49, 0x8B, 0xCE], post_glass_mid) {
                log_line(&format!("effects: post-glass mid-hook failed at {p:#x}; near dust disabled"));
            }
        }
    }
    log_line(&format!("effects: drawing at {site:#x}, near dust at {post:#x?}"));
    INSTALLED.store(true, Ordering::Relaxed);
    Ok(())
}

extern "system" fn pre_glass(rt_set: usize, view: usize, renderer: usize) {
    let _ = std::panic::catch_unwind(|| unsafe { crate::rotor::spiralshader::scan() });
    let _ = std::panic::catch_unwind(|| unsafe { draw_pre(rt_set, view, renderer) });
}

extern "system" fn post_glass(rt_set: usize, view: usize, renderer: usize) {
    let _ = std::panic::catch_unwind(|| unsafe { draw_post(rt_set, view, renderer) });
}

/// The dust `draw_pre` leaves for `draw_post` to draw (nearer than the split), with the frame's
/// uniforms.
struct PendingNear {
    dust_near: Vec<[f32; 17]>,
    rel: [f32; 16],
    size: (f32, f32),
    depth: u32,
    gcolor: u32,
    gnormal: u32,
    fog: f32,
    light: Light,
}
static PENDING_NEAR: Mutex<Option<PendingNear>> = Mutex::new(None);

/// The main game view only: not monitors (camera feeds) or the editor's preview.
unsafe fn is_main_view(rt_set: usize, view: usize, renderer: usize) -> bool {
    use crate::offsets::*;
    rt_set == renderer + OFF_RENDERER_MAIN_TARGETS && read_usize_at(view + OFF_VIEW_FEED) == 0 && ((view + OFF_VIEW_EDITOR) as *const u8).read() == 0
}

unsafe fn draw_post(rt_set: usize, view: usize, renderer: usize) {
    if !is_main_view(rt_set, view, renderer) || stormworks_core::unload::STOP.load(Ordering::Relaxed) {
        return;
    }
    let Some(p) = PENDING_NEAR.lock().unwrap_or_else(|e| e.into_inner()).take() else { return };
    if let Some(r) = renderer_gl() {
        let _state = r.gl.save_state();
        r.draw(&r.dust, p.dust_near.as_flattened(), &DUST_ATTRS, &p.rel, p.size, p.depth, p.gcolor, p.gnormal, p.fog, &p.light, None, GL_TRIANGLES);
    }
}

unsafe fn draw_pre(rt_set: usize, view: usize, renderer: usize) {
    use crate::offsets::*;
    if !is_main_view(rt_set, view, renderer) || stormworks_core::unload::STOP.load(Ordering::Relaxed) {
        return;
    }
    // Nothing left from a frame whose post-glass call never came.
    *PENDING_NEAR.lock().unwrap_or_else(|e| e.into_inner()) = None;
    let enabled = crate::fx::ENABLED.load(Ordering::Relaxed);
    let mut snaps = if enabled { crate::fx::SNAPSHOT.lock().map(|s| s.clone()).unwrap_or_default() } else { Vec::new() };
    // The bodies the next frame's draw capture looks for: where the game draws them, exactly.
    let mut track: Vec<usize> = Vec::new();
    for s in &snaps {
        let heads = s.trails.iter().filter_map(|(_, h)| h.as_ref().map(|h| h.body));
        for b in s.pace.map(|p| p.0).into_iter().chain(heads).chain(s.clouds.iter().map(|c| c.body)).chain(s.lerx.iter().map(|c| c.body)).chain(s.cones.iter().map(|c| c.body)) {
            if b != 0 && !track.contains(&b) {
                track.push(b);
            }
        }
    }
    let discs = crate::rotor::blur::live_discs();
    for d in &discs {
        if d.body != 0 && !track.contains(&d.body) {
            track.push(d.body);
        }
    }
    crate::modjet::draw::on_render_frame();
    let mut plumes_snap = crate::modjet::snap::snapshot_visuals();
    let plume_anchors: Vec<Option<crate::modjet::draw::DrawnNozzleAnchor>> = plumes_snap
        .iter()
        .map(|v| crate::modjet::draw::drawn_nozzle_anchor(v.comp))
        .collect();
    for a in plume_anchors.iter().flatten() {
        if a.body != 0 && !track.contains(&a.body) {
            track.push(a.body);
        }
    }
    *crate::game::drawcap::TRACK_FX.lock().unwrap_or_else(|p| p.into_inner()) = track;
    if snaps.is_empty() && discs.is_empty() && plumes_snap.is_empty() {
        return;
    }
    let (Some(vp), Some((alpha, _))) = (crate::game::flight::main_viewproj(), crate::game::flight::render_frame()) else {
        return;
    };
    let Some(eye) = crate::math::camera_eye(&vp) else {
        return;
    };
    // A body's point where the game draws it this frame: exactly as drawn (draw capture), else its
    // two latest builds blended by the frame's alpha.
    let drawn = |body: usize, local: crate::math::V3| -> Option<(crate::math::V3, bool)> {
        if let Some(m) = crate::game::drawcap::drawn_now(body) {
            return Some((crate::math::xf_point(&m, local), true));
        }
        crate::game::watch::built_anchor(body, local).map(|(cur, prev)| (prev + (cur - prev) * alpha as f64, false))
    };
    // The moment each snapshot is drawn at: the main body's drawn pose against where it was at the
    // snapshot, in its travel. The meshes take (1 − alpha) steps back from the snapshot; the rest
    // is where the game's frame is off that (a step or more when the update thread ran ahead,
    // which put the trails' newest points past the tips and made the mist's streaks jump).
    for s in &mut snaps {
        #[cfg(feature = "logging")]
        DRAWN.fetch_add(1, Ordering::Relaxed);
        let Some((body, local, at, vel)) = s.pace else { continue };
        let step = vel * s.dt;
        let Some((now_at, exact)) = drawn(body, local).filter(|_| step.dot(step) > 1e-4) else { continue };
        let behind = ((at - now_at).dot(step) / step.dot(step)).clamp(-1.0, 3.0);
        let off = if exact { behind - (1.0 - alpha as f64) } else { (behind - (1.0 - alpha as f64)).round() };
        #[cfg(feature = "logging")]
        {
            EXACT.fetch_add(exact as usize, Ordering::Relaxed);
            AHEAD.fetch_add((off.abs() > 0.5) as usize, Ordering::Relaxed);
        }
        s.back_up(off);
    }
    #[cfg(feature = "logging")]
    let log_now = {
        let ms = crate::game::editor::now_ms();
        if ms.saturating_sub(AHEAD_LOG_MS.load(Ordering::Relaxed)) > 10_000 {
            AHEAD_LOG_MS.store(ms, Ordering::Relaxed);
            log_line(&format!(
                "effects: {} snapshots drawn, {} placed by the drawn pose, {} a step or more off the frame's alpha",
                DRAWN.swap(0, Ordering::Relaxed),
                EXACT.swap(0, Ordering::Relaxed),
                AHEAD.swap(0, Ordering::Relaxed)
            ));
            true
        } else {
            false
        }
    };
    let head = |h: &Head| drawn(h.body, h.local).map(|d| d.0);
    let mesh = crate::fx::ribbon_mesh(&snaps, eye, alpha as f64, &head);
    let anchor = |body: usize, local: crate::math::V3| drawn(body, local).map(|d| d.0);
    let clouds = crate::fx::wing::cloud_mesh(&snaps, eye, alpha as f64, &anchor);
    let [lerx_under, lerx_over] = crate::fx::lerx::vortex_mesh(&snaps, eye, alpha as f64, &anchor);
    let cones = crate::fx::mach::cone_mesh(&snaps, eye, alpha as f64, &anchor);
    let disc_draws: Vec<_> = discs.iter().map(|d| disc_draw(d, eye, alpha as f64, &anchor)).collect();
    // Dust nearer than the nearest disc's centre (else the nearest vehicle) is drawn after the glass
    // pass, over the vehicle's own glass; the rest before it, under the discs.
    let split_dist_sq = disc_draws
        .iter()
        .map(|d| d.dist_sq)
        .min_by(f64::total_cmp)
        .or_else(|| snaps.iter().filter_map(|s| s.pace.map(|p| (p.2 - eye).dot(p.2 - eye))).min_by(f64::total_cmp));
    let (dust_far, dust_near) = if crate::fx::DUST.load(Ordering::Relaxed) { crate::fx::dust::dust_mesh_split(&snaps, eye, alpha as f64, split_dist_sq) } else { (Vec::new(), Vec::new()) };
    let time = crate::modjet::snap::visual_time_s();
    let a_f64 = (alpha as f64).clamp(0.0, 1.0);
    for (v, opt_a) in plumes_snap.iter_mut().zip(&plume_anchors) {
        let Some(a) = opt_a else { continue };
        if a.body != 0 {
            if let Some(centre) = anchor(a.body, a.local_pos) {
                v.world_pos = centre;
                if let Some(tip) = anchor(a.body, a.local_pos + a.local_dir) {
                    let d = tip - centre;
                    if d.len() > 1e-4 && d.len().is_finite() {
                        v.exhaust_dir = d.norm();
                    }
                }
                continue;
            }
        }
        let pos = a.world_prev + (a.world_cur - a.world_prev) * a_f64;
        let dir = a.dir_prev + (a.dir_cur - a.dir_prev) * a_f64;
        if pos.len().is_finite() && dir.len().is_finite() && dir.len() > 1e-4 {
            v.world_pos = pos;
            v.exhaust_dir = dir.norm();
        }
    }
    let plumes = crate::fx::jet_plume::plume_mesh(&plumes_snap, eye, time);
    let haze = if enabled && crate::fx::HEAT_HAZE.load(Ordering::Relaxed) {
        crate::fx::jet_plume::haze_mesh(&plumes_snap, eye, time)
    } else {
        Vec::new()
    };
    #[cfg(feature = "logging")]
    if log_now {
        log_line(&format!(
            "rotor blur: {} discs, hub moved within its body by up to {} mm between frame builds (0: placed exactly); at 0.75 R: {}",
            discs.len(),
            crate::rotor::blur::DISC_DRIFT_MM.swap(0, Ordering::Relaxed),
            discs.iter().map(|d| format!("{:.0} mm deep, cover {:.3}", d.slabs[36][0] as f64 * d.radius * 1000.0, d.rings[0][36][3])).collect::<Vec<_>>().join(", ")
        ));
    }
    if mesh.is_empty() && clouds.is_empty() && lerx_under.is_empty() && lerx_over.is_empty() && cones.is_empty() && dust_far.is_empty() && dust_near.is_empty() && disc_draws.is_empty() && plumes.is_empty() && haze.is_empty() {
        return;
    }
    let target = read_usize_at(rt_set + 8);
    let size = (read_u32_at(target + OFF_TARGET_WIDTH) as f32, read_u32_at(target + OFF_TARGET_HEIGHT) as f32);
    let gbuffer = read_usize_at(rt_set);
    let depth = read_u32_at(gbuffer + OFF_GBUFFER_DEPTH_TEX);
    // The albedo attachment: the ring entry after the head (the dust reads the ground's material);
    // the normal attachment: the head (the dust keeps to upward-facing ground).
    let ring = read_usize_at(gbuffer + OFF_GBUFFER_ATTACH_RING);
    let cap = read_u32_at(gbuffer + OFF_GBUFFER_ATTACH_CAP) as usize;
    let head = read_u32_at(gbuffer + OFF_GBUFFER_ATTACH_HEAD) as usize;
    let gcolor = if ring != 0 && cap >= 2 { read_u32_at(ring + 12 * ((head + 1) % cap)) } else { 0 };
    let gnormal = if ring != 0 && cap >= 2 { read_u32_at(ring + 12 * (head % cap)) } else { 0 };
    let fog = f32::from_bits(read_u32_at(view + OFF_VIEW_FOG_DENSITY));
    let fog = if fog.is_finite() { fog.clamp(0.0, 1.0) } else { 0.0 };
    // Camera-relative view-projection (row vectors, clip = [x y z 1]·M): row 3 takes in the eye, in f64.
    let mut rel = vp;
    for j in 0..4 {
        rel[12 + j] = eye.x * vp[j] + eye.y * vp[4 + j] + eye.z * vp[8 + j] + vp[12 + j];
    }
    let rel: [f32; 16] = rel.map(|v| v as f32);
    if let Some(r) = renderer_gl() {
        let _state = r.gl.save_state();
        let light = read_light(view);
        let probes = if gcolor != 0 && !(dust_far.is_empty() && dust_near.is_empty()) { crate::fx::dust::dust_cache_probes(&snaps, eye) } else { Vec::new() };
        if !probes.is_empty() {
            r.fill_mat_cache(probes.as_flattened(), &rel, size, depth, gcolor, gnormal, fog, &light);
        }
        #[cfg(feature = "logging")]
        if log_now {
            log_line(&format!("effects: light sun {:.2?} ambient {:.2?}..{:.2?}", light.sun, light.amb_low, light.amb_high));
        }
        // The mist back to front: the strakes' vortices lie over the wing's, the trails mostly off it.
        r.draw(&r.lerx, lerx_under.as_flattened(), &VORTEX_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        r.draw(&r.clouds, clouds.as_flattened(), &CLOUD_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        r.draw(&r.lerx, lerx_over.as_flattened(), &VORTEX_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        r.draw(&r.cones, cones.as_flattened(), &CONE_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        r.draw(&r.dust, dust_far.as_flattened(), &DUST_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        for d in &disc_draws {
            r.draw(&r.discs, &d.box_mesh, &DISC_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, Some(d), GL_TRIANGLES);
        }
        r.draw(&r.ribbons, mesh.as_flattened(), &RIBBON_ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        if depth != 0 && crate::fx::jet_plume::haze_in_view(&haze, &rel) && r.copy_scene(size) {
            r.draw(&r.haze, haze.as_flattened(), &crate::fx::jet_plume::ATTRS, &rel, size, depth, 0, 0, fog, &light, None, GL_TRIANGLES);
        }
        r.draw(&r.plumes, plumes.as_flattened(), &crate::fx::jet_plume::ATTRS, &rel, size, depth, gcolor, gnormal, fog, &light, None, GL_TRIANGLES);
        if !dust_near.is_empty() {
            *PENDING_NEAR.lock().unwrap_or_else(|e| e.into_inner()) = Some(PendingNear { dust_near, rel, size, depth, gcolor, gnormal, fog, light });
        }
    }
}

/// A propeller disc's box (`DISC_ATTRS`, camera-relative) and the uniforms of the side the eye
/// is on (`fx::glsl::DISC_FRAGMENT`).
struct DiscDraw<'a> {
    box_mesh: [f32; 216],
    rings: &'a crate::rotor::blur::DiscRings,
    normals: &'a crate::rotor::blur::DiscRings,
    slabs: &'a crate::rotor::blur::DiscRings,
    up: [f32; 3],
    e1: [f32; 3],
    spin: [f32; 4],
    eye: [f32; 4],
    slab: [f32; 4],
    /// Squared distance from the eye to the hub.
    dist_sq: f64,
}

/// A propeller disc (`blur::Disc`) round its hub: on its body where the game draws it (`anchor`),
/// else between its last two builds by `alpha`; the blades turned by `alpha` between builds too.
fn disc_draw<'a>(d: &'a crate::rotor::blur::Disc, eye: crate::math::V3, alpha: f64, anchor: &dyn Fn(usize, crate::math::V3) -> Option<crate::math::V3>) -> DiscDraw<'a> {
    let centre = anchor(d.body, d.local);
    let dir = |l: crate::math::V3| centre.and_then(|c| anchor(d.body, d.local + l).map(|a| a - c)).filter(|v| v.len() > 0.5).map(|v| v.norm());
    let up = dir(d.up_local).unwrap_or(d.up_world);
    let e1 = dir(d.ref_local).unwrap_or(d.ref_world);
    let e1 = (e1 - up * e1.dot(up)).norm();
    let e2 = up.cross(e1);
    let centre = centre.unwrap_or(d.world.0 + (d.world.1 - d.world.0) * alpha);
    let rel = centre - eye;
    // The box round the slab, two triangles a face (no culling: the shader keeps the far faces).
    let corner = |c: usize| {
        let l = [if c & 1 == 0 { -1.0 } else { 1.0 }, if c & 2 == 0 { -1.0 } else { 1.0 }, if c & 4 == 0 { d.slab.0 as f64 } else { d.slab.1 as f64 }];
        let p = rel + (e1 * l[0] + e2 * l[1] + up * l[2]) * d.radius;
        [p.x as f32, p.y as f32, p.z as f32, l[0] as f32, l[1] as f32, l[2] as f32]
    };
    let faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
    let mut box_mesh = [0.0; 216];
    for (f, q) in faces.iter().enumerate() {
        for (k, c) in [q[0], q[1], q[2], q[0], q[2], q[3]].into_iter().enumerate() {
            box_mesh[36 * f + 6 * k..36 * f + 6 * k + 6].copy_from_slice(&corner(c));
        }
    }
    let turn = (d.phase.1 - d.phase.0 + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    // The eye on the up side sees the faces turned up (side 0).
    let s = (rel.dot(up) > 0.0) as usize;
    let f = |v: crate::math::V3| [v.x as f32, v.y as f32, v.z as f32];
    let r = d.radius.max(1e-3);
    DiscDraw {
        box_mesh,
        rings: &d.rings[s],
        normals: &d.normals[s],
        slabs: &d.slabs,
        up: f(up),
        e1: f(e1),
        spin: [(d.phase.0 + turn * alpha) as f32, d.sweep as f32, d.period as f32, d.fade],
        eye: [(-rel.dot(e1) / r) as f32, (-rel.dot(e2) / r) as f32, (-rel.dot(up) / r) as f32, 0.0],
        slab: [d.slab.0, d.slab.1, d.mask as f32, d.total_blades as f32],
        dist_sq: rel.dot(rel),
    }
}

/// The game's lights for this view (`fx::glsl::light_glsl`): sun, moon and sky from the view state,
/// as the light pass uploads them.
#[derive(Clone, Copy, Default)]
struct Light {
    /// Sun and moon together (the mist and trails), then each with its direction (the discs).
    sun: [f32; 3],
    amb_low: [f32; 3],
    amb_high: [f32; 3],
    sun_dir: [f32; 3],
    sun_rgb: [f32; 3],
    moon_dir: [f32; 3],
    moon_rgb: [f32; 3],
}

unsafe fn read_light(view: usize) -> Light {
    use crate::offsets::*;
    let f = |off: usize| Some(f32::from_bits(read_u32_at(view + off))).filter(|v| v.is_finite()).unwrap_or(0.0);
    let v3 = |off: usize| [f(off), f(off + 4), f(off + 8)];
    let rgb = |off: usize| {
        let c = read_u32_at(view + off).to_le_bytes();
        [c[0], c[1], c[2]].map(|b| b as f32 / 255.0)
    };
    let sun_i = (1.0 - (1.0 - f(OFF_VIEW_SUN_DIM_A)) * f(OFF_VIEW_SUN_DIM_B)) * f(OFF_VIEW_SUN_INTENSITY);
    let (sun, moon, moon_i) = (v3(OFF_VIEW_SUN_COLOR), v3(OFF_VIEW_MOON_COLOR), f(OFF_VIEW_MOON_INTENSITY));
    let unit = |v: [f32; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if l > 1e-3 { v.map(|c| c / l) } else { [0.0, -1.0, 0.0] }
    };
    Light {
        sun: std::array::from_fn(|i| (sun[i] * sun_i + moon[i] * moon_i).max(0.0)),
        amb_low: rgb(OFF_VIEW_AMBIENT_LOW),
        amb_high: rgb(OFF_VIEW_AMBIENT_HIGH),
        sun_dir: unit(v3(OFF_VIEW_SUN_DIR)),
        sun_rgb: sun.map(|c| (c * sun_i).max(0.0)),
        moon_dir: unit(v3(OFF_VIEW_MOON_DIR)),
        moon_rgb: moon.map(|c| (c * moon_i).max(0.0)),
    }
}

use crate::fx::glsl::{CLOUD_ATTRS, CLOUD_FRAGMENT, CLOUD_VERTEX, CONE_ATTRS, CONE_FRAGMENT, CONE_VERTEX, DISC_ATTRS, DUST_ATTRS, DUST_CACHE_ATTRS, DUST_CACHE_FRAGMENT, DUST_CACHE_VERTEX, DUST_FRAGMENT, DUST_VERTEX, DISC_FRAGMENT, DISC_VERTEX, FRAGMENT, RIBBON_ATTRS, VERTEX, VORTEX_ATTRS, VORTEX_FRAGMENT, VORTEX_VERTEX};


macro_rules! gl_fns {
    ($($f:ident = $name:literal: fn($($a:ty),*) $(-> $r:ty)?;)*) => {
        #[allow(non_snake_case)]
        struct Gl { $($f: unsafe extern "system" fn($($a),*) $(-> $r)?,)* }
        unsafe fn load_gl() -> Option<Gl> {
            Some(Gl { $($f: std::mem::transmute::<usize, unsafe extern "system" fn($($a),*) $(-> $r)?>(crate::paint::gl_proc($name)?),)* })
        }
    };
}
gl_fns! {
    CreateShader = c"glCreateShader": fn(u32) -> u32;
    ShaderSource = c"glShaderSource": fn(u32, i32, *const *const i8, *const i32);
    CompileShader = c"glCompileShader": fn(u32);
    GetShaderiv = c"glGetShaderiv": fn(u32, u32, *mut i32);
    GetShaderInfoLog = c"glGetShaderInfoLog": fn(u32, i32, *mut i32, *mut u8);
    DeleteShader = c"glDeleteShader": fn(u32);
    CreateProgram = c"glCreateProgram": fn() -> u32;
    AttachShader = c"glAttachShader": fn(u32, u32);
    LinkProgram = c"glLinkProgram": fn(u32);
    GetProgramiv = c"glGetProgramiv": fn(u32, u32, *mut i32);
    GetProgramInfoLog = c"glGetProgramInfoLog": fn(u32, i32, *mut i32, *mut u8);
    DeleteProgram = c"glDeleteProgram": fn(u32);
    GetUniformLocation = c"glGetUniformLocation": fn(u32, *const i8) -> i32;
    UseProgram = c"glUseProgram": fn(u32);
    UniformMatrix4fv = c"glUniformMatrix4fv": fn(i32, i32, u8, *const f32);
    Uniform1i = c"glUniform1i": fn(i32, i32);
    Uniform1f = c"glUniform1f": fn(i32, f32);
    Uniform2f = c"glUniform2f": fn(i32, f32, f32);
    Uniform3f = c"glUniform3f": fn(i32, f32, f32, f32);
    Uniform4fv = c"glUniform4fv": fn(i32, i32, *const f32);
    GenVertexArrays = c"glGenVertexArrays": fn(i32, *mut u32);
    BindVertexArray = c"glBindVertexArray": fn(u32);
    GetIntegerv = c"glGetIntegerv": fn(u32, *mut i32);
    GenBuffers = c"glGenBuffers": fn(i32, *mut u32);
    BindBuffer = c"glBindBuffer": fn(u32, u32);
    BufferData = c"glBufferData": fn(u32, isize, *const c_void, u32);
    VertexAttribPointer = c"glVertexAttribPointer": fn(u32, i32, u32, u8, i32, *const c_void);
    EnableVertexAttribArray = c"glEnableVertexAttribArray": fn(u32);
    DisableVertexAttribArray = c"glDisableVertexAttribArray": fn(u32);
    DrawArrays = c"glDrawArrays": fn(u32, i32, i32);
    Enable = c"glEnable": fn(u32);
    Disable = c"glDisable": fn(u32);
    BlendFunc = c"glBlendFunc": fn(u32, u32);
    BlendFuncSeparate = c"glBlendFuncSeparate": fn(u32, u32, u32, u32);
    IsEnabled = c"glIsEnabled": fn(u32) -> u8;
    DepthMask = c"glDepthMask": fn(u8);
    ColorMask = c"glColorMask": fn(u8, u8, u8, u8);
    ActiveTexture = c"glActiveTexture": fn(u32);
    BindTexture = c"glBindTexture": fn(u32, u32);
    GenTextures = c"glGenTextures": fn(i32, *mut u32);
    TexImage2D = c"glTexImage2D": fn(u32, i32, i32, i32, i32, i32, u32, u32, *const c_void);
    TexParameteri = c"glTexParameteri": fn(u32, u32, i32);
    GenFramebuffers = c"glGenFramebuffers": fn(i32, *mut u32);
    BindFramebuffer = c"glBindFramebuffer": fn(u32, u32);
    FramebufferTexture2D = c"glFramebufferTexture2D": fn(u32, u32, u32, u32, i32);
    CheckFramebufferStatus = c"glCheckFramebufferStatus": fn(u32) -> u32;
    BlitFramebuffer = c"glBlitFramebuffer": fn(i32, i32, i32, i32, i32, i32, i32, i32, u32, u32);
    ReadBuffer = c"glReadBuffer": fn(u32);
    Viewport = c"glViewport": fn(i32, i32, i32, i32);
}

struct Program {
    id: u32,
    u_view_proj: i32,
    u_gdepth: i32,
    u_scene_copy: i32,
    u_gcolor: i32,
    u_has_gcolor: i32,
    u_gnormal: i32,
    u_has_gnormal: i32,
    u_mat_cache: i32,
    u_noise_tex: i32,
    u_size: i32,
    u_fog: i32,
    u_sun: i32,
    u_amb_low: i32,
    u_amb_high: i32,
    u_rings: i32,
    u_normals: i32,
    u_slabs: i32,
    u_disc_eye: i32,
    u_disc_box: i32,
    u_disc_up: i32,
    u_disc_e1: i32,
    u_disc_spin: i32,
    u_sun_dir: i32,
    u_sun_rgb: i32,
    u_moon_dir: i32,
    u_moon_rgb: i32,
}

struct Renderer {
    gl: Gl,
    vao: u32,
    vbo: u32,
    ribbons: Program,
    clouds: Program,
    lerx: Program,
    cones: Program,
    dust: Program,
    discs: Program,
    plumes: Program,
    haze: Program,
    scene_copy: Mutex<SceneCopy>,
    /// Each vehicle's last ground material seen under its dust, a texel each (16x1 RGBA8), and
    /// the framebuffer that writes it.
    dust_cache: Program,
    mat_fbo: u32,
    mat_tex: u32,
    /// Two independent 64x64 tileable value noises (RG8, linear, repeating) for the dust shader.
    noise_tex: u32,
}

/// Made on the first draw (the render thread, the only GL thread); None if it failed (logged).
fn renderer_gl() -> Option<&'static Renderer> {
    struct Shared(Option<Renderer>);
    unsafe impl Sync for Shared {}
    unsafe impl Send for Shared {}
    static R: OnceLock<Shared> = OnceLock::new();
    R.get_or_init(|| {
        let r = unsafe { make_renderer() };
        if let Err(e) = &r {
            log_line(&format!("effects: {e}"));
            INSTALLED.store(false, Ordering::Relaxed);
        }
        Shared(r.ok())
    })
    .0
    .as_ref()
}

unsafe fn make_renderer() -> Result<Renderer, String> {
    let gl = load_gl().ok_or("GL entry points missing")?;
    let ribbons = link(&gl, VERTEX, FRAGMENT).map_err(|e| format!("trail {e}"))?;
    let clouds = link(&gl, CLOUD_VERTEX, CLOUD_FRAGMENT).map_err(|e| format!("wing mist {e}"))?;
    let lerx = link(&gl, VORTEX_VERTEX, VORTEX_FRAGMENT).map_err(|e| format!("strake vortex {e}"))?;
    let cones = link(&gl, CONE_VERTEX, CONE_FRAGMENT).map_err(|e| format!("vapour cone {e}"))?;
    let dust = link(&gl, DUST_VERTEX, DUST_FRAGMENT).map_err(|e| format!("rotor wash dust {e}"))?;
    let discs = link(&gl, DISC_VERTEX, DISC_FRAGMENT).map_err(|e| format!("propeller disc {e}"))?;
    let plumes = link(&gl, crate::fx::jet_plume::VERTEX, crate::fx::jet_plume::FRAGMENT).map_err(|e| format!("jet plume {e}"))?;
    let haze = link(&gl, crate::fx::jet_plume::VERTEX, crate::fx::jet_plume::HAZE_FRAGMENT).map_err(|e| format!("heat haze {e}"))?;
    let dust_cache = link(&gl, DUST_CACHE_VERTEX, DUST_CACHE_FRAGMENT).map_err(|e| format!("dust material cache {e}"))?;
    let (mut vao, mut vbo) = (0, 0);
    (gl.GenVertexArrays)(1, &mut vao);
    (gl.GenBuffers)(1, &mut vbo);
    let (mut prev_fbo, mut prev_tex) = (0i32, 0i32);
    (gl.GetIntegerv)(GL_DRAW_FRAMEBUFFER_BINDING, &mut prev_fbo);
    (gl.GetIntegerv)(GL_TEXTURE_BINDING_2D, &mut prev_tex);
    let (mut mat_tex, mut mat_fbo) = (0, 0);
    (gl.GenTextures)(1, &mut mat_tex);
    (gl.BindTexture)(GL_TEXTURE_2D, mat_tex);
    let zero = [0u8; 64];
    (gl.TexImage2D)(GL_TEXTURE_2D, 0, GL_RGBA8, 16, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, zero.as_ptr().cast());
    for (name, v) in [(GL_TEXTURE_MIN_FILTER, GL_NEAREST), (GL_TEXTURE_MAG_FILTER, GL_NEAREST), (GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE), (GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE)] {
        (gl.TexParameteri)(GL_TEXTURE_2D, name, v as i32);
    }
    // Random lattice values, one per texel: bilinear filtering over a repeating texture makes
    // seamless value noise with a cell per world metre (tiling every 64 m, which divides the
    // 1024 m the mesh wraps noise coordinates into).
    let mut s = 0x2545_F491u32;
    let noise: Vec<u8> = (0..64 * 64 * 2)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s >> 24) as u8
        })
        .collect();
    let mut noise_tex = 0;
    (gl.GenTextures)(1, &mut noise_tex);
    (gl.BindTexture)(GL_TEXTURE_2D, noise_tex);
    (gl.TexImage2D)(GL_TEXTURE_2D, 0, GL_RG8, 64, 64, 0, GL_RG, GL_UNSIGNED_BYTE, noise.as_ptr().cast());
    for (name, v) in [(GL_TEXTURE_MIN_FILTER, GL_LINEAR), (GL_TEXTURE_MAG_FILTER, GL_LINEAR), (GL_TEXTURE_WRAP_S, GL_REPEAT), (GL_TEXTURE_WRAP_T, GL_REPEAT)] {
        (gl.TexParameteri)(GL_TEXTURE_2D, name, v as i32);
    }
    (gl.BindTexture)(GL_TEXTURE_2D, prev_tex as u32);
    // The draw binding only: the game's read framebuffer stays as it is.
    (gl.GenFramebuffers)(1, &mut mat_fbo);
    (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, mat_fbo);
    (gl.FramebufferTexture2D)(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, mat_tex, 0);
    (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, prev_fbo as u32);
    log_line("effects: shaders ready");
    Ok(Renderer { gl, vao, vbo, ribbons, clouds, lerx, cones, dust, discs, plumes, haze, scene_copy: Mutex::default(), dust_cache, mat_fbo, mat_tex, noise_tex })
}

unsafe fn link(gl: &Gl, vertex: &str, fragment: &str) -> Result<Program, String> {
    let compile = |kind: u32, src: &str| -> Result<u32, String> {
        let src = CString::new(src).map_err(|e| e.to_string())?;
        let s = (gl.CreateShader)(kind);
        (gl.ShaderSource)(s, 1, &src.as_ptr(), std::ptr::null());
        (gl.CompileShader)(s);
        let mut ok = 0;
        (gl.GetShaderiv)(s, GL_COMPILE_STATUS, &mut ok);
        if ok == 0 {
            let mut buf = [0u8; 1024];
            let mut n = 0;
            (gl.GetShaderInfoLog)(s, buf.len() as i32, &mut n, buf.as_mut_ptr());
            (gl.DeleteShader)(s);
            return Err(format!("shader compile: {}", String::from_utf8_lossy(&buf[..n.clamp(0, 1024) as usize])));
        }
        Ok(s)
    };
    let vs = compile(GL_VERTEX_SHADER, vertex)?;
    let fs = match compile(GL_FRAGMENT_SHADER, fragment) {
        Ok(s) => s,
        Err(e) => {
            (gl.DeleteShader)(vs);
            return Err(e);
        }
    };
    let program = (gl.CreateProgram)();
    (gl.AttachShader)(program, vs);
    (gl.AttachShader)(program, fs);
    (gl.LinkProgram)(program);
    (gl.DeleteShader)(vs);
    (gl.DeleteShader)(fs);
    let mut ok = 0;
    (gl.GetProgramiv)(program, GL_LINK_STATUS, &mut ok);
    if ok == 0 {
        let mut buf = [0u8; 1024];
        let mut n = 0;
        (gl.GetProgramInfoLog)(program, buf.len() as i32, &mut n, buf.as_mut_ptr());
        (gl.DeleteProgram)(program);
        return Err(format!("shader link: {}", String::from_utf8_lossy(&buf[..n.clamp(0, 1024) as usize])));
    }
    let u = |n: &CStr| (gl.GetUniformLocation)(program, n.as_ptr());
    Ok(Program {
        id: program,
        u_view_proj: u(c"view_proj"),
        u_gdepth: u(c"gdepth"),
        u_scene_copy: u(c"scene_copy"),
        u_gcolor: u(c"gcolor"),
        u_has_gcolor: u(c"has_gcolor"),
        u_gnormal: u(c"gnormal"),
        u_has_gnormal: u(c"has_gnormal"),
        u_mat_cache: u(c"mat_cache"),
        u_noise_tex: u(c"noise_tex"),
        u_size: u(c"target_size"),
        u_fog: u(c"fog_density"),
        u_sun: u(c"sun_col"),
        u_amb_low: u(c"amb_low"),
        u_amb_high: u(c"amb_high"),
        u_rings: u(c"rings"),
        u_normals: u(c"normals"),
        u_slabs: u(c"slabs"),
        u_disc_eye: u(c"disc_eye"),
        u_disc_box: u(c"disc_box"),
        u_disc_up: u(c"disc_up"),
        u_disc_e1: u(c"disc_e1"),
        u_disc_spin: u(c"disc_spin"),
        u_sun_dir: u(c"sun_dir"),
        u_sun_rgb: u(c"sun_rgb"),
        u_moon_dir: u(c"moon_dir"),
        u_moon_rgb: u(c"moon_rgb"),
    })
}

const GL_VERTEX_SHADER: u32 = 0x8B31;
const GL_FRAGMENT_SHADER: u32 = 0x8B30;
const GL_COMPILE_STATUS: u32 = 0x8B81;
const GL_LINK_STATUS: u32 = 0x8B82;
const GL_ARRAY_BUFFER: u32 = 0x8892;
const GL_STREAM_DRAW: u32 = 0x88E0;
const GL_FLOAT: u32 = 0x1406;
const GL_TRIANGLES: u32 = 0x0004;
const GL_BLEND: u32 = 0x0BE2;
const GL_DEPTH_TEST: u32 = 0x0B71;
const GL_CULL_FACE: u32 = 0x0B44;
const GL_ONE: u32 = 1;
const GL_ONE_MINUS_SRC_ALPHA: u32 = 0x0303;
const GL_TEXTURE0: u32 = 0x84C0;
const GL_TEXTURE1: u32 = 0x84C1;
const GL_TEXTURE_2D: u32 = 0x0DE1;
const GL_VERTEX_ARRAY_BINDING: u32 = 0x85B5;
const GL_POINTS: u32 = 0x0000;
const GL_TEXTURE2: u32 = 0x84C2;
const GL_TEXTURE3: u32 = 0x84C3;
const GL_TEXTURE4: u32 = 0x84C4;
const GL_TEXTURE_BINDING_2D: u32 = 0x8069;
const GL_RGBA8: i32 = 0x8058;
const GL_RGBA: u32 = 0x1908;
const GL_RG8: i32 = 0x822B;
const GL_RG: u32 = 0x8227;
const GL_LINEAR: u32 = 0x2601;
const GL_REPEAT: u32 = 0x2901;
const GL_UNSIGNED_BYTE: u32 = 0x1401;
const GL_TEXTURE_MIN_FILTER: u32 = 0x2801;
const GL_TEXTURE_MAG_FILTER: u32 = 0x2800;
const GL_TEXTURE_WRAP_S: u32 = 0x2802;
const GL_TEXTURE_WRAP_T: u32 = 0x2803;
const GL_NEAREST: u32 = 0x2600;
const GL_CLAMP_TO_EDGE: u32 = 0x812F;
const GL_DRAW_FRAMEBUFFER: u32 = 0x8CA9;
const GL_DRAW_FRAMEBUFFER_BINDING: u32 = 0x8CA6;
const GL_COLOR_ATTACHMENT0: u32 = 0x8CE0;
const GL_VIEWPORT: u32 = 0x0BA2;

const GL_READ_FRAMEBUFFER: u32 = 0x8CA8;
const GL_READ_FRAMEBUFFER_BINDING: u32 = 0x8CAA;
const GL_READ_BUFFER: u32 = 0x0C02;
const GL_FRAMEBUFFER_COMPLETE: u32 = 0x8CD5;
const GL_COLOR_BUFFER_BIT: u32 = 0x4000;
const GL_RGBA16F: i32 = 0x881A;
const GL_SCISSOR_TEST: u32 = 0x0C11;
const GL_ACTIVE_TEXTURE: u32 = 0x84E0;
const GL_ARRAY_BUFFER_BINDING: u32 = 0x8894;
const GL_CURRENT_PROGRAM: u32 = 0x8B8D;
const GL_DEPTH_WRITEMASK: u32 = 0x0B72;
const GL_COLOR_WRITEMASK: u32 = 0x0C23;
const GL_BLEND_SRC_RGB: u32 = 0x80C9;
const GL_BLEND_DST_RGB: u32 = 0x80C8;
const GL_BLEND_SRC_ALPHA: u32 = 0x80CB;
const GL_BLEND_DST_ALPHA: u32 = 0x80CA;

impl Gl {
    unsafe fn integer(&self, name: u32) -> u32 {
        let mut v = 0;
        (self.GetIntegerv)(name, &mut v);
        v as u32
    }

    /// Save once per batch, not once per volume or rotor disc.
    unsafe fn save_state(&self) -> impl Drop + '_ {
        let active = self.integer(GL_ACTIVE_TEXTURE);
        let bindings = [GL_TEXTURE0, GL_TEXTURE1, GL_TEXTURE2, GL_TEXTURE3, GL_TEXTURE4].map(|unit| {
            (self.ActiveTexture)(unit);
            (unit, self.integer(GL_TEXTURE_BINDING_2D))
        });
        let program = self.integer(GL_CURRENT_PROGRAM);
        let vao = self.integer(GL_VERTEX_ARRAY_BINDING);
        let buffer = self.integer(GL_ARRAY_BUFFER_BINDING);
        let caps = [GL_BLEND, GL_CULL_FACE, GL_DEPTH_TEST].map(|cap| (cap, (self.IsEnabled)(cap) != 0));
        let [src, dst, src_a, dst_a] = [GL_BLEND_SRC_RGB, GL_BLEND_DST_RGB, GL_BLEND_SRC_ALPHA, GL_BLEND_DST_ALPHA].map(|n| self.integer(n));
        let depth = self.integer(GL_DEPTH_WRITEMASK);
        let mut mask = [0; 4];
        (self.GetIntegerv)(GL_COLOR_WRITEMASK, mask.as_mut_ptr());

        struct Restore<F: Fn()>(F);
        impl<F: Fn()> Drop for Restore<F> {
            fn drop(&mut self) {
                (self.0)();
            }
        }
        Restore(move || {
            (self.UseProgram)(program);
            (self.BindVertexArray)(vao);
            (self.BindBuffer)(GL_ARRAY_BUFFER, buffer);
            for (unit, tex) in bindings {
                (self.ActiveTexture)(unit);
                (self.BindTexture)(GL_TEXTURE_2D, tex);
            }
            (self.ActiveTexture)(active);
            (self.BlendFuncSeparate)(src, dst, src_a, dst_a);
            (self.DepthMask)(depth as u8);
            (self.ColorMask)(mask[0] as u8, mask[1] as u8, mask[2] as u8, mask[3] as u8);
            for (cap, on) in caps {
                (if on { self.Enable } else { self.Disable })(cap);
            }
        })
    }
}

#[derive(Default)]
struct SceneCopy {
    scene_copy_tex: u32,
    copy_fbo: u32,
    size: (i32, i32),
}

impl Renderer {
    /// Copy the lit draw attachment, which need not be the current read FBO.
    /// Leave the copy on unit 1 for the haze shader (which never reads
    /// albedo). The batch guard restores texture bindings after the draw.
    unsafe fn copy_scene(&self, size: (f32, f32)) -> bool {
        let (w, h) = (size.0 as i32, size.1 as i32);
        let gl = &self.gl;
        let draw = gl.integer(GL_DRAW_FRAMEBUFFER_BINDING);
        if w <= 0 || h <= 0 || draw == 0 {
            return false;
        }
        let mut copy = self.scene_copy.lock().unwrap_or_else(|e| e.into_inner());
        if copy.copy_fbo == 0 {
            (gl.GenFramebuffers)(1, &mut copy.copy_fbo);
            (gl.GenTextures)(1, &mut copy.scene_copy_tex);
        }
        (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, copy.copy_fbo);
        (gl.ActiveTexture)(GL_TEXTURE1);
        (gl.BindTexture)(GL_TEXTURE_2D, copy.scene_copy_tex);
        if copy.size != (w, h) {
            (gl.TexImage2D)(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_FLOAT, std::ptr::null());
            for (name, value) in [(GL_TEXTURE_MIN_FILTER, GL_LINEAR), (GL_TEXTURE_MAG_FILTER, GL_LINEAR), (GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE), (GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE)] {
                (gl.TexParameteri)(GL_TEXTURE_2D, name, value as i32);
            }
            (gl.FramebufferTexture2D)(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, copy.scene_copy_tex, 0);
            if (gl.CheckFramebufferStatus)(GL_DRAW_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE {
                (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, draw);
                return false;
            }
            copy.size = (w, h);
        }
        let read = gl.integer(GL_READ_FRAMEBUFFER_BINDING);
        (gl.BindFramebuffer)(GL_READ_FRAMEBUFFER, draw);
        let read_buffer = gl.integer(GL_READ_BUFFER);
        (gl.ReadBuffer)(GL_COLOR_ATTACHMENT0);
        let scissor = (gl.IsEnabled)(GL_SCISSOR_TEST) != 0;
        if scissor {
            (gl.Disable)(GL_SCISSOR_TEST);
        }
        (gl.BlitFramebuffer)(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        if scissor {
            (gl.Enable)(GL_SCISSOR_TEST);
        }
        (gl.ReadBuffer)(read_buffer);
        (gl.BindFramebuffer)(GL_READ_FRAMEBUFFER, read);
        (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, draw);
        true
    }

    /// Writes each probe's ground material into its texel of `mat_tex` (`DUST_CACHE_VERTEX`); a
    /// probe whose ground is off screen leaves its texel as it was.
    #[allow(clippy::too_many_arguments)]
    unsafe fn fill_mat_cache(&self, probes: &[f32], view_proj: &[f32; 16], size: (f32, f32), depth: u32, gcolor: u32, gnormal: u32, fog: f32, light: &Light) {
        let gl = &self.gl;
        let mut prev_fbo = 0i32;
        let mut viewport = [0i32; 4];
        (gl.GetIntegerv)(GL_DRAW_FRAMEBUFFER_BINDING, &mut prev_fbo);
        (gl.GetIntegerv)(GL_VIEWPORT, viewport.as_mut_ptr());
        (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, self.mat_fbo);
        (gl.Viewport)(0, 0, 16, 1);
        self.draw(&self.dust_cache, probes, &DUST_CACHE_ATTRS, view_proj, size, depth, gcolor, gnormal, fog, light, None, GL_POINTS);
        (gl.BindFramebuffer)(GL_DRAW_FRAMEBUFFER, prev_fbo as u32);
        (gl.Viewport)(viewport[0], viewport[1], viewport[2], viewport[3]);
    }

    /// Premultiplied-alpha triangles over the lit scene; hidden behind geometry by the shader (the
    /// G-buffer depth), so no depth test. Refraction replaces the scene colour directly.
    #[allow(clippy::too_many_arguments)]
    /// `gcolor`, `gnormal`: the G-buffer's albedo and normals (0: unknown), for shaders that read
    /// them; `disc`: the disc
    /// shader's own uniforms; `mode`:
    /// `GL_POINTS` writes the dust's material cache, unblended.
    unsafe fn draw(&self, p: &Program, data: &[f32], attrs: &[usize], view_proj: &[f32; 16], size: (f32, f32), depth: u32, gcolor: u32, gnormal: u32, fog: f32, light: &Light, disc: Option<&DiscDraw>, mode: u32) {
        let stride: usize = attrs.iter().sum();
        if data.len() < stride {
            return;
        }
        let gl = &self.gl;
        (gl.UseProgram)(p.id);
        (gl.UniformMatrix4fv)(p.u_view_proj, 1, 0, view_proj.as_ptr());
        (gl.Uniform1i)(p.u_gdepth, 0);
        (gl.Uniform1i)(p.u_scene_copy, 1);
        (gl.Uniform1i)(p.u_gcolor, 1);
        (gl.Uniform1i)(p.u_has_gcolor, (gcolor != 0) as i32);
        (gl.Uniform1i)(p.u_gnormal, 3);
        (gl.Uniform1i)(p.u_has_gnormal, (gnormal != 0) as i32);
        (gl.Uniform2f)(p.u_size, size.0.max(1.0), size.1.max(1.0));
        (gl.Uniform1f)(p.u_fog, fog);
        let v3 = |at: i32, v: [f32; 3]| (gl.Uniform3f)(at, v[0], v[1], v[2]);
        v3(p.u_sun, light.sun);
        v3(p.u_amb_low, light.amb_low);
        v3(p.u_amb_high, light.amb_high);
        v3(p.u_sun_dir, light.sun_dir);
        v3(p.u_sun_rgb, light.sun_rgb);
        v3(p.u_moon_dir, light.moon_dir);
        v3(p.u_moon_rgb, light.moon_rgb);
        if let Some(d) = disc {
            (gl.Uniform4fv)(p.u_rings, d.rings.len() as i32, d.rings.as_flattened().as_ptr());
            (gl.Uniform4fv)(p.u_normals, d.normals.len() as i32, d.normals.as_flattened().as_ptr());
            v3(p.u_disc_up, d.up);
            v3(p.u_disc_e1, d.e1);
            (gl.Uniform4fv)(p.u_disc_spin, 1, d.spin.as_ptr());
            (gl.Uniform4fv)(p.u_slabs, d.slabs.len() as i32, d.slabs.as_flattened().as_ptr());
            (gl.Uniform4fv)(p.u_disc_eye, 1, d.eye.as_ptr());
            (gl.Uniform4fv)(p.u_disc_box, 1, d.slab.as_ptr());
        }
        (gl.BindVertexArray)(self.vao);
        let reads_gcolor = p.u_gcolor >= 0;
        if reads_gcolor {
            (gl.ActiveTexture)(GL_TEXTURE1);
            (gl.BindTexture)(GL_TEXTURE_2D, gcolor);
        }
        let reads_cache = p.u_mat_cache >= 0;
        if reads_cache {
            (gl.Uniform1i)(p.u_mat_cache, 2);
            (gl.ActiveTexture)(GL_TEXTURE2);
            (gl.BindTexture)(GL_TEXTURE_2D, self.mat_tex);
        }
        let reads_gnormal = p.u_gnormal >= 0;
        if reads_gnormal {
            (gl.ActiveTexture)(GL_TEXTURE3);
            (gl.BindTexture)(GL_TEXTURE_2D, gnormal);
        }
        let reads_noise = p.u_noise_tex >= 0;
        if reads_noise {
            (gl.Uniform1i)(p.u_noise_tex, 4);
            (gl.ActiveTexture)(GL_TEXTURE4);
            (gl.BindTexture)(GL_TEXTURE_2D, self.noise_tex);
        }
        (gl.ActiveTexture)(GL_TEXTURE0);
        (gl.BindTexture)(GL_TEXTURE_2D, depth);
        (gl.BindBuffer)(GL_ARRAY_BUFFER, self.vbo);
        (gl.BufferData)(GL_ARRAY_BUFFER, std::mem::size_of_val(data) as isize, data.as_ptr().cast(), GL_STREAM_DRAW);
        let mut at = 0;
        for (i, &n) in attrs.iter().enumerate() {
            (gl.VertexAttribPointer)(i as u32, n as i32, GL_FLOAT, 0, (stride * 4) as i32, (at * 4) as *const c_void);
            (gl.EnableVertexAttribArray)(i as u32);
            at += n;
        }
        (gl.Disable)(GL_DEPTH_TEST);
        (gl.DepthMask)(0);
        (gl.Disable)(GL_CULL_FACE);
        (gl.ColorMask)(1, 1, 1, 1);
        if mode == GL_POINTS || p.u_scene_copy >= 0 {
            (gl.Disable)(GL_BLEND);
        } else {
            (gl.Enable)(GL_BLEND);
            (gl.BlendFunc)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        }
        (gl.DrawArrays)(mode, 0, (data.len() / stride) as i32);
        for i in 0..attrs.len() {
            (gl.DisableVertexAttribArray)(i as u32);
        }
    }
}

