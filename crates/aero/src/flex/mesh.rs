//! Render-thread wing-flex mesh deformation: triple-buffered shadow VBO ring, spanwise greedy-quad
//! subdivision, precomputed vertex bindings, `chunk_draw` transform callback, and `depth_draw` shadow pass.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::sync::atomic::Ordering;

use super::{dot3, frame_alpha, mul_mat4, tls_flex_snap, FlexWing, FLEX_ACTIVE, FLEX_IBO_BITS, FLEX_VISUAL, FLEX_WORLD_GEN};
use crate::logging::log_line;
use crate::memory::{read_u32_at, PTR_MIN};
use crate::paint::{gl, Gl, MESH_IBO, MESH_ICOUNT, MESH_STRIDE, MESH_VBO, MESH_VCOUNT};

/// `depth_chunk_draw_item(bindset, mesh, first, count, mat_world)`: shadow-map depth pass for
/// 232-byte items.
type DepthDraw = unsafe extern "system" fn(usize, usize, u32, u32, *const f32);
static ORIGINAL_DEPTH: stormworks_core::hook::Original<DepthDraw> = stormworks_core::hook::Original::new();

pub(super) unsafe fn install(base: usize) {
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("depth shadow flex", base, stormworks_core::addrs::get().depth_chunk_draw_item, depth_draw_detour as *mut std::ffi::c_void, &ORIGINAL_DEPTH) {
        Ok(at) => log_line(&format!("depth shadow flex hook installed ({at:#x})")),
        Err(e) => log_line(&format!("{e}; shadow pass unbent")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        if let Some(rva) = stormworks_core::addrs::get().depth_chunk_draw_item {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, depth_draw_detour, ORIGINAL_DEPTH) {
                log_line(&format!("depth shadow flex hook installed ({at:#x})"));
                return;
            }
        }
        log_line("depth shadow flex hook failed; shadow pass unbent");
    }
}

const GL_COPY_READ_BUFFER: u32 = 0x8F36;
const GL_COPY_WRITE_BUFFER: u32 = 0x8F37;
const GL_STREAM_DRAW: u32 = 0x88E0;
const GL_STATIC_DRAW: u32 = 0x88E4;
const SHADOW_RING: usize = 3;

#[cfg(feature = "logging")]
use std::sync::atomic::AtomicU64;

#[cfg(feature = "logging")]
static FLEX_DEFORM_US: AtomicU64 = AtomicU64::new(0);
#[cfg(feature = "logging")]
static FLEX_DEFORM_MAX_US: AtomicU64 = AtomicU64::new(0);
#[cfg(feature = "logging")]
static FLEX_UPLOADS: AtomicU64 = AtomicU64::new(0);
#[cfg(feature = "logging")]
static FLEX_SKIPPED: AtomicU64 = AtomicU64::new(0);
#[cfg(feature = "logging")]
static FLEX_LAST_DIAG: AtomicU64 = AtomicU64::new(0);

#[cfg(feature = "logging")]
pub(super) fn flex_diag() {
    let now = crate::game::editor::now_ms();
    let last = FLEX_LAST_DIAG.load(Ordering::Relaxed);
    if now.saturating_sub(last) < 5000 || FLEX_LAST_DIAG.compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed).is_err() {
        return;
    }
    let up = FLEX_UPLOADS.swap(0, Ordering::Relaxed);
    let sk = FLEX_SKIPPED.swap(0, Ordering::Relaxed);
    let us = FLEX_DEFORM_US.swap(0, Ordering::Relaxed);
    let mx = FLEX_DEFORM_MAX_US.swap(0, Ordering::Relaxed);
    if up > 0 || sk > 0 {
        log_line(&format!("flex: {up} VBO uploads ({us} us total, {mx} us worst), {sk} static hits skipped"));
    }
}

/// Precomputed static vertex-to-wing binding coefficients (computed once per mesh/wing-axes,
/// eliminating all dot products, cantilever polynomials, `atan`, and normal `sqrt` from `deform_verts`).
#[derive(Clone, Copy)]
struct VertBind {
    vert_idx: u32,
    wing_idx: u16,
    p: [f32; 3],
    phi_h: f32,
    slope_k: f32,
    eta_t: f32,
    du: f32,
    dn: f32,
    nu: f32,
    nn: f32,
    ns: f32,
}

struct ShadowDraw {
    vbo: u32,
    /// `(shadow_ibo, sub_icount, new_first, new_count)` when greedy-meshed wing quads were subdivided.
    ibo: Option<(u32, u32, u32, u32)>,
}

struct ShadowMesh {
    vbo: u32,
    vcount: u32,
    icount: u32,
    geom_key: u64,
    axes_sig: u64,
    last_pose: Vec<(f32, f32)>,
    shadow_vbos: [u32; SHADOW_RING],
    ring_idx: usize,
    shadow_ibo: u32,
    sub_icount: u32,
    tri_start: Vec<u32>,
    min_v: usize,
    max_v: usize,
    orig_verts: Vec<u8>,
    orig_idx: Vec<u16>,
    base_verts: Vec<u8>,
    work_verts: Vec<u8>,
    bindings: Vec<VertBind>,
}

thread_local! {
    /// Keyed by `(mesh_ptr, orig_vbo)` so recycled GL IDs never alias across meshes.
    static SHADOW_CACHE: RefCell<HashMap<(usize, u32), ShadowMesh>> = RefCell::new(HashMap::new());
    static TLS_FLEX_HAS_CACHE: Cell<bool> = const { Cell::new(false) };
    static TLS_FLEX_WORLD_GEN: Cell<u64> = const { Cell::new(0) };
}

unsafe fn sync_flex_world() {
    let gen = FLEX_WORLD_GEN.load(Ordering::Relaxed);
    TLS_FLEX_WORLD_GEN.with(|g| {
        if g.get() != gen {
            g.set(gen);
            clear_flex_cache();
        }
    });
}

unsafe fn delete_shadow(gl: &Gl, sm: &ShadowMesh) {
    for &vbo in &sm.shadow_vbos {
        if vbo != 0 {
            (gl.delete_buffers)(1, &vbo);
        }
    }
    if sm.shadow_ibo != 0 {
        (gl.delete_buffers)(1, &sm.shadow_ibo);
    }
}

unsafe fn clear_flex_cache() {
    TLS_FLEX_HAS_CACHE.with(|c| c.set(false));
    SHADOW_CACHE.with(|sc| {
        let mut sc = sc.borrow_mut();
        if sc.is_empty() {
            return;
        }
        if let Some(gl) = gl() {
            for sm in sc.values() {
                delete_shadow(gl, sm);
            }
        }
        sc.clear();
    });
}

/// Registered as `paint::CHUNK_TRANSFORM`: substitutes the flexed shadow VBO/IBO and sub-grid
/// `ride` matrices right before Stormworks draws a chunk mesh.
#[allow(clippy::too_many_arguments)]
pub(super) unsafe fn before_chunk_draw(
    in_editor: bool,
    mesh: usize,
    first: u32,
    count: u32,
    m: *const f32,
    mp: *const f32,
    mn: *const f32,
    mesh_copy: &mut [u32; 28],
    m_buf: &mut [f32; 16],
    mp_buf: &mut [f32; 16],
    mn_buf: &mut [f32; 16],
) -> (usize, u32, u32, *const f32, *const f32, *const f32, bool) {
    let (mut mesh_arg, mut first_arg, mut count_arg, mut m_arg, mut mp_arg, mut mn_arg) = (mesh, first, count, m, mp, mn);
    let flex_slot = usize::from(in_editor);
    let flex_vis = flex_slot == 1 || FLEX_VISUAL.load(Ordering::Relaxed);
    let flex_enabled = !stormworks_core::unload::STOP.load(Ordering::Relaxed) && flex_vis && FLEX_ACTIVE[flex_slot].load(Ordering::Relaxed);
    if !flex_enabled {
        if TLS_FLEX_HAS_CACHE.with(|c| c.get()) {
            let _ = std::panic::catch_unwind(|| clear_flex_cache());
        }
        return (mesh_arg, first_arg, count_arg, m_arg, mp_arg, mn_arg, false);
    }
    if mesh >= PTR_MIN {
        let ibo = read_u32_at(mesh + MESH_IBO);
        if ibo != 0 && FLEX_IBO_BITS[flex_slot][(ibo as usize >> 6) & 63].load(Ordering::Relaxed) & (1u64 << (ibo & 63)) != 0 {
            if let Ok(Some((shadow, ride))) = std::panic::catch_unwind(|| {
                sync_flex_world();
                prepare_flex(flex_slot, mesh, ibo, first, count)
            }) {
                if let Some(sh) = shadow {
                    std::ptr::copy_nonoverlapping(mesh as *const u32, mesh_copy.as_mut_ptr(), 28);
                    mesh_copy[24] = sh.vbo;
                    if let Some((sibo, sicount, nf, nc)) = sh.ibo {
                        mesh_copy[23] = sicount;
                        mesh_copy[25] = sibo;
                        first_arg = nf;
                        count_arg = nc;
                    }
                    mesh_arg = mesh_copy.as_ptr() as usize;
                }
                if let Some(t) = ride {
                    if !m.is_null() {
                        *m_buf = mul_mat4(&m.cast::<[f32; 16]>().read_unaligned(), &t);
                        m_arg = m_buf.as_ptr();
                    }
                    if !mp.is_null() {
                        *mp_buf = mul_mat4(&mp.cast::<[f32; 16]>().read_unaligned(), &t);
                        mp_arg = mp_buf.as_ptr();
                    }
                    if !mn.is_null() {
                        *mn_buf = mul_mat4(&mn.cast::<[f32; 16]>().read_unaligned(), &t);
                        mn_arg = mn_buf.as_ptr();
                    }
                }
            }
        }
    }
    (mesh_arg, first_arg, count_arg, m_arg, mp_arg, mn_arg, true)
}

/// Remap an original-IBO `(first, count)` index run into the subdivided `shadow_ibo` when
/// greedy-meshed wing quads were split in `SHADOW_CACHE`.
pub(super) unsafe fn remap_run(orig_mesh: usize, orig_vbo: u32, first: u32, count: u32) -> Option<(u32, u32)> {
    SHADOW_CACHE.with(|sc| {
        let sc = sc.borrow();
        let sm = sc.get(&(orig_mesh, orig_vbo))?;
        if sm.shadow_ibo == 0 || sm.tri_start.is_empty() {
            return Some((first, count));
        }
        let t0 = (first / 3) as usize;
        let t1 = ((first + count) / 3) as usize;
        if t0 < t1 && t1 < sm.tri_start.len() {
            let nf = sm.tri_start[t0];
            Some((nf, sm.tri_start[t1] - nf))
        } else {
            None
        }
    })
}

/// Shadow-map depth pass (`depth_chunk_draw_item`): applies the exact same shadow VBO/IBO and sub-grid
/// `ride` matrix as `before_chunk_draw` so flexed wings never self-shadow against an unbent shadow map.
unsafe extern "system" fn depth_draw_detour(a1: usize, mesh: usize, first: u32, count: u32, m: *const f32) {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_DEPTH) else { return };
    if stormworks_core::unload::STOP.load(Ordering::Relaxed) || mesh < PTR_MIN {
        return orig(a1, mesh, first, count, m);
    }
    let in_editor = crate::game::editor::editor_active();
    let flex_slot = usize::from(in_editor);
    if !FLEX_ACTIVE[flex_slot].load(Ordering::Relaxed) {
        return orig(a1, mesh, first, count, m);
    }
    if flex_slot == 0 && !FLEX_VISUAL.load(Ordering::Relaxed) {
        return orig(a1, mesh, first, count, m);
    }
    let ibo = read_u32_at(mesh + MESH_IBO);
    if ibo == 0 || FLEX_IBO_BITS[flex_slot][(ibo as usize >> 6) & 63].load(Ordering::Relaxed) & (1u64 << (ibo & 63)) == 0 {
        return orig(a1, mesh, first, count, m);
    }
    let mut mesh_copy = [0u32; 28];
    let m_buf;
    let (mut mesh_arg, mut first_arg, mut count_arg, mut m_arg) = (mesh, first, count, m);
    if let Ok(Some((shadow, ride))) = std::panic::catch_unwind(|| {
        sync_flex_world();
        prepare_flex(flex_slot, mesh, ibo, first, count)
    }) {
        if let Some(sh) = shadow {
            std::ptr::copy_nonoverlapping(mesh as *const u32, mesh_copy.as_mut_ptr(), 28);
            mesh_copy[24] = sh.vbo;
            if let Some((sibo, sicount, nf, nc)) = sh.ibo {
                mesh_copy[23] = sicount;
                mesh_copy[25] = sibo;
                first_arg = nf;
                count_arg = nc;
            }
            mesh_arg = mesh_copy.as_ptr() as usize;
        }
        if let Some(t) = ride {
            if !m.is_null() {
                m_buf = mul_mat4(&m.cast::<[f32; 16]>().read_unaligned(), &t);
                m_arg = m_buf.as_ptr();
            }
        }
    }
    orig(a1, mesh_arg, first_arg, count_arg, m_arg);
}

#[inline]
fn read_f3(buf: &[u8], off: usize) -> [f32; 3] {
    [
        f32::from_le_bytes(buf[off..off + 4].try_into().unwrap()),
        f32::from_le_bytes(buf[off + 4..off + 8].try_into().unwrap()),
        f32::from_le_bytes(buf[off + 8..off + 12].try_into().unwrap()),
    ]
}

#[inline]
fn write_f3(buf: &mut [u8], off: usize, v: [f32; 3]) {
    buf[off..off + 4].copy_from_slice(&v[0].to_le_bytes());
    buf[off + 4..off + 8].copy_from_slice(&v[1].to_le_bytes());
    buf[off + 8..off + 12].copy_from_slice(&v[2].to_le_bytes());
}

/// Pure position-only voxel membership test (no face-normal dependency, so unshared Stormworks
/// faces meeting at the same 3D vertex `p` ALWAYS classify identically and never split apart).
#[inline]
fn point_in_wing(p: [f32; 3], w: &FlexWing) -> bool {
    if w.whole_body {
        return true;
    }
    if p[0] < w.bb_min[0]
        || p[0] > w.bb_max[0]
        || p[1] < w.bb_min[1]
        || p[1] > w.bb_max[1]
        || p[2] < w.bb_min[2]
        || p[2] > w.bb_max[2]
    {
        return false;
    }
    let range = |c: f32| {
        let f = c / 0.25;
        ((f - 0.08).round() as i32, (f + 0.08).round() as i32)
    };
    let (x0, x1) = range(p[0]);
    let (y0, y1) = range(p[1]);
    let (z0, z1) = range(p[2]);
    for vx in x0..=x1 {
        for vy in y0..=y1 {
            for vz in z0..=z1 {
                if w.voxels.contains(&[vx, vy, vz]) {
                    return true;
                }
            }
        }
    }
    false
}

fn lerp_vert(a: &[u8; 28], b: &[u8; 28], t: f32) -> [u8; 28] {
    let mut out = [0u8; 28];
    let pa = read_f3(a, 0);
    let pb = read_f3(b, 0);
    write_f3(&mut out, 0, [pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t, pa[2] + (pb[2] - pa[2]) * t]);
    for k in 0..4 {
        let ca = a[12 + k] as f32;
        let cb = b[12 + k] as f32;
        out[12 + k] = (ca + (cb - ca) * t).round().clamp(0.0, 255.0) as u8;
    }
    let na = read_f3(a, 16);
    let nb = read_f3(b, 16);
    let nx = na[0] + (nb[0] - na[0]) * t;
    let ny = na[1] + (nb[1] - na[1]) * t;
    let nz = na[2] + (nb[2] - na[2]) * t;
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    let n = if len > 1e-6 { [nx / len, ny / len, nz / len] } else { na };
    write_f3(&mut out, 16, n);
    out
}

/// Split a convex polygon along plane `dot(p, axis) = cut` into `(below_or_on, above_or_on)`.
fn split_poly(poly: &[[u8; 28]], axis: [f32; 3], cut: f32) -> (Vec<[u8; 28]>, Vec<[u8; 28]>) {
    let mut left = Vec::with_capacity(poly.len() + 1);
    let mut right = Vec::with_capacity(poly.len() + 1);
    let n = poly.len();
    for i in 0..n {
        let a = &poly[i];
        let b = &poly[(i + 1) % n];
        let da = dot3(read_f3(a, 0), axis) - cut;
        let db = dot3(read_f3(b, 0), axis) - cut;
        if da <= 1e-5 {
            left.push(*a);
        }
        if da >= -1e-5 {
            right.push(*a);
        }
        if (da < -1e-5 && db > 1e-5) || (da > 1e-5 && db < -1e-5) {
            let t = da / (da - db);
            let m = lerp_vert(a, b, t);
            left.push(m);
            right.push(m);
        }
    }
    (left, right)
}

/// Subdivide greedy-meshed long wing triangles at 0.25 m spanwise voxel planes so long merged
/// quads bend along the exact same smooth parabolic curve as neighboring single-voxel wedges.
/// Returns `Some((sub_verts, sub_idx, tri_start))` if any triangles were split (within u16 limits).
fn subdivide_wing_mesh(orig_verts: &[u8], orig_idx: &[u16], wings: &[FlexWing]) -> Option<(Vec<u8>, Vec<u16>, Vec<u32>)> {
    let orig_vcount = orig_verts.len() / 28;
    let orig_tris = orig_idx.len() / 3;
    let mut sub_verts = orig_verts.to_vec();
    let mut sub_idx: Vec<u16> = Vec::with_capacity(orig_idx.len());
    let mut tri_start: Vec<u32> = Vec::with_capacity(orig_tris + 1);
    let mut any_split = false;

    for t in 0..orig_tris {
        tri_start.push(sub_idx.len() as u32);
        let i0 = orig_idx[t * 3] as usize;
        let i1 = orig_idx[t * 3 + 1] as usize;
        let i2 = orig_idx[t * 3 + 2] as usize;
        if i0 >= orig_vcount || i1 >= orig_vcount || i2 >= orig_vcount {
            continue;
        }
        let p0 = read_f3(orig_verts, i0 * 28);
        let p1 = read_f3(orig_verts, i1 * 28);
        let p2 = read_f3(orig_verts, i2 * 28);
        let pc = [(p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0, (p0[2] + p1[2] + p2[2]) / 3.0];

        let split_wing = wings.iter().find(|w| {
            if !(point_in_wing(pc, w) || point_in_wing(p0, w) || point_in_wing(p1, w) || point_in_wing(p2, w)) {
                return false;
            }
            let s0 = dot3(p0, w.e_s);
            let s1 = dot3(p1, w.e_s);
            let s2 = dot3(p2, w.e_s);
            let smin = s0.min(s1).min(s2);
            let smax = s0.max(s1).max(s2);
            smax - smin > 0.30
        });

        let Some(w) = split_wing else {
            sub_idx.push(i0 as u16);
            sub_idx.push(i1 as u16);
            sub_idx.push(i2 as u16);
            continue;
        };

        let s0 = dot3(p0, w.e_s);
        let s1 = dot3(p1, w.e_s);
        let s2 = dot3(p2, w.e_s);
        let smin = s0.min(s1).min(s2);
        let smax = s0.max(s1).max(s2);
        let k_lo = ((smin - w.s_root) / 0.25).floor() as i32 + 1;
        let k_hi = ((smax - w.s_root) / 0.25).ceil() as i32 - 1;
        if k_lo > k_hi {
            sub_idx.push(i0 as u16);
            sub_idx.push(i1 as u16);
            sub_idx.push(i2 as u16);
            continue;
        }

        let v_at = |vi: usize| -> [u8; 28] { orig_verts[vi * 28..vi * 28 + 28].try_into().unwrap() };
        let mut poly = vec![v_at(i0), v_at(i1), v_at(i2)];
        let mut emit_poly = |p: &[[u8; 28]]| -> bool {
            if p.len() < 3 {
                return true;
            }
            let base = sub_verts.len() / 28;
            if base + p.len() > u16::MAX as usize {
                return false;
            }
            for v in p {
                sub_verts.extend_from_slice(v);
            }
            for k in 1..p.len() - 1 {
                sub_idx.push(base as u16);
                sub_idx.push((base + k) as u16);
                sub_idx.push((base + k + 1) as u16);
            }
            true
        };

        any_split = true;
        for k in k_lo..=k_hi {
            if poly.len() < 3 {
                break;
            }
            let cut = w.s_root + k as f32 * 0.25;
            let (left, right) = split_poly(&poly, w.e_s, cut);
            if !emit_poly(&left) {
                return None;
            }
            poly = right;
        }
        if !emit_poly(&poly) {
            return None;
        }
    }
    tri_start.push(sub_idx.len() as u32);
    any_split.then_some((sub_verts, sub_idx, tri_start))
}

#[inline]
fn wing_axes_sig(wings: &[FlexWing]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    let mut mix = |v: f32| h = (h ^ ((v * 1000.0).round() as i32 as u32 as u64)).wrapping_mul(0x100000001b3);
    for w in wings {
        for c in [w.e_n[0], w.e_n[1], w.e_n[2], w.e_u[0], w.e_u[1], w.e_u[2], w.e_s[0], w.e_s[1], w.e_s[2], w.s_root, w.ea_u, w.n_mid] {
            mix(c);
        }
    }
    h
}

#[inline]
fn make_vert_bind(vi: u32, wi: u16, p: [f32; 3], nrm: [f32; 3], w: &FlexWing) -> VertBind {
    let span = w.span.max(0.25);
    let s_rel = (dot3(p, w.e_s) - w.s_root).max(0.0);
    let eta_raw = s_rel / span;
    let du = dot3(p, w.e_u) - (w.ea_u - s_rel * w.ea_sweep);
    let dn = dot3(p, w.e_n) - w.n_mid;
    let (phi_h, dphi_h, eta_t) = if eta_raw <= 1.0 {
        let e2 = eta_raw * eta_raw;
        (e2 * (6.0 - 4.0 * eta_raw + e2) / 3.0, (4.0 / 3.0) * eta_raw * (3.0 - 3.0 * eta_raw + e2), eta_raw)
    } else {
        (1.0 + (4.0 / 3.0) * (eta_raw - 1.0), 4.0 / 3.0, 1.0)
    };
    let nlen = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]).sqrt();
    let n = if nlen > 1e-6 { [nrm[0] / nlen, nrm[1] / nlen, nrm[2] / nlen] } else { [0.0, 1.0, 0.0] };
    VertBind {
        vert_idx: vi,
        wing_idx: wi,
        p,
        phi_h,
        slope_k: dphi_h / span,
        eta_t,
        du,
        dn,
        nu: dot3(n, w.e_u),
        nn: dot3(n, w.e_n),
        ns: dot3(n, w.e_s),
    }
}

fn build_bindings(base_verts: &[u8], vcount: usize, wings: &[FlexWing]) -> (Vec<VertBind>, usize, usize) {
    let mut bindings = Vec::new();
    let mut min_v = usize::MAX;
    let mut max_v = 0usize;
    for vi in 0..vcount {
        let off = vi * 28;
        let p = read_f3(base_verts, off);
        let mut best: Option<(usize, f32)> = None;
        for (wi, w) in wings.iter().enumerate() {
            if !point_in_wing(p, w) {
                continue;
            }
            let eta = ((dot3(p, w.e_s) - w.s_root) / w.span.max(0.25)).clamp(0.0, 1.0);
            if eta <= 1e-3 {
                continue;
            }
            if best.is_none_or(|(_, be)| eta > be) {
                best = Some((wi, eta));
            }
        }
        if let Some((wi, _)) = best {
            let nrm = read_f3(base_verts, off + 16);
            min_v = min_v.min(vi);
            max_v = max_v.max(vi);
            bindings.push(make_vert_bind(vi as u32, wi as u16, p, nrm, &wings[wi]));
        }
    }
    (bindings, min_v, max_v)
}

/// Update precomputed `VertBind` coefficients in-place when a hinged follower sub-grid rotates
/// relative to its parent wing (no GPU readback or subdivision needed).
fn refresh_bindings(base_verts: &[u8], bindings: &mut [VertBind], wings: &[FlexWing]) {
    for b in bindings.iter_mut() {
        let Some(w) = wings.get(b.wing_idx as usize) else { continue };
        let off = b.vert_idx as usize * 28;
        let nrm = read_f3(base_verts, off + 16);
        *b = make_vert_bind(b.vert_idx, b.wing_idx, b.p, nrm, w);
    }
}

fn deform_verts(work: &mut [u8], bindings: &[VertBind], wings: &[FlexWing], poses: &[(f32, f32)]) {
    for b in bindings {
        let wi = b.wing_idx as usize;
        let (Some(w), Some(&(tip_h, tip_alpha))) = (wings.get(wi), poses.get(wi)) else { continue };
        let off = b.vert_idx as usize * 28;
        let (st, ct) = if tip_alpha.abs() > 1e-5 {
            (b.eta_t * tip_alpha).sin_cos()
        } else {
            (0.0, 1.0)
        };
        let d_u = b.du * (ct - 1.0) - b.dn * st;
        let d_n = b.du * st + b.dn * (ct - 1.0) + b.phi_h * tip_h;

        write_f3(
            work,
            off,
            [
                b.p[0] + w.e_u[0] * d_u + w.e_n[0] * d_n,
                b.p[1] + w.e_u[1] * d_u + w.e_n[1] * d_n,
                b.p[2] + w.e_u[2] * d_u + w.e_n[2] * d_n,
            ],
        );

        let nu1 = b.nu * ct - b.nn * st;
        let nn1 = b.nu * st + b.nn * ct;
        // Exact algebraic identity for sin/cos(atan(s)): (s / sqrt(1 + s²), 1 / sqrt(1 + s²)).
        let s = b.slope_k * tip_h;
        let inv = (1.0 + s * s).sqrt().recip();
        let sb = s * inv;
        let cb = inv;
        let ns2 = b.ns * cb - nn1 * sb;
        let nn2 = b.ns * sb + nn1 * cb;
        write_f3(
            work,
            off + 16,
            [
                w.e_u[0] * nu1 + w.e_n[0] * nn2 + w.e_s[0] * ns2,
                w.e_u[1] * nu1 + w.e_n[1] * nn2 + w.e_s[1] * ns2,
                w.e_u[2] * nu1 + w.e_n[2] * nn2 + w.e_s[2] * ns2,
            ],
        );
    }
}

unsafe fn rebuild_shadow(gl: &Gl, sm: &mut ShadowMesh, wings: &[FlexWing], geom_key: u64) {
    delete_shadow(gl, sm);
    sm.shadow_vbos = [0; SHADOW_RING];
    sm.ring_idx = 0;
    sm.shadow_ibo = 0;
    sm.sub_icount = 0;
    sm.tri_start.clear();

    let alloc_vbo_ring = |base_verts: &[u8]| -> [u32; SHADOW_RING] {
        let mut bufs = [0u32; SHADOW_RING];
        (gl.gen_buffers)(SHADOW_RING as i32, bufs.as_mut_ptr());
        if bufs.iter().all(|&b| b != 0) {
            for &b in &bufs {
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, b);
                (gl.buffer_data)(GL_COPY_WRITE_BUFFER, base_verts.len() as isize, base_verts.as_ptr().cast(), GL_STREAM_DRAW);
            }
            (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
            bufs
        } else {
            for &b in &bufs {
                if b != 0 {
                    (gl.delete_buffers)(1, &b);
                }
            }
            [0; SHADOW_RING]
        }
    };

    if let Some((sub_v, sub_i, tri_start)) = subdivide_wing_mesh(&sm.orig_verts, &sm.orig_idx, wings) {
        let (bindings, min_v, max_v) = build_bindings(&sub_v, sub_v.len() / 28, wings);
        sm.base_verts = sub_v;
        sm.bindings = bindings;
        sm.min_v = min_v;
        sm.max_v = max_v;
        sm.tri_start = tri_start;
        sm.sub_icount = sub_i.len() as u32;
        if !sm.bindings.is_empty() {
            let vbos = alloc_vbo_ring(&sm.base_verts);
            let mut sibo = 0u32;
            (gl.gen_buffers)(1, &mut sibo);
            if vbos[0] != 0 && sibo != 0 {
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, sibo);
                (gl.buffer_data)(GL_COPY_WRITE_BUFFER, (sub_i.len() * 2) as isize, sub_i.as_ptr().cast(), GL_STATIC_DRAW);
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
                sm.shadow_vbos = vbos;
                sm.shadow_ibo = sibo;
                sm.work_verts = sm.base_verts.clone();
            } else {
                for &b in &vbos {
                    if b != 0 {
                        (gl.delete_buffers)(1, &b);
                    }
                }
                if sibo != 0 {
                    (gl.delete_buffers)(1, &sibo);
                }
            }
        }
    } else {
        let (bindings, min_v, max_v) = build_bindings(&sm.orig_verts, sm.orig_verts.len() / 28, wings);
        sm.base_verts = sm.orig_verts.clone();
        sm.bindings = bindings;
        sm.min_v = min_v;
        sm.max_v = max_v;
        if !sm.bindings.is_empty() {
            let vbos = alloc_vbo_ring(&sm.base_verts);
            if vbos[0] != 0 {
                sm.shadow_vbos = vbos;
                sm.work_verts = sm.base_verts.clone();
            }
        }
    }
    sm.geom_key = geom_key;
    sm.axes_sig = wing_axes_sig(wings);
    sm.last_pose = vec![(0.0, 0.0); wings.len()];
}

unsafe fn prepare_flex(slot: usize, mesh: usize, ibo: u32, first: u32, count: u32) -> Option<(Option<ShadowDraw>, Option<[f32; 16]>)> {
    let orig_vbo = read_u32_at(mesh + MESH_VBO);
    if orig_vbo == 0 {
        return None;
    }
    let snap = tls_flex_snap(slot)?;
    let &body = snap.ibo_to_body.get(&ibo)?;
    let fb = snap.by_body.get(&body)?;
    let alpha = frame_alpha(slot, &snap);

    let interp_ride = match (fb.prev_ride, fb.ride) {
        (Some(pr), Some(cr)) => Some(std::array::from_fn(|k| pr[k] + (cr[k] - pr[k]) * alpha)),
        (_, r) => r,
    };
    let n_wings = fb.wings.len();
    if n_wings == 0 {
        return interp_ride.map(|r| (None, Some(r)));
    }
    let mut pose_buf = [(0.0f32, 0.0f32); 16];
    let mut pose_vec;
    let poses: &[(f32, f32)] = if n_wings <= pose_buf.len() {
        for (i, w) in fb.wings.iter().enumerate() {
            pose_buf[i] = (w.prev_tip_h + (w.tip_h - w.prev_tip_h) * alpha, w.prev_tip_alpha + (w.tip_alpha - w.prev_tip_alpha) * alpha);
        }
        &pose_buf[..n_wings]
    } else {
        pose_vec = Vec::with_capacity(n_wings);
        for w in fb.wings.iter() {
            pose_vec.push((w.prev_tip_h + (w.tip_h - w.prev_tip_h) * alpha, w.prev_tip_alpha + (w.tip_alpha - w.prev_tip_alpha) * alpha));
        }
        &pose_vec
    };

    let any_bend = poses.iter().any(|&(h, a)| h.abs() > 5e-5 || a.abs() > 5e-5);
    let (vcount, stride, icount) = (read_u32_at(mesh + MESH_VCOUNT), read_u32_at(mesh + MESH_STRIDE), read_u32_at(mesh + MESH_ICOUNT));
    if stride != 28 || vcount == 0 || vcount > 65536 || icount == 0 || icount > (3 << 20) {
        return interp_ride.map(|r| (None, Some(r)));
    }
    let gl = gl()?;

    let shadow = SHADOW_CACHE.with(|sc| {
        let mut sc = sc.borrow_mut();
        let key = (mesh, orig_vbo);
        let exists = sc.get(&key).is_some_and(|sm| sm.vcount == vcount && sm.icount == icount && sm.vbo == orig_vbo);
        if !exists && !any_bend {
            return None;
        }
        if sc.len() > 512 {
            for sm in sc.values() {
                delete_shadow(gl, sm);
            }
            sc.clear();
        }
        if !exists {
            if let Some(old) = sc.remove(&key) {
                delete_shadow(gl, &old);
            }
            let v_bytes = vcount as usize * 28;
            let mut orig_verts = vec![0u8; v_bytes];
            let mut orig_idx = vec![0u16; icount as usize];
            (gl.bind_buffer)(GL_COPY_READ_BUFFER, orig_vbo);
            (gl.get_buffer_sub_data)(GL_COPY_READ_BUFFER, 0, v_bytes as isize, orig_verts.as_mut_ptr().cast());
            (gl.bind_buffer)(GL_COPY_READ_BUFFER, ibo);
            (gl.get_buffer_sub_data)(GL_COPY_READ_BUFFER, 0, (icount as usize * 2) as isize, orig_idx.as_mut_ptr().cast());
            (gl.bind_buffer)(GL_COPY_READ_BUFFER, 0);
            let mut sm = ShadowMesh {
                vbo: orig_vbo,
                vcount,
                icount,
                geom_key: 0,
                axes_sig: 0,
                last_pose: Vec::new(),
                shadow_vbos: [0; SHADOW_RING],
                ring_idx: 0,
                shadow_ibo: 0,
                sub_icount: 0,
                tri_start: Vec::new(),
                min_v: usize::MAX,
                max_v: 0,
                orig_verts,
                orig_idx,
                base_verts: Vec::new(),
                work_verts: Vec::new(),
                bindings: Vec::new(),
            };
            rebuild_shadow(gl, &mut sm, &fb.wings, fb.geom_key);
            sc.insert(key, sm);
            TLS_FLEX_HAS_CACHE.with(|c| c.set(true));
        }
        let sm = sc.get_mut(&key)?;
        if sm.geom_key != fb.geom_key {
            rebuild_shadow(gl, sm, &fb.wings, fb.geom_key);
        }
        if sm.shadow_vbos[0] == 0 || sm.bindings.is_empty() {
            return None;
        }
        let axes_sig = wing_axes_sig(&fb.wings);
        let axes_changed = sm.axes_sig != axes_sig;
        if axes_changed {
            refresh_bindings(&sm.base_verts, &mut sm.bindings, &fb.wings);
            sm.axes_sig = axes_sig;
        }
        let pose_changed = axes_changed
            || sm.last_pose.len() != poses.len()
            || sm
                .last_pose
                .iter()
                .zip(poses)
                .any(|(&(lh, la), &(h, a))| (lh - h).abs() > 5e-5 || (la - a).abs() > 5e-5);
        if pose_changed {
            #[cfg(feature = "logging")]
            let t0 = std::time::Instant::now();
            deform_verts(&mut sm.work_verts, &sm.bindings, &fb.wings, poses);
            sm.ring_idx = (sm.ring_idx + 1) % SHADOW_RING;
            let dst_vbo = sm.shadow_vbos[sm.ring_idx];
            let start = sm.min_v * 28;
            let len = (sm.max_v - sm.min_v + 1) * 28;
            (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, dst_vbo);
            (gl.buffer_sub_data)(GL_COPY_WRITE_BUFFER, start as isize, len as isize, sm.work_verts[start..].as_ptr().cast());
            (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
            sm.last_pose.clear();
            sm.last_pose.extend_from_slice(poses);
            #[cfg(feature = "logging")]
            {
                let us = t0.elapsed().as_micros() as u64;
                FLEX_DEFORM_US.fetch_add(us, Ordering::Relaxed);
                FLEX_DEFORM_MAX_US.fetch_max(us, Ordering::Relaxed);
                FLEX_UPLOADS.fetch_add(1, Ordering::Relaxed);
            }
        } else {
            #[cfg(feature = "logging")]
            FLEX_SKIPPED.fetch_add(1, Ordering::Relaxed);
        }
        let ibo_info = if sm.shadow_ibo != 0 && !sm.tri_start.is_empty() {
            let eff_count = if count == 0 { sm.icount } else { count };
            let t0 = (first / 3) as usize;
            let t1 = ((first + eff_count) / 3) as usize;
            if t0 <= t1 && t1 < sm.tri_start.len() {
                let nf = sm.tri_start[t0];
                let nc = sm.tri_start[t1] - nf;
                Some((sm.shadow_ibo, sm.sub_icount, nf, nc))
            } else {
                Some((sm.shadow_ibo, sm.sub_icount, 0, sm.sub_icount))
            }
        } else {
            None
        };
        Some(ShadowDraw { vbo: sm.shadow_vbos[sm.ring_idx], ibo: ibo_info })
    });

    if shadow.is_some() || interp_ride.is_some() {
        Some((shadow, interp_ride))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;
    use std::sync::Arc;

    use super::*;
    use crate::flex::{find_component_wing, wing_local_flex_mat};

    fn make_vert(p: [f32; 3], n: [f32; 3]) -> [u8; 28] {
        let mut v = [0u8; 28];
        write_f3(&mut v, 0, p);
        v[12..16].copy_from_slice(&[255, 255, 255, 255]);
        write_f3(&mut v, 16, n);
        v
    }

    #[test]
    fn subdivide_long_quad_splits_on_voxel_planes_and_binds_watertight() {
        let mut voxels = HashSet::new();
        for x in 1..=8 {
            voxels.insert([x, 0, 0]);
        }
        let wing = FlexWing {
            e_n: [0.0, 1.0, 0.0],
            e_u: [0.0, 0.0, 1.0],
            e_s: [1.0, 0.0, 0.0],
            s_root: 0.125,
            span: 2.0,
            ea_u: 0.0,
            ea_sweep: 0.0,
            n_mid: 0.0,
            bb_min: [0.0, -0.3, -0.3],
            bb_max: [2.3, 0.3, 0.3],
            voxels: Arc::new(voxels),
            whole_body: false,
            prev_tip_h: 0.2,
            prev_tip_alpha: 0.05,
            tip_h: 0.2,
            tip_alpha: 0.05,
        };
        let mut verts = Vec::new();
        verts.extend_from_slice(&make_vert([0.125, 0.125, -0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([2.125, 0.125, -0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([2.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([0.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        let idx = [0u16, 1, 2, 0, 2, 3];

        let (sub_v, sub_i, tri_start) = subdivide_wing_mesh(&verts, &idx, &[wing.clone()]).expect("long quad must subdivide");
        assert_eq!(tri_start.len(), 3);
        assert!(sub_i.len() >= 16 * 3, "8-voxel quad should split into >=16 triangles, got {}", sub_i.len() / 3);

        let mut corner_pair = Vec::new();
        corner_pair.extend_from_slice(&make_vert([1.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        corner_pair.extend_from_slice(&make_vert([1.125, 0.125, 0.125], [0.0, 0.0, 1.0]));
        let (binds, _, _) = build_bindings(&corner_pair, 2, &[wing.clone()]);
        assert_eq!(binds.len(), 2, "both unshared faces at the same corner must bind");
        assert_eq!(binds[0].wing_idx, binds[1].wing_idx);

        let mut work = sub_v.clone();
        let (sb, _, _) = build_bindings(&sub_v, sub_v.len() / 28, &[wing.clone()]);
        deform_verts(&mut work, &sb, &[wing], &[(0.2, 0.05)]);
        let mid_idx = (0..work.len() / 28)
            .find(|&vi| (read_f3(&work, vi * 28)[0] - 1.125).abs() < 0.02)
            .expect("should have subdivided vertex at x=1.125");
        let mid_y = read_f3(&work, mid_idx * 28)[1];
        assert!((mid_y - (0.125 + 0.0708)).abs() < 0.015, "mid-span should follow cantilever curve: y={mid_y}");
        let mid_n = read_f3(&work, mid_idx * 28 + 16);
        let n_len = (mid_n[0] * mid_n[0] + mid_n[1] * mid_n[1] + mid_n[2] * mid_n[2]).sqrt();
        assert!((n_len - 1.0).abs() < 1e-5, "rotated normal must stay unit length: len={n_len}");
    }

    #[test]
    fn wing_local_flex_mat_and_surface_mount_matching() {
        let mut voxels = HashSet::new();
        for x in 1..=8 {
            voxels.insert([x, 0, 0]);
        }
        let wing = FlexWing {
            e_n: [0.0, 1.0, 0.0],
            e_u: [0.0, 0.0, 1.0],
            e_s: [1.0, 0.0, 0.0],
            s_root: 0.125,
            span: 2.0,
            ea_u: 0.0,
            ea_sweep: 0.0,
            n_mid: 0.0,
            bb_min: [0.0, -0.3, -0.3],
            bb_max: [2.3, 0.3, 0.3],
            voxels: Arc::new(voxels),
            whole_body: false,
            prev_tip_h: 0.2,
            prev_tip_alpha: 0.05,
            tip_h: 0.2,
            tip_alpha: 0.05,
        };
        assert_eq!(find_component_wing([5, -1, 0], [1.25, -0.25, 0.0], &[wing.clone()]), Some(0));
        assert_eq!(find_component_wing([0, -1, 0], [0.0, -0.25, 0.0], &[wing.clone()]), None);

        let p = [1.125f32, 0.0, 0.0];
        let m = wing_local_flex_mat(&wing, p, 0.2, 0.0);
        let apply = |q: [f64; 3]| -> [f64; 3] {
            [
                q[0] * m[0] + q[1] * m[4] + q[2] * m[8] + m[12],
                q[0] * m[1] + q[1] * m[5] + q[2] * m[9] + m[13],
                q[0] * m[2] + q[1] * m[6] + q[2] * m[10] + m[14],
            ]
        };
        let p_out = apply([1.125, 0.0, 0.0]);
        assert!((p_out[0] - 1.125).abs() < 1e-5);
        assert!((p_out[1] - 0.2 * 17.0 / 48.0).abs() < 1e-5);
        let s_tip = apply([1.225, 0.0, 0.0]);
        assert!(s_tip[1] > p_out[1], "bending slope should tilt +x upward");
    }
}
