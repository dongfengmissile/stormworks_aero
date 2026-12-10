//! In-game wing flexibility runtime (aero plugin only): lock-free flight/workbench snapshots,
//! bloom-filtered draw/physics hooks, triple-buffered shadow VBO deformation (`mesh`), dynamic
//! component mesh transforms (`dynamic`), and wheel raycast / static Bullet collision pre-bend (`physics`).

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use crate::memory::{read_usize_at, readable, RegionCacheScope, PTR_MIN};
use crate::offsets::{OFF_BODY_PHYS_OBJ, OFF_EDITOR_VEHICLE};

mod dynamic;
mod mesh;
mod physics;

pub(crate) use physics::apply_static_prebend_collision;

#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct AlignedMat4([f64; 16]);

#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct AlignedVec4([f64; 4]);

/// One flexible wing panel in Stormworks body-local vertex space (metres = voxel * 0.25).
#[derive(Clone, Debug)]
pub(crate) struct FlexWing {
    /// Orthonormal wing axes in body-local vertex space:
    /// `e_n` (+bending direction), `e_u` (+chord toward LE), `e_s` (+span root to tip).
    pub e_n: [f32; 3],
    pub e_u: [f32; 3],
    pub e_s: [f32; 3],
    pub s_root: f32,
    pub span: f32,
    /// Elastic-axis chordwise coordinate at `s_root`, and sweep slope (`ea_u(s) = ea_u - (s - s_root) * ea_sweep`).
    pub ea_u: f32,
    pub ea_sweep: f32,
    pub n_mid: f32,
    /// Padded body-local AABB for fast vertex pre-reject.
    pub bb_min: [f32; 3],
    pub bb_max: [f32; 3],
    /// Exact voxel set of this wing panel (prevents swept wings from pulling fuselage/intake blocks).
    pub voxels: Arc<HashSet<[i32; 3]>>,
    /// If true, every vertex on this sub-grid body deforms along this wing curve (used for
    /// outboard wingtip sub-grids so lights/rails/tips stay seamlessly attached to the wingtip).
    pub whole_body: bool,
    /// Live tip bending displacement (m along `e_n`) and tip twist (rad, nose-up: `+e_u -> +e_n`),
    /// plus previous physics tick values for smooth sub-frame render interpolation, and static 0G
    /// pre-bend `static_h` (used when dynamic flex is disabled so pre-bent collision/wheels stay matched).
    pub prev_tip_h: f32,
    pub prev_tip_alpha: f32,
    pub tip_h: f32,
    pub tip_alpha: f32,
    pub static_h: f32,
}

/// Published per-body wing-flex data: optional rigid ride matrix for sub-grids + body's own wings.
#[derive(Clone, Debug)]
pub(crate) struct FlexBody {
    pub geom_key: u64,
    /// Previous and current column-major 4×4 local delta matrices for smooth sub-frame sub-grid riding.
    pub prev_ride: Option<[f32; 16]>,
    pub ride: Option<[f32; 16]>,
    /// Static 0G pre-bend ride matrix (used when dynamic flex is disabled).
    pub static_ride: Option<[f32; 16]>,
    pub wings: Arc<Vec<FlexWing>>,
}

/// Workbench wing-flex preview set by the overlay: `(key, body_idx -> FlexBody)`. None = off.
pub(crate) static WORKBENCH_FLEX: Mutex<Option<(u64, HashMap<usize, FlexBody>)>> = Mutex::new(None);
static WORKBENCH_PUB_KEY: AtomicU64 = AtomicU64::new(0);
static WORKBENCH_TICK: AtomicU64 = AtomicU64::new(0);

/// Editor update tick (game thread): resolves overlay's workbench flex body indices to live body pointers.
pub(crate) unsafe fn editor_tick(editor: usize) {
    let tick = WORKBENCH_TICK.fetch_add(1, Ordering::Relaxed) + 1;
    if tick % 5 != 0 {
        return;
    }
    let flex = WORKBENCH_FLEX.lock().unwrap_or_else(|p| p.into_inner()).clone();
    match flex {
        Some((key, by_idx)) => {
            if WORKBENCH_PUB_KEY.swap(key, Ordering::Relaxed) != key || tick % 30 == 0 {
                let bodies = crate::game::editor::vehicle_bodies(read_usize_at(editor + OFF_EDITOR_VEHICLE)).unwrap_or_default();
                let by_ptr: HashMap<usize, FlexBody> = by_idx
                    .into_iter()
                    .filter_map(|(bi, fb)| bodies.get(bi).map(|&ptr| (ptr, fb)))
                    .collect();
                publish_workbench(by_ptr);
            }
        }
        None => {
            if WORKBENCH_PUB_KEY.swap(0, Ordering::Relaxed) != 0 {
                publish_workbench(HashMap::new());
            }
        }
    }
}

/// Immutable per-tick snapshot shared lock-free via `Arc` + thread-local version caches across the
/// render thread (`chunk_draw`/`depth_draw`), game thread (`body_draw_dynamic`), and physics thread (`wheel_tick`).
struct FlexSnapshot {
    version: u64,
    tick_time: std::time::Instant,
    tick_dt: f32,
    by_body: HashMap<usize, FlexBody>,
    ibo_to_body: HashMap<u32, usize>,
    phys_to_body: HashMap<usize, usize>,
}

struct FlexSource {
    snap: Option<Arc<FlexSnapshot>>,
    tick_time: Option<std::time::Instant>,
    tick_dt: f32,
    /// Update-thread cache: `body -> (geom_key, chunk IBOs, phys_obj)` so `body_ibos` is not
    /// re-walked 60 times/s for unchanged bodies.
    body_cache: Option<HashMap<usize, (u64, Vec<u32>, usize)>>,
    pub_ticks: u64,
    last_sig: u64,
}

/// Slot 0 = flight live flex, Slot 1 = workbench live preview flex.
static FLEX_STATE: [Mutex<FlexSource>; 2] = [
    Mutex::new(FlexSource { snap: None, tick_time: None, tick_dt: 1.0 / 60.0, body_cache: None, pub_ticks: 0, last_sig: 0 }),
    Mutex::new(FlexSource { snap: None, tick_time: None, tick_dt: 1.0 / 60.0, body_cache: None, pub_ticks: 0, last_sig: 0 }),
];
static FLEX_SLOT_VER: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];
static FLEX_ACTIVE: [AtomicBool; 2] = [AtomicBool::new(false), AtomicBool::new(false)];
/// True when any flight vehicle in slot 0 has non-zero static pre-bend (`fp:`).
static FLEX_STATIC_ACTIVE: AtomicBool = AtomicBool::new(false);
/// Local Display toggle: whether dynamic flight wing bending/flutter visuals are drawn (slot 0).
static FLEX_VISUAL: AtomicBool = AtomicBool::new(true);
/// Host-authoritative physics toggle: whether wheel raycasts follow dynamic wing flex (else static pre-bend only).
static FLEX_WHEEL_DYNAMIC: AtomicBool = AtomicBool::new(true);
static FLEX_VERSION: AtomicU64 = AtomicU64::new(0);
static FLEX_WORLD_GEN: AtomicU64 = AtomicU64::new(0);
/// Incremented once per presented frame via `paint::ON_NEW_FRAME` so all shadow cascades and the
/// main pass within one frame share one frozen interpolation alpha and deform/upload at most once.
static RENDER_FRAME_ID: AtomicU64 = AtomicU64::new(1);
/// Lock-free 4096-bit bloom filters for O(1) rejection of non-flexing chunks, bodies, and physics objects.
static FLEX_IBO_BITS: [[AtomicU64; 64]; 2] = [[const { AtomicU64::new(0) }; 64], [const { AtomicU64::new(0) }; 64]];
static FLEX_BODY_BITS: [[AtomicU64; 64]; 2] = [[const { AtomicU64::new(0) }; 64], [const { AtomicU64::new(0) }; 64]];
static FLEX_PHYS_BITS: [AtomicU64; 64] = [const { AtomicU64::new(0) }; 64];

thread_local! {
    /// Per-thread lock-free snapshot cache `[slot 0 flight, slot 1 workbench]`: `(version, snap)`.
    static TLS_FLEX_SNAP: RefCell<[(u64, Option<Arc<FlexSnapshot>>); 2]> = const { RefCell::new([(0, None), (0, None)]) };
    /// Latched per-render-frame interpolation alpha: `(frame_id, snap_version, alpha)`.
    static TLS_FRAME_ALPHA: Cell<(u64, u64, f32)> = const { Cell::new((0, 0, 1.0)) };
}

/// Register the `paint` chunk/frame callbacks and install wing-flex's own detours (shadow depth
/// pass, dynamic component meshes, and advanced wheel suspension raycasts).
pub(crate) unsafe fn install() {
    let _ = crate::paint::CHUNK_TRANSFORM.set(mesh::before_chunk_draw);
    let _ = crate::paint::ON_NEW_FRAME.set(on_new_frame);
    let base = crate::state::MODULE_BASE.load(Ordering::SeqCst);
    mesh::install(base);
    dynamic::install(base);
    physics::install(base);
}

fn on_new_frame() {
    RENDER_FRAME_ID.fetch_add(1, Ordering::Relaxed);
    #[cfg(feature = "logging")]
    if FLEX_ACTIVE[0].load(Ordering::Relaxed) {
        let _ = std::panic::catch_unwind(mesh::flex_diag);
    }
}

/// World reload / scene swap: invalidate cached GPU shadow VBOs, component caches, and pre-bent collision records.
pub(crate) fn on_world_reset() {
    FLEX_WORLD_GEN.fetch_add(1, Ordering::Relaxed);
    physics::clear_prebent();
    for slot in 0..2 {
        let mut st = FLEX_STATE[slot].lock().unwrap_or_else(|p| p.into_inner());
        st.body_cache = None;
        st.last_sig = 0;
    }
}

/// Set whether dynamic flight wing-flex visuals are rendered (Display setting; never changes physics).
pub(crate) fn set_visual(on: bool) {
    FLEX_VISUAL.store(on, Ordering::Relaxed);
}

/// Set whether wheel suspension raycasts follow dynamic wing flex (host-authoritative physics setting).
pub(crate) fn set_wheel_dynamic(on: bool) {
    FLEX_WHEEL_DYNAMIC.store(on, Ordering::Relaxed);
}

/// Game thread: publish live flight wing-flex states per body pointer (empty map disables flex).
pub(crate) fn publish(body_flex: HashMap<usize, FlexBody>) {
    publish_slot(0, body_flex);
}

/// Game thread: publish workbench wing-flex preview per body pointer (empty map disables preview).
pub(crate) fn publish_workbench(body_flex: HashMap<usize, FlexBody>) {
    publish_slot(1, body_flex);
}

#[inline]
fn bloom_ptr_idx(ptr: usize) -> (usize, u64) {
    let h = ptr >> 4;
    ((h >> 6) & 63, 1u64 << (h & 63))
}

#[inline]
fn tls_flex_snap(slot: usize) -> Option<Arc<FlexSnapshot>> {
    let live_ver = FLEX_SLOT_VER[slot].load(Ordering::Acquire);
    TLS_FLEX_SNAP.with(|cell| {
        let mut arr = cell.borrow_mut();
        if arr[slot].0 != live_ver {
            let snap = FLEX_STATE[slot].lock().ok().and_then(|s| s.snap.clone());
            arr[slot] = (live_ver, snap);
        }
        arr[slot].1.clone()
    })
}

#[inline]
fn frame_alpha(slot: usize, dynamic: bool, snap: &FlexSnapshot) -> f32 {
    if slot == 1 || !dynamic {
        return 1.0;
    }
    let fid = RENDER_FRAME_ID.load(Ordering::Relaxed);
    TLS_FRAME_ALPHA.with(|c| {
        let (last_fid, last_ver, last_a) = c.get();
        if last_fid == fid && last_ver == snap.version {
            last_a
        } else {
            let a = (snap.tick_time.elapsed().as_secs_f32() / snap.tick_dt.max(0.004)).clamp(0.0, 1.0);
            c.set((fid, snap.version, a));
            a
        }
    })
}

fn flex_publish_sig(body_flex: &HashMap<usize, FlexBody>) -> u64 {
    let mut keys: Vec<usize> = body_flex.keys().copied().collect();
    keys.sort_unstable();
    let mut h: u64 = 0xcbf29ce484222325;
    let mut mix = |v: u64| h = (h ^ v).wrapping_mul(0x100000001b3);
    let q = |x: f32| (x * 20_000.0).round() as i32 as u32 as u64;
    for b in keys {
        let fb = &body_flex[&b];
        mix(b as u64);
        mix(fb.geom_key);
        for w in fb.wings.iter() {
            mix(q(w.tip_h));
            mix(q(w.tip_alpha));
            mix(q(w.prev_tip_h));
            mix(q(w.prev_tip_alpha));
            mix(q(w.static_h));
            for c in [w.e_n[0], w.e_n[1], w.e_n[2], w.e_s[0], w.e_s[1], w.e_s[2], w.s_root] {
                mix((c * 1000.0).round() as i32 as u32 as u64);
            }
        }
        for r in [fb.ride, fb.prev_ride, fb.static_ride] {
            mix(u64::from(r.is_some()));
            if let Some(m) = r {
                for &v in &m {
                    mix(q(v));
                }
            }
        }
    }
    h
}

fn publish_slot(slot: usize, body_flex: HashMap<usize, FlexBody>) {
    let mut st = FLEX_STATE[slot].lock().unwrap_or_else(|p| p.into_inner());
    let now = std::time::Instant::now();
    if let Some(prev) = st.tick_time {
        let dt = now.duration_since(prev).as_secs_f32();
        if dt > 0.004 && dt < 0.05 {
            st.tick_dt = st.tick_dt * 0.8 + dt * 0.2;
        }
    }
    st.tick_time = Some(now);
    st.pub_ticks = st.pub_ticks.wrapping_add(1);

    if body_flex.is_empty() {
        if st.snap.is_some() || FLEX_ACTIVE[slot].load(Ordering::Relaxed) {
            for w in &FLEX_IBO_BITS[slot] {
                w.store(0, Ordering::Relaxed);
            }
            for w in &FLEX_BODY_BITS[slot] {
                w.store(0, Ordering::Relaxed);
            }
            if slot == 0 {
                for w in &FLEX_PHYS_BITS {
                    w.store(0, Ordering::Relaxed);
                }
                FLEX_STATIC_ACTIVE.store(false, Ordering::Relaxed);
            }
            st.snap = None;
            st.body_cache = None;
            st.last_sig = 0;
            let ver = FLEX_VERSION.fetch_add(1, Ordering::Relaxed) + 1;
            FLEX_SLOT_VER[slot].store(ver, Ordering::Release);
            FLEX_ACTIVE[slot].store(false, Ordering::Relaxed);
        }
        return;
    }

    let sig = flex_publish_sig(&body_flex);
    let periodic_refresh = st.pub_ticks % 30 == 0;
    let same_sig = sig == st.last_sig && st.snap.is_some();
    let cache = st.body_cache.get_or_insert_with(HashMap::new);
    let need_ibo_refresh = periodic_refresh
        || body_flex.iter().any(|(&b, fb)| {
            cache.get(&b).is_none_or(|(gk, ibos, _)| *gk != fb.geom_key || ibos.is_empty())
        });
    if !need_ibo_refresh && same_sig {
        return;
    }

    let _region_guard = need_ibo_refresh.then(RegionCacheScope::new);
    let mut ibo_to_body: HashMap<u32, usize> = HashMap::new();
    let mut by_body: HashMap<usize, FlexBody> = HashMap::with_capacity(body_flex.len());
    let mut phys_to_body: HashMap<usize, usize> = HashMap::new();
    let mut ibo_words = [0u64; 64];
    let mut body_words = [0u64; 64];
    let mut phys_words = [0u64; 64];
    let mut static_any = false;

    for (body, fb) in body_flex {
        if body < PTR_MIN || (fb.wings.is_empty() && fb.ride.is_none() && fb.static_ride.is_none()) {
            continue;
        }
        if slot == 0 && (fb.static_ride.is_some() || fb.wings.iter().any(|w| w.static_h.abs() > 1e-4)) {
            static_any = true;
        }
        let refresh_this = periodic_refresh
            || cache.get(&body).is_none_or(|(gk, ibos, _)| *gk != fb.geom_key || ibos.is_empty());
        let (ibos, phys) = if refresh_this {
            let ibos = unsafe { crate::paint::body_ibos(body) };
            let phys = if slot == 0 && readable(body + OFF_BODY_PHYS_OBJ, 8) {
                let p = unsafe { read_usize_at(body + OFF_BODY_PHYS_OBJ) };
                if p >= PTR_MIN { p } else { 0 }
            } else {
                0
            };
            cache.insert(body, (fb.geom_key, ibos, phys));
            let e = &cache[&body];
            (&e.1, e.2)
        } else {
            let e = &cache[&body];
            (&e.1, e.2)
        };
        for &ibo in ibos {
            ibo_words[(ibo as usize >> 6) & 63] |= 1u64 << (ibo & 63);
            ibo_to_body.insert(ibo, body);
        }
        let (bw, bb) = bloom_ptr_idx(body);
        body_words[bw] |= bb;
        if slot == 0 && phys >= PTR_MIN {
            let (pw, pb) = bloom_ptr_idx(phys);
            phys_words[pw] |= pb;
            phys_to_body.insert(phys, body);
        }
        by_body.insert(body, fb);
    }
    cache.retain(|b, _| by_body.contains_key(b));

    for (w, v) in FLEX_IBO_BITS[slot].iter().zip(ibo_words) {
        w.store(v, Ordering::Relaxed);
    }
    for (w, v) in FLEX_BODY_BITS[slot].iter().zip(body_words) {
        w.store(v, Ordering::Relaxed);
    }
    if slot == 0 {
        for (w, v) in FLEX_PHYS_BITS.iter().zip(phys_words) {
            w.store(v, Ordering::Relaxed);
        }
        FLEX_STATIC_ACTIVE.store(static_any, Ordering::Relaxed);
    }
    let active = !by_body.is_empty();
    let ver = FLEX_VERSION.fetch_add(1, Ordering::Relaxed) + 1;
    st.last_sig = sig;
    st.snap = active.then(|| {
        Arc::new(FlexSnapshot {
            version: ver,
            tick_time: now,
            tick_dt: st.tick_dt,
            by_body,
            ibo_to_body,
            phys_to_body,
        })
    });
    FLEX_SLOT_VER[slot].store(ver, Ordering::Release);
    FLEX_ACTIVE[slot].store(active, Ordering::Relaxed);
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn mul_mat4(a: &[f32; 16], b: &[f32; 16]) -> [f32; 16] {
    let mut out = [0f32; 16];
    for col in 0..4 {
        for row in 0..4 {
            out[col * 4 + row] = a[row] * b[col * 4]
                + a[4 + row] * b[col * 4 + 1]
                + a[8 + row] * b[col * 4 + 2]
                + a[12 + row] * b[col * 4 + 3];
        }
    }
    out
}

/// Row-vector 4×4 matrix multiply `out = a * b`.
#[inline]
fn mul_row4(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut out = [0.0f64; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[r * 4 + c] = a[r * 4] * b[c]
                + a[r * 4 + 1] * b[4 + c]
                + a[r * 4 + 2] * b[8 + c]
                + a[r * 4 + 3] * b[12 + c];
        }
    }
    out
}

/// Local rigid-frame wing flex transform (row-vector f64[16]) at body-grid point `p` (metres)
/// for dynamic component meshes (wheel tires, props, rudders, lights) and wheel/collision transforms.
fn wing_local_flex_mat(w: &FlexWing, p: [f32; 3], tip_h: f32, tip_alpha: f32) -> [f64; 16] {
    let s_rel = (dot3(p, w.e_s) - w.s_root).max(0.0);
    let span = w.span.max(0.25);
    let eta_raw = s_rel / span;
    let du = dot3(p, w.e_u) - (w.ea_u - s_rel * w.ea_sweep);
    let dn = dot3(p, w.e_n) - w.n_mid;
    let (phi_h, dphi_h, theta) = if eta_raw <= 1.0 {
        let e2 = eta_raw * eta_raw;
        (e2 * (6.0 - 4.0 * eta_raw + e2) / 3.0, (4.0 / 3.0) * eta_raw * (3.0 - 3.0 * eta_raw + e2), eta_raw * tip_alpha)
    } else {
        (1.0 + (4.0 / 3.0) * (eta_raw - 1.0), 4.0 / 3.0, tip_alpha)
    };
    let (st, ct) = (theta as f64).sin_cos();
    let slope = (dphi_h * tip_h / span) as f64;
    let inv = (1.0 + slope * slope).sqrt().recip();
    let (sb, cb) = (slope * inv, inv);
    let d_u = (du as f64) * (ct - 1.0) - (dn as f64) * st;
    let d_n = (du as f64) * st + (dn as f64) * (ct - 1.0) + (phi_h * tip_h) as f64;
    let eu = [w.e_u[0] as f64, w.e_u[1] as f64, w.e_u[2] as f64];
    let en = [w.e_n[0] as f64, w.e_n[1] as f64, w.e_n[2] as f64];
    let es = [w.e_s[0] as f64, w.e_s[1] as f64, w.e_s[2] as f64];
    let p_d = [p[0] as f64, p[1] as f64, p[2] as f64];
    let p_def = [
        p_d[0] + eu[0] * d_u + en[0] * d_n,
        p_d[1] + eu[1] * d_u + en[1] * d_n,
        p_d[2] + eu[2] * d_u + en[2] * d_n,
    ];
    let rot_vec = |v: [f64; 3]| -> [f64; 3] {
        let vu = v[0] * eu[0] + v[1] * eu[1] + v[2] * eu[2];
        let vn = v[0] * en[0] + v[1] * en[1] + v[2] * en[2];
        let vs = v[0] * es[0] + v[1] * es[1] + v[2] * es[2];
        let vu1 = vu * ct - vn * st;
        let vn1 = vu * st + vn * ct;
        let vs2 = vs * cb - vn1 * sb;
        let vn2 = vs * sb + vn1 * cb;
        [
            eu[0] * vu1 + en[0] * vn2 + es[0] * vs2,
            eu[1] * vu1 + en[1] * vn2 + es[1] * vs2,
            eu[2] * vu1 + en[2] * vn2 + es[2] * vs2,
        ]
    };
    let r0 = rot_vec([1.0, 0.0, 0.0]);
    let r1 = rot_vec([0.0, 1.0, 0.0]);
    let r2 = rot_vec([0.0, 0.0, 1.0]);
    let rp = rot_vec(p_d);
    let tr = [p_def[0] - rp[0], p_def[1] - rp[1], p_def[2] - rp[2]];
    [
        r0[0], r0[1], r0[2], 0.0,
        r1[0], r1[1], r1[2], 0.0,
        r2[0], r2[1], r2[2], 0.0,
        tr[0], tr[1], tr[2], 1.0,
    ]
}

/// Match a component at voxel `pos` to the wing panel it is mounted on (including ±1 voxel
/// surface mounts like landing gear wheels, lights, props, and control surfaces bolted to a wing).
fn find_component_wing(pos: [i32; 3], p: [f32; 3], wings: &[FlexWing]) -> Option<usize> {
    let mut best: Option<(usize, f32)> = None;
    for (wi, w) in wings.iter().enumerate() {
        let eta = ((dot3(p, w.e_s) - w.s_root) / w.span.max(0.25)).clamp(0.0, 1.25);
        if w.whole_body {
            if best.is_none_or(|(_, be)| eta > be) {
                best = Some((wi, eta));
            }
            continue;
        }
        if eta < 0.05 {
            continue;
        }
        if p[0] < w.bb_min[0] - 0.30
            || p[0] > w.bb_max[0] + 0.30
            || p[1] < w.bb_min[1] - 0.30
            || p[1] > w.bb_max[1] + 0.30
            || p[2] < w.bb_min[2] - 0.30
            || p[2] > w.bb_max[2] + 0.30
        {
            continue;
        }
        let mut hit = false;
        'vox: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if w.voxels.contains(&[pos[0] + dx, pos[1] + dy, pos[2] + dz]) {
                        hit = true;
                        break 'vox;
                    }
                }
            }
        }
        if hit && best.is_none_or(|(_, be)| eta > be) {
            best = Some((wi, eta));
        }
    }
    best.map(|(wi, _)| wi)
}
