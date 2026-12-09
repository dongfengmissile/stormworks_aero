//! Paints chosen voxels in the game's own render: stalled wing voxels red in flight (F9 open,
//! plugin flight on), and wing voxels by role / aerofoil on the workbench vehicle (Aero wings mode).
//!
//! The game draws every vehicle chunk mesh through `opaque_chunk_draw_item` (0x680C00) with the
//! opaque program current. After the game's own draw we call it again for the index runs of the
//! stalled voxels' triangles, with `is_force_color = 1` and a red `override_color_1`: the same
//! program, matrices, depth, normals and velocity, so the red blocks are lit, shadowed and hidden
//! exactly like the game's. Chunk vertices are body-local voxel·0.25 (the vehicle file frame).
//!
//! Data flow: the flight tick (game thread) maps each stalled body's chunk meshes (IBO id, from the
//! `body+0x540/+0x588` ringvecs as in the infrared plugin) to the body's stalled voxels; the render
//! thread reads each mesh's triangles back once (`glGetBufferSubData`), finds each triangle's voxel
//! and caches the runs of stalled triangles until the stalled set changes.

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use windows_sys::Win32::System::LibraryLoader::{GetProcAddress, LoadLibraryA};

use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::voxel::{colour_runs, groups, triangle_voxels, Group};

pub type ChunkDraw = unsafe extern "system" fn(
    usize,      // bindset (renderer+0x920)
    usize,      // mesh
    u32,        // first index
    u32,        // index count (0 = whole mesh)
    *const f32, // mat_world (interpolated)
    *const f32, // mat_world_prev
    *const f32, // mat_world_next
    f32,        // light_factor
    u32,        // override_color_1 (RGBA8, R in the low byte)
    u32,        // override_color_2
    u32,        // override_color_3
    u8,         // is_preview
    u8,         // is_force_color
    u8,         // is_disable_color_replace
    usize,      // unused
    u8,         // wireframe pass
);
pub static ORIGINAL: OnceLock<ChunkDraw> = OnceLock::new();
pub type DepthDraw = unsafe extern "system" fn(usize, usize, u32, u32, *const f32);
pub static ORIGINAL_DEPTH: OnceLock<DepthDraw> = OnceLock::new();
/// Whether flight paint shows now (the aero plugin: its flight model on and F9 open).
pub static FLIGHT_SHOWN: OnceLock<fn() -> bool> = OnceLock::new();

fn flight_shown() -> bool {
    FLIGHT_SHOWN.get().is_some_and(|f| f())
}

/// The block paint in the game render (workbench and flight). Failure only loses the paint.
pub unsafe fn install() {
    let at = crate::state::MODULE_BASE.load(Ordering::SeqCst) + crate::offsets::RVA_CHUNK_DRAW;
    if !crate::hook::verify(at, &crate::offsets::CHUNK_DRAW_PROLOGUE) {
        log_line(&format!("opaque_chunk_draw_item prologue mismatch at {at:#x}; blocks not painted"));
        return;
    }
    // Batches the paint's draws (`draw_elements_detour`); without it each run is its own draw.
    let gl32 = windows_sys::Win32::System::LibraryLoader::LoadLibraryA(c"opengl32.dll".as_ptr().cast());
    let de = if gl32.is_null() { None } else { windows_sys::Win32::System::LibraryLoader::GetProcAddress(gl32, c"glDrawElements".as_ptr().cast()) };
    if let Some(de) = de {
        if let Err(e) = crate::hook::install("glDrawElements", de as usize, &[], draw_elements_detour as *mut std::ffi::c_void, &ORIGINAL_DRAW_ELEMENTS) {
            log_line(&e);
        }
    }
    match crate::hook::install("block paint", at, &[], chunk_draw_detour as *mut std::ffi::c_void, &ORIGINAL) {
        Ok(()) => log_line(&format!("block paint hook installed ({at:#x})")),
        Err(e) => log_line(&e),
    }
    let depth_at = crate::state::MODULE_BASE.load(Ordering::SeqCst) + crate::offsets::RVA_DEPTH_DRAW;
    if crate::hook::verify(depth_at, &crate::offsets::DEPTH_DRAW_PROLOGUE) {
        match crate::hook::install("depth shadow flex", depth_at, &[], depth_draw_detour as *mut std::ffi::c_void, &ORIGINAL_DEPTH) {
            Ok(()) => log_line(&format!("depth shadow flex hook installed ({depth_at:#x})")),
            Err(e) => log_line(&e),
        }
    } else {
        log_line(&format!("depth_chunk_draw_item prologue mismatch at {depth_at:#x}; shadow pass unbent"));
    }
}

/// Stall red as [r, g, b] (the shader linearises colours like vertex colours).
pub const RED: [u8; 3] = [230, 32, 32];

/// Voxel -> colour (RGBA8, R in the low byte) of one body.
pub type VoxelColours = HashMap<[i32; 3], u32>;

pub fn rgba(c: [u8; 3]) -> u32 {
    c[0] as u32 | (c[1] as u32) << 8 | (c[2] as u32) << 16 | 0xFF00_0000
}
const MESH_VBO: usize = 0x60;
const MESH_IBO: usize = 0x64;
// Logged in game: +0x54 = 28 (stride), +0x58 = vertex count, +0x5C = index count (multiple of 3).
const MESH_STRIDE: usize = 0x54;
const MESH_VCOUNT: usize = 0x58;
const MESH_ICOUNT: usize = 0x5C;
const BODY_CHUNK_TABLES: [usize; 2] = [0x540, 0x588];
const MAX_CHUNK_ITEMS: u32 = 8192;
/// Extra draws per frame at most (each stalled run is one).
/// Grid lines left unpainted split the runs, roughly one per painted block.
const MAX_RUNS_PER_FRAME: u32 = 12000;

/// One paint source: mesh IBO id -> voxel colours of its body, with a version that bumps on change,
/// and the last published (body -> colours key, IBO -> body) to skip unchanged ticks.
struct Source {
    version: u64,
    map: Option<HashMap<u32, Arc<VoxelColours>>>,
    last: Option<(u64, HashMap<u32, usize>)>,
}
static FLIGHT: Mutex<Source> = Mutex::new(Source { version: 0, map: None, last: None });
static WORKBENCH: Mutex<Source> = Mutex::new(Source { version: 0, map: None, last: None });
static FLIGHT_ACTIVE: AtomicBool = AtomicBool::new(false);
static WORKBENCH_ACTIVE: AtomicBool = AtomicBool::new(false);
static VERSION: AtomicU64 = AtomicU64::new(0);

/// Moving component meshes (missile fins, control surfaces) to tint: component pointer -> RGB
/// colour, for the workbench vehicle and for flight (stalled, F9 open). Their class draw passes
/// the colour with `TINT_MARK` as alpha; `chunk_draw_detour` then draws it forced, like voxels.
static BENCH_TINT: Mutex<Option<HashMap<usize, u32>>> = Mutex::new(None);
static FLIGHT_TINT: Mutex<Option<HashMap<usize, u32>>> = Mutex::new(None);
const TINT_MARK: u32 = 0x5A00_0000;

pub fn publish_bench_tint(t: HashMap<usize, u32>) {
    *BENCH_TINT.lock().unwrap_or_else(|p| p.into_inner()) = (!t.is_empty()).then_some(t);
}
pub fn publish_flight_tint(t: HashMap<usize, u32>) {
    *FLIGHT_TINT.lock().unwrap_or_else(|p| p.into_inner()) = (!t.is_empty()).then_some(t);
}

/// A moving-mesh class draw (`rocket_draw`, `rudder_draw`).
pub type ClassDraw = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize, usize, usize) -> usize;
pub static ORIGINAL_ROCKET_DRAW: OnceLock<ClassDraw> = OnceLock::new();
pub static ORIGINAL_RUDDER_DRAW: OnceLock<ClassDraw> = OnceLock::new();

/// Tint for this component's draw now (game thread), if any.
fn tint_of(comp: usize) -> Option<u32> {
    let look = |m: &Mutex<Option<HashMap<usize, u32>>>| m.lock().ok().and_then(|g| g.as_ref()?.get(&comp).copied());
    let bench = || crate::editor::editor_active().then(|| look(&BENCH_TINT)).flatten();
    let flight = || flight_shown().then(|| look(&FLIGHT_TINT)).flatten();
    bench().or_else(flight).map(|c| (c & 0x00FF_FFFF) | TINT_MARK)
}

#[allow(clippy::too_many_arguments)]
unsafe fn class_draw(
    orig: Option<&ClassDraw>,
    c: usize,
    q: usize,
    ma: usize,
    mb: usize,
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
) -> usize {
    let Some(orig) = orig else { return 0 };
    match tint_of(c) {
        Some(col) => orig(c, q, ma, mb, a5, a6, a7, 1, a9, col as usize),
        None => orig(c, q, ma, mb, a5, a6, a7, a8, a9, a10),
    }
}

#[allow(clippy::too_many_arguments)]
pub unsafe extern "system" fn rocket_draw_detour(
    c: usize,
    q: usize,
    ma: usize,
    mb: usize,
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
) -> usize {
    class_draw(ORIGINAL_ROCKET_DRAW.get(), c, q, ma, mb, a5, a6, a7, a8, a9, a10)
}
#[allow(clippy::too_many_arguments)]
pub unsafe extern "system" fn rudder_draw_detour(
    c: usize,
    q: usize,
    ma: usize,
    mb: usize,
    a5: usize,
    a6: usize,
    a7: usize,
    a8: usize,
    a9: usize,
    a10: usize,
) -> usize {
    class_draw(ORIGINAL_RUDDER_DRAW.get(), c, q, ma, mb, a5, a6, a7, a8, a9, a10)
}

thread_local! {
    /// Inside the main-view draw (sim render slot 7).
    static MAIN: Cell<bool> = const { Cell::new(false) };
    static CACHE: RefCell<Cache> = RefCell::new(Cache::default());
    /// Runs (first indices, index counts, how many) the next `glDrawElements` draws instead of its
    /// own range; they point into the `Group` `paint` holds across that draw.
    static MULTI: Cell<(*const u32, *const i32, usize)> = const { Cell::new(NO_MULTI) };
}

const NO_MULTI: (*const u32, *const i32, usize) = (std::ptr::null(), std::ptr::null(), 0);
/// Per source (workbench, flight): bit `ibo & 4095` set for every mesh IBO it paints, so a draw of
/// any other mesh costs two loads (the workbench makes about 2000 chunk draws a frame).
static IBO_BITS: [[AtomicU64; 64]; 2] = [const { [const { AtomicU64::new(0) }; 64] }; 2];

type DrawElements = unsafe extern "system" fn(u32, i32, u32, *const c_void);
type MultiDrawElements = unsafe extern "system" fn(u32, *const i32, u32, *const *const c_void, i32);
pub static ORIGINAL_DRAW_ELEMENTS: OnceLock<DrawElements> = OnceLock::new();
/// Off once a batched draw did not reach `glDrawElements`: each run is then drawn on its own.
static BATCH_OK: AtomicBool = AtomicBool::new(true);

/// `glDrawElements` (opengl32 export, render thread). With runs queued by `paint`, the game's own
/// draw call (its state and uniforms set) draws all of them in one `glMultiDrawElements`, from
/// the same base offset the game used for its own first index.
pub unsafe extern "system" fn draw_elements_detour(mode: u32, count: i32, ty: u32, indices: *const c_void) {
    let Some(&orig) = ORIGINAL_DRAW_ELEMENTS.get() else { return };
    let (firsts, counts, n) = MULTI.with(|m| m.get());
    let multi = if n == 0 { None } else { gl().and_then(|g| g.multi_draw_elements) };
    let Some(multi) = multi else {
        return orig(mode, count, ty, indices);
    };
    MULTI.with(|m| m.set(NO_MULTI));
    let size = match ty {
        GL_UNSIGNED_SHORT => 2,
        GL_UNSIGNED_INT => 4,
        _ => 1,
    };
    // The game asked for the first run: its offset gives the buffer base for the others.
    let firsts = std::slice::from_raw_parts(firsts, n);
    let base = (indices as usize).wrapping_sub(firsts[0] as usize * size);
    let offs: Vec<*const c_void> = firsts.iter().map(|&f| (base + f as usize * size) as *const c_void).collect();
    multi(mode, counts, ty, offs.as_ptr(), n as i32);
}

/// Diagnostics (render thread): chunk draws, in the main view, IBO hits, readback failures.
static N_HIT: AtomicU64 = AtomicU64::new(0);
static N_NO_TRIS: AtomicU64 = AtomicU64::new(0);
static N_PAINTED: AtomicU64 = AtomicU64::new(0);
/// Render-thread microseconds spent finding painted triangle runs (after each colour change).
static RUNS_US: AtomicU64 = AtomicU64::new(0);
static RUNS_MAX_US: AtomicU64 = AtomicU64::new(0);
/// Run rebuilds this frame (microseconds): past `REBUILD_BUDGET_US` a mesh keeps drawing its
/// previous runs until a later frame, so a colour change spreads over frames instead of one
/// spike (every painted mesh used to be redone in the frame after each marked block).
static FRAME_REBUILD_US: AtomicU64 = AtomicU64::new(0);
const REBUILD_BUDGET_US: u64 = 2000;

static LAST_DIAG: AtomicU64 = AtomicU64::new(0);

#[derive(Default)]
struct Cache {
    /// mesh -> (IBO, index count, voxel per triangle).
    tris: HashMap<usize, (u32, u32, Arc<Vec<crate::voxel::TriVoxels>>)>,
    /// (mesh, first, count) -> (version, runs of painted triangles by colour).
    runs: HashMap<(usize, u32, u32), (u64, Arc<Vec<Group>>)>,
    logged: HashSet<u32>,
}

/// Extra draws issued since the last frame was presented (reset by the overlay each frame).
static FRAME_RUNS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

pub fn main_view(on: bool) {
    MAIN.with(|m| m.set(on));
}

/// Once per presented frame (overlay render, before SwapBuffers).
pub fn new_frame() {
    FRAME_RUNS.store(0, Ordering::Relaxed);
    let frame = FRAME_REBUILD_US.swap(0, Ordering::Relaxed);
    RUNS_MAX_US.fetch_max(frame, Ordering::Relaxed);
    if WORKBENCH_ACTIVE.load(Ordering::Relaxed) || FLIGHT_ACTIVE.load(Ordering::Relaxed) {
        let _ = std::panic::catch_unwind(diag);
    }
}

// ---------------------------------------------------------------------------------------------
// Game thread: stalled voxels per body -> per chunk mesh
// ---------------------------------------------------------------------------------------------

unsafe fn ringvec_elems(base: usize, stride: usize) -> Vec<usize> {
    if base < PTR_MIN || !readable(base, 0x14) {
        return Vec::new();
    }
    let ptr = read_usize_at(base);
    let (cap, start, count) = (read_u32_at(base + 8), read_u32_at(base + 0xC), read_u32_at(base + 0x10));
    if ptr < PTR_MIN || cap == 0 || cap > MAX_CHUNK_ITEMS || count > cap || !readable(ptr, cap as usize * stride) {
        return Vec::new();
    }
    (0..count as usize).map(|i| ptr + stride * ((i + start as usize) % cap as usize)).collect()
}

/// IBO ids of a body's chunk meshes (88-byte chunk entries, each a ringvec of 96-byte instances
/// with geometry elements at +0/+0x10/+0x20; mesh = *(*element + 8)).
unsafe fn body_ibos(body: usize) -> Vec<u32> {
    let mut out = Vec::new();
    for table in BODY_CHUNK_TABLES {
        for entry in ringvec_elems(body + table, 88) {
            for inst in ringvec_elems(entry, 96) {
                for slot in [0usize, 0x10, 0x20] {
                    let el = inst + slot;
                    if !readable(el, 8) {
                        continue;
                    }
                    let group = read_usize_at(el);
                    if group < PTR_MIN || !readable(group + 8, 8) {
                        continue;
                    }
                    let mesh = read_usize_at(group + 8);
                    if mesh >= PTR_MIN && readable(mesh + MESH_IBO, 4) {
                        let ibo = read_u32_at(mesh + MESH_IBO);
                        if ibo != 0 {
                            out.push(ibo);
                        }
                    }
                }
            }
        }
    }
    out
}

/// Publish `colours` (body pointer -> voxel colours; `key` changes whenever the colours do) into a
/// source. Game thread only: it walks the bodies' chunk containers.
fn publish_into(src: &Mutex<Source>, active: &AtomicBool, bits: &[AtomicU64; 64], key: u64, colours: &HashMap<usize, Arc<VoxelColours>>) {
    let mut ibo_body: HashMap<u32, usize> = HashMap::new();
    for &body in colours.keys() {
        if body >= PTR_MIN {
            for ibo in unsafe { body_ibos(body) } {
                ibo_body.insert(ibo, body);
            }
        }
    }
    let mut s = src.lock().unwrap_or_else(|p| p.into_inner());
    if s.last.as_ref().is_some_and(|(k, m)| *k == key && *m == ibo_body) {
        return;
    }
    static PUBLISH_LOGS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if !colours.is_empty() && PUBLISH_LOGS.fetch_add(1, Ordering::Relaxed) < 12 {
        let per: Vec<String> =
            colours.iter().map(|(&b, v)| format!("{b:#x}: {} voxels, {} meshes", v.len(), ibo_body.values().filter(|&&x| x == b).count())).collect();
        log_line(&format!("paint: publish {} bodies [{}]", colours.len(), per.join("; ")));
    }
    let map: HashMap<u32, Arc<VoxelColours>> = ibo_body.iter().filter_map(|(&ibo, b)| Some((ibo, colours.get(b)?.clone()))).collect();
    let mut words = [0u64; 64];
    for &ibo in map.keys() {
        words[(ibo as usize >> 6) & 63] |= 1 << (ibo & 63);
    }
    // Word by word, so an IBO painted before and after never reads as unpainted in between.
    for (w, v) in bits.iter().zip(words) {
        w.store(v, Ordering::Relaxed);
    }
    active.store(!map.is_empty(), Ordering::Relaxed);
    s.version = VERSION.fetch_add(1, Ordering::Relaxed) + 1;
    s.map = Some(map);
    s.last = Some((key, ibo_body));
}

/// Flight tick (game thread): stalled voxels per body, painted red.
pub fn publish(stalled: HashMap<usize, HashSet<[i32; 3]>>) {
    let mut key: u64 = 0xcbf29ce484222325;
    let mut cells: Vec<(usize, [i32; 3])> = stalled.iter().flat_map(|(&b, v)| v.iter().map(move |&c| (b, c))).collect();
    cells.sort_unstable();
    for (b, c) in cells {
        for v in [b as u64, c[0] as u32 as u64, c[1] as u32 as u64, c[2] as u32 as u64] {
            key = (key ^ v).wrapping_mul(0x100000001b3);
        }
    }
    let colours: HashMap<usize, Arc<VoxelColours>> = stalled.into_iter().map(|(b, v)| (b, Arc::new(v.into_iter().map(|c| (c, rgba(RED))).collect()))).collect();
    publish_into(&FLIGHT, &FLIGHT_ACTIVE, &IBO_BITS[1], key, &colours);
}

/// Editor tick (game thread): the workbench vehicle's voxel colours per body (empty = off).
pub fn publish_workbench(key: u64, colours: &HashMap<usize, Arc<VoxelColours>>) {
    publish_into(&WORKBENCH, &WORKBENCH_ACTIVE, &IBO_BITS[0], key, colours);
}

// ---------------------------------------------------------------------------------------------
// Render thread
// ---------------------------------------------------------------------------------------------

pub struct Gl {
    pub bind_buffer: unsafe extern "system" fn(u32, u32),
    gen_buffers: unsafe extern "system" fn(i32, *mut u32),
    delete_buffers: unsafe extern "system" fn(i32, *const u32),
    buffer_data: unsafe extern "system" fn(u32, isize, *const c_void, u32),
    get_buffer_sub_data: unsafe extern "system" fn(u32, isize, isize, *mut c_void),
    buffer_sub_data: unsafe extern "system" fn(u32, isize, isize, *const c_void),
    pub get_integerv: unsafe extern "system" fn(u32, *mut i32),
    multi_draw_elements: Option<MultiDrawElements>,
    depth_func: unsafe extern "system" fn(u32),
    pub bind_texture: unsafe extern "system" fn(u32, u32),
    pub compressed_tex_sub_image_2d: unsafe extern "system" fn(u32, i32, i32, i32, i32, i32, u32, i32, *const c_void),
    pub get_tex_image: unsafe extern "system" fn(u32, i32, u32, u32, *mut c_void),
    pub get_tex_level_parameteriv: unsafe extern "system" fn(u32, i32, u32, *mut i32),
}

/// An OpenGL entry point: an opengl32 export, else from `wglGetProcAddress` (needs a current context).
pub fn gl_proc(name: &std::ffi::CStr) -> Option<usize> {
    unsafe {
        let module = LoadLibraryA(c"opengl32.dll".as_ptr().cast());
        if module.is_null() {
            return None;
        }
        if let Some(f) = GetProcAddress(module, name.as_ptr().cast()) {
            return Some(f as usize);
        }
        let wgl = GetProcAddress(module, c"wglGetProcAddress".as_ptr().cast())?;
        let wgl: unsafe extern "system" fn(*const u8) -> usize = std::mem::transmute(wgl);
        let p = wgl(name.as_ptr().cast()); // small sentinels mean "unknown"
        (p > 0x10000).then_some(p)
    }
}

pub fn gl() -> Option<&'static Gl> {
    static GL: OnceLock<Option<Gl>> = OnceLock::new();
    GL.get_or_init(|| unsafe {
        let sym = gl_proc;
        let gl = Gl {
            bind_buffer: std::mem::transmute::<usize, _>(sym(c"glBindBuffer")?),
            gen_buffers: std::mem::transmute::<usize, _>(sym(c"glGenBuffers")?),
            delete_buffers: std::mem::transmute::<usize, _>(sym(c"glDeleteBuffers")?),
            buffer_data: std::mem::transmute::<usize, _>(sym(c"glBufferData")?),
            get_buffer_sub_data: std::mem::transmute::<usize, _>(sym(c"glGetBufferSubData")?),
            buffer_sub_data: std::mem::transmute::<usize, _>(sym(c"glBufferSubData")?),
            get_integerv: std::mem::transmute::<usize, _>(sym(c"glGetIntegerv")?),
            multi_draw_elements: sym(c"glMultiDrawElements").map(|p| std::mem::transmute::<usize, MultiDrawElements>(p)),
            depth_func: std::mem::transmute::<usize, _>(sym(c"glDepthFunc")?),
            bind_texture: std::mem::transmute::<usize, _>(sym(c"glBindTexture")?),
            compressed_tex_sub_image_2d: std::mem::transmute::<usize, _>(sym(c"glCompressedTexSubImage2D")?),
            get_tex_image: std::mem::transmute::<usize, _>(sym(c"glGetTexImage")?),
            get_tex_level_parameteriv: std::mem::transmute::<usize, _>(sym(c"glGetTexLevelParameteriv")?),
        };
        Some(gl)
    })
    .as_ref()
}

const GL_COPY_READ_BUFFER: u32 = 0x8F36;
const GL_COPY_WRITE_BUFFER: u32 = 0x8F37;
const GL_DYNAMIC_DRAW: u32 = 0x88E8;
const GL_DEPTH_FUNC: u32 = 0x0B74;
const GL_UNSIGNED_SHORT: u32 = 0x1403;
const GL_UNSIGNED_INT: u32 = 0x1405;

const GL_LEQUAL: u32 = 0x0203;

/// Why a mesh's triangles could not be read (first few logged with the mesh's raw fields).
fn readback_fail(mesh: usize, why: &str) -> Option<Arc<Vec<crate::voxel::TriVoxels>>> {
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if N.fetch_add(1, Ordering::Relaxed) < 6 {
        let raw: Vec<String> = if readable(mesh + 0x20, 0x50) {
            (0..0x50).step_by(4).map(|o| format!("+{:#x}={:#x}", 0x20 + o, unsafe { read_u32_at(mesh + 0x20 + o) })).collect()
        } else {
            vec!["unreadable".into()]
        };
        log_line(&format!("paint: mesh {mesh:#x} not read back: {why}; {}", raw.join(" ")));
    }
    None
}

/// Reads the mesh's vertices and indices (CPU copy if the game kept one, else from GL, once per
/// mesh) and maps triangles to voxels.
unsafe fn mesh_tris(gl: Option<&Gl>, mesh: usize, ibo: u32) -> Option<Arc<Vec<crate::voxel::TriVoxels>>> {
    let u = |o: usize| read_u32_at(mesh + o);
    let icount_now = u(MESH_ICOUNT);
    if let Some((i, n, t)) = CACHE.with(|c| c.borrow().tris.get(&mesh).cloned()) {
        if i == ibo && n == icount_now {
            return Some(t);
        }
    }
    let (vcount, stride, icount) = (u(MESH_VCOUNT), u(MESH_STRIDE), icount_now);
    if stride != 28 || vcount == 0 || vcount > 65536 || icount == 0 || icount > 3 << 20 {
        return readback_fail(mesh, &format!("counts v={vcount} stride={stride} i={icount}"));
    }
    let mut verts = vec![0u8; vcount as usize * 28];
    let mut idx = vec![0u16; icount as usize];
    let (cpu_v, cpu_i) = (read_usize_at(mesh + 0x28), read_usize_at(mesh + 0x38));
    if cpu_v >= PTR_MIN && cpu_i >= PTR_MIN && readable(cpu_v, verts.len()) && readable(cpu_i, idx.len() * 2) {
        std::ptr::copy_nonoverlapping(cpu_v as *const u8, verts.as_mut_ptr(), verts.len());
        std::ptr::copy_nonoverlapping(cpu_i as *const u16, idx.as_mut_ptr(), idx.len());
    } else {
        let Some(gl) = gl else {
            return readback_fail(mesh, "GL entry points missing (glBindBuffer/glGetBufferSubData)");
        };
        let vbo = u(MESH_VBO);
        if vbo == 0 {
            return readback_fail(mesh, "no VBO id");
        }
        (gl.bind_buffer)(GL_COPY_READ_BUFFER, vbo);
        (gl.get_buffer_sub_data)(GL_COPY_READ_BUFFER, 0, verts.len() as isize, verts.as_mut_ptr().cast());
        (gl.bind_buffer)(GL_COPY_READ_BUFFER, ibo);
        (gl.get_buffer_sub_data)(GL_COPY_READ_BUFFER, 0, idx.len() as isize * 2, idx.as_mut_ptr().cast());
        (gl.bind_buffer)(GL_COPY_READ_BUFFER, 0);
    }
    let tris = Arc::new(triangle_voxels(&verts, 28, &idx));
    CACHE.with(|c| c.borrow_mut().tris.insert(mesh, (ibo, icount_now, tris.clone())));
    Some(tris)
}

/// Shadow-map depth pass (`0x92B1F0`): applies the exact same shadow VBO/IBO and sub-grid `ride`
/// matrix as `chunk_draw_detour` so flexed wings never self-shadow against their unbent shadow map.
pub unsafe extern "system" fn depth_draw_detour(a1: usize, mesh: usize, first: u32, count: u32, m: *const f32) {
    let Some(&orig) = ORIGINAL_DEPTH.get() else { return };
    let mut mesh_copy = [0u32; 28];
    let m_buf;
    let (mut mesh_arg, mut first_arg, mut count_arg, mut m_arg) = (mesh, first, count, m);
    if !crate::editor::editor_active() && !crate::unload::STOP.load(Ordering::Relaxed) && mesh >= PTR_MIN && FLEX_ACTIVE.load(Ordering::Relaxed) {
        if let Ok(Some((shadow, ride))) = std::panic::catch_unwind(|| prepare_flex(mesh, first, count)) {
            if let Some(sh) = shadow {
                for (k, slot) in mesh_copy.iter_mut().enumerate() {
                    *slot = read_u32_at(mesh + k * 4);
                }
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
    }
    orig(a1, mesh_arg, first_arg, count_arg, m_arg);
}

#[allow(clippy::too_many_arguments)]
pub unsafe extern "system" fn chunk_draw_detour(
    a1: usize,
    mesh: usize,
    first: u32,
    count: u32,
    m: *const f32,
    mp: *const f32,
    mn: *const f32,
    light: f32,
    c1: u32,
    c2: u32,
    c3: u32,
    preview: u8,
    force: u8,
    no_replace: u8,
    a15: usize,
    wire: u8,
) {
    let Some(&orig) = ORIGINAL.get() else { return };
    // A tinted moving mesh (`class_draw`): its colour, forced over the texture.
    if c1 == c2 && c2 == c3 && c1 & 0xFF00_0000 == TINT_MARK {
        let c = c1 | 0xFF00_0000;
        return orig(a1, mesh, first, count, m, mp, mn, light, c, c, c, preview, 1, no_replace, a15, wire);
    }
    // Flight-only wing flex: plugin-owned shadow VBO (+ optional subdivided shadow IBO for smooth
    // curved greedy-meshed quads) + sub-grid mat_world riding. Workbench clears shadow buffers.
    let mut mesh_copy = [0u32; 28];
    let (m_buf, mp_buf, mn_buf);
    let (mut mesh_arg, mut first_arg, mut count_arg, mut m_arg, mut mp_arg, mut mn_arg) = (mesh, first, count, m, mp, mn);
    if crate::editor::editor_active() || crate::unload::STOP.load(Ordering::Relaxed) {
        clear_flex_cache();
    } else if mesh >= PTR_MIN && FLEX_ACTIVE.load(Ordering::Relaxed) {
        if let Ok(Some((shadow, ride))) = std::panic::catch_unwind(|| prepare_flex(mesh, first, count)) {
            if let Some(sh) = shadow {
                for (k, slot) in mesh_copy.iter_mut().enumerate() {
                    *slot = read_u32_at(mesh + k * 4);
                }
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
                if !mp.is_null() {
                    mp_buf = mul_mat4(&mp.cast::<[f32; 16]>().read_unaligned(), &t);
                    mp_arg = mp_buf.as_ptr();
                }
                if !mn.is_null() {
                    mn_buf = mul_mat4(&mn.cast::<[f32; 16]>().read_unaligned(), &t);
                    mn_arg = mn_buf.as_ptr();
                }
            }
        }
    }
    // `wire` != 0 (the workbench block grid on): this call draws the triangles, then the same
    // triangles again as black lines. The paint below passes it on, so the lines stay on top.
    orig(a1, mesh_arg, first_arg, count_arg, m_arg, mp_arg, mn_arg, light, c1, c2, c3, preview, force, no_replace, a15, wire);
    if mesh < PTR_MIN {
        return;
    }
    // The game just drew from this mesh, so its fields are readable.
    let ibo = read_u32_at(mesh + MESH_IBO);
    let (w, b) = ((ibo as usize >> 6) & 63, 1u64 << (ibo & 63));
    let (in_bench, in_flight) = (IBO_BITS[0][w].load(Ordering::Relaxed) & b != 0, IBO_BITS[1][w].load(Ordering::Relaxed) & b != 0);
    if !in_bench && !in_flight {
        return;
    }
    // Workbench: any view of the editor vehicle's meshes. Flight: main view only, F9 open.
    // The editor must still be ticking: its meshes' GL ids are recycled once it closes.
    let bench = in_bench && WORKBENCH_ACTIVE.load(Ordering::Relaxed) && crate::editor::editor_active();
    let flight = in_flight
        && FLIGHT_ACTIVE.load(Ordering::Relaxed)
        && flight_shown()
        && MAIN.with(|v| v.get());
    if !bench && !flight {
        return;
    }
    let _ = std::panic::catch_unwind(|| paint(orig, bench, flight, a1, mesh, first, count, m, mp, mn, light, c1, c2, c3, preview, force, no_replace, a15, wire));
}

fn log_once_gl() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| log_line("paint: GL entry points missing (opengl32 / wglGetProcAddress)"));
}

/// Every 5 s while painting is wanted: where the pipeline stops.
fn diag() {
    let now = crate::editor::now_ms();
    let last = LAST_DIAG.load(Ordering::Relaxed);
    if now.saturating_sub(last) < 5000 || LAST_DIAG.compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed).is_err() {
        return;
    }
    log_line(&format!(
        "paint: target hits {} no-readback {} painted {}, run rebuilds {} ms (worst frame {} ms)",
        N_HIT.swap(0, Ordering::Relaxed),
        N_NO_TRIS.swap(0, Ordering::Relaxed),
        N_PAINTED.swap(0, Ordering::Relaxed),
        RUNS_US.swap(0, Ordering::Relaxed) / 1000,
        RUNS_MAX_US.swap(0, Ordering::Relaxed) / 1000
    ));
}

#[allow(clippy::too_many_arguments)]
unsafe fn paint(
    orig: ChunkDraw,
    bench: bool,
    flight: bool,
    a1: usize,
    mesh: usize,
    first: u32,
    count: u32,
    m: *const f32,
    mp: *const f32,
    mn: *const f32,
    light: f32,
    c1: u32,
    c2: u32,
    c3: u32,
    preview: u8,
    force: u8,
    no_replace: u8,
    a15: usize,
    wire: u8,
) {
    let ibo = read_u32_at(mesh + MESH_IBO);
    let look = |src: &Mutex<Source>| src.lock().ok().and_then(|s| Some((s.version, s.map.as_ref()?.get(&ibo)?.clone())));
    // The workbench colours list the unpainted parts' cells too (colour 0), so corners may fill in.
    let Some((version, set, corners)) =
        bench.then(|| look(&WORKBENCH)).flatten().map(|(v, s)| (v, s, true)).or_else(|| flight.then(|| look(&FLIGHT)).flatten().map(|(v, s)| (v, s, false)))
    else {
        return;
    };
    N_HIT.fetch_add(1, Ordering::Relaxed);
    let gl = gl();
    if gl.is_none() {
        log_once_gl();
    }
    let Some(tris) = mesh_tris(gl, mesh, ibo) else {
        N_NO_TRIS.fetch_add(1, Ordering::Relaxed);
        return;
    };
    let count = if count == 0 { tris.len() as u32 * 3 } else { count };
    let key = (mesh, first, count);
    let runs = match CACHE.with(|c| c.borrow().runs.get(&key).cloned()) {
        Some((v, r)) if v == version => r,
        Some((_, r)) if FRAME_REBUILD_US.load(Ordering::Relaxed) >= REBUILD_BUDGET_US => r,
        _ => {
            let t0 = std::time::Instant::now();
            let r = Arc::new(groups(colour_runs(&tris, first, count, &set, corners)));
            let us = t0.elapsed().as_micros() as u64;
            RUNS_US.fetch_add(us, Ordering::Relaxed);
            FRAME_REBUILD_US.fetch_add(us, Ordering::Relaxed);
            CACHE.with(|c| {
                let mut c = c.borrow_mut();
                if c.runs.len() > 4096 {
                    c.runs.clear();
                }
                if c.tris.len() > 1024 {
                    c.tris.clear();
                }
                c.runs.insert(key, (version, r.clone()));
                if c.logged.insert(ibo) && c.logged.len() <= 16 {
                    // Frame check: the stalled voxels should fall inside this mesh's voxel box.
                    let ok = tris.iter().map(|t| &t[0]).filter(|v| v[0] != i32::MIN);
                    let (lo, hi) = ok.fold(([i32::MAX; 3], [i32::MIN; 3]), |(lo, hi), v| {
                        (std::array::from_fn(|k| lo[k].min(v[k])), std::array::from_fn(|k| hi[k].max(v[k])))
                    });
                    let (slo, shi) = set.keys().fold(([i32::MAX; 3], [i32::MIN; 3]), |(lo, hi), v| {
                        (std::array::from_fn(|k| lo[k].min(v[k])), std::array::from_fn(|k| hi[k].max(v[k])))
                    });
                    let hit: HashSet<[i32; 3]> = tris.iter().map(|t| t[0]).filter(|v| set.get(v).is_some_and(|&c| c != 0)).collect();
                    log_line(&format!(
                        "paint: ibo {ibo}: {} tris, voxels {lo:?}..{hi:?}; body painted {} voxels {slo:?}..{shi:?}; {} found in this mesh, {} runs",
                        tris.len(),
                        set.len(),
                        hit.len(),
                        r.iter().map(|g| g.firsts.len()).sum::<usize>()
                    ));
                }
            });
            r
        }
    };
    if runs.is_empty() {
        return;
    }
    // Batched, a mesh costs a draw per colour whatever its run count; one by one, runs are rationed.
    // `wire` makes the game draw twice per call, and only the first would take the batch.
    let batched = wire == 0 && ORIGINAL_DRAW_ELEMENTS.get().is_some();
    let total: usize = runs.iter().map(|g| g.firsts.len()).sum();
    if !(batched && BATCH_OK.load(Ordering::Relaxed)) && FRAME_RUNS.fetch_add(total as u32, Ordering::Relaxed) >= MAX_RUNS_PER_FRAME {
        return;
    }
    let Some(gl) = gl else { return };
    let mut prev = 0i32;
    (gl.get_integerv)(GL_DEPTH_FUNC, &mut prev);
    // Same program and inputs give identical depth: LEQUAL lets the red pass over the game's own draw.
    (gl.depth_func)(GL_LEQUAL);
    N_PAINTED.fetch_add(1, Ordering::Relaxed);
    for g in runs.iter() {
        let draw = |f: u32, n: i32| {
            if g.col == 0 {
                // Grid lines: drawn as the game did, over the paint.
                orig(a1, mesh, f, n as u32, m, mp, mn, light, c1, c2, c3, preview, force, no_replace, a15, wire);
            } else {
                orig(a1, mesh, f, n as u32, m, mp, mn, light, g.col, c2, c3, preview, 1, no_replace, a15, wire);
            }
        };
        let mut from = 0;
        if batched && g.firsts.len() > 1 && BATCH_OK.load(Ordering::Relaxed) {
            MULTI.with(|q| q.set((g.firsts.as_ptr(), g.counts.as_ptr(), g.firsts.len())));
            draw(g.firsts[0], g.counts[0]);
            if MULTI.with(|q| q.replace(NO_MULTI)).2 == 0 {
                continue;
            }
            // The game's draw did not go through glDrawElements: only the first run was drawn.
            BATCH_OK.store(false, Ordering::Relaxed);
            log_line("paint: batched draw did not reach glDrawElements; drawing runs one by one");
            from = 1;
        }
        for i in from..g.firsts.len() {
            draw(g.firsts[i], g.counts[i]);
        }
    }
    (gl.depth_func)(prev as u32);
}

// ---------------------------------------------------------------------------------------------
// Wing flexibility visual deformation (plugin-owned shadow VBO + exact voxel mask + sub-grid ride)
// ---------------------------------------------------------------------------------------------

/// One flexible wing panel in Stormworks body-local vertex space (metres = voxel * 0.25).
#[derive(Clone, Debug)]
pub struct FlexWing {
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
    /// plus previous physics tick values for smooth sub-frame render interpolation.
    pub prev_tip_h: f32,
    pub prev_tip_alpha: f32,
    pub tip_h: f32,
    pub tip_alpha: f32,
}

/// Published per-body wing-flex data: optional rigid ride matrix for sub-grids + body's own wings.
#[derive(Clone, Debug)]
pub struct FlexBody {
    pub geom_key: u64,
    /// Previous and current column-major 4×4 local delta matrices for smooth sub-frame sub-grid riding.
    pub prev_ride: Option<[f32; 16]>,
    pub ride: Option<[f32; 16]>,
    pub wings: Arc<Vec<FlexWing>>,
}

struct FlexSource {
    version: u64,
    tick_time: Option<std::time::Instant>,
    tick_dt: f32,
    map: Option<HashMap<u32, FlexBody>>,
}

static FLEX_STATE: Mutex<FlexSource> = Mutex::new(FlexSource { version: 0, tick_time: None, tick_dt: 1.0 / 60.0, map: None });
static FLEX_ACTIVE: AtomicBool = AtomicBool::new(false);
static FLEX_VERSION: AtomicU64 = AtomicU64::new(0);
static FLEX_IBO_BITS: [AtomicU64; 64] = [const { AtomicU64::new(0) }; 64];

/// Game thread: publish live wing-flex states per body pointer (empty map disables flex).
pub fn publish_flex(body_flex: HashMap<usize, FlexBody>) {
    let mut map: HashMap<u32, FlexBody> = HashMap::new();
    let mut words = [0u64; 64];
    for (body, fb) in body_flex {
        if body < PTR_MIN || (fb.wings.is_empty() && fb.ride.is_none()) {
            continue;
        }
        for ibo in unsafe { body_ibos(body) } {
            words[(ibo as usize >> 6) & 63] |= 1u64 << (ibo & 63);
            map.insert(ibo, fb.clone());
        }
    }
    for (w, v) in FLEX_IBO_BITS.iter().zip(words) {
        w.store(v, Ordering::Relaxed);
    }
    let active = !map.is_empty();
    let now = std::time::Instant::now();
    let mut st = FLEX_STATE.lock().unwrap_or_else(|p| p.into_inner());
    if let Some(prev) = st.tick_time {
        let dt = now.duration_since(prev).as_secs_f32();
        if dt > 0.004 && dt < 0.05 {
            st.tick_dt = st.tick_dt * 0.8 + dt * 0.2;
        }
    }
    st.tick_time = Some(now);
    st.version = FLEX_VERSION.fetch_add(1, Ordering::Relaxed) + 1;
    st.map = active.then_some(map);
    FLEX_ACTIVE.store(active, Ordering::Relaxed);
}

#[derive(Clone, Copy)]
struct VertBind {
    vert_idx: u32,
    wing_idx: u16,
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
    last_version: u64,
    last_alpha_q: u16,
    shadow_vbo: u32,
    shadow_ibo: u32,
    sub_icount: u32,
    /// Maps each original triangle index `t` -> starting index in `shadow_ibo` (len = orig_tris + 1).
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
}

unsafe fn delete_shadow(gl: &Gl, sm: &ShadowMesh) {
    if sm.shadow_vbo != 0 {
        (gl.delete_buffers)(1, &sm.shadow_vbo);
    }
    if sm.shadow_ibo != 0 {
        (gl.delete_buffers)(1, &sm.shadow_ibo);
    }
}

unsafe fn clear_flex_cache() {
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

        // Find if this triangle spans > 1 voxel along a flexing wing's span axis.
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
                return None; // hit u16 vertex limit: safely fall back to un-subdivided mesh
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

fn build_bindings(base_verts: &[u8], vcount: usize, wings: &[FlexWing]) -> (Vec<VertBind>, usize, usize) {
    let mut bindings = Vec::new();
    let mut min_v = usize::MAX;
    let mut max_v = 0usize;
    for vi in 0..vcount {
        let p = read_f3(base_verts, vi * 28);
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
            min_v = min_v.min(vi);
            max_v = max_v.max(vi);
            bindings.push(VertBind { vert_idx: vi as u32, wing_idx: wi as u16 });
        }
    }
    (bindings, min_v, max_v)
}

fn deform_verts(base: &[u8], work: &mut [u8], bindings: &[VertBind], wings: &[FlexWing], alpha: f32) {
    for b in bindings {
        let Some(w) = wings.get(b.wing_idx as usize) else { continue };
        let off = b.vert_idx as usize * 28;
        let p = read_f3(base, off);
        let nrm = read_f3(base, off + 16);

        let tip_h = w.prev_tip_h + (w.tip_h - w.prev_tip_h) * alpha;
        let tip_alpha = w.prev_tip_alpha + (w.tip_alpha - w.prev_tip_alpha) * alpha;
        let s_rel = (dot3(p, w.e_s) - w.s_root).max(0.0);
        let eta_raw = s_rel / w.span.max(0.25);
        // Swept elastic axis: rotate each spanwise station around its OWN local 40%-chord spar
        // so swept wings bend in one clean cantilever arch instead of an S-wave along the span.
        let du = dot3(p, w.e_u) - (w.ea_u - s_rel * w.ea_sweep);
        let dn = dot3(p, w.e_n) - w.n_mid;
        // True Euler-Bernoulli distributed-load cantilever beam mode shape:
        // φ(η) = (6η² − 4η³ + η⁴)/3, φ'(η) = 4η(3 − 3η + η²)/3 for η ∈ [0, 1].
        // Past η = 1 (e.g. a follower strip slightly overhanging the parent span), extend smoothly
        // along the zero-curvature tip tangent: φ(η) = 1 + (4/3)(η − 1), φ'(η) = 4/3, θ = tip_alpha.
        let (phi_h, dphi_h, theta) = if eta_raw <= 1.0 {
            let e2 = eta_raw * eta_raw;
            (
                e2 * (6.0 - 4.0 * eta_raw + e2) / 3.0,
                (4.0 / 3.0) * eta_raw * (3.0 - 3.0 * eta_raw + e2),
                eta_raw * tip_alpha,
            )
        } else {
            (1.0 + (4.0 / 3.0) * (eta_raw - 1.0), 4.0 / 3.0, tip_alpha)
        };
        let (st, ct) = theta.sin_cos();

        let du_new = du * ct - dn * st;
        let dn_new = du * st + dn * ct;
        let d_u = du_new - du;
        let d_n = (dn_new - dn) + phi_h * tip_h;

        let p_new = [
            p[0] + w.e_u[0] * d_u + w.e_n[0] * d_n,
            p[1] + w.e_u[1] * d_u + w.e_n[1] * d_n,
            p[2] + w.e_u[2] * d_u + w.e_n[2] * d_n,
        ];
        write_f3(work, off, p_new);

        let nu = dot3(nrm, w.e_u);
        let nn = dot3(nrm, w.e_n);
        let ns = dot3(nrm, w.e_s);
        let nu1 = nu * ct - nn * st;
        let nn1 = nu * st + nn * ct;
        let (sb, cb) = (dphi_h * tip_h / w.span.max(0.25)).atan().sin_cos();
        let ns2 = ns * cb - nn1 * sb;
        let nn2 = ns * sb + nn1 * cb;
        let nx = w.e_u[0] * nu1 + w.e_n[0] * nn2 + w.e_s[0] * ns2;
        let ny = w.e_u[1] * nu1 + w.e_n[1] * nn2 + w.e_s[1] * ns2;
        let nz = w.e_u[2] * nu1 + w.e_n[2] * nn2 + w.e_s[2] * ns2;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        let n_new = if len > 1e-6 { [nx / len, ny / len, nz / len] } else { nrm };
        write_f3(work, off + 16, n_new);
    }
}

/// Build (or rebuild) the shadow VBO/IBO and vertex bindings for `sm` from `sm.orig_verts`/`orig_idx`.
unsafe fn rebuild_shadow(gl: &Gl, sm: &mut ShadowMesh, wings: &[FlexWing], geom_key: u64) {
    delete_shadow(gl, sm);
    sm.shadow_vbo = 0;
    sm.shadow_ibo = 0;
    sm.sub_icount = 0;
    sm.tri_start.clear();

    if let Some((sub_v, sub_i, tri_start)) = subdivide_wing_mesh(&sm.orig_verts, &sm.orig_idx, wings) {
        let (bindings, min_v, max_v) = build_bindings(&sub_v, sub_v.len() / 28, wings);
        sm.base_verts = sub_v;
        sm.bindings = bindings;
        sm.min_v = min_v;
        sm.max_v = max_v;
        sm.tri_start = tri_start;
        sm.sub_icount = sub_i.len() as u32;
        if !sm.bindings.is_empty() {
            let mut bufs = [0u32; 2];
            (gl.gen_buffers)(2, bufs.as_mut_ptr());
            if bufs[0] != 0 && bufs[1] != 0 {
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, bufs[0]);
                (gl.buffer_data)(GL_COPY_WRITE_BUFFER, sm.base_verts.len() as isize, sm.base_verts.as_ptr().cast(), GL_DYNAMIC_DRAW);
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, bufs[1]);
                (gl.buffer_data)(GL_COPY_WRITE_BUFFER, (sub_i.len() * 2) as isize, sub_i.as_ptr().cast(), GL_DYNAMIC_DRAW);
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
                sm.shadow_vbo = bufs[0];
                sm.shadow_ibo = bufs[1];
                sm.work_verts = sm.base_verts.clone();
            } else {
                (gl.delete_buffers)(2, bufs.as_ptr());
            }
        }
    } else {
        let (bindings, min_v, max_v) = build_bindings(&sm.orig_verts, sm.orig_verts.len() / 28, wings);
        sm.base_verts = sm.orig_verts.clone();
        sm.bindings = bindings;
        sm.min_v = min_v;
        sm.max_v = max_v;
        if !sm.bindings.is_empty() {
            let mut svbo = 0u32;
            (gl.gen_buffers)(1, &mut svbo);
            if svbo != 0 {
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, svbo);
                (gl.buffer_data)(GL_COPY_WRITE_BUFFER, sm.base_verts.len() as isize, sm.base_verts.as_ptr().cast(), GL_DYNAMIC_DRAW);
                (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
                sm.shadow_vbo = svbo;
                sm.work_verts = sm.base_verts.clone();
            }
        }
    }
    sm.geom_key = geom_key;
    sm.last_version = 0;
}

/// Returns `Some((optional_shadow_draw, optional_ride_mat4))` when this chunk has active wing flex.
/// Never modifies Stormworks' own VBO, IBO, or mesh struct.
unsafe fn prepare_flex(mesh: usize, first: u32, count: u32) -> Option<(Option<ShadowDraw>, Option<[f32; 16]>)> {
    let ibo = read_u32_at(mesh + MESH_IBO);
    let orig_vbo = read_u32_at(mesh + MESH_VBO);
    if orig_vbo == 0 || ibo == 0 {
        return None;
    }
    let (w, bit) = ((ibo as usize >> 6) & 63, 1u64 << (ibo & 63));
    if FLEX_IBO_BITS[w].load(Ordering::Relaxed) & bit == 0 {
        return None;
    }
    let (version, alpha, fb) = FLEX_STATE.lock().ok().and_then(|s| {
        let fb = s.map.as_ref()?.get(&ibo)?.clone();
        let alpha = s.tick_time.map_or(1.0, |t| (t.elapsed().as_secs_f32() / s.tick_dt.max(0.004)).clamp(0.0, 1.0));
        Some((s.version, alpha, fb))
    })?;
    let interp_ride = match (fb.prev_ride, fb.ride) {
        (Some(pr), Some(cr)) => Some(std::array::from_fn(|k| pr[k] + (cr[k] - pr[k]) * alpha)),
        (_, r) => r,
    };
    let alpha_q = (alpha * 255.0).round() as u16;
    if fb.wings.is_empty() {
        return interp_ride.map(|r| (None, Some(r)));
    }
    let (vcount, stride, icount) = (read_u32_at(mesh + MESH_VCOUNT), read_u32_at(mesh + MESH_STRIDE), read_u32_at(mesh + MESH_ICOUNT));
    if stride != 28 || vcount == 0 || vcount > 65536 || icount == 0 || icount > (3 << 20) {
        return interp_ride.map(|r| (None, Some(r)));
    }
    let gl = gl()?;

    let shadow = SHADOW_CACHE.with(|sc| {
        let mut sc = sc.borrow_mut();
        if sc.len() > 512 {
            for sm in sc.values() {
                delete_shadow(gl, sm);
            }
            sc.clear();
        }
        let key = (mesh, orig_vbo);
        let need_init = sc.get(&key).is_none_or(|sm| sm.vcount != vcount || sm.icount != icount || sm.vbo != orig_vbo);
        if need_init {
            if let Some(old) = sc.remove(&key) {
                delete_shadow(gl, &old);
            }
            let v_bytes = vcount as usize * 28;
            let mut orig_verts = vec![0u8; v_bytes];
            let mut orig_idx = vec![0u16; icount as usize];
            // Read rest geometry strictly from Stormworks' GPU VBO/IBO (never mesh+0x28).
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
                last_version: 0,
                last_alpha_q: u16::MAX,
                shadow_vbo: 0,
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
        }
        let sm = sc.get_mut(&key)?;
        if sm.geom_key != fb.geom_key {
            rebuild_shadow(gl, sm, &fb.wings, fb.geom_key);
        }
        if sm.shadow_vbo == 0 || sm.bindings.is_empty() {
            return None;
        }
        if sm.last_version != version || sm.last_alpha_q != alpha_q {
            deform_verts(&sm.base_verts, &mut sm.work_verts, &sm.bindings, &fb.wings, alpha);
            let start = sm.min_v * 28;
            let len = (sm.max_v - sm.min_v + 1) * 28;
            (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, sm.shadow_vbo);
            (gl.buffer_sub_data)(GL_COPY_WRITE_BUFFER, start as isize, len as isize, sm.work_verts[start..].as_ptr().cast());
            (gl.bind_buffer)(GL_COPY_WRITE_BUFFER, 0);
            sm.last_version = version;
            sm.last_alpha_q = alpha_q;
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
        Some(ShadowDraw { vbo: sm.shadow_vbo, ibo: ibo_info })
    });

    if shadow.is_some() || interp_ride.is_some() {
        Some((shadow, interp_ride))
    } else {
        None
    }
}

#[cfg(test)]
mod flex_tests {
    use super::*;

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
        // One greedy-meshed 8-voxel-long quad (2 triangles) from x=0.125 to x=2.125.
        let mut verts = Vec::new();
        verts.extend_from_slice(&make_vert([0.125, 0.125, -0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([2.125, 0.125, -0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([2.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        verts.extend_from_slice(&make_vert([0.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        let idx = [0u16, 1, 2, 0, 2, 3];

        let (sub_v, sub_i, tri_start) = subdivide_wing_mesh(&verts, &idx, &[wing.clone()]).expect("long quad must subdivide");
        assert_eq!(tri_start.len(), 3);
        assert!(sub_i.len() >= 16 * 3, "8-voxel quad should split into >=16 triangles, got {}", sub_i.len() / 3);

        // Position-only binding: two vertices at the same 3D corner with opposite normals must bind identically.
        let mut corner_pair = Vec::new();
        corner_pair.extend_from_slice(&make_vert([1.125, 0.125, 0.125], [0.0, 1.0, 0.0]));
        corner_pair.extend_from_slice(&make_vert([1.125, 0.125, 0.125], [0.0, 0.0, 1.0]));
        let (binds, _, _) = build_bindings(&corner_pair, 2, &[wing.clone()]);
        assert_eq!(binds.len(), 2, "both unshared faces at the same corner must bind");
        assert_eq!(binds[0].wing_idx, binds[1].wing_idx);

        let mut work = sub_v.clone();
        let (sb, _, _) = build_bindings(&sub_v, sub_v.len() / 28, &[wing.clone()]);
        deform_verts(&sub_v, &mut work, &sb, &[wing], 1.0);
        // Mid-span vertices (x ≈ 1.125, eta = 0.5) follow true cantilever φ(0.5) = 0.354 * 0.2 ≈ 0.0708 m.
        let mid_y = (0..work.len() / 28)
            .map(|vi| read_f3(&work, vi * 28))
            .find(|p| (p[0] - 1.125).abs() < 0.02)
            .expect("should have subdivided vertex at x=1.125")[1];
        assert!((mid_y - (0.125 + 0.0708)).abs() < 0.015, "mid-span should follow cantilever curve: y={mid_y}");
    }
}
