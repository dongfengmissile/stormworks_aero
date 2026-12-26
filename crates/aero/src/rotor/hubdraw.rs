//! Modelled rotor heads and blades drawn in game (docs/HUB_MODELS.md, "In game"). A flown rotor
//! part with a head (`hubmodel::Look::of` its hub type and blade count) draws its kit instead of
//! the game's hub and blades: `blur::draw_detour` runs the part's draw inside `headed`, which
//! sets the head and its inputs for this draw; `blur::mesh0_detour` (the hub, once per draw and
//! blur copy) calls `draw_hub`, which poses the kit at the hub's azimuth and draws every piece and
//! blade through `draw_def_mesh1` with a stand-in definition (`bentblades::with_variant`), and
//! `blur::mesh1_detour` drops the game's blades (still reading their angles back for the cyclic
//! fit). The blur sorts the kit's items as it does the game's: pieces on a blade and the blades
//! go to the blur copies (`holds_blade`), the rest stays sharp.
//!
//! Each piece and the blade at every bend level is a mesh of its own, loaded on the draw thread
//! (the update thread, which also pushes the sim's resource events onto the same queue, so it is
//! the queue's producer) the first time a part draws with that kit; the game's meshes are drawn
//! until all of them are on the GPU. Kits are per definition, look, blade count, blade length,
//! width and mast tilt. A mirrored part (`def+0x40`) draws the same kit mirrored as a whole: the
//! game puts its mirror matrix S in front of every matrix it is given, so a piece at `xf` in the
//! kit goes in as S·xf·S·part (`placed`), and what the kit reads off the part (hub azimuth, bar,
//! cyclic) is taken in the mirrored frame.
//!
//! The coaxial bases' dummy swashplate (rods and plates above the gearbox) is cut out of their
//! `mesh_data` when the definition loads (`strip_base`): the game bakes that mesh into the body's
//! chunk meshes from its CPU copy (knowledge/rendering.md, "mesh_data bake"), so a draw hook cannot
//! hide it. A coaxial part without a head draws the cut-out remainder itself, with the hub.
//!
//! The game's meshes wind their triangles clockwise seen from outside (normals out), the other way
//! from the kit's: every mesh loaded here is rewound (`game_winding`).

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard};
use std::time::Instant;

use crate::rotor::bentblades::{load_block, loader_ok, read_mesh, uploaded, with_variant, OBJ_EVQ, OBJ_HOLDER};
use crate::rotor::bladebend::{self, Mesh, Sub, Vert};
use crate::rotor::hubmodel::{self, m::*, part::Part, shape, Input, Kit, Look, Piece};
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::offsets::*;

const OFF_DEF_MESH_DATA: usize = 0x3A0;
const OFF_DEF_MESH0: usize = 0x4E0;
const OFF_VARIANT_MIRROR: usize = 0x7B0;
const OFF_DEF_MESH_DATA_NAME: usize = 0x760;
/// Blade bend levels, degrees (tip above the unbent blade seen from the hub); the rest of a
/// blade's bend turns it at the hub (`bentblades`, the same).
const LEVEL_LO: f64 = -6.0;
const LEVEL_HI: f64 = 18.0;
/// Stabilizer bar of a head the flight model doesn't fly: the dampers pull it to the shaft with the
/// flown bar's time constant (`stabbar`).
const BAR_TAU: f64 = crate::rotor::stabbar::TAU;

struct Obj {
    block: usize,
    ready: AtomicBool,
}

impl Obj {
    unsafe fn load(m: &Mesh, evq: usize) -> Option<Obj> {
        let file = bladebend::write(m)?;
        Some(Obj { block: load_block(&file, evq), ready: AtomicBool::new(false) })
    }
    unsafe fn ready(&self) -> bool {
        if !self.ready.load(Ordering::Relaxed) {
            if !uploaded(self.block + OFF_DEF_MESH1) {
                return false;
            }
            self.ready.store(true, Ordering::Relaxed);
        }
        true
    }
    unsafe fn holder(&self) -> usize {
        read_usize_at(self.block + OFF_DEF_MESH1 + OBJ_HOLDER)
    }
}

struct Head {
    /// Its base definition and the world's resource queue it was loaded on.
    base: usize,
    evq: usize,
    kit: Kit,
    /// One per kit mesh; None for an empty one (e.g. a spider a layout does not use).
    pieces: Vec<Option<Obj>>,
    /// Pieces that ride a blade (blurred with it).
    rides: Vec<bool>,
    /// The blade at each bend level: tip angle (rad), mesh and its centreline for the blur.
    levels: Vec<(f64, Obj, Arc<bladebend::Bend>)>,
    /// Disc colour profile built from the custom blade mesh so blurred discs use its paint slots.
    disc: Option<Arc<crate::rotor::blur::DiscShape>>,
    ready: AtomicBool,
    /// When it was loaded and on which thread; whether a slow upload was reported.
    born: Instant,
    thread: u32,
    late: AtomicBool,
}

impl Head {
    unsafe fn ready(&self) -> bool {
        if self.ready.load(Ordering::Relaxed) {
            return true;
        }
        if !self.pieces.iter().flatten().all(|o| o.ready()) || !self.levels.iter().all(|l| l.1.ready()) {
            if self.born.elapsed().as_secs_f64() > 3.0 && !self.late.swap(true, Ordering::Relaxed) {
                self.report();
            }
            return false;
        }
        if self.late.load(Ordering::Relaxed) {
            log_line(&format!("rotor head: def {:#x}: uploaded after {:.1} s", self.base, self.born.elapsed().as_secs_f64()));
        }
        let mut h: Vec<usize> = self.pieces.iter().zip(&self.rides).filter(|(_, r)| **r).filter_map(|(o, _)| o.as_ref().map(|o| o.holder())).collect();
        h.extend(self.levels.iter().map(|l| l.1.holder()));
        let mut holders = BLADE_HOLDERS.lock().unwrap_or_else(|p| p.into_inner());
        let list = holders.entry(self.base).or_default();
        for x in h {
            if !list.contains(&x) {
                list.push(x);
            }
        }
        self.ready.store(true, Ordering::Relaxed);
        true
    }
}

impl Head {
    /// Why it is not on the GPU yet: per mesh, the holder, its geometry and the buffers.
    unsafe fn report(&self) {
        let objs: Vec<&Obj> = self.pieces.iter().flatten().chain(self.levels.iter().map(|l| &l.1)).collect();
        let (mut no_h, mut no_g, mut no_buf, mut ok) = (0, 0, 0, 0);
        for o in &objs {
            let h = o.holder();
            if h < PTR_MIN || !readable(h, 16) {
                no_h += 1;
                continue;
            }
            let g = read_usize_at(h + 8);
            if g < PTR_MIN || !readable(g, 0x68) {
                no_g += 1;
            } else if o.ready() {
                ok += 1;
            } else {
                no_buf += 1;
            }
        }
        log_line(&format!(
            "rotor head: def {:#x}: not on the GPU after 3 s ({} meshes: {ok} ready, {no_h} without holder, {no_g} not created, {no_buf} not uploaded); loaded on thread {}, now drawn on thread {}, evq {:#x}",
            self.base,
            objs.len(),
            self.thread,
            thread_id(),
            self.evq
        ));
    }
}

fn thread_id() -> u32 {
    #[cfg(feature = "standalone")]
    unsafe { windows_sys::Win32::System::Threading::GetCurrentThreadId() }
    #[cfg(not(feature = "standalone"))]
    unsafe { stormworks_core::host::win32_min::GetCurrentThreadId() }
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct Key {
    def: usize,
    look: Look,
    blades: u32,
    /// Blade length, width and mast tilt, in hundredths.
    length: i32,
    width: i32,
    tilt: i32,
    /// The top connection shows (`coaxport::keeps_top`): the drive shaft rises to it.
    port: bool,
}

/// Heads by key (None: this one cannot be built), parts by base definition.
static HEADS: LazyLock<Mutex<HashMap<Key, Option<Arc<Head>>>>> = LazyLock::new(Default::default);
/// Aircraft Propellers the workbench drew lately, as drawn, and when: what the paint tool can hit
/// (`paintpick`).
type Paintable = HashMap<usize, (Drawing, f64, Instant)>;
static PAINTABLE: LazyLock<Mutex<Paintable>> = LazyLock::new(Default::default);

fn paintable(c: usize) -> Option<(Drawing, f64)> {
    let m = PAINTABLE.lock().unwrap_or_else(|p| p.into_inner());
    m.get(&c).filter(|e| e.2.elapsed().as_millis() < 1000).map(|e| (e.0.clone(), e.1))
}

/// The Aircraft Propellers drawn in the workbench in the last second.
pub(crate) fn paint_candidates() -> Vec<usize> {
    PAINTABLE.lock().unwrap_or_else(|p| p.into_inner()).iter().filter(|e| e.1 .2.elapsed().as_millis() < 1000).map(|e| *e.0).collect()
}

/// Matches a live painted Aircraft Propeller by its editor `mesh_0` matrix and picks on it.
#[cfg(not(feature = "standalone"))]
pub(crate) fn paint_pick_by_matrix(mesh0: [f64; 16], o: V3, dir: V3) -> Option<Option<(f64, shape::Rgba)>> {
    let comp = {
        let m = PAINTABLE.lock().unwrap_or_else(|p| p.into_inner());
        m.iter()
            .filter(|e| e.1 .2.elapsed().as_millis() < 1000)
            .filter_map(|(&c, (d, _, _))| {
                let drawn = mirrored(&d.pa, d.s);
                let off = (12..15).map(|k| (mesh0[k] - drawn[k]).abs()).fold(0.0, f64::max);
                (off < 0.05).then_some((off, c))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, c)| c)
    }?;
    paint_pick(comp, Some(mesh0), o, dir)
}

/// The nearest hit of a ray (editor world, `dir` unit) on a drawn Aircraft Propeller's pieces,
/// posed as drawn: its distance and the paint marker under it. `mesh0`: the part's mesh_0 matrix
/// (its mirror, then the part); None: the drawn one. None: not a propeller drawn lately.
pub(crate) fn paint_pick(c: usize, mesh0: Option<[f64; 16]>, o: V3, dir: V3) -> Option<Option<(f64, shape::Rgba)>> {
    use crate::rotor::hubmodel::propeller::{PAINT_1, PAINT_2};
    let (d, az) = paintable(c)?;
    let drawn = mirrored(&d.pa, d.s);
    if let Some(m) = mesh0 {
        static ONCE: AtomicBool = AtomicBool::new(false);
        let off = (12..15).map(|k| (m[k] - drawn[k]).abs()).fold(0.0, f64::max);
        if off > 0.01 && !ONCE.swap(true, Ordering::Relaxed) {
            log_line(&format!("paint pick: the editor's mesh_0 matrix is {off:.3} m from the drawn one; spinner clicks outside the part's block may miss"));
        }
    }
    let m = mesh0.unwrap_or(drawn);
    let kit = &d.head.kit;
    let (pose, _) = hubmodel::pose(kit, &Input { azimuth: az, ..d.inp });
    // A layered spiral (`spiralshader`): the paint is the band's, per pixel.
    let layered = kit.meshes.iter().any(|(n, m)| *n == "prop_spinner_accent" && !m.pos.is_empty());
    let mut best: Option<(f64, shape::Rgba)> = None;
    for a in &pose {
        let Piece::Mesh(i) = a.piece else { continue };
        let (name, mesh) = &kit.meshes[i];
        if *name == "prop_spinner_accent" || a.blade.is_some_and(|b| b < 32 && d.active & (1 << b) == 0) {
            continue;
        }
        let w = world(&(d.lean * a.xf), &m);
        let at = |p: [f32; 3]| -> V3 { std::array::from_fn(|j| (0..3).map(|k| p[k] as f64 * w[4 * k + j]).sum::<f64>() + w[12 + j]) };
        let (lo, hi) = mesh.bounds();
        for (k, t) in mesh.pos.as_chunks::<3>().0.iter().enumerate() {
            let Some((dist, u, v)) = ray_triangle(o, dir, [at(t[0]), at(t[1]), at(t[2])]) else { continue };
            if best.is_some_and(|b| b.0 <= dist) {
                continue;
            }
            let col = if layered && *name == "prop_spinner" {
                let p: V3 = std::array::from_fn(|j| (1.0 - u - v) * t[0][j] as f64 + u * t[1][j] as f64 + v * t[2][j] as f64);
                let turn = p[2].atan2(p[0]) / std::f64::consts::TAU;
                if crate::rotor::spiralshader::in_band(turn, (p[1] - lo[1]) / (hi[1] - lo[1]).max(1e-9)) {
                    PAINT_2
                } else {
                    PAINT_1
                }
            } else {
                mesh.col[3 * k]
            };
            best = Some((dist, col));
        }
    }
    Some(best)
}

/// Mesh holders of the heads' blades and the pieces riding them, by base definition: the blur
/// sorts pushed items by them after every part has drawn (`blur::push232_detour`).
static BLADE_HOLDERS: LazyLock<Mutex<HashMap<usize, Vec<usize>>>> = LazyLock::new(Default::default);
/// Coaxial bases cut at load, by base definition.
static STRIPPED: LazyLock<Mutex<HashMap<usize, Arc<Stripped>>>> = LazyLock::new(Default::default);
static PARTS: LazyLock<Mutex<HashMap<usize, Option<Arc<Part>>>>> = LazyLock::new(Default::default);

/// Cap on distinct head variants built per world (`evq`), preventing unbounded GPU/C++ mesh leaks.
const MAX_HEADS_PER_WORLD: usize = 256;
/// Debounce for slider-driven workbench head rebuilds (ms) so dragging a slider builds one head.
const WORKBENCH_DEBOUNCE_MS: u64 = 250;

static WORLD_GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// World reload / scene swap: drop lazily-built per-world heads and thread-local state.
/// (`STRIPPED` and `PARTS` are managed per `def` in `strip_base`, which runs before the first scene tick.)
pub(crate) fn on_world_reset() {
    WORLD_GEN.fetch_add(1, Ordering::Relaxed);
    heads().clear();
    BLADE_HOLDERS.lock().unwrap_or_else(|p| p.into_inner()).clear();
}

fn sync_tls_world() {
    let g = WORLD_GEN.load(Ordering::Relaxed);
    TLS_WORLD_GEN.with(|cur| {
        if cur.get() != g {
            cur.set(g);
            BARS.with(|m| m.borrow_mut().clear());
            WHY.with(|m| m.borrow_mut().clear());
            AZIMUTHS.with(|m| m.borrow_mut().clear());
            PENDING.with(|m| m.borrow_mut().clear());
            LAST_HEAD.with(|m| m.borrow_mut().clear());
        }
    });
}

fn heads() -> MutexGuard<'static, HashMap<Key, Option<Arc<Head>>>> {
    HEADS.lock().unwrap_or_else(|p| p.into_inner())
}

/// A headless cut coaxial part's draw: variant, part matrices, its base.
type Rest = (usize, [f64; 16], [f64; 16], Arc<Stripped>);

struct Stripped {
    /// The base as authored and its `mesh_data` name (`hubmodel::base_fit`).
    base: Mesh,
    name: String,
    /// What was cut out, drawn by parts without a head.
    rest: Obj,
}

/// Flip triangles whose winding agrees with their normals (the kit's way) to the game's way.
fn game_winding(m: &mut Mesh) {
    for t in m.indices.chunks_exact_mut(3) {
        let p: [[f64; 3]; 3] = std::array::from_fn(|k| m.verts[t[k] as usize].pos.map(|c| c as f64));
        let n = (0..3).fold([0.0; 3], |a, k| add(a, m.verts[t[k] as usize].normal.map(|c| c as f64)));
        if dot(cross(sub(p[1], p[0]), sub(p[2], p[0])), n) > 0.0 {
            t.swap(1, 2);
        }
    }
}

/// After a definition loads (`bentblades::finalize_detour`, on the loader thread with its queue):
/// forget what was kept for an earlier definition at this address, and cut a coaxial base's dummy
/// swashplate out of its `mesh_data`.
pub(crate) unsafe fn strip_base(def: usize, evq: usize) {
    STRIPPED.lock().unwrap_or_else(|p| p.into_inner()).remove(&def);
    PARTS.lock().unwrap_or_else(|p| p.into_inner()).remove(&def);
    BLADE_HOLDERS.lock().unwrap_or_else(|p| p.into_inner()).remove(&def);
    heads().retain(|k, _| k.def != def);
    if !readable(def, OFF_DEF_MESH1 + 0xA0) || read_usize_at(def + 0x40) != 0 || evq < PTR_MIN || !loader_ok() {
        return;
    }
    let Some(name) = crate::game::editor::def_string(def, OFF_DEF_MESH_DATA_NAME) else { return };
    let Some(fit) = hubmodel::base_fit(&name) else { return };
    let obj = def + OFF_DEF_MESH_DATA;
    if *(obj as *const u8) != 1 || read_usize_at(obj + 0x28) != evq {
        return;
    }
    let Some(base) = read_mesh(obj) else { return };
    let (Some(kept), Some(rest)) = (hubmodel::strip_base(&base, fit.strip), hubmodel::strip_rest(&base, fit.strip)) else { return };
    let (Some(file), Some(rest)) = (bladebend::write(&kept), Obj::load(&rest, evq)) else { return };
    crate::rotor::bentblades::reload(obj, &file, evq);
    log_line(&format!("rotor head: {name}: dummy swashplate cut from the base ({} of {} triangles left)", kept.indices.len() / 3, base.indices.len() / 3));
    STRIPPED.lock().unwrap_or_else(|p| p.into_inner()).insert(def, Arc::new(Stripped { base, name, rest }));
}

/// Replace `def + OFF_DEF_MESH0` (hub) and `def + OFF_DEF_MESH1` (blade) at definition load time
/// so the placement ghost, editor thumbnails, and pre-world previews show the modelled head.
pub(crate) unsafe fn replace_default_meshes(def: usize, evq: usize) {
    if !readable(def, OFF_DEF_MESH1 + 0xA0)
        || read_usize_at(def + 0x40) != 0
        || read_u32_at(def + OFF_DEF_CLASS) != 2
        || evq < PTR_MIN
        || !loader_ok()
    {
        return;
    }
    let m0 = def + OFF_DEF_MESH0;
    let m1 = def + OFF_DEF_MESH1;
    if *(m0 as *const u8) != 1
        || read_usize_at(m0 + OBJ_EVQ) != evq
        || *(m1 as *const u8) != 1
        || read_usize_at(m1 + OBJ_EVQ) != evq
    {
        return;
    }
    let name = crate::game::editor::def_name(def).unwrap_or_default();
    let prop = crate::marks::aircraft_propeller(&name);
    let tail = crate::marks::tail_rotor(&name);
    let flags = read_u32_at(def + OFF_DEF_PROP_FLAGS);
    if flags & 6 != 0 && !prop && !tail {
        return;
    }
    let Some(info) = crate::rotor::blur::prop_info_sync(def) else { return };
    if info.heavy || (info.airscrew && !prop && !tail) {
        return;
    }
    // Cache the original game meshes in `PARTS` before reloading `mesh_0`/`mesh_1` in place.
    let Some(part) = part_of(def, &info) else { return };
    let blades = if tail { 2usize } else { 3 };
    let look = if prop {
        Look::Propeller(crate::marks::PropStyle::default().look())
    } else if tail {
        Look::Tail(crate::marks::TailStyle::of(None, blades as u32))
    } else {
        Look::of(None, blades as u32)
    };
    let fit = if prop {
        part.prop_fit(blades, 0.5, 1.0)
    } else {
        part.fit(blades, 0.5, 1.0, 0.0, part.stripped.is_some(), false)
    };
    let Some(fit) = fit else { return };
    let kit = hubmodel::build(look, fit.clone());
    let Some(mut blade) = hubmodel::blade::build(&kit, &part.blade) else { return };
    let Some(sub0) = part.blade.subs.first().cloned() else { return };
    let (placed, _) = hubmodel::pose(&kit, &Input::default());

    let mut merged = shape::Mesh::default();
    for p in &placed {
        let Piece::Mesh(i) = p.piece else { continue };
        let m = &kit.meshes[i].1;
        for j in 0..m.pos.len() {
            let pos = p.xf.p(m.pos[j].map(|x| x as f64)).map(|x| x as f32);
            let nrm = unit_or(p.xf.d(m.nrm[j].map(|x| x as f64)), Y).map(|x| x as f32);
            merged.pos.push(pos);
            merged.nrm.push(nrm);
            merged.col.push(m.col[j]);
        }
    }
    let Some(mut hub_mesh) = to_mesh(&merged, &sub0) else { return };
    game_winding(&mut hub_mesh);
    let Some(hub_file) = bladebend::write(&hub_mesh) else { return };

    let posed_y = placed
        .iter()
        .find(|p| matches!(p.piece, Piece::Blade(_)))
        .map(|p| p.xf.t[1])
        .unwrap_or(fit.height);
    let dy = (posed_y - fit.height) as f32;
    if dy.abs() > 1e-6 {
        for v in &mut blade.verts {
            v.pos[1] += dy;
        }
        for s in &mut blade.subs {
            s.aabb[1] += dy;
            s.aabb[4] += dy;
        }
    }
    game_winding(&mut blade);
    let Some(blade_file) = bladebend::write(&blade) else { return };

    crate::rotor::bentblades::reload(m0, &hub_file, evq);
    crate::rotor::bentblades::reload(m1, &blade_file, evq);
    log_line(&format!(
        "rotor head: replaced default meshes for {name} (hub {} tris, blade {} tris)",
        hub_mesh.indices.len() / 3,
        blade.indices.len() / 3
    ));
}

/// The part's room from its loaded definition's meshes (`hubmodel::part`).
unsafe fn part_of(base: usize, info: &crate::rotor::blur::PropInfo) -> Option<Arc<Part>> {
    let mut parts = PARTS.lock().unwrap_or_else(|p| p.into_inner());
    if let Some(p) = parts.get(&base) {
        return p.clone();
    }
    let mesh = |o: usize| if readable(base + o, 0xA0) && *((base + o) as *const u8) == 1 { read_mesh(base + o) } else { None };
    let stripped = STRIPPED.lock().unwrap_or_else(|p| p.into_inner()).get(&base).cloned();
    let part = mesh(OFF_DEF_MESH1).map(|blade| {
        let hub = mesh(OFF_DEF_MESH0);
        Arc::new(match &stripped {
            // A cut coaxial base: the head stands on its gearbox, the actuators on its feet.
            Some(s) => Part::new(blade, Some(&s.base), Some(&s.name), hub.as_ref(), info.blade_height, info.mast_base),
            None => Part::new(blade, mesh(OFF_DEF_MESH_DATA).as_ref(), None, hub.as_ref(), info.blade_height, info.mast_base),
        })
    });
    parts.insert(base, part.clone());
    part
}

/// A kit piece as a `.mesh` (one vertex per corner), with the game blade's submesh record.
fn to_mesh(m: &shape::Mesh, sub0: &Sub) -> Option<Mesh> {
    if m.pos.is_empty() || m.pos.len() > 65535 {
        return None;
    }
    let verts: Vec<Vert> = (0..m.pos.len()).map(|i| Vert { pos: m.pos[i], rgba: m.col[i], normal: m.nrm[i] }).collect();
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for v in &verts {
        for k in 0..3 {
            lo[k] = lo[k].min(v.pos[k]);
            hi[k] = hi[k].max(v.pos[k]);
        }
    }
    let n = verts.len() as u32;
    Some(Mesh { verts, indices: (0..n).collect(), subs: vec![Sub { first: 0, count: n, flags: sub0.flags, aabb: [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]], tail: sub0.tail.clone() }] })
}

/// Build and load a head (on the draw thread).
unsafe fn build(key: Key, part: &Part, length: f64, width: f64, tilt: f64, evq: usize) -> Option<Arc<Head>> {
    let prop = matches!(key.look, Look::Propeller(_));
    let fit = if prop { hubmodel::Fit { port: key.port.then_some(crate::rotor::propport::PORT_Y), ..part.prop_fit(key.blades as usize, length, width)? } } else { part.fit(key.blades as usize, length, width, tilt.to_radians(), part.stripped.is_some(), key.port)? };
    let kit = hubmodel::build(key.look, fit);
    let mut blade = hubmodel::blade::build(&kit, &part.blade)?;
    game_winding(&mut blade);
    let sub0 = part.blade.subs.first()?.clone();
    let (placed, _) = hubmodel::pose(&kit, &Input::default());
    let mut rides = vec![false; kit.meshes.len()];
    for p in &placed {
        if let (Piece::Mesh(i), Some(_)) = (p.piece, p.blade) {
            rides[i] = true;
        }
    }
    let mut pieces = Vec::with_capacity(kit.meshes.len());
    for (name, m) in &kit.meshes {
        if m.pos.is_empty() {
            pieces.push(None);
            continue;
        }
        let Some(o) = to_mesh(m, &sub0).and_then(|mut m| {
            game_winding(&mut m);
            Obj::load(&m, evq)
        }) else {
            log_line(&format!("rotor head: piece {name} ({} vertices) not loadable, head not drawn", m.pos.len()));
            return None;
        };
        pieces.push(Some(o));
    }
    let disc = blade_disc(&blade);
    let span = bladebend::span_of(&blade)?;
    let mut levels = Vec::new();
    // Propeller and tail rotor blades are rigid: the unbent one only.
    let (lo, hi) = if matches!(key.look, Look::Propeller(_) | Look::Tail(_)) { (0.0, 0.0) } else { (LEVEL_LO, LEVEL_HI) };
    let mut deg = lo;
    while deg <= hi + 1e-9 {
        let lift = bladebend::lift_for(span, deg.to_radians());
        let curve = Arc::new(bladebend::Bend::new(span, lift));
        let m = if deg == 0.0 { blade.clone() } else { curve.mesh(&blade, 1.0) };
        levels.push((deg.to_radians(), Obj::load(&m, evq)?, curve));
        deg += 1.0;
    }
    log_line(&format!(
        "rotor head: def {:#x} {:?} {} blades, length {length:.2} width {width:.2} tilt {tilt:.1}: {} pieces, blade {} vertices x {} bend levels, thread {}, evq {evq:#x}",
        key.def,
        key.look,
        key.blades,
        pieces.iter().flatten().count(),
        blade.verts.len(),
        levels.len(),
        thread_id()
    ));
    Some(Arc::new(Head { base: key.def, evq, kit, pieces, rides, levels, disc, ready: AtomicBool::new(false), born: Instant::now(), thread: thread_id(), late: AtomicBool::new(false) }))
}

/// The custom blade already includes its width. Wind faces outward for `disc_profile`.
fn blade_disc(mesh: &bladebend::Mesh) -> Option<Arc<crate::rotor::blur::DiscShape>> {
    let mut tris = Vec::with_capacity(mesh.indices.len() / 3);
    let mut cols = Vec::with_capacity(mesh.indices.len() / 3);
    let mut tip = 0.0f64;
    for t in mesh.indices.chunks_exact(3) {
        let [v0, v1, v2] = [t[0] as usize, t[1] as usize, t[2] as usize].map(|i| &mesh.verts[i]);
        let mut p = [v0, v1, v2].map(|v| crate::math::v3(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64));
        let mut c = [v0.rgba, v1.rgba, v2.rgba];
        let g = (p[1] - p[0]).cross(p[2] - p[0]);
        let vn = crate::math::v3(
            (v0.normal[0] + v1.normal[0] + v2.normal[0]) as f64,
            (v0.normal[1] + v1.normal[1] + v2.normal[1]) as f64,
            (v0.normal[2] + v1.normal[2] + v2.normal[2]) as f64,
        );
        if g.dot(vn) < 0.0 {
            p.swap(1, 2);
            c.swap(1, 2);
        }
        let n = (p[1] - p[0]).cross(p[2] - p[0]).norm();
        if n.len() < 0.5 {
            continue;
        }
        for q in &p {
            tip = tip.max(q.x.hypot(q.z));
        }
        tris.push((p, n));
        cols.push(c);
    }
    let bands = stormworks_core::defs::disc_profile(&tris, &cols)?;
    Some(Arc::new((tip, bands)))
}

/// One part's draw with its head.
#[derive(Clone)]
struct Drawing {
    variant: usize,
    head: Arc<Head>,
    /// The definition's mirror signs (x, y, z: ±1).
    s: [f64; 3],
    /// The part's matrices (row vectors, unmirrored), this frame's and the last.
    pa: [f64; 16],
    pb: [f64; 16],
    /// Everything but the azimuth, which `draw_hub` reads off the hub's matrix.
    inp: Input,
    /// Blades the part still has (`OFF_PROP_ACTIVE`).
    active: u32,
    /// The part, and whether this is the Select tool's highlight copy, which the game draws
    /// without the hub's turn: posed at the azimuth the part's own draw last showed.
    comp: usize,
    still: bool,
    /// An Aircraft Propeller's thrust line offset, kit frame (`bladepose::thrust_turn`).
    lean: Xf,
}

thread_local! {
    static DRAWING: RefCell<Option<Drawing>> = const { RefCell::new(None) };
    /// Per part: its stabilizer bar's plane normal (world) and when it was last drawn.
    static BARS: RefCell<HashMap<usize, ([f64; 3], Instant)>> = RefCell::new(HashMap::new());
    static BUILDING: Cell<bool> = const { Cell::new(false) };
    /// Each part's last logged head state (`why`).
    static WHY: RefCell<HashMap<usize, &'static str>> = RefCell::new(HashMap::new());
    /// A cut coaxial part drawing without a head: its variant, matrices and the cut-out remainder.
    static REST: RefCell<Option<Rest>> = const { RefCell::new(None) };
    /// Each part's hub azimuth as its own draw last posed it, for the highlight copy (`still`).
    static AZIMUTHS: RefCell<HashMap<usize, f64>> = RefCell::new(HashMap::new());
    static TLS_WORLD_GEN: Cell<u64> = const { Cell::new(0) };
    /// Workbench slider debounce: (pending key, when it was last changed) per component.
    static PENDING: RefCell<HashMap<usize, (Key, Instant)>> = RefCell::new(HashMap::new());
    /// Last ready head drawn per component, kept on screen while a new variant debounces or uploads.
    static LAST_HEAD: RefCell<HashMap<usize, Arc<Head>>> = RefCell::new(HashMap::new());
}

struct ClearDrawing;
impl Drop for ClearDrawing {
    fn drop(&mut self) {
        DRAWING.with(|x| *x.borrow_mut() = None);
    }
}

struct ClearRest;
impl Drop for ClearRest {
    fn drop(&mut self) {
        REST.with(|x| *x.borrow_mut() = None);
    }
}

fn row(m: &[f64; 16], i: usize) -> [f64; 3] {
    [m[4 * i], m[4 * i + 1], m[4 * i + 2]]
}

/// `v` (world) in the part's frame, `m` its matrix (rows: the part's axes).
fn in_part(m: &[f64; 16], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|j| {
        let r = row(m, j);
        dot(v, r) / dot(r, r).max(1e-12)
    })
}

/// Rows 0..2 of a row-vector matrix times the mirror signs: S·m.
fn mirrored(m: &[f64; 16], s: [f64; 3]) -> [f64; 16] {
    std::array::from_fn(|k| if k < 12 { m[k] * s[k / 4] } else { m[k] })
}

/// What to hand the game for a kit piece at `xf` on a part drawn with `part` and mirror signs `s`:
/// it draws S·m, which must be xf·S·part (the kit mirrored as a whole), so m = S·xf·S·part.
fn placed(xf: &Xf, part: &[f64; 16], s: [f64; 3]) -> [f64; 16] {
    mirrored(&world(xf, &mirrored(part, s)), s)
}

/// A piece's map as a row-vector matrix, then through the part's.
fn world(xf: &Xf, part: &[f64; 16]) -> [f64; 16] {
    let mut m = [0.0; 16];
    for i in 0..3 {
        for j in 0..3 {
            m[4 * i + j] = xf.r[j][i];
        }
        m[12 + i] = xf.t[i];
    }
    m[15] = 1.0;
    std::array::from_fn(|k| {
        let (i, j) = (k / 4, k % 4);
        (0..4).map(|n| m[4 * i + n] * part[4 * n + j]).sum()
    })
}

/// Disc colour profile of the head currently drawing (`blur::draw_part`).
pub(crate) fn active_disc() -> Option<Arc<crate::rotor::blur::DiscShape>> {
    DRAWING.with(|x| x.borrow().as_ref().and_then(|d| d.head.disc.clone()))
}

/// Run a part's draw with its head, if it has one and the plugin flies it. `still`: the Select
/// tool's highlight copy (`force_emitter_editor_draw`), drawn without the hub's turn.
pub(crate) unsafe fn headed(c: usize, ma: usize, mb: usize, flown: bool, still: bool, draw: impl FnOnce() -> usize) -> usize {
    sync_tls_world();
    let d = if flown { std::panic::catch_unwind(|| drawing(c, ma, mb).map(|d| Drawing { still, ..d })).unwrap_or(Err(Why::Log("panicked"))) } else if is_rotor(c) { Err(Why::Log("the plugin does not fly this part")) } else { Err(Why::Quiet) };
    if !still {
        why(c, d.as_ref().map(|_| ()).map_err(|w| *w));
    }
    let Ok(d) = d else {
        let rest = std::panic::catch_unwind(|| rest_of(c, ma, mb)).ok().flatten();
        if rest.is_none() {
            return draw();
        }
        REST.with(|x| *x.borrow_mut() = rest);
        let _clear = ClearRest;
        return draw();
    };
    DRAWING.with(|x| *x.borrow_mut() = Some(d));
    let _clear = ClearDrawing;
    draw()
}

/// A cut coaxial part's remainder and matrices, for a draw without a head.
unsafe fn rest_of(c: usize, ma: usize, mb: usize) -> Option<Rest> {
    if !readable(c + 0x58, 8) || !readable(ma, 128) || !readable(mb, 128) {
        return None;
    }
    let variant = read_usize_at(c + 0x58);
    if !readable(variant, 8) {
        return None;
    }
    let s = STRIPPED.lock().unwrap_or_else(|p| p.into_inner()).get(&read_usize_at(variant)).cloned()?;
    if !s.rest.ready() {
        return None;
    }
    let read = |p: usize| (p as *const [f64; 16]).read_unaligned();
    Some((variant, read(ma), read(mb), s))
}

/// Why a part is drawn as the game's: `Quiet` for parts that never get a head (propellers,
/// heavy rotors), `Log` for the rest (`why` logs each part's changes).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Why {
    Quiet,
    Log(&'static str),
}

/// Log a part's head state when it changes (at most 400 lines a session).
fn why(c: usize, w: Result<(), Why>) {
    static LINES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let text = match w {
        Ok(()) => "drawn with its head",
        Err(Why::Log(t)) => t,
        Err(Why::Quiet) => return,
    };
    let changed = WHY.with(|m| {
        let mut m = m.borrow_mut();
        if m.len() > 4096 {
            m.clear();
        }
        m.insert(c, text) != Some(text)
    });
    if changed && LINES.fetch_add(1, Ordering::Relaxed) < 400 {
        log_line(&format!("rotor head: part {c:#x}: {text} (thread {})", thread_id()));
    }
}

/// A rotor part (`PropDef::rotor`), not a propeller or fan.
unsafe fn is_rotor(c: usize) -> bool {
    if !readable(c + 0x58, 8) {
        return false;
    }
    let variant = read_usize_at(c + 0x58);
    readable(variant + OFF_DEF_PROP_FLAGS, 4) && read_u32_at(variant + OFF_DEF_PROP_FLAGS) & 6 == 0 && crate::rotor::blur::prop_info(variant).is_some_and(|i| !i.airscrew && !i.heavy)
}

/// Clears `BUILDING` however the build ends.
struct Building;

impl Drop for Building {
    fn drop(&mut self) {
        BUILDING.with(|b| b.set(false));
    }
}

unsafe fn drawing(c: usize, ma: usize, mb: usize) -> Result<Drawing, Why> {
    use Why::*;
    if !readable(c + 0x58, 8) || !readable(c + OFF_PROP_ACTIVE, 4) || !readable(ma, 128) || !readable(mb, 128) {
        return Err(Quiet);
    }
    let variant = read_usize_at(c + 0x58);
    let base = if readable(variant, 8) { read_usize_at(variant) } else { 0 };
    if base < PTR_MIN || !readable(variant + OFF_DEF_PROP_FLAGS, 4) || !readable(base + OFF_DEF_MESH1, 0xA0) {
        return Err(Quiet);
    }
    // A rotor (`PropDef::rotor`) with rotor blades, not folded, not a heavy rotor's dome; or the
    // Aircraft Propeller (only that part: other propellers keep the game's look); or the tail rotor.
    let prop = crate::game::editor::def_name(variant).is_some_and(|n| crate::marks::aircraft_propeller(&n));
    let tail = crate::game::editor::def_name(variant).is_some_and(|n| crate::marks::tail_rotor(&n));
    if read_u32_at(variant + OFF_DEF_PROP_FLAGS) & 6 != 0 && !prop && !tail {
        return Err(Quiet);
    }
    let marks = crate::marks::get(c);
    let info = crate::rotor::blur::prop_info(variant).ok_or(Quiet)?;
    if info.heavy || (info.airscrew && !prop && !tail) {
        return Err(Quiet);
    }
    if !loader_ok() {
        return Err(Log("the game's mesh loader is not the known one"));
    }
    if *((c + OFF_PROP_FOLDED) as *const u8) != 0 {
        return Err(Log("folded"));
    }
    // The kit is built in the unmirrored part's mesh frame and drawn mirrored as a whole through
    // the variant's mirror matrix, which must be the plain flip of its mirror bits (`def+0x40`).
    if !readable(variant + OFF_DEF_MIRROR, 1) || !readable(variant + OFF_VARIANT_MIRROR, 0x41) {
        return Err(Quiet);
    }
    let bits = *((variant + OFF_DEF_MIRROR) as *const u8);
    let s = [1u8, 2, 4].map(|b| if bits & b != 0 { -1.0 } else { 1.0 });
    let mirror: [f32; 16] = (variant as *const u8).add(OFF_VARIANT_MIRROR).cast::<[f32; 16]>().read_unaligned();
    let want: [f64; 16] = std::array::from_fn(|k| if k == 15 { 1.0 } else if k % 5 == 0 { s[k / 5] } else { 0.0 });
    if mirror.iter().zip(want).any(|(a, b)| (*a as f64 - b).abs() > 1e-4) {
        static ONCE: AtomicBool = AtomicBool::new(false);
        if !ONCE.swap(true, Ordering::Relaxed) {
            log_line(&format!("rotor head: mirror bits {bits:#x} with mirror matrix {mirror:?}: drawn as the game's"));
        }
        return Err(Log("mirror matrix not its mirror bits' flip"));
    }
    // Spinning about its own y (a variant's thrust axis may carry its mirror).
    let fd: [f64; 3] = std::array::from_fn(|k| f32::from_bits(read_u32_at(variant + OFF_DEF_FORCE_DIR + 4 * k)) as f64);
    if !(fd[1].abs() > 0.99 && fd[0].abs() < 0.05 && fd[2].abs() < 0.05) {
        return Err(Log("does not spin about its own y"));
    }
    let n = read_u32_at(c + OFF_PROP_BLADES).clamp(1, 8);
    let style = marks.as_ref().and_then(|m| m.prop).unwrap_or_default();
    let look = if prop {
        Look::Propeller(style.look())
    } else if tail {
        Look::Tail(crate::marks::TailStyle::of(marks.as_ref().and_then(|m| m.tail), n))
    } else {
        Look::of(marks.as_ref().and_then(|m| m.hub), n)
    };
    let f = |o: usize| f32::from_bits(read_u32_at(c + o)) as f64;
    let (length, width) = (f(OFF_PROP_LENGTH), marks.as_ref().and_then(|m| m.blade_width).map_or(1.0, |w| w as f64));
    // The flight model's clamps (`model`): a rotor's mast tilt, a tail rotor's cant.
    let (lo, hi) = if tail { crate::marks::TAIL_CANT_RANGE } else { crate::marks::MAST_TILT_RANGE };
    let tilt = if prop { 0.0 } else { marks.as_ref().and_then(|m| m.mast_tilt).map_or(0.0, |t| t.clamp(lo, hi) as f64) };
    if !length.is_finite() {
        return Err(Log("blade length unreadable"));
    }
    let q = |x: f64| (x * 100.0).round() as i32;
    // A drive shaft up to the top connection: the coaxial lower head's, a pass-through propeller's.
    let port = if prop { style.pass() && crate::rotor::propport::hooks::live() } else { !tail && crate::rotor::coaxport::keeps_top(marks.as_ref().and_then(|m| m.hub)) };
    let key = Key { def: base, look, blades: n, length: q(length), width: q(width), tilt: q(tilt), port };
    let evq = read_usize_at(base + OFF_DEF_MESH1 + OBJ_EVQ);
    let last_ready = || -> Option<Arc<Head>> {
        LAST_HEAD.with(|m| {
            m.borrow()
                .get(&c)
                .filter(|h| h.base == base && h.evq == evq && h.ready())
                .cloned()
        })
    };
    let found = heads().get(&key).cloned();
    let head = match found {
        Some(Some(h)) if h.evq == evq => {
            if h.ready() {
                h
            } else {
                last_ready().ok_or(Log("waiting for its head's meshes to reach the GPU"))?
            }
        }
        Some(None) => return Err(Log("its head could not be built")),
        _ => {
            let settled = !crate::game::editor::editor_active()
                || PENDING.with(|p| {
                    let mut p = p.borrow_mut();
                    if p.len() > 256 {
                        p.clear();
                    }
                    let entry = p.entry(c).or_insert_with(|| (key, Instant::now()));
                    if entry.0 != key {
                        *entry = (key, Instant::now());
                        false
                    } else {
                        entry.1.elapsed().as_millis() as u64 >= WORKBENCH_DEBOUNCE_MS
                    }
                });
            if !settled {
                last_ready().ok_or(Quiet)?
            } else {
                let built_now = heads().values().filter(|h| h.as_ref().is_some_and(|h| h.evq == evq)).count();
                if built_now >= MAX_HEADS_PER_WORLD {
                    static CAPPED: AtomicBool = AtomicBool::new(false);
                    if !CAPPED.swap(true, Ordering::Relaxed) {
                        log_line(&format!("rotor head: built {MAX_HEADS_PER_WORLD} head variants in this world; new variants drawn as the game's"));
                    }
                    last_ready().ok_or(Quiet)?
                } else {
                    // Built here, on the thread that pushes the world's resource events.
                    if evq < PTR_MIN {
                        return Err(Log("no resource queue"));
                    }
                    if BUILDING.with(|b| b.replace(true)) {
                        return Err(Log("another head is being built"));
                    }
                    let _building = Building;
                    // A new world: the last one's meshes went with it.
                    if matches!(&found, Some(Some(h)) if h.evq != evq) {
                        BLADE_HOLDERS.lock().unwrap_or_else(|p| p.into_inner()).remove(&base);
                        PARTS.lock().unwrap_or_else(|p| p.into_inner()).remove(&base);
                    }
                    let part = part_of(base, &info);
                    let head = part.and_then(|p| build(key, &p, length, width, tilt, evq));
                    if head.is_none() {
                        log_line(&format!("rotor head: def {base:#x} {look:?} {n} blades: not built, drawn as the game's"));
                    }
                    heads().insert(key, head.clone());
                    let h = head.ok_or(Log("its head could not be built"))?;
                    if h.ready() {
                        h
                    } else {
                        last_ready().ok_or(Log("waiting for its head's meshes to reach the GPU"))?
                    }
                }
            }
        }
    };
    LAST_HEAD.with(|m| {
        let mut m = m.borrow_mut();
        if m.len() > 4096 {
            m.clear();
        }
        m.insert(c, head.clone());
    });
    let read = |p: usize| (p as *const [f64; 16]).read_unaligned();
    let (pa, pb) = (read(ma), read(mb));
    let inp = if prop { prop_inputs(c) } else { inputs(c, &head.kit, &pa, tilt, s) };
    let lean = if prop { thrust_lean(c, style, s, head.kit.fit.pivot) } else { Xf::ID };
    Ok(Drawing { variant, inp, head, s, pa, pb, active: read_u32_at(c + OFF_PROP_ACTIVE), comp: c, still: false, lean })
}

/// A propeller's inputs: the plugin's blade angle (`model::drawn_pitch`), nothing else.
unsafe fn prop_inputs(c: usize) -> Input {
    let f = |o: usize| f32::from_bits(read_u32_at(c + o)) as f64;
    let raw = read_u32_at(c + OFF_PROP_PITCH) as i32 as f64 + f(OFF_PROP_COLLECTIVE);
    let raw = if raw.is_finite() { raw } else { 0.0 };
    let back = crate::game::flight::prop_shaft_speed(c) < 0.0;
    Input { collective: crate::rotor::blur::pitch_sign_now() * crate::physics::model::drawn_pitch(raw, true, back), ..Input::default() }
}

/// The Aircraft Propeller's thrust line offset as the flight model flies it (`model`, the same
/// `thrust_turn` about the hub mesh's base `pivot`), in the kit's frame: the part's, mirrored by
/// `s`, whose axes are the grid's through the part's rotation (`comp+0x30`, without the mirror).
unsafe fn thrust_lean(c: usize, style: crate::marks::PropStyle, s: [f64; 3], pivot: f64) -> Xf {
    if (style.side, style.down) == (0, 0) || !readable(c + OFF_COMP_ROT, 36) {
        return Xf::ID;
    }
    let r: [f64; 9] = std::array::from_fn(|i| read_u32_at(c + OFF_COMP_ROT + 4 * i) as i32 as f64);
    use crate::math::v3;
    let up = v3(s[0] * r[1], s[1] * r[4], s[2] * r[7]).norm();
    let right = v3(s[0] * r[0], s[1] * r[3], s[2] * r[6]).norm();
    let e = crate::rotor::bladepose::thrust_turn(up, right, style.side as f64 / 10.0, style.down as f64 / 10.0).map(|v| [v.x, v.y, v.z]);
    let p = [0.0, pivot, 0.0];
    Xf::tr(p) * Xf::basis(e[0], e[1], e[2], [0.0; 3]) * Xf::tr(mul(p, -1.0))
}

/// The kit's inputs for a part (all but the azimuth): the plugin's blade angle and the cyclic
/// fitted from the game's blades (`blur`), and where the rotor model flies the disc. In the kit's
/// frame: the part's, mirrored by `s`.
unsafe fn inputs(c: usize, kit: &Kit, pa: &[f64; 16], tilt: f64, s: [f64; 3]) -> Input {
    let f = |o: usize| f32::from_bits(read_u32_at(c + o)) as f64;
    let raw = read_u32_at(c + OFF_PROP_PITCH) as i32 as f64 + f(OFF_PROP_COLLECTIVE);
    let raw = if raw.is_finite() { raw } else { 0.0 };
    // The drawn angle's sign as the game's blades show it (`blur::PITCH_SIGN`; +1: the leading
    // edge at the mesh's +z, as the kit's blades have it).
    let sign = crate::rotor::blur::pitch_sign_now();
    // A shaft turning backwards flies the mirror-image rotor: its stops mirrored (`model::drawn_pitch`).
    let back = crate::game::flight::prop_shaft_speed(c) < 0.0;
    let collective = sign * crate::physics::model::drawn_pitch_for(raw, false, matches!(kit.look, Look::Tail(_)), back);
    // k = w · r, r = (cos ψ, sin ψ) for a blade at azimuth ψ (`blur::mesh1_detour`'s basis: the
    // part's x and the spin axis × x, read off the game's blade matrices before its mirror); the
    // kit's pitch is collective + cyclic · (dir.x, dir.z). A game blade pointing where a mirrored
    // kit's blade at d points has r = (−d.x, sx·sz·d.z).
    let w = crate::rotor::blur::cyclic_weights(c).unwrap_or([0.0; 2]);
    let cyclic = [-sign * crate::physics::model::CYCLIC_RAD * w[0], s[0] * s[2] * sign * crate::physics::model::CYCLIC_RAD * w[1]];
    // Disc and coning come in the part's mesh frame, mirrored: the kit's (`bladepose::RotorPose`).
    let pose = crate::game::flight::rotor_pose(c).unwrap_or_default();
    let disc = unit_or(pose.disc, Y);
    // The bar holds its plane in space while the dampers pull it to the shaft (the kit's y): the
    // flight model's (`stabbar`, which feeds the blades), else one kept here for the draw.
    let mut shaft = unit_or(row(pa, 1).map(|v| v * s[1]), Y);
    if tilt != 0.0 {
        if let Some(l) = crate::rotor::bladepose::Lean::of_part(pa, tilt, 0.0, s[1], s[2]) {
            shaft = l.dir(shaft);
        }
    }
    let now = Instant::now();
    let bar_world = BARS.with(|b| {
        let mut b = b.borrow_mut();
        if b.len() > 4096 {
            b.clear();
        }
        let e = b.entry(c).or_insert((shaft, now));
        let dt = now.duration_since(e.1).as_secs_f64().min(1.0);
        let k = (dt / BAR_TAU).min(1.0);
        e.0 = unit_or(lerp(e.0, shaft, k), shaft);
        e.1 = now;
        e.0
    });
    let b = in_part(pa, bar_world);
    let mut bar = unit_or(std::array::from_fn(|k| b[k] * s[k]), Y);
    if kit.fit.mast != 0.0 {
        bar = Xf::rot(X, -kit.fit.mast).d(bar);
    }
    if pose.bar != [0.0; 3] {
        bar = unit_or(pose.bar, Y);
    }
    Input { azimuth: 0.0, collective, cyclic, disc, cone: pose.cone, bend: pose.bend, lag: pose.lag, lag_cyc: pose.lag_cyc, bar }
}

/// A head's whole draw in place of the part's hub (`blur::mesh0_detour`): None to draw the game's.
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe fn draw_hub(variant: usize, q: usize, ma: usize, mb: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize) -> Option<usize> {
    let Some(d) = DRAWING.with(|x| x.borrow().clone()) else {
        draw_rest(variant, q, a5, a6, a7, a8, a9);
        return None;
    };
    if d.variant != variant || !readable(ma, 128) || !readable(mb, 128) {
        hub_fail("hub drawn with another definition or unreadable matrices");
        return None;
    }
    let orig = stormworks_core::hook::get_orig(&crate::rotor::blur::ORIGINAL_MESH1)?;
    let read = |p: usize| (p as *const [f64; 16]).read_unaligned();
    // The hub's turn: its matrix is R_hub · part (the blur's copies turned on top), drawn as
    // S·R_hub·part, which is the kit's S·R_hub·S turned through the mirrored part.
    let s = d.s;
    let azimuth = |h: &[f64; 16], p: &[f64; 16]| {
        let x = in_part(p, row(h, 0));
        let x: [f64; 3] = std::array::from_fn(|k| s[0] * s[k] * x[k]);
        (-x[2]).atan2(x[0])
    };
    let (ha, hb) = (read(ma), read(mb));
    let (az_a, az_b) = AZIMUTHS.with(|m| {
        let mut m = m.borrow_mut();
        if d.still {
            let az = m.get(&d.comp).copied().unwrap_or(0.0);
            return (az, az);
        }
        if m.len() > 4096 {
            m.clear(); // dead parts
        }
        let az = (azimuth(&ha, &d.pa), azimuth(&hb, &d.pb));
        m.insert(d.comp, az.0);
        az
    });
    let head = &d.head;
    if matches!(head.kit.look, Look::Propeller(_)) && crate::game::editor::editor_active() {
        let mut p = PAINTABLE.lock().unwrap_or_else(|p| p.into_inner());
        if p.len() > 4096 {
            p.retain(|_, e| e.2.elapsed().as_millis() < 1000);
        }
        p.insert(d.comp, (d.clone(), az_a, Instant::now()));
    }
    let (pa, _) = hubmodel::pose(&head.kit, &Input { azimuth: az_a, ..d.inp });
    let (pb, _) = hubmodel::pose(&head.kit, &Input { azimuth: az_b, ..d.inp });
    // The spinner's paint layers say so in their paint colour 3 (`spiralshader`), through a blur
    // tag too.
    let own_c3 = if a7 >= PTR_MIN && readable(a7, 4) { read_u32_at(a7) } else { 0 };
    let spin_c3 = crate::rotor::blur::with_colour3(own_c3, crate::rotor::spiralshader::SENTINEL);
    let mut r = 0;
    for (a, b) in pa.iter().zip(&pb) {
        if a.blade.is_some_and(|i| i < 32 && d.active & (1 << i) == 0) {
            continue;
        }
        let mut c3 = a7;
        let (obj, turn, curve) = match a.piece {
            Piece::Mesh(i) => match &head.pieces[i] {
                Some(o) => {
                    if head.kit.meshes[i].0.starts_with("prop_spinner") {
                        c3 = &spin_c3 as *const u32 as usize;
                    }
                    (o, 0.0, None)
                }
                None => continue,
            },
            Piece::Blade(_) => {
                let l = head.levels.iter().min_by(|x, y| (x.0 - a.bend).abs().total_cmp(&(y.0 - a.bend).abs()))?;
                (&l.1, a.bend - l.0, Some(&l.2))
            }
        };
        // The rest of a blade's bend: turned at the hub, tip up (the blade spans its mesh −x).
        let rest = Xf::rot(Z, -turn);
        let (wa, wb) = (placed(&(d.lean * a.xf * rest), &d.pa, s), placed(&(d.lean * b.xf * rest), &d.pb, s));
        if let Some(curve) = curve {
            crate::rotor::blur::capture_blade(variant, &wa, Some(curve), 1.0);
        }
        let Some(x) = with_variant(variant, obj.block, |v| orig(v, q, wa.as_ptr() as usize, wb.as_ptr() as usize, a5, a6, c3, a8, a9)) else {
            hub_fail("stand-in definition not built");
            return None;
        };
        r = x;
    }
    Some(r)
}

/// A cut coaxial part without a head: its cut-out remainder, with the part (blur copies drop it
/// with the hub).
#[allow(clippy::too_many_arguments)]
unsafe fn draw_rest(variant: usize, q: usize, a5: usize, a6: usize, a7: usize, a8: usize, a9: usize) {
    let Some((v, pa, pb, s)) = REST.with(|x| x.borrow().clone()) else { return };
    let Some(orig) = stormworks_core::hook::get_orig(&crate::rotor::blur::ORIGINAL_MESH1) else { return };
    if v == variant {
        let _ = with_variant(variant, s.rest.block, |v| orig(v, q, pa.as_ptr() as usize, pb.as_ptr() as usize, a5, a6, a7, a8, a9));
    }
}

fn hub_fail(what: &str) {
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if N.fetch_add(1, Ordering::Relaxed) < 20 {
        log_line(&format!("rotor head: {what}: hub drawn as the game's"));
    }
}

/// This part draws its head: the game's blades are not drawn.
pub(crate) fn active(variant: usize) -> bool {
    DRAWING.with(|x| x.borrow().as_ref().is_some_and(|d| d.variant == variant))
}

/// `holder` (a pushed item's mesh holder) is a blade, or rides one, of a head of base
/// definition `base`.
pub(crate) fn holds_blade(base: usize, holder: usize) -> bool {
    holder != 0 && BLADE_HOLDERS.lock().unwrap_or_else(|p| p.into_inner()).get(&base).is_some_and(|h| h.contains(&holder))
}
