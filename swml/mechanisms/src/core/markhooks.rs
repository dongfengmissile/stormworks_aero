//! Game hooks that keep `marks` attached to their components (build c38c03ff756b,
//! knowledge/vehicle-model.md "Component XML serialize / clone flows"):
//! - XML: `aero` attribute on each `<c>` (written in `body_serialize_components`, read when
//!   `body_create_component_by_class` creates the part right after `component_def_ref_serialize`).
//! - Binary copies (spawning, the editor's restore): the marks ride after the vehicle's data
//!   (`trailer`, written and read around `vehicle_serialize_xml`), so they reach a multiplayer host
//!   with a client's vehicle. Data without them (a game without the plugin wrote it): the marks a body
//!   had when this game wrote it are kept by a signature of its parts and put back on an identical body read.
//! - Copy/paste and toolbox parts: `component_clone_state(dst, src)`. Undo: by undo record.
//! - Every new component starts unmarked (factory / create-by-class): a freed pointer's marks never
//!   reach the part that reuses it.

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, VecDeque};
#[cfg(feature = "standalone")]
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{LazyLock, Mutex, OnceLock};

#[cfg(feature = "standalone")]
use crate::core::hook::install_group;
use crate::core::hook::{get_orig, Original};

use crate::core::editor::{ptr_ok, ring};
use crate::core::logging::log_line;
use crate::core::marks;
use crate::core::memory::{read_u32_at, read_usize_at, readable};
use crate::core::offsets::*;
use crate::core::state::MODULE_BASE;
use crate::core::trailer;

const OFF_SER_MODE: usize = 0x20; // 0 XML, 1 binary
const OFF_SER_WRITE: usize = 0x24; // 1 write, 0 read
/// Binary mode: the stream `{+0 ser*, +8 u8* cursor, +0x10 u32 bytes left}`. Bytes that do not fit
/// are skipped by the game, so `cursor + left` is the end of the data on read and of the buffer on write.
const OFF_SER_STREAM: usize = 0x10;
const OFF_STREAM_CURSOR: usize = 0x08;
const OFF_STREAM_LEFT: usize = 0x10;
const OFF_DEF_NAME_LEN: usize = 0x290;
/// This plugin's attribute (NUL-terminated), and an older attribute to read when it is missing,
/// filtered to this plugin's tokens.
static ATTR: OnceLock<(&'static [u8], Option<(&'static [u8], fn(&str) -> String)>)> = OnceLock::new();

#[repr(C)]
struct GStr {
    data: *const u8,
    len: u32,
    cap: u32,
}

type Fn2 = unsafe extern "system" fn(usize, usize) -> usize;
type Fn3 = unsafe extern "system" fn(usize, usize, usize) -> usize;
type Fn4 = unsafe extern "system" fn(usize, usize, usize, usize) -> usize;
type Fn5 = unsafe extern "system" fn(usize, usize, usize, usize, usize) -> usize;
type Fn6 = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> usize;
type SerStringField = unsafe extern "system" fn(usize, usize, *const u8, *const GStr, *const GStr) -> usize;
type AttrFind = unsafe extern "system" fn(usize, *const u8) -> usize;

static O_BODY_SER_XML: Original<Fn5> = Original::new();
static O_DEF_REF_SER: Original<Fn5> = Original::new();
static O_CREATE_BY_CLASS: Original<Fn2> = Original::new();
static O_BODY_SER_BIN: Original<Fn5> = Original::new();
static O_FACTORY: Original<Fn3> = Original::new();
static O_CLONE_STATE: Original<Fn4> = Original::new();
static O_UNDO_FROM_COMP: Original<Fn3> = Original::new();
static O_UNDO_COPY: Original<Fn2> = Original::new();
static O_UNDO_APPLY: Original<Fn6> = Original::new();
static O_VEHICLE_SER: Original<Fn4> = Original::new();
static VEHICLE_SER_HOOKED: AtomicBool = AtomicBool::new(false);
static O_PLAYER_SPAWN: Original<Fn5> = Original::new();
/// The plugin's mark text with its player tag added (`tag_player_spawns`).
static PLAYER_TAG: OnceLock<fn(&str) -> String> = OnceLock::new();
static SER_STRING_FIELD: OnceLock<SerStringField> = OnceLock::new();
static ATTR_FIND: OnceLock<AttrFind> = OnceLock::new();

thread_local! {
    /// XML write of one body: its components in set order (the `<c>` order) and the next index.
    static XML_WRITE: RefCell<Option<(Vec<usize>, usize)>> = const { RefCell::new(None) };
    /// XML read: the `<c>` node whose part `body_create_component_by_class` creates next.
    static XML_NODE: Cell<usize> = const { Cell::new(0) };
    /// Inside an undo apply: (record, parts the factory made).
    static UNDO: RefCell<Option<(usize, Vec<usize>)>> = const { RefCell::new(None) };
    /// Binary vehicle reads and writes in progress, innermost last.
    static FRAMES: RefCell<Vec<Frame>> = const { RefCell::new(Vec::new()) };
    /// Inside `host_handle_request_spawn_vehicle_msg`: the vehicle read now is a player's.
    static PLAYER_SPAWN: Cell<bool> = const { Cell::new(false) };
}

/// One vehicle's bodies as the game writes or reads them, in stream order.
#[derive(Default)]
struct Frame {
    /// Write: each body's parts' mark text.
    written: Vec<Vec<String>>,
    /// Read: each body's new parts (None: the game could not read that body).
    read: Vec<Option<Vec<usize>>>,
}

fn in_frame(f: impl FnOnce(&mut Frame)) {
    FRAMES.with(|s| {
        if let Some(top) = s.borrow_mut().last_mut() {
            f(top)
        }
    });
}

/// Marks of bodies written to a binary blob, by part signature (newest last).
static BINARY: LazyLock<Mutex<VecDeque<(u64, Vec<String>)>>> = LazyLock::new(Default::default);
const BINARY_KEEP: usize = 256;
/// Marks by undo record.
static RECORDS: LazyLock<Mutex<HashMap<usize, String>>> = LazyLock::new(Default::default);
pub static HOOKED: AtomicBool = AtomicBool::new(false);

/// A new world's workbench is initialising: drop undo records and `def*`-hashed binary signatures
/// from the previous world (whose definitions and undo records were freed).
pub fn clear_editor_caches() {
    BINARY.lock().unwrap_or_else(|p| p.into_inner()).clear();
    RECORDS.lock().unwrap_or_else(|p| p.into_inner()).clear();
}

unsafe fn ser_is(ser: usize, mode: u8, write: u8) -> bool {
    ptr_ok(ser, OFF_SER_WRITE + 1) && *((ser + OFF_SER_MODE) as *const u8) == mode && *((ser + OFF_SER_WRITE) as *const u8) == write
}

unsafe fn body_parts(body: usize) -> Vec<usize> {
    ring(body + OFF_BODY_COMPONENTS, 1 << 20).unwrap_or_default()
}

/// Order-sensitive hash of the parts (def*, position, transform); None if one is unreadable.
unsafe fn signature(parts: &[usize]) -> Option<u64> {
    let mut h: u64 = 0xcbf29ce484222325;
    let mut mix = |v: u64| h = (h ^ v).wrapping_mul(0x100000001b3);
    mix(parts.len() as u64);
    for &c in parts {
        if !ptr_ok(c, OFF_COMP_DEF + 8) {
            return None;
        }
        mix(read_usize_at(c + OFF_COMP_DEF) as u64);
        (0..12).for_each(|k| mix(read_u32_at(c + if k < 3 { OFF_COMP_POS + 4 * k } else { OFF_COMP_ROT + 4 * (k - 3) }) as u64));
    }
    Some(h)
}

/// Evidence for the log: the first few of each event.
fn note(what: &'static str) {
    static SEEN: Mutex<Vec<(&str, u32)>> = Mutex::new(Vec::new());
    let mut s = SEEN.lock().unwrap_or_else(|p| p.into_inner());
    let n = match s.iter_mut().find(|(w, _)| *w == what) {
        Some(e) => {
            e.1 += 1;
            e.1
        }
        None => {
            s.push((what, 1));
            1
        }
    };
    if n <= 3 || n.is_power_of_two() {
        log_line(&format!("marks: {what} (#{n})"));
    }
}

fn once(flag: &AtomicBool, msg: impl FnOnce() -> String) {
    if !flag.swap(true, Ordering::Relaxed) {
        log_line(&msg());
    }
}

unsafe extern "system" fn body_ser_xml_detour(body: usize, ctx: usize, ser: usize, node: usize, compact: usize) -> usize {
    let Some(o) = get_orig(&O_BODY_SER_XML) else {
        return 0;
    };
    let _ = std::panic::catch_unwind(|| {
        let write = ser_is(ser, 0, 1);
        XML_WRITE.with(|w| *w.borrow_mut() = write.then(|| (body_parts(body), 0)));
        XML_NODE.with(|n| n.set(0));
    });
    let r = o(body, ctx, ser, node, compact);
    let _ = std::panic::catch_unwind(|| {
        XML_WRITE.with(|w| *w.borrow_mut() = None);
        XML_NODE.with(|n| n.set(0));
    });
    r
}

/// The `<c>` written here belongs to the part whose def name and mirror `src` holds.
unsafe fn same_def(src: usize, comp: usize) -> bool {
    if !ptr_ok(src, 0x18) || !ptr_ok(comp, OFF_COMP_DEF + 8) {
        return false;
    }
    let def = read_usize_at(comp + OFF_COMP_DEF);
    if !ptr_ok(def, OFF_DEF_NAME_LEN + 4) {
        return false;
    }
    let (a, alen) = (read_usize_at(src), read_u32_at(src + 8) as usize);
    let (b, blen) = (read_usize_at(def + OFF_DEF_NAME), read_u32_at(def + OFF_DEF_NAME_LEN) as usize);
    alen == blen
        && alen < 512
        && readable(a, alen)
        && readable(b, blen)
        && std::slice::from_raw_parts(a as *const u8, alen) == std::slice::from_raw_parts(b as *const u8, blen)
        && *((src + 0x10) as *const u8) == *((def + OFF_DEF_MIRROR) as *const u8)
}

unsafe extern "system" fn def_ref_ser_detour(src: usize, a2: usize, ser: usize, node: usize, compact: usize) -> usize {
    let Some(o) = get_orig(&O_DEF_REF_SER) else {
        return 0;
    };
    let r = o(src, a2, ser, node, compact);
    let _ = std::panic::catch_unwind(|| {
        let write = ser_write_flag(ser);
        if node == 0 || !ser_is(ser, 0, write) {
            return;
        }
        if write == 0 {
            XML_NODE.with(|n| n.set(node));
            return;
        }
        let comp = XML_WRITE.with(|w| {
            let mut w = w.borrow_mut();
            let (parts, i) = w.as_mut()?;
            let c = parts.get(*i).copied();
            *i += 1;
            if c.is_none_or(|c| !same_def(src, c)) {
                static WARNED: AtomicBool = AtomicBool::new(false);
                once(&WARNED, || "marks: XML write order does not match the body's parts; marks not written for that body".into());
                *w = None;
                return None;
            }
            c
        });
        let (Some(comp), Some(f)) = (comp, SER_STRING_FIELD.get()) else {
            return;
        };
        if let (Some(m), Some((name, _))) = (marks::get(comp), ATTR.get()) {
            let text = m + "\0";
            let val = GStr { data: text.as_ptr(), len: text.len() as u32 - 1, cap: text.len() as u32 };
            let none = GStr { data: std::ptr::null(), len: 0, cap: 0 };
            f(ser, node, name.as_ptr(), &val, &none);
            note("written to XML");
        }
    });
    r
}

unsafe fn ser_write_flag(ser: usize) -> u8 {
    if ptr_ok(ser, OFF_SER_WRITE + 1) {
        *((ser + OFF_SER_WRITE) as *const u8)
    } else {
        0xFF
    }
}

/// The `aero` value on an XML node, if any.
unsafe fn node_attr(node: usize) -> Option<String> {
    let &(name, legacy) = ATTR.get()?;
    attr_text(node, name).or_else(|| legacy.and_then(|(old, keep)| attr_text(node, old).map(|s| keep(&s))))
}

unsafe fn attr_text(node: usize, name: &[u8]) -> Option<String> {
    let attr = (ATTR_FIND.get()?)(node, name.as_ptr());
    if attr == 0 || !ptr_ok(attr, 0x10) {
        return None;
    }
    let p = read_usize_at(attr + 8);
    let _cache = crate::core::memory::RegionCacheScope::new();
    let mut bytes = Vec::new();
    while bytes.len() < 0x2000 && readable(p + bytes.len(), 1) {
        let b = *((p + bytes.len()) as *const u8);
        if b == 0 {
            break;
        }
        bytes.push(b);
    }
    String::from_utf8(bytes).ok()
}

unsafe extern "system" fn create_by_class_detour(body: usize, class: usize) -> usize {
    let Some(o) = get_orig(&O_CREATE_BY_CLASS) else {
        return 0;
    };
    let comp = o(body, class);
    if comp != 0 {
        let _ = std::panic::catch_unwind(|| {
            let node = XML_NODE.with(|n| n.replace(0));
            let mark = if node != 0 { node_attr(node).filter(|s| !s.is_empty()) } else { None };
            if mark.is_some() {
                note("read from XML");
            }
            marks::set(comp, mark, true);
        });
    }
    comp
}

unsafe extern "system" fn body_ser_bin_detour(body: usize, ctx: usize, ser: usize, node: usize, compact: usize) -> usize {
    let Some(o) = get_orig(&O_BODY_SER_BIN) else {
        return 0;
    };
    let (write, before) = std::panic::catch_unwind(|| {
        let write = ser_write_flag(ser);
        let before = if ptr_ok(body, OFF_BODY_COMPONENTS + 0x14) { crate::core::editor::body_comp_count(body) as usize } else { 0 };
        (write, before)
    })
    .unwrap_or((0xFF, 0));
    let r = o(body, ctx, ser, node, compact);
    let _ = std::panic::catch_unwind(|| {
        let parts = body_parts(body);
        if write == 1 {
            let m = marks::read(&parts);
            in_frame(|f| f.written.push(m.clone()));
            let Some(sig) = signature(&parts) else {
                return;
            };
            let mut bin = BINARY.lock().unwrap_or_else(|p| p.into_inner());
            bin.retain(|(s, _)| *s != sig);
            if m.iter().any(|m| !m.is_empty()) {
                if bin.len() >= BINARY_KEEP {
                    bin.pop_front();
                }
                bin.push_back((sig, m));
            }
        } else if write == 0 {
            let ok = r & 0xFF != 0;
            let new = parts.get(before..).unwrap_or_default();
            in_frame(|f| f.read.push(ok.then(|| new.to_vec())));
            if !ok || new.is_empty() {
                return;
            }
            let Some(sig) = signature(new) else { return };
            let bin = BINARY.lock().unwrap_or_else(|p| p.into_inner());
            if let Some((_, m)) = bin.iter().rev().find(|(s, m)| *s == sig && m.len() == new.len()) {
                new.iter().zip(m).for_each(|(&c, m)| marks::set(c, Some(m.clone()), true));
                note("restored on a binary copy");
            }
        }
    });
    r
}

/// Around every binary vehicle write and read: the bodies' marks go after the vehicle's data, and
/// come back from there onto the parts the read made (over what the signature cache gave them).
unsafe extern "system" fn vehicle_ser_detour(vehicle: usize, ctx: usize, ser: usize, node: usize) -> usize {
    let Some(o) = get_orig(&O_VEHICLE_SER) else { return 0 };
    let write = std::panic::catch_unwind(|| {
        let w = ser_write_flag(ser);
        (w <= 1 && ser_is(ser, 1, w)).then_some(w)
    })
    .ok()
    .flatten();
    let Some(write) = write else {
        return o(vehicle, ctx, ser, node);
    };
    let _ = std::panic::catch_unwind(|| FRAMES.with(|s| s.borrow_mut().push(Frame::default())));
    let r = o(vehicle, ctx, ser, node);
    let _ = std::panic::catch_unwind(|| {
        let Some(frame) = FRAMES.with(|s| s.borrow_mut().pop()) else { return };
        let Some(attr) = ATTR.get().and_then(|(a, _)| std::str::from_utf8(&a[..a.len() - 1]).ok()) else {
            return;
        };
        if write == 1 && !frame.written.is_empty() {
            let bytes = trailer::encode(attr, &frame.written);
            if append(ser, &bytes) {
                let marked = frame.written.iter().flatten().filter(|m| !m.is_empty()).count();
                detail(false, || format!("marks: {marked} marked parts written after the vehicle data ({} bodies, {} bytes)", frame.written.len(), bytes.len()));
            }
        } else if write == 0 && !frame.read.is_empty() {
            apply(ser, attr, &frame.read);
            if let (true, Some(tag)) = (PLAYER_SPAWN.with(Cell::get), PLAYER_TAG.get()) {
                tag_player(&frame.read, *tag);
            }
        }
    });
    r
}

/// Tags each body's first part: the XML snapshots the game writes next (and loads the vehicle
/// from) carry it, and a body that leaves as its own vehicle (a missile) brings it along.
fn tag_player(read: &[Option<Vec<usize>>], tag: fn(&str) -> String) {
    let firsts: Vec<usize> = read.iter().flatten().filter_map(|p| p.first().copied()).collect();
    for &c in &firsts {
        marks::set(c, Some(tag(&marks::get(c).unwrap_or_default())), true);
    }
    note("player spawn tagged");
    detail(true, || format!("marks: a player spawned a vehicle; {} bodies tagged", firsts.len()));
}

unsafe extern "system" fn player_spawn_detour(a1: usize, a2: usize, a3: usize, a4: usize, msg: usize) -> usize {
    let Some(o) = get_orig(&O_PLAYER_SPAWN) else { return 0 };
    let was = PLAYER_SPAWN.with(|p| p.replace(true));
    let r = o(a1, a2, a3, a4, msg);
    PLAYER_SPAWN.with(|p| p.set(was));
    r
}

/// Marks every vehicle a player spawns with `tag` (the plugin's own token), so the plugin can
/// tell them from addon and mission vehicles. Needs `install` first (the tag is added as the
/// vehicle's data is read, and kept like any mark).
/// # Safety
/// Hooks the game; call once at bootstrap, after `install`.
pub unsafe fn tag_player_spawns(tag: fn(&str) -> String) {
    if !VEHICLE_SER_HOOKED.load(Ordering::Relaxed) {
        log_line("player spawns not tagged: the vehicle data hook is not installed");
        return;
    }
    let _ = PLAYER_TAG.set(tag);
    let base = MODULE_BASE.load(Ordering::SeqCst);
    #[cfg(feature = "standalone")]
    match crate::core::hook::install_rva("host_handle_request_spawn_vehicle_msg", base, crate::core::addrs::get().player_spawn, player_spawn_detour as *mut c_void, &O_PLAYER_SPAWN) {
        Ok(_) => log_line("player spawn hook installed (vehicles players spawn are tagged)"),
        Err(e) => log_line(&format!("{e}; vehicles players spawn are not tagged")),
    }
    #[cfg(not(feature = "standalone"))]
    if let Some(rva) = crate::core::addrs::get().player_spawn {
        let at = base + rva;
        if crate::core::hook::verify(at, &[]) && swml::hook_address!(at, player_spawn_detour, O_PLAYER_SPAWN) {
            log_line("player spawn hook installed (vehicles players spawn are tagged)");
        } else {
            log_line("host_handle_request_spawn_vehicle_msg hook failed; vehicles players spawn are not tagged");
        }
    } else {
        log_line("host_handle_request_spawn_vehicle_msg: address not resolved; vehicles players spawn are not tagged");
    }
}

/// (stream, cursor, bytes left) of a binary `ser`.
unsafe fn stream(ser: usize) -> Option<(usize, usize, usize)> {
    let s = read_usize_at(ser + OFF_SER_STREAM);
    ptr_ok(s, OFF_STREAM_LEFT + 4).then(|| (s, read_usize_at(s + OFF_STREAM_CURSOR), read_u32_at(s + OFF_STREAM_LEFT) as usize))
}

/// The first few trailer writes, and reads, in full for the log.
#[cfg(feature = "logging")]
fn detail(read: bool, msg: impl FnOnce() -> String) {
    static N: [std::sync::atomic::AtomicU32; 2] = [const { std::sync::atomic::AtomicU32::new(0) }; 2];
    if N[read as usize].fetch_add(1, Ordering::Relaxed) < 12 {
        log_line(&msg());
    }
}

#[cfg(not(feature = "logging"))]
fn detail(_read: bool, _msg: impl FnOnce() -> String) {}

/// Writes `bytes` at the stream's cursor, as the game's own fields are.
unsafe fn append(ser: usize, bytes: &[u8]) -> bool {
    let Some((s, cur, left)) = stream(ser) else { return false };
    if left < bytes.len() || !readable(cur, bytes.len()) {
        note("no room for the marks after the vehicle data");
        return false;
    }
    std::ptr::copy_nonoverlapping(bytes.as_ptr(), cur as *mut u8, bytes.len());
    *((s + OFF_STREAM_CURSOR) as *mut usize) = cur + bytes.len();
    *((s + OFF_STREAM_LEFT) as *mut u32) = (left - bytes.len()) as u32;
    note("written after the vehicle data");
    true
}

unsafe fn apply(ser: usize, attr: &str, read: &[Option<Vec<usize>>]) {
    let Some((_, cur, left)) = stream(ser) else { return };
    let data = read_usize_at(ser);
    let end = cur.wrapping_add(left);
    if data == 0 || end <= data || end - data > 0x1000_0000 || !readable(data, end - data) {
        static WARNED: AtomicBool = AtomicBool::new(false);
        once(&WARNED, || format!("marks: vehicle data bounds look wrong (data {data:#x}, end {end:#x}); marks after it not read"));
        return;
    }
    let Some(bodies) = trailer::find(std::slice::from_raw_parts(data as *const u8, end - data), attr) else {
        note("vehicle data read without marks after it");
        return;
    };
    let (mut matched, mut marked) = (0, 0);
    for (i, parts) in read.iter().enumerate() {
        if let (Some(p), Some(m)) = (parts, bodies.get(i)) {
            if p.len() == m.len() {
                p.iter().zip(m).for_each(|(&c, t)| marks::set(c, Some(t.clone()), true));
                matched += 1;
                marked += m.iter().filter(|t| !t.is_empty()).count();
            }
        }
    }
    note("read from after the vehicle data");
    detail(true, || format!("marks: {marked} marked parts read from after the vehicle data ({matched} of {} bodies match, {} in the data)", read.len(), bodies.len()));
}

unsafe extern "system" fn factory_detour(def: usize, placement: usize, uid: usize) -> usize {
    let Some(o) = get_orig(&O_FACTORY) else { return 0 };
    let comp = o(def, placement, uid);
    if comp != 0 {
        let _ = std::panic::catch_unwind(|| {
            marks::set(comp, None, true);
            UNDO.with(|u| {
                if let Some((_, made)) = u.borrow_mut().as_mut() {
                    made.push(comp);
                }
            });
        });
    }
    comp
}

unsafe extern "system" fn clone_state_detour(dst: usize, src: usize, ser: usize, ctx: usize) -> usize {
    let Some(o) = get_orig(&O_CLONE_STATE) else {
        return 0;
    };
    let r = o(dst, src, ser, ctx);
    let _ = std::panic::catch_unwind(|| marks::copy(dst, src));
    r
}

fn records() -> std::sync::MutexGuard<'static, HashMap<usize, String>> {
    RECORDS.lock().unwrap_or_else(|p| p.into_inner())
}

unsafe extern "system" fn undo_from_comp_detour(rec: usize, src: usize, ser: usize) -> usize {
    let Some(o) = get_orig(&O_UNDO_FROM_COMP) else {
        return 0;
    };
    let r = o(rec, src, ser);
    let _ = std::panic::catch_unwind(|| {
        match marks::get(src) {
            Some(m) => records().insert(rec, m),
            None => records().remove(&rec),
        };
    });
    r
}

unsafe extern "system" fn undo_copy_detour(dst: usize, src: usize) -> usize {
    let Some(o) = get_orig(&O_UNDO_COPY) else { return 0 };
    let r = o(dst, src);
    let _ = std::panic::catch_unwind(|| {
        let mut t = records();
        match t.get(&src).cloned() {
            Some(m) => t.insert(dst, m),
            None => t.remove(&dst),
        };
    });
    r
}

unsafe extern "system" fn undo_apply_detour(a1: usize, a2: usize, a3: usize, a4: usize, rec: usize, editor: usize) -> usize {
    let Some(o) = get_orig(&O_UNDO_APPLY) else {
        return 0;
    };
    let outer = std::panic::catch_unwind(|| UNDO.with(|u| u.replace(Some((rec, Vec::new()))))).ok().flatten();
    let r = o(a1, a2, a3, a4, rec, editor);
    let _ = std::panic::catch_unwind(|| {
        let made = UNDO.with(|u| u.replace(outer)).map(|(_, m)| m).unwrap_or_default();
        let mark = records().get(&rec).cloned();
        if mark.is_some() {
            made.iter().for_each(|&c| marks::set(c, mark.clone(), true));
        }
    });
    r
}

/// All of the save/load/copy hooks or none: writing without reading (or the reverse) would drop
/// marks from vehicle files. Undo is a separate group (without it, undoing a delete loses marks).
pub unsafe fn install(attr: &'static [u8], legacy: Option<(&'static [u8], fn(&str) -> String)>) {
    assert!(attr.ends_with(&[0]) && legacy.is_none_or(|(a, _)| a.ends_with(&[0])));
    let _ = ATTR.set((attr, legacy));
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let addrs = crate::core::addrs::get();
    let (Some(rva_ser_str), Some(rva_attr_find)) = (addrs.ser_string_field, addrs.attr_find) else {
        log_line("ser_string_field or xml attr find not resolved; designations are not stored in vehicle files");
        return;
    };
    let _ = SER_STRING_FIELD.set(std::mem::transmute::<usize, SerStringField>(base + rva_ser_str));
    let _ = ATTR_FIND.set(std::mem::transmute::<usize, AttrFind>(base + rva_attr_find));
    #[cfg(feature = "standalone")]
    {
        if let Err(e) = install_group(base, &[
            ("body_serialize_components", addrs.body_ser_xml, body_ser_xml_detour as *mut c_void, O_BODY_SER_XML.slot()),
            ("component_def_ref_serialize", addrs.def_ref_ser, def_ref_ser_detour as *mut c_void, O_DEF_REF_SER.slot()),
            ("body_create_component_by_class", addrs.create_by_class, create_by_class_detour as *mut c_void, O_CREATE_BY_CLASS.slot()),
            ("body_serialize_components_binary", addrs.body_ser_bin, body_ser_bin_detour as *mut c_void, O_BODY_SER_BIN.slot()),
            ("veh_component_factory", addrs.factory, factory_detour as *mut c_void, O_FACTORY.slot()),
            ("component_clone_state", addrs.clone_state, clone_state_detour as *mut c_void, O_CLONE_STATE.slot()),
        ]) {
            log_line(&format!("{e}; designations are not stored in vehicle files"));
            return;
        }
        HOOKED.store(true, Ordering::Relaxed);
        log_line("mark hooks installed (designations stored in vehicle files)");

        match crate::core::hook::install_rva("vehicle_serialize_xml", base, addrs.vehicle_ser, vehicle_ser_detour as *mut c_void, &O_VEHICLE_SER) {
            Ok(_) => {
                VEHICLE_SER_HOOKED.store(true, Ordering::Relaxed);
                log_line("vehicle data hook installed (designations travel with a spawned vehicle)");
            }
            Err(e) => log_line(&format!("{e}; a multiplayer host does not get a client's designations")),
        }

        if let Err(e) = install_group(base, &[
            ("undo_record_from_component", addrs.undo_from_comp, undo_from_comp_detour as *mut c_void, O_UNDO_FROM_COMP.slot()),
            ("undo_record_copy", addrs.undo_copy, undo_copy_detour as *mut c_void, O_UNDO_COPY.slot()),
            ("undo_record_apply_component", addrs.undo_apply, undo_apply_detour as *mut c_void, O_UNDO_APPLY.slot()),
        ]) {
            log_line(&format!("{e}; undoing a delete loses the part's designations"));
            return;
        }
    }
    #[cfg(not(feature = "standalone"))]
    {
        let (Some(a1), Some(a2), Some(a3), Some(a4), Some(a5), Some(a6)) = (
            addrs.body_ser_xml,
            addrs.def_ref_ser,
            addrs.create_by_class,
            addrs.body_ser_bin,
            addrs.factory,
            addrs.clone_state,
        ) else {
            log_line("mark hooks: address not resolved; designations are not stored in vehicle files");
            return;
        };
        let mut installed = Vec::new();
        let ok = swml::hook_address!(base + a1, body_ser_xml_detour, O_BODY_SER_XML) && { installed.push(base + a1); true }
            && swml::hook_address!(base + a2, def_ref_ser_detour, O_DEF_REF_SER) && { installed.push(base + a2); true }
            && swml::hook_address!(base + a3, create_by_class_detour, O_CREATE_BY_CLASS) && { installed.push(base + a3); true }
            && swml::hook_address!(base + a4, body_ser_bin_detour, O_BODY_SER_BIN) && { installed.push(base + a4); true }
            && swml::hook_address!(base + a5, factory_detour, O_FACTORY) && { installed.push(base + a5); true }
            && swml::hook_address!(base + a6, clone_state_detour, O_CLONE_STATE) && { installed.push(base + a6); true };
        if !ok {
            for at in installed.into_iter().rev() {
                let _ = swml::hooks::unhook(at);
            }
            log_line("mark hooks install failed; designations are not stored in vehicle files");
            return;
        }
        HOOKED.store(true, Ordering::Relaxed);
        log_line("mark hooks installed (designations stored in vehicle files)");

        if let Some(rva) = addrs.vehicle_ser {
            if swml::hook_address!(base + rva, vehicle_ser_detour, O_VEHICLE_SER) {
                VEHICLE_SER_HOOKED.store(true, Ordering::Relaxed);
                log_line("vehicle data hook installed (designations travel with a spawned vehicle)");
            } else {
                log_line("vehicle_serialize_xml hook failed; a multiplayer host does not get a client's designations");
            }
        }

        if let (Some(u1), Some(u2), Some(u3)) = (addrs.undo_from_comp, addrs.undo_copy, addrs.undo_apply) {
            let mut u_inst = Vec::new();
            let u_ok = swml::hook_address!(base + u1, undo_from_comp_detour, O_UNDO_FROM_COMP) && { u_inst.push(base + u1); true }
                && swml::hook_address!(base + u2, undo_copy_detour, O_UNDO_COPY) && { u_inst.push(base + u2); true }
                && swml::hook_address!(base + u3, undo_apply_detour, O_UNDO_APPLY) && { u_inst.push(base + u3); true };
            if !u_ok {
                for at in u_inst.into_iter().rev() {
                    let _ = swml::hooks::unhook(at);
                }
                log_line("undo hooks failed; undoing a delete loses the part's designations");
            }
        }
    }
}
