//! Each plugin's per-part data, stored on the components themselves: its own attribute on each
//! `<c>` of the vehicle XML (`markhooks`), and in memory this table of the attribute's text, keyed by
//! component pointer. The plugin decodes its own tokens; the table only carries the text through
//! save/load, copy/paste and undo.

use std::cell::Cell;
use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{LazyLock, Mutex, MutexGuard};

static TABLE: LazyLock<Mutex<HashMap<usize, String>>> = LazyLock::new(Default::default);
/// Diagnostics: how each part's marks got there (the path that set them) and in which world.
static ORIGINS: LazyLock<Mutex<HashMap<usize, (&'static str, u32)>>> = LazyLock::new(Default::default);
/// Worlds loaded so far (bumped as the plugin's toolbar button is added, once per world).
static WORLD: AtomicU32 = AtomicU32::new(0);
thread_local! {
    /// The path setting marks now (`with_origin`); the plugin's own edits otherwise.
    static ORIGIN: Cell<&'static str> = const { Cell::new("plugin edit") };
}
/// Bumped when the game moves marks (load, clone, undo): the workbench snapshot re-reads them.
pub static GEN: AtomicU64 = AtomicU64::new(0);

/// The whole table, for edits across many parts.
pub fn table() -> MutexGuard<'static, HashMap<usize, String>> {
    TABLE.lock().unwrap_or_else(|p| p.into_inner())
}

pub fn get(comp: usize) -> Option<String> {
    table().get(&comp).cloned()
}

/// Set (or with an empty/None text, clear) a component's marks. `game`: the game moved them.
pub fn set(comp: usize, text: Option<String>, game: bool) {
    let mut t = table();
    let changed = match text.filter(|s| !s.is_empty()) {
        Some(s) => t.insert(comp, s.clone()).as_ref() != Some(&s),
        None => t.remove(&comp).is_some(),
    };
    let mut o = ORIGINS.lock().unwrap_or_else(|p| p.into_inner());
    match t.contains_key(&comp) {
        true => o.insert(comp, (ORIGIN.with(Cell::get), WORLD.load(Ordering::Relaxed))),
        false => o.remove(&comp),
    };
    if changed && game {
        GEN.fetch_add(1, Ordering::Relaxed);
    }
}

/// Copy `src`'s marks onto `dst` (clone, undo).
pub fn copy(dst: usize, src: usize) {
    let m = get(src);
    set(dst, m, true);
}

/// Each part's text ("" for none).
pub fn read(ptrs: &[usize]) -> Vec<String> {
    let t = table();
    ptrs.iter().map(|p| t.get(p).cloned().unwrap_or_default()).collect()
}

/// Runs `f` with marks set in it recorded as set by `origin` (diagnostics).
pub fn with_origin<R>(origin: &'static str, f: impl FnOnce() -> R) -> R {
    let was = ORIGIN.with(|o| o.replace(origin));
    let r = f();
    ORIGIN.with(|o| o.set(was));
    r
}

/// A new world is loading: marks set from now on count as this world's.
pub fn new_world() {
    WORLD.fetch_add(1, Ordering::Relaxed);
}

/// Diagnostics: how the marked parts among `ptrs` got their marks, e.g.
/// `"world 2; 1120 marked: 1104 read from XML (world 2), 16 plugin edit (world 1)"`.
pub fn origins(ptrs: &[usize]) -> String {
    let t = table();
    let o = ORIGINS.lock().unwrap_or_else(|p| p.into_inner());
    let mut by: BTreeMap<(&str, u32), usize> = BTreeMap::new();
    let mut marked = 0;
    for p in ptrs {
        if t.contains_key(p) {
            marked += 1;
            *by.entry(o.get(p).copied().unwrap_or(("unknown", 0))).or_default() += 1;
        }
    }
    let parts: Vec<String> = by.iter().map(|((what, w), n)| format!("{n} {what} (world {w})")).collect();
    format!("world {}; {marked} of {} parts marked: {}", WORLD.load(Ordering::Relaxed), ptrs.len(), parts.join(", "))
}
