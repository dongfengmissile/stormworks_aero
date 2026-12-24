//! SWML for Rust mods: logging, settings, files, hooks and game addresses, on top of the public SWML SDK.
//! Maintainer-owned; compiled by SWML's build, never taken from a submission.
#![no_std]
extern crate alloc;
extern crate std;

use alloc::{string::String, vec::Vec};
use core::ffi::{CStr, c_char, c_void};
use core::fmt;

pub mod collections;
pub mod json;
mod services;
pub mod sync;
pub mod ui;
pub use services::{commands, content, options, translations, world_data};

mod raw {
    use super::*;
    /// swml_event of swml_v2.h.
    #[repr(C)]
    pub struct RawEvent { pub size: u32, pub lane: u32, pub time_ms: u64, pub topic: *const c_char, pub sender: *const c_char, pub data: *const u8, pub data_size: u32 }
    /// swml_ui_event of swml_v3.h.
    #[repr(C)]
    pub struct UiEvent { pub size: u32, pub kind: u32, pub watch: u64, pub root: u64, pub element: u64 }
    /// swml_ui_info of swml_v3.h.
    #[repr(C)]
    #[derive(Default)]
    pub struct UiInfo { pub size: u32, pub kind: u32, pub owned: u32, pub visible: u32, pub enabled: u32, pub rect: crate::ui::Rect }
    unsafe extern "C-unwind" { pub fn swml_rs_stop() -> !; }
    unsafe extern "C" {
        pub fn swml_rs_log(text: *const u8, n: usize);
        pub fn swml_rs_status(text: *const u8, n: usize);
        pub fn swml_rs_hook_game(address: usize, detour: *mut c_void, original: *mut *mut c_void) -> bool;
        pub fn swml_rs_hook_address(live: usize, detour: *mut c_void, original: *mut *mut c_void) -> bool;
        pub fn swml_rs_game_live(address: usize) -> usize;
        pub fn swml_rs_game_field(owner: *const c_char, original: usize) -> usize;
        pub fn swml_rs_find_pattern(pattern: *const c_char) -> usize;
        pub fn swml_rs_dedicated_server() -> bool;
        pub fn swml_rs_setting(section: *const u8, sn: usize, key: *const u8, kn: usize, out: *mut u8, cap: usize) -> usize;
        pub fn swml_rs_file_read(name: *const u8, n: usize, out: *mut u8, cap: usize) -> i64;
        pub fn swml_rs_file_write(name: *const u8, n: usize, data: *const u8, len: usize) -> bool;
        pub fn swml_rs_asset_read(path: *const u8, n: usize, out: *mut u8, cap: usize) -> i64;
        pub fn swml_rs_setting_write(s: *const u8, sn: usize, k: *const u8, kn: usize, v: *const u8, vn: usize) -> bool;
        pub fn swml_rs_status_line(text: *const u8, n: usize, color: u32) -> bool;
        pub fn swml_rs_on_present(cb: extern "C" fn(*mut c_void, *mut c_void), ctx: *mut c_void);
        pub fn swml_rs_on_frame(cb: extern "C" fn(f64, *mut c_void), ctx: *mut c_void);
        pub fn swml_rs_on_tick(cb: extern "C" fn(f64, *mut c_void), ctx: *mut c_void) -> bool;
        pub fn swml_rs_lock(lock: *mut *mut c_void, shared: bool) -> bool;
        pub fn swml_rs_try_lock(lock: *mut *mut c_void, shared: bool) -> bool;
        pub fn swml_rs_unlock(lock: *mut *mut c_void, shared: bool);
        pub fn swml_rs_subscribe(topic: *const u8, n: usize, cb: extern "C" fn(*const RawEvent, *mut c_void), ctx: *mut c_void) -> u64;
        pub fn swml_rs_subscribe_own(name: *const u8, n: usize, cb: extern "C" fn(*const RawEvent, *mut c_void), ctx: *mut c_void) -> u64;
        pub fn swml_rs_publish(topic: *const u8, n: usize, data: *const u8, len: usize) -> bool;
        pub fn swml_rs_schedule(render: bool, delay: u64, period: u64, cb: extern "C" fn(*const RawEvent, *mut c_void), ctx: *mut c_void) -> u64;
        pub fn swml_rs_cancel(handle: u64);
        pub fn swml_rs_action(name: *const u8, n: usize, label: *const c_char, after: *const c_char, key: u32, modifiers: u32,
                              cb: extern "C" fn(*const RawEvent, *mut c_void), ctx: *mut c_void) -> u64;
        pub fn swml_rs_notify(title: *const u8, tn: usize, text: *const u8, n: usize, kind: u32) -> bool;
        pub fn swml_rs_hud_hide(hidden: bool) -> bool;
        pub fn swml_rs_world(generation: *mut u64, role: *mut u32, simulation_ms: *mut u64) -> bool;
        pub fn swml_rs_nanos() -> u64;
        pub fn swml_rs_ui_watch(class: *const c_char, rect: *const crate::ui::Rect, cb: extern "C" fn(*const UiEvent, *mut c_void), ctx: *mut c_void, out: *mut u64) -> i32;
        pub fn swml_rs_ui_unwatch(watch: u64) -> i32;
        pub fn swml_rs_ui_create(parent: u64, widget: *const crate::ui::RawWidget, out: *mut u64) -> i32;
        pub fn swml_rs_ui_settings_row(page: u64, widget: *const crate::ui::RawWidget, out: *mut u64) -> i32;
        pub fn swml_rs_ui_settings_sync(page: u64, row: u64) -> i32;
        pub fn swml_rs_ui_destroy(element: u64) -> i32;
        pub fn swml_rs_ui_children(element: u64, out: *mut u64, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_ui_find(root: u64, class: *const c_char, nth: u32, out: *mut u64) -> i32;
        pub fn swml_rs_ui_info(element: u64, out: *mut UiInfo) -> i32;
        pub fn swml_rs_ui_set_rect(element: u64, rect: *const crate::ui::Rect) -> i32;
        pub fn swml_rs_ui_set_visible(element: u64, visible: bool) -> i32;
        pub fn swml_rs_ui_set_enabled(element: u64, enabled: bool) -> i32;
        pub fn swml_rs_ui_text(element: u64, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_ui_set_text(element: u64, text: *const u8, n: usize) -> i32;
        pub fn swml_rs_ui_text_in_panel(panel: u64, label: u64, text: *const u8, n: usize, padding: f32, minimum: f32) -> i32;
        pub fn swml_rs_ui_value(element: u64, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_ui_set_value(element: u64, value: *const u8, n: usize) -> i32;
        pub fn swml_rs_command(name: *const u8, nn: usize, help: *const u8, hn: usize, cb: extern "C" fn(*const RawEvent, *mut c_void), ctx: *mut c_void) -> i32;
        pub fn swml_rs_command_run(name: *const u8, nn: usize, arguments: *const u8, an: usize) -> i32;
        pub fn swml_rs_option(id: *const u8, n: usize, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_option_set(id: *const u8, n: usize, value: *const u8, vn: usize) -> i32;
        pub fn swml_rs_translations(locale: *const u8, ln: usize, words: *const u8, wn: usize) -> i32;
        pub fn swml_rs_translate(locale: *const u8, ln: usize, key: *const u8, kn: usize, arguments: *const u8, an: usize, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_content_define(list: *const u8, ln: usize, version: u32, schema: *const u8, sn: usize) -> i32;
        pub fn swml_rs_content_put(list: *const u8, ln: usize, id: *const u8, n: usize, value: *const u8, vn: usize) -> i32;
        pub fn swml_rs_content(list: *const u8, ln: usize, id: *const u8, n: usize, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_world_read(name: *const u8, n: usize, version: u32, stored: *mut u32, out: *mut u8, cap: u32, needed: *mut u32) -> i32;
        pub fn swml_rs_world_write(name: *const u8, n: usize, version: u32, data: *const u8, len: usize) -> i32;
        pub fn swml_rs_hook_wrap(address: usize, detour: *mut c_void, original: *mut *mut c_void) -> bool;
        pub fn swml_rs_hook_yielding(live: usize, detour: *mut c_void, original: *mut *mut c_void) -> i32;
        pub fn swml_rs_hook_export(module: *const c_char, name: *const c_char, detour: *mut c_void, original: *mut *mut c_void) -> bool;
        pub fn swml_rs_unhook(live: usize) -> bool;
        pub fn swml_rs_game_base() -> usize;
        pub fn swml_rs_game_build() -> u32;
        pub fn swml_rs_game_live_if_mapped(address: usize) -> usize;
        pub fn swml_rs_game_live_wrap(address: usize) -> usize;
        pub fn swml_rs_game_vtable(class: *const c_char) -> usize;
        pub fn swml_rs_game_bounds(address: usize, begin: *mut usize, end: *mut usize) -> bool;
        pub fn swml_rs_game_is_a(object: *const c_void, class: *const c_char) -> bool;
        pub fn swml_rs_game_unpatched(live: usize, n: usize) -> bool;
        pub fn swml_rs_game_changed_since(build: u32, what: *const u8, n: usize) -> bool;
        pub fn swml_rs_game_code_missing(what: *const u8, n: usize);
        pub fn swml_rs_session_rules() -> i64;
        pub fn swml_rs_gl_function(name: *const c_char) -> *const c_void;
        pub fn swml_rs_draw_quad(image: u32, points: *const f32, region: *const f32, tint: *const crate::draw::Color);
        pub fn swml_rs_draw_graph(rect: *const f32, radius: f32, values: *const f32, count: usize, low: f32, high: f32, fill: *const crate::draw::Color, line: *const crate::draw::Color);
        pub fn swml_rs_mod_dir(out: *mut u16, cap: usize) -> usize;
        pub fn swml_rs_peers(out: *mut crate::net::Peer, cap: usize) -> usize;
        pub fn swml_rs_send(peer: *const crate::net::Peer, topic: *const u8, n: usize, data: *const u8, len: usize) -> u64;
        pub fn swml_rs_write_code(at: usize, expected: *const u8, bytes: *const u8, n: usize) -> bool;
        pub fn swml_rs_mid_hook(at: usize, expected: *const u8, n: usize, handler: extern "C" fn(&mut crate::patch::Registers)) -> bool;
        pub fn swml_rs_draw_begin(dc: *mut c_void, width: *mut i32, height: *mut i32) -> bool;
        pub fn swml_rs_draw_end();
        pub fn swml_rs_draw_clip(rect: *const f32);
        pub fn swml_rs_draw_rect(rect: *const f32, radius: f32, fill: *const crate::draw::Color, border: f32, line: *const crate::draw::Color);
        pub fn swml_rs_draw_shadow(rect: *const f32, radius: f32, blur: f32, color: *const crate::draw::Color);
        pub fn swml_rs_draw_triangle(points: *const f32, color: *const crate::draw::Color);
        pub fn swml_rs_draw_text(text: *const u8, n: usize, x: f32, baseline: f32, size: f32, bold: bool, align: u8, color: *const crate::draw::Color);
        pub fn swml_rs_draw_text_width(text: *const u8, n: usize, size: f32, bold: bool) -> f32;
        pub fn swml_rs_draw_upload(width: i32, height: i32, rgba: *const u8) -> u32;
        pub fn swml_rs_draw_image(image: u32, rect: *const f32, tint: *const crate::draw::Color);
    }
}

/// This mod's text on SWML's line in the bottom-left corner ("" removes it). False on an older SWML.
pub fn status_line(text: &str) -> bool { unsafe { raw::swml_rs_status_line(text.as_ptr(), text.len(), 0) } }

/// Why SWML didn't do something.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Error(i32);
impl Error {
    pub const INVALID: Error = Error(-1);
    /// Not on this SWML, this game version or a dedicated server.
    pub const UNAVAILABLE: Error = Error(-2);
    pub const NOT_FOUND: Error = Error(-3);
    pub const CONFLICT: Error = Error(-4);
    pub const LIMIT: Error = Error(-5);
    pub(crate) const BUFFER_SMALL: Error = Error(-6);
    pub const IO: Error = Error(-7);
    pub const DENIED: Error = Error(-8);
    /// Outside the callback this belongs to.
    pub const WRONG_THREAD: Error = Error(-9);
    pub const CORRUPT: Error = Error(-10);
    pub fn code(self) -> i32 { self.0 }
}
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self.0 { -1 => "invalid", -2 => "not available here", -3 => "not found", -4 => "taken by something else", -5 => "too much", -6 => "too long", -7 => "file error", -8 => "not allowed",
                                   -9 => "outside its callback", -10 => "damaged", _ => "failed" })
    }
}
impl fmt::Debug for Error { fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result { write!(f, "{self} ({})", self.0) } }
impl core::error::Error for Error {}
pub type Result<T = ()> = core::result::Result<T, Error>;
fn check(code: i32) -> Result { if code >= 0 { Ok(()) } else { Err(Error(code)) } }
/// A text SWML writes into a buffer, with a zero byte at its end.
fn read_text(read: impl Fn(*mut u8, u32, *mut u32) -> i32) -> Result<String> {
    let mut out = alloc::vec![0u8; 256];
    loop {
        let mut needed = 0;
        match check(read(out.as_mut_ptr(), out.len() as u32, &mut needed)) {
            Ok(()) => { out.truncate((needed as usize).saturating_sub(1)); return String::from_utf8(out).map_err(|_| Error::INVALID) }
            Err(Error::BUFFER_SMALL) if needed as usize > out.len() => out.resize(needed as usize, 0),
            Err(e) => return Err(e),
        }
    }
}

/// Where a part runs.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side { Both = 0, Client = 1, Server = 2 }

/// One feature of the mod. `install` returns false when it can't run; the other parts carry on.
#[repr(C)]
pub struct Part { name: *const c_char, needs_known_build: bool, side: Side, install: fn() -> bool }
// The name is a constant string.
unsafe impl Sync for Part {}

impl Part {
    /// A part that works on any game build (it finds what it needs while the game runs).
    pub const fn new(name: &'static CStr, install: fn() -> bool) -> Self {
        Part { name: name.as_ptr(), needs_known_build: false, side: Side::Both, install }
    }
    /// A part that uses fixed game addresses: skipped when SWML has no data for the running build.
    pub const fn with_game_addresses(mut self) -> Self { self.needs_known_build = true; self }
    pub const fn on(mut self, side: Side) -> Self { self.side = side; self }
}

#[doc(hidden)]
pub fn install_part(part: &Part) -> bool { (part.install)() }

/// Runs the mod's part of a callback. A panic in it is caught here, before it reaches SWML's own code, then handed on as a fault of
/// this mod, which SWML treats like any other mod's.
fn guarded(f: impl FnOnce()) {
    if let Err(payload) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        core::mem::forget(payload);
        unsafe { raw::swml_rs_stop() }
    }
}

/// One line in the mod's log.
#[macro_export]
macro_rules! log { ($($a:tt)*) => { $crate::log_line($crate::format_args!($($a)*)) } }
/// The mod's line in the mod window.
#[macro_export]
macro_rules! status { ($($a:tt)*) => { $crate::status_text($crate::format_args!($($a)*)) } }
#[doc(hidden)]
pub use core::format_args;

#[doc(hidden)]
pub fn log_line(a: fmt::Arguments) {
    let s = alloc::fmt::format(a);
    let s = cut(&s);
    unsafe { raw::swml_rs_log(s.as_ptr(), s.len()) }
}
#[doc(hidden)]
pub fn status_text(a: fmt::Arguments) {
    let s = alloc::fmt::format(a);
    let s = cut(&s);
    unsafe { raw::swml_rs_status(s.as_ptr(), s.len()) }
}
/// The log takes 900 bytes a line: what fits, without half a character at the end.
fn cut(s: &str) -> &str { &s[..s.floor_char_boundary(900)] }

pub fn dedicated_server() -> bool { unsafe { raw::swml_rs_dedicated_server() } }

/// The mod's own folder: the place for every file the mod makes or changes. Plain data files are simpler with `files`.
pub fn mod_dir() -> std::path::PathBuf {
    let mut out = alloc::vec![0u16; 32_768];
    let n = unsafe { raw::swml_rs_mod_dir(out.as_mut_ptr(), out.len()) };
    <std::ffi::OsString as std::os::windows::ffi::OsStringExt>::from_wide(&out[..n]).into()
}

pub mod settings {
    use super::*;
    /// A value of the mod's settings.ini, trimmed; None when it is missing or empty.
    pub fn text(section: &str, key: &str) -> Option<String> {
        let mut out = [0u8; 2048];
        let n = unsafe { raw::swml_rs_setting(section.as_ptr(), section.len(), key.as_ptr(), key.len(), out.as_mut_ptr(), out.len()) };
        let s = core::str::from_utf8(&out[..n]).ok()?.trim();
        if s.is_empty() { None } else { Some(String::from(s)) }
    }
    /// Saves a value in the player's settings for this mod.
    pub fn write(section: &str, key: &str, value: &str) -> bool {
        unsafe { raw::swml_rs_setting_write(section.as_ptr(), section.len(), key.as_ptr(), key.len(), value.as_ptr(), value.len()) }
    }
    pub fn number(section: &str, key: &str, default: f64) -> f64 { text(section, key).and_then(|s| s.parse().ok()).unwrap_or(default) }
    /// "1", "true", "on" and "yes" are on.
    pub fn on(section: &str, key: &str, default: bool) -> bool {
        text(section, key).map_or(default, |s| ["1", "true", "on", "yes"].iter().any(|v| s.eq_ignore_ascii_case(v)))
    }
}

pub mod files {
    //! Files in the mod's own `data` folder. A name is one plain file name ending in .txt, .csv, .json, .dat or .log, at most
    //! 16 MB; anything else is refused while the game runs.
    use super::*;
    pub fn read(name: &str) -> Option<Vec<u8>> {
        let size = unsafe { raw::swml_rs_file_read(name.as_ptr(), name.len(), core::ptr::null_mut(), 0) };
        let mut out = alloc::vec![0u8; usize::try_from(size).ok()?];
        if out.is_empty() { return Some(out); }
        let got = unsafe { raw::swml_rs_file_read(name.as_ptr(), name.len(), out.as_mut_ptr(), out.len()) };
        out.truncate(usize::try_from(got).ok()?);
        Some(out)
    }
    pub fn write(name: &str, data: &[u8]) -> bool { unsafe { raw::swml_rs_file_write(name.as_ptr(), name.len(), data.as_ptr(), data.len()) } }
}

pub mod assets {
    //! Files that ship with the mod, in the folder mod.ini names (`assets = FOLDER`).
    use super::*;
    pub fn read(path: &str) -> Option<Vec<u8>> {
        let size = unsafe { raw::swml_rs_asset_read(path.as_ptr(), path.len(), core::ptr::null_mut(), 0) };
        let mut out = alloc::vec![0u8; usize::try_from(size).ok()?];
        if out.is_empty() { return Some(out); }
        let got = unsafe { raw::swml_rs_asset_read(path.as_ptr(), path.len(), out.as_mut_ptr(), out.len()) };
        if got == size { Some(out) } else { None }
    }
}

pub mod events {
    //! Functions SWML calls while the game runs. Set them up in a part's install.
    use super::*;
    extern "C" fn present(dc: *mut c_void, ctx: *mut c_void) {
        let f: fn(&draw::Screen) = unsafe { core::mem::transmute(ctx) };
        guarded(|| f(&draw::Screen::new(dc)));
    }
    extern "C" fn number(ms: f64, ctx: *mut c_void) {
        let f: fn(f64) = unsafe { core::mem::transmute(ctx) };
        guarded(|| f(ms));
    }
    /// Render thread, just before each frame is shown: the place to draw. Never on a dedicated server.
    pub fn on_present(f: fn(&draw::Screen)) { unsafe { raw::swml_rs_on_present(present, f as *mut c_void) } }
    /// Render thread, after each frame, with the frame time in milliseconds.
    pub fn on_frame(f: fn(f64)) { unsafe { raw::swml_rs_on_frame(number, f as *mut c_void) } }
    /// A message of another mod (or this one), copied: it is delivered on the game thread a little later.
    pub struct Event<'a> { pub topic: &'a str, pub sender: &'a str, pub data: &'a [u8] }
    pub(crate) unsafe fn text<'a>(p: *const c_char) -> &'a str { if p.is_null() { "" } else { unsafe { CStr::from_ptr(p) }.to_str().unwrap_or("") } }
    extern "C" fn message(e: *const raw::RawEvent, ctx: *mut c_void) {
        let f: fn(&Event) = unsafe { core::mem::transmute(ctx) };
        let e = unsafe { &*e };
        let data = if e.data.is_null() { &[][..] } else { unsafe { core::slice::from_raw_parts(e.data, e.data_size as usize) } };
        guarded(|| f(&Event { topic: unsafe { text(e.topic) }, sender: unsafe { text(e.sender) }, data }));
    }
    /// Calls `f` for every message on `topic`, a full name like "other_mod.changed". False when SWML doesn't take it.
    pub fn on(topic: &str, f: fn(&Event)) -> bool { unsafe { raw::swml_rs_subscribe(topic.as_ptr(), topic.len(), message, f as *mut c_void) != 0 } }
    /// Sends `data` to every mod that listens to "<this mod's id>.<name>".
    pub fn emit(name: &str, data: &[u8]) -> bool { unsafe { raw::swml_rs_publish(name.as_ptr(), name.len(), data.as_ptr(), data.len()) } }
    /// Game thread, after each game tick, with the tick time in milliseconds. False when it can't be had.
    pub fn on_tick(f: fn(f64)) -> bool { unsafe { raw::swml_rs_on_tick(number, f as *mut c_void) } }
}

pub mod tasks {
    //! Work for later, on one of the game's own threads. Real time, not game time: it runs on while the game is paused.
    use super::*;
    use core::time::Duration;
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Lane { Game, Render }
    /// Dropping it changes nothing; `cancel` stops it.
    #[derive(Debug, PartialEq, Eq)]
    pub struct Task(u64);
    impl Task { pub fn cancel(self) { unsafe { raw::swml_rs_cancel(self.0) } } }
    extern "C" fn run(_: *const raw::RawEvent, ctx: *mut c_void) {
        let f: fn() = unsafe { core::mem::transmute(ctx) };
        guarded(f);
    }
    fn add(lane: Lane, delay: Duration, period: u64, f: fn()) -> Option<Task> {
        let delay = delay.as_millis().min(u64::MAX as u128) as u64;
        match unsafe { raw::swml_rs_schedule(lane == Lane::Render, delay, period, run, f as *mut c_void) } { 0 => None, id => Some(Task(id)) }
    }
    /// Once, `delay` from now. None when SWML doesn't take it.
    pub fn after(lane: Lane, delay: Duration, f: fn()) -> Option<Task> { add(lane, delay, 0, f) }
    /// Again and again, `period` after each run ends (at least a millisecond).
    pub fn every(lane: Lane, period: Duration, f: fn()) -> Option<Task> { add(lane, period, (period.as_millis().min(u64::MAX as u128) as u64).max(1), f) }
}

pub mod input {
    //! Keys the player can change, in the game's own Settings > Controls. They work where the game's own keys do: not in menus or text boxes.
    use super::*;
    /// A key and its row. `key` is a Windows key code (0: no key yet). `after` is the game action whose row it follows.
    #[derive(Clone, Copy, Debug)]
    pub struct Key { pub name: &'static str, pub key: u32, pub label: &'static CStr, pub after: &'static CStr }
    extern "C" fn pressed(e: *const raw::RawEvent, ctx: *mut c_void) {
        #[repr(C)]
        struct Action { size: u32, phase: u32 }
        let e = unsafe { &*e };
        if e.data.is_null() || (e.data_size as usize) < size_of::<Action>() { return; }
        let phase = unsafe { e.data.cast::<Action>().read_unaligned() }.phase;
        let f: fn(bool) = unsafe { core::mem::transmute(ctx) };
        if phase == 1 || phase == 2 { guarded(|| f(phase == 1)); }
    }
    /// Calls `f(true)` when the key goes down and `f(false)` when it comes up, on the game thread. False on a dedicated server or
    /// when SWML can't offer it on this game version.
    pub fn on_key(key: &Key, f: fn(bool)) -> bool {
        unsafe { raw::swml_rs_action(key.name.as_ptr(), key.name.len(), key.label.as_ptr(), key.after.as_ptr(), key.key, 0, pressed, f as *mut c_void) != 0 }
    }
}

pub mod hud {
    use super::*;
    /// The look of a notification, named as the game does.
    #[repr(u32)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Kind { NewMission = 0, FailedMission = 2, CompleteMission = 4, Info = 7, Rewards = 9, ImportantInfo = 10, ResearchComplete = 11 }
    /// The game's own notification, for this player only. False on a dedicated server or an older SWML.
    pub fn notify(title: &str, text: &str, kind: Kind) -> bool { unsafe { raw::swml_rs_notify(title.as_ptr(), title.len(), text.as_ptr(), text.len(), kind as u32) } }
    /// Asks SWML to hide the game's HUD; undo it with false. Notifications stay.
    pub fn hide(hidden: bool) -> bool { unsafe { raw::swml_rs_hud_hide(hidden) } }
}

pub mod world {
    use super::*;
    use core::time::Duration;
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Role { Unknown, Host, Client, Single }
    /// `generation` changes with every world that is loaded: throw away what belongs to an older one.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct World { pub generation: u64, pub role: Role, pub time: Duration }
    /// None while no mod or SWML part tells which world is loaded.
    pub fn current() -> Option<World> {
        let (mut generation, mut role, mut ms) = (0, 0, 0);
        if !unsafe { raw::swml_rs_world(&mut generation, &mut role, &mut ms) } { return None; }
        let role = match role { 1 => Role::Host, 2 => Role::Client, 3 => Role::Single, _ => Role::Unknown };
        Some(World { generation, role, time: Duration::from_millis(ms) })
    }
}

pub mod draw {
    //! Simple drawing over the game, from `events::on_present`. Window pixels, origin top-left.
    use super::*;
    #[repr(C)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Color { pub r: f32, pub g: f32, pub b: f32, pub a: f32 }
    impl Color {
        /// `Color::hex(0xff8800, 1.0)`
        pub const fn hex(rgb: u32, a: f32) -> Self {
            Color { r: ((rgb >> 16) & 255) as f32 / 255.0, g: ((rgb >> 8) & 255) as f32 / 255.0, b: (rgb & 255) as f32 / 255.0, a }
        }
    }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Rect { pub x: f32, pub y: f32, pub w: f32, pub h: f32 }
    impl Rect {
        pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Self { Rect { x, y, w, h } }
        fn parts(self) -> [f32; 4] { [self.x, self.y, self.w, self.h] }
    }
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Align { Left, Center, Right }
    #[derive(Clone, Copy, Debug)]
    pub struct TextStyle { pub size: f32, pub bold: bool, pub color: Color, pub align: Align }
    /// A picture on the graphics card. Upload once, inside `draw`, and keep it.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Image(u32);

    /// The frame about to be shown.
    pub struct Screen { dc: *mut c_void }
    impl Screen {
        pub(crate) fn new(dc: *mut c_void) -> Self { Screen { dc } }
        /// Draws what `f` asks for. False when drawing isn't possible this frame (`f` doesn't run).
        pub fn draw(&self, f: impl FnOnce(&mut Canvas)) -> bool {
            let mut c = Canvas { width: 0, height: 0, _inside: () };
            if !unsafe { raw::swml_rs_draw_begin(self.dc, &mut c.width, &mut c.height) } { return false; }
            f(&mut c);
            unsafe { raw::swml_rs_draw_end() }
            true
        }
    }
    /// Only `Screen::draw` makes one, so drawing always happens inside a frame.
    pub struct Canvas { pub width: i32, pub height: i32, _inside: () }
    impl Canvas {
        pub fn rect(&mut self, r: Rect, radius: f32, fill: Color) { self.bordered_rect(r, radius, fill, 0.0, fill) }
        pub fn bordered_rect(&mut self, r: Rect, radius: f32, fill: Color, border: f32, line: Color) {
            unsafe { raw::swml_rs_draw_rect(r.parts().as_ptr(), radius, &fill, border, &line) }
        }
        pub fn shadow(&mut self, r: Rect, radius: f32, blur: f32, color: Color) { unsafe { raw::swml_rs_draw_shadow(r.parts().as_ptr(), radius, blur, &color) } }
        pub fn triangle(&mut self, a: (f32, f32), b: (f32, f32), c: (f32, f32), color: Color) {
            unsafe { raw::swml_rs_draw_triangle([a.0, a.1, b.0, b.1, c.0, c.1].as_ptr(), &color) }
        }
        /// `baseline` is the y of the line the letters stand on.
        pub fn text(&mut self, text: &str, x: f32, baseline: f32, style: TextStyle) {
            unsafe { raw::swml_rs_draw_text(text.as_ptr(), text.len(), x, baseline, style.size, style.bold, style.align as u8, &style.color) }
        }
        pub fn text_width(&self, text: &str, size: f32, bold: bool) -> f32 { unsafe { raw::swml_rs_draw_text_width(text.as_ptr(), text.len(), size, bold) } }
        /// Drawing outside `r` is cut off until `clip(None)`.
        pub fn clip(&mut self, r: Option<Rect>) { unsafe { raw::swml_rs_draw_clip(r.map(Rect::parts).as_ref().map_or(core::ptr::null(), |p| p.as_ptr())) } }
        /// `rgba` holds width * height * 4 bytes; None when it doesn't.
        pub fn upload(&mut self, width: u32, height: u32, rgba: &[u8]) -> Option<Image> {
            let (w, h) = (i32::try_from(width).ok()?, i32::try_from(height).ok()?);
            if w == 0 || h == 0 || w > 16_384 || h > 16_384 || rgba.len() != width as usize * height as usize * 4 { return None; }
            match unsafe { raw::swml_rs_draw_upload(w, h, rgba.as_ptr()) } { 0 => None, id => Some(Image(id)) }
        }
        pub fn image(&mut self, image: Image, r: Rect, tint: Color) { unsafe { raw::swml_rs_draw_image(image.0, r.parts().as_ptr(), &tint) } }
        /// A picture between four corners (top left, top right, bottom left, bottom right). `region`: the part of it, 0 to 1 across and down.
        pub fn quad(&mut self, image: Image, corners: [(f32, f32); 4], region: Rect, tint: Color) {
            let p = corners.map(|(x, y)| [x, y]);
            unsafe { raw::swml_rs_draw_quad(image.0, p.as_ptr().cast(), region.parts().as_ptr(), &tint) }
        }
        /// A filled curve of `values`, `low` at the bottom and `high` at the top.
        pub fn graph(&mut self, r: Rect, radius: f32, values: &[f32], low: f32, high: f32, fill: Color, line: Color) {
            unsafe { raw::swml_rs_draw_graph(r.parts().as_ptr(), radius, values.as_ptr(), values.len(), low, high, &fill, &line) }
        }
    }
}

pub mod time {
    pub use core::time::Duration;
    /// A moment on a clock that only moves forward.
    #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
    pub struct Instant(u64);
    impl Instant {
        pub fn now() -> Self { Instant(unsafe { super::raw::swml_rs_nanos() }) }
        pub fn elapsed(&self) -> Duration { Self::now().duration_since(*self) }
        /// Zero when `earlier` is later.
        pub fn duration_since(&self, earlier: Instant) -> Duration { Duration::from_nanos(self.0.saturating_sub(earlier.0)) }
    }
}

pub mod math {
    //! `use swml::math::Float;` gives f32 and f64 the functions `core` lacks: `x.sqrt()`, `x.sin()`, `x.powf(y)` and so on.
    macro_rules! float { ($($one:ident $c1:ident $c1f:ident),*; $($two:ident $c2:ident $c2f:ident),*) => {
        mod raw { unsafe extern "C" {
            $(pub safe fn $c1(x: f64) -> f64; pub safe fn $c1f(x: f32) -> f32;)*
            $(pub safe fn $c2(x: f64, y: f64) -> f64; pub safe fn $c2f(x: f32, y: f32) -> f32;)*
        } }
        pub trait Float: Copy {
            $(fn $one(self) -> Self;)*
            $(fn $two(self, other: Self) -> Self;)*
            fn powi(self, n: i32) -> Self;
            fn sin_cos(self) -> (Self, Self);
            fn fract(self) -> Self;
            fn mul_add(self, a: Self, b: Self) -> Self;
            fn rem_euclid(self, other: Self) -> Self;
        }
        impl Float for f64 { $(fn $one(self) -> f64 { raw::$c1(self) })* $(fn $two(self, other: f64) -> f64 { raw::$c2(self, other) })* float!(@shared f64); }
        impl Float for f32 { $(fn $one(self) -> f32 { raw::$c1f(self) })* $(fn $two(self, other: f32) -> f32 { raw::$c2f(self, other) })* float!(@shared f32); }
    }; (@shared $t:ident) => {
        fn powi(self, n: i32) -> $t { Float::powf(self, n as $t) }
        fn sin_cos(self) -> ($t, $t) { (Float::sin(self), Float::cos(self)) }
        fn fract(self) -> $t { self - Float::trunc(self) }
        fn mul_add(self, a: $t, b: $t) -> $t { self * a + b }
        fn rem_euclid(self, other: $t) -> $t { let r = self % other; if r < 0.0 { r + if other < 0.0 { -other } else { other } } else { r } }
    } }
    float!(sqrt swml_rs_math_sqrt swml_rs_math_sqrtf, cbrt swml_rs_math_cbrt swml_rs_math_cbrtf, sin swml_rs_math_sin swml_rs_math_sinf, cos swml_rs_math_cos swml_rs_math_cosf,
        tan swml_rs_math_tan swml_rs_math_tanf, asin swml_rs_math_asin swml_rs_math_asinf, acos swml_rs_math_acos swml_rs_math_acosf, atan swml_rs_math_atan swml_rs_math_atanf,
        sinh swml_rs_math_sinh swml_rs_math_sinhf, cosh swml_rs_math_cosh swml_rs_math_coshf, tanh swml_rs_math_tanh swml_rs_math_tanhf, exp swml_rs_math_exp swml_rs_math_expf,
        ln swml_rs_math_log swml_rs_math_logf, log2 swml_rs_math_log2 swml_rs_math_log2f, log10 swml_rs_math_log10 swml_rs_math_log10f, floor swml_rs_math_floor swml_rs_math_floorf,
        ceil swml_rs_math_ceil swml_rs_math_ceilf, round swml_rs_math_round swml_rs_math_roundf, trunc swml_rs_math_trunc swml_rs_math_truncf;
        powf swml_rs_math_pow swml_rs_math_powf, atan2 swml_rs_math_atan2 swml_rs_math_atan2f, hypot swml_rs_math_hypot swml_rs_math_hypotf);
}

pub mod game {
    use super::*;
    /// The running address of a game address written as SWML's reference build has it. None when this build has no match.
    pub fn live(address: usize) -> Option<usize> { some(unsafe { raw::swml_rs_game_live(address) }) }
    /// Where a field of a growing game object is on the running build. None: switch the part off.
    pub fn field(owner: &CStr, original: usize) -> Option<usize> { some(unsafe { raw::swml_rs_game_field(owner.as_ptr(), original) }) }
    /// The one place in the game's code that matches a byte pattern like c"48 8B ?? 05".
    pub fn find_pattern(pattern: &CStr) -> Option<usize> { some(unsafe { raw::swml_rs_find_pattern(pattern.as_ptr()) }) }
    /// Like `live`, for an address that may be gone from later builds: no fault is counted.
    pub fn live_if_mapped(address: usize) -> Option<usize> { some(unsafe { raw::swml_rs_game_live_if_mapped(address) }) }
    /// The running address of a function you only call or wrap, whatever else in it changed.
    pub fn live_wrap(address: usize) -> Option<usize> { some(unsafe { raw::swml_rs_game_live_wrap(address) }) }
    /// Where the game's image starts, and the time stamp that names its build.
    pub fn base() -> usize { unsafe { raw::swml_rs_game_base() } }
    pub fn build() -> u32 { unsafe { raw::swml_rs_game_build() } }
    /// The table of virtual functions of a class of the game, by its name.
    pub fn vtable(class: &CStr) -> Option<usize> { some(unsafe { raw::swml_rs_game_vtable(class.as_ptr()) }) }
    /// First and last address of the function that `address` is in.
    pub fn function_bounds(address: usize) -> Option<(usize, usize)> {
        let (mut begin, mut end) = (0, 0);
        if unsafe { raw::swml_rs_game_bounds(address, &mut begin, &mut end) } { Some((begin, end)) } else { None }
    }
    /// Whether an object of the game is of this class.
    /// # Safety
    /// `object` points at a live object of the game that has virtual functions.
    pub unsafe fn is_a(object: *const c_void, class: &CStr) -> bool { unsafe { raw::swml_rs_game_is_a(object, class.as_ptr()) } }
    /// The code is as in the game's file: no other mod has changed it.
    pub fn is_unpatched(live: usize, n: usize) -> bool { unsafe { raw::swml_rs_game_unpatched(live, n) } }
    /// True on build `since` and later, for a part not reworked for it yet: logged, and the part should switch off.
    pub fn changed_since(since: u32, what: &str) -> bool { unsafe { raw::swml_rs_game_changed_since(since, what.as_ptr(), what.len()) } }
    /// Tells the log that code a part needs isn't there on this build.
    pub fn code_missing(what: &str) { unsafe { raw::swml_rs_game_code_missing(what.as_ptr(), what.len()) } }
    /// The rules for joining the game being played (SWML_SESSION_* flags). None when SWML can't tell.
    pub fn session_rules() -> Option<u64> { u64::try_from(unsafe { raw::swml_rs_session_rules() }).ok() }
    fn some(v: usize) -> Option<usize> { if v == 0 { None } else { Some(v) } }
}

pub mod net {
    //! Messages to the same mod on other computers in a multiplayer game. They arrive at whoever listens to the topic there, with
    //! `on_message`. Never trust what arrives: check it.
    use super::*;
    /// The most bytes one message holds.
    pub const MAX_MESSAGE: usize = SWML_NET_MAX_PAYLOAD;
    const SWML_NET_MAX_PAYLOAD: usize = 896;
    /// Another player's (or the server's) SWML, for as long as it stays connected.
    #[repr(C)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub struct Peer { identity: [u8; 16], generation: u64 }
    /// Who can be reached now.
    pub fn peers() -> Vec<Peer> {
        let mut out = alloc::vec![Peer { identity: [0; 16], generation: 0 }; 256];
        let n = unsafe { raw::swml_rs_peers(out.as_mut_ptr(), out.len()) };
        out.truncate(n);
        out
    }
    /// Sends `data` on "<this mod's id>.<name>". True when SWML takes it, which doesn't mean it has arrived.
    pub fn send(peer: &Peer, name: &str, data: &[u8]) -> bool {
        data.len() <= MAX_MESSAGE && unsafe { raw::swml_rs_send(peer, name.as_ptr(), name.len(), data.as_ptr(), data.len()) != 0 }
    }
    /// A message from another computer.
    pub struct Message<'a> { pub peer: Peer, pub data: &'a [u8] }
    #[repr(C)]
    struct RawMessage { peer: Peer, size: u32, data: [u8; MAX_MESSAGE] }
    extern "C" fn message(e: *const raw::RawEvent, ctx: *mut c_void) {
        let f: fn(&Message) = unsafe { core::mem::transmute(ctx) };
        let e = unsafe { &*e };
        let head = core::mem::offset_of!(RawMessage, data);
        if e.data.is_null() || (e.data_size as usize) < head { return; }
        let m = e.data.cast::<RawMessage>();
        let (peer, size) = unsafe { ((&raw const (*m).peer).read_unaligned(), (&raw const (*m).size).read_unaligned() as usize) };
        if size > MAX_MESSAGE || size > e.data_size as usize - head { return; }
        guarded(|| f(&Message { peer, data: unsafe { core::slice::from_raw_parts(e.data.add(head), size) } }));
    }
    /// Calls `f` on the game thread for every message this mod's other copies send on `name`. False when SWML doesn't take it.
    pub fn on_message(name: &str, f: fn(&Message)) -> bool {
        unsafe { raw::swml_rs_subscribe_own(name.as_ptr(), name.len(), message, f as *mut c_void) != 0 }
    }
}

pub mod patch {
    //! Changes to the game's own code, where a hook isn't enough. Each takes the bytes that must be there now, so a game update
    //! switches the patch off and never writes over something else.
    use super::*;
    /// The registers at a `mid_hook!`; what the handler writes is what the game goes on with.
    #[repr(C)]
    #[derive(Clone, Copy, Debug)]
    pub struct Registers {
        pub r15: u64, pub r14: u64, pub r13: u64, pub r12: u64, pub r11: u64, pub r10: u64, pub r9: u64, pub r8: u64,
        pub rdi: u64, pub rsi: u64, pub rbp: u64, pub rdx: u64, pub rcx: u64, pub rbx: u64, pub rax: u64, pub flags: u64,
    }
    #[doc(hidden)]
    pub fn swml_write_code_unchecked(live: usize, expected: &[u8], bytes: &[u8]) -> bool {
        expected.len() == bytes.len() && !bytes.is_empty() && unsafe { raw::swml_rs_write_code(live, expected.as_ptr(), bytes.as_ptr(), bytes.len()) }
    }
    #[doc(hidden)]
    pub fn swml_mid_hook_unchecked(live: usize, expected: &[u8], handler: extern "C" fn(&mut Registers)) -> bool {
        unsafe { raw::swml_rs_mid_hook(live, expected.as_ptr(), expected.len(), handler) }
    }
}
/// Replaces bytes of the game's code: `write_code!(address, [0x74, 0x05], [0xEB, 0x05])`, the bytes there now and the new ones. Both are
/// constants: what the review reads is what gets written. False when the game's code is not what was expected.
#[macro_export]
macro_rules! write_code { ($live:expr, [$($old:literal),+ $(,)?], [$($new:literal),+ $(,)?]) => {
    $crate::patch::swml_write_code_unchecked($live, const { &[$($old),+] }, const { &[$($new),+] })
} }
/// Runs `handler` in the middle of a game function, right after the 5 to 32 bytes of whole instructions given, which move with it:
/// none of them may be a jump, a call or name an address relative to itself.
#[macro_export]
macro_rules! mid_hook { ($live:expr, [$($old:literal),+ $(,)?], $handler:ident) => {
    $crate::patch::swml_mid_hook_unchecked($live, const { &[$($old),+] }, const { $handler })
} }

pub mod gl {
    use super::*;
    /// An OpenGL function by name, null when there is none: what loaders like `gl::load_with` ask for. Only inside a drawing callback.
    pub fn function(name: &str) -> *const c_void {
        match alloc::ffi::CString::new(name) { Ok(name) => unsafe { raw::swml_rs_gl_function(name.as_ptr()) }, Err(_) => core::ptr::null() }
    }
}

pub mod hooks {
    use super::*;
    use core::cell::UnsafeCell;
    /// A function pointer a hook can use: `unsafe extern "system" fn(...) -> R` only, so a detour with Rust's own calling
    /// convention does not compile.
    pub unsafe trait Function: Copy { #[doc(hidden)] fn pointer(self) -> *mut c_void; }
    macro_rules! functions { ($($a:ident)*) => {
        unsafe impl<R, $($a),*> Function for unsafe extern "system" fn($($a),*) -> R { fn pointer(self) -> *mut c_void { self as *mut c_void } }
    } }
    functions!(); functions!(A); functions!(A B); functions!(A B C); functions!(A B C D); functions!(A B C D E); functions!(A B C D E F);
    functions!(A B C D E F G); functions!(A B C D E F G H); functions!(A B C D E F G H I); functions!(A B C D E F G H I J);
    functions!(A B C D E F G H I J K); functions!(A B C D E F G H I J K L);
    functions!(A B C D E F G H I J K L M); functions!(A B C D E F G H I J K L M N);
    functions!(A B C D E F G H I J K L M N O); functions!(A B C D E F G H I J K L M N O P);
    functions!(A B C D E F G H I J K L M N O P Q); functions!(A B C D E F G H I J K L M N O P Q S);
    functions!(A B C D E F G H I J K L M N O P Q S T); functions!(A B C D E F G H I J K L M N O P Q S T U);

    /// The game's own function behind a hook. Filled in when the hook is made, before the detour can run.
    pub struct Original<F: Function>(UnsafeCell<*mut c_void>, core::marker::PhantomData<F>);
    unsafe impl<F: Function> Sync for Original<F> {}
    impl<F: Function> Original<F> {
        pub const fn new() -> Self { Original(UnsafeCell::new(core::ptr::null_mut()), core::marker::PhantomData) }
        /// The function to call. Panics when the hook was never made.
        pub fn get(&self) -> F {
            let p = unsafe { self.0.get().read_volatile() };
            assert!(!p.is_null(), "this function isn't hooked");
            unsafe { core::mem::transmute_copy(&p) }
        }
    }
    #[doc(hidden)]
    pub fn swml_hook_game_unchecked<F: Function>(original: &'static Original<F>, address: usize, detour: F) -> bool {
        unsafe { raw::swml_rs_hook_game(address, detour.pointer(), original.0.get()) }
    }
    #[doc(hidden)]
    pub fn swml_hook_wrap_unchecked<F: Function>(original: &'static Original<F>, address: usize, detour: F) -> bool {
        unsafe { raw::swml_rs_hook_wrap(address, detour.pointer(), original.0.get()) }
    }
    /// What became of `hook_address_yielding!`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Yield { Hooked, SteppedAside, Failed }
    #[doc(hidden)]
    pub fn swml_hook_yielding_unchecked<F: Function>(original: &'static Original<F>, live: usize, detour: F) -> Yield {
        match unsafe { raw::swml_rs_hook_yielding(live, detour.pointer(), original.0.get()) } { 0 => Yield::Hooked, 1 => Yield::SteppedAside, _ => Yield::Failed }
    }
    #[doc(hidden)]
    pub fn swml_hook_export_unchecked<F: Function>(original: &'static Original<F>, module: &'static CStr, name: &'static CStr, detour: F) -> bool {
        unsafe { raw::swml_rs_hook_export(module.as_ptr(), name.as_ptr(), detour.pointer(), original.0.get()) }
    }
    /// The Windows modules whose functions mods may hook; of kernel32.dll only the clock.
    #[doc(hidden)]
    pub const fn swml_may_hook(module: &str, name: &str) -> bool {
        const fn same(a: &str, b: &str) -> bool {
            let (a, b) = (a.as_bytes(), b.as_bytes());
            if a.len() != b.len() { return false; }
            let mut i = 0;
            while i < a.len() { if a[i] != b[i] { return false; } i += 1; }
            true
        }
        same(module, "opengl32.dll") || same(module, "gdi32.dll") || same(module, "user32.dll") || same(module, "kernel32.dll") && same(name, "QueryPerformanceCounter")
    }
    /// Takes one of this mod's hooks off again. False when SWML can't.
    pub fn unhook(live: usize) -> bool { unsafe { raw::swml_rs_unhook(live) } }
    #[doc(hidden)]
    pub fn swml_hook_address_unchecked<F: Function>(original: &'static Original<F>, live: usize, detour: F) -> bool {
        unsafe { raw::swml_rs_hook_address(live, detour.pointer(), original.0.get()) }
    }
}

/// Hooks a game function: `hook_game!(0x140123450, detour, ORIGINAL)`. The address is SWML's reference build's. Address and detour
/// are constants: what the review reads is what gets hooked.
#[macro_export]
macro_rules! hook_game { ($address:expr, $detour:ident, $original:ident) => { $crate::hooks::swml_hook_game_unchecked(&$original, const { $address }, const { $detour }) } }
/// Hooks a function found while the game runs: `hook_address!(address, detour, ORIGINAL)`.
#[macro_export]
macro_rules! hook_address { ($address:expr, $detour:ident, $original:ident) => { $crate::hooks::swml_hook_address_unchecked(&$original, $address, const { $detour }) } }
/// Like `hook_game!`, for a detour that only wraps the function: it passes on every argument and returns what the game returns.
#[macro_export]
macro_rules! hook_game_wrap { ($address:expr, $detour:ident, $original:ident) => { $crate::hooks::swml_hook_wrap_unchecked(&$original, const { $address }, const { $detour }) } }
/// Like `hook_address!`, for a fix that must not stack on another mod's change of the same function: it steps aside, also later.
#[macro_export]
macro_rules! hook_address_yielding { ($address:expr, $detour:ident, $original:ident) => { $crate::hooks::swml_hook_yielding_unchecked(&$original, $address, const { $detour }) } }
/// Hooks a Windows function: `hook_export!("opengl32.dll", "wglSwapBuffers", detour, ORIGINAL)`. Both names are written out; opengl32,
/// gdi32 and user32 are open, and QueryPerformanceCounter of kernel32.
#[macro_export]
macro_rules! hook_export { ($module:literal, $name:literal, $detour:ident, $original:ident) => {
    $crate::hooks::swml_hook_export_unchecked(&$original, const { assert!($crate::hooks::swml_may_hook($module, $name), "mods may not hook this"); $crate::literal!($module) }, const { $crate::literal!($name) }, const { $detour })
} }
#[doc(hidden)]
#[macro_export]
macro_rules! literal { ($text:literal) => { match core::ffi::CStr::from_bytes_with_nul(concat!($text, "\0").as_bytes()) { Ok(text) => text, Err(_) => panic!("a name with a zero byte in it") } } }
