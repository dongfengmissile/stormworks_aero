//! Native SWML backend (`swml_api.h` v1 + `swml_v2.h` v2).
//! Compiled only under `--features swml`, with zero injector/SWPML/MinHook code.

use std::ffi::{c_char, c_int, c_void, CString, OsString};
use std::mem::{offset_of, size_of};
use std::os::windows::ffi::OsStringExt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};
use std::sync::OnceLock;

use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;

const SWML_OK: i32 = 0;
const SWML_BUFFER_SMALL: i32 = -6;
pub const SWML_NET_MAX_PAYLOAD: usize = 896;

pub type PresentCb = unsafe extern "C" fn(*mut c_void, *mut c_void);
pub type EventCb = unsafe extern "C" fn(*const SwmlEvent, *mut c_void);

type LogFn = unsafe extern "C" fn(*mut c_void, *const c_char);
type ModDirFn = unsafe extern "C" fn(*mut c_void) -> *const u16;
type GameBaseFn = unsafe extern "C" fn() -> usize;
type HookFn = unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void, *mut *mut c_void, *const c_char) -> c_int;
type OnPresentFn = unsafe extern "C" fn(*mut c_void, PresentCb, *mut c_void);
type SetStatusFn = unsafe extern "C" fn(*mut c_void, *const c_char);
type ReportFaultFn = unsafe extern "C" fn(*mut c_void);
type UnhookFn = unsafe extern "C" fn(*mut c_void, *mut c_void);

type SubscribeFn = unsafe extern "C" fn(*mut c_void, *const c_char, EventCb, *mut c_void, *mut u64) -> i32;
type ServicePublishFn = unsafe extern "C" fn(*mut c_void, *const c_char, *const ServiceHeader) -> i32;
type ServiceQueryFn = unsafe extern "C" fn(*mut c_void, *const c_char, u32, u32, *mut *const ServiceHeader) -> i32;
type StorageReadFn = unsafe extern "C" fn(*mut c_void, *const u16, *mut c_void, u32, *mut u32) -> i32;
type StorageWriteFn = unsafe extern "C" fn(*mut c_void, *const u16, *const c_void, u32) -> i32;
type NetworkPeersFn = unsafe extern "C" fn(*mut c_void, *mut SwmlPeer, u32, *mut u32) -> i32;
type NetworkSendFn = unsafe extern "C" fn(*mut c_void, *const SwmlPeer, *const c_char, *const c_void, u32, *mut u64) -> i32;

/// `swml_service_header` from `swml_v2.h`.
#[repr(C)]
pub struct ServiceHeader {
    pub version: u32,
    pub size: u32,
}

/// `swml_event` from `swml_v2.h`.
#[repr(C)]
pub struct SwmlEvent {
    pub size: u32,
    pub lane: u32,
    pub time_ms: u64,
    pub topic: *const c_char,
    pub sender: *const c_char,
    pub data: *const c_void,
    pub data_size: u32,
}

/// `swml_peer` from `swml_v2.h`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct SwmlPeer {
    pub identity: [u8; 16],
    pub generation: u64,
}

/// `swml_network_message` from `swml_v2.h`.
#[repr(C)]
pub struct SwmlNetworkMessage {
    pub peer: SwmlPeer,
    pub data_size: u32,
    pub data: [u8; SWML_NET_MAX_PAYLOAD],
}

/// `swml_api_v2` from `swml_v2.h`.
#[repr(C)]
pub struct ApiV2 {
    version: u32,
    size: u32,
    _capabilities: *const c_void,
    _now_ms: *const c_void,
    _mod_id: *const c_void,
    subscribe: Option<SubscribeFn>,
    _publish: *const c_void,
    _schedule: *const c_void,
    _cancel: *const c_void,
    service_publish: Option<ServicePublishFn>,
    service_query: Option<ServiceQueryFn>,
    _setting_read: *const c_void,
    storage_read: Option<StorageReadFn>,
    storage_write: Option<StorageWriteFn>,
    network_peers: Option<NetworkPeersFn>,
    network_send: Option<NetworkSendFn>,
    _stats: *const c_void,
    _transport_bind: *const c_void,
    _transport_peer: *const c_void,
    _transport_peek: *const c_void,
    _transport_complete: *const c_void,
    _transport_receive: *const c_void,
}

/// `swml_api` from `swml_api.h` through the `unhook` extension (SWML 5.0.4+).
#[repr(C)]
pub struct Api {
    version: u32,
    size: u32,
    log: Option<LogFn>,
    mod_dir: Option<ModDirFn>,
    _logs_dir: *const c_void,
    _settings_path: *const c_void,
    game_base: Option<GameBaseFn>,
    _game_build_known: *const c_void,
    hook: Option<HookFn>,
    _hook_export: *const c_void,
    on_present: Option<OnPresentFn>,
    _on_frame: *const c_void,
    _on_loop: *const c_void,
    set_status: Option<SetStatusFn>,
    v2: *const ApiV2,
    _v3: *const c_void,
    _v4: *const c_void,
    _runtime_status: *const c_void,
    report_fault: Option<ReportFaultFn>,
    _port_info: *const c_void,
    _port_ranges: *const c_void,
    _port_fields: *const c_void,
    _status_line: *const c_void,
    _host_info: *const c_void,
    unhook: Option<UnhookFn>,
}

struct State {
    module: usize,
    log: Option<LogFn>,
    mod_dir: Option<PathBuf>,
    game_base: Option<GameBaseFn>,
    hook: HookFn,
    on_present: Option<OnPresentFn>,
    unhook: UnhookFn,
    set_status: SetStatusFn,
    report_fault: Option<ReportFaultFn>,
    subscribe: Option<SubscribeFn>,
    service_publish: Option<ServicePublishFn>,
    service_query: Option<ServiceQueryFn>,
    storage_read: Option<StorageReadFn>,
    storage_write: Option<StorageWriteFn>,
    network_peers: Option<NetworkPeersFn>,
    network_send: Option<NetworkSendFn>,
}

static STATE: OnceLock<State> = OnceLock::new();
static STATUS_SET: AtomicBool = AtomicBool::new(false);

fn wide_to_path(ptr: *const u16) -> Option<PathBuf> {
    if ptr.is_null() {
        return None;
    }
    let mut len = 0usize;
    unsafe {
        while len < 4096 && *ptr.add(len) != 0 {
            len += 1;
        }
        (len > 0).then(|| PathBuf::from(OsString::from_wide(std::slice::from_raw_parts(ptr, len))))
    }
}

fn to_wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain([0]).collect()
}

fn to_cstring(s: &str) -> CString {
    let clean = s.replace('\0', " ");
    CString::new(clean).unwrap_or_default()
}

/// # Safety
/// `api` and `module` must be the table and mod handle passed by SWML to `swml_mod_init`.
pub unsafe fn init(api: *const Api, module: *mut c_void, bootstrap: fn() -> bool) -> c_int {
    if api.is_null() || module.is_null() {
        return 0;
    }
    let version = (&raw const (*api).version).read();
    let size = (&raw const (*api).size).read() as usize;
    if version < 1 || size < offset_of!(Api, v2) {
        return 0;
    }
    let Some(set_status) = (&raw const (*api).set_status).read() else {
        return 0;
    };
    if size < size_of::<Api>() {
        set_status(module, c"failed: requires SWML shared hooks and rollback (5.0.4 or newer)".as_ptr());
        return 0;
    }
    let (Some(hook), Some(unhook)) = ((&raw const (*api).hook).read(), (&raw const (*api).unhook).read()) else {
        set_status(module, c"failed: SWML shared hooks unavailable".as_ptr());
        return 0;
    };
    let log = (&raw const (*api).log).read();
    let mod_dir = (&raw const (*api).mod_dir).read().and_then(|f| wide_to_path(f(module)));
    let game_base = (&raw const (*api).game_base).read();
    let on_present = (&raw const (*api).on_present).read();
    let report_fault = (&raw const (*api).report_fault).read();

    let (mut subscribe, mut service_publish, mut service_query, mut storage_read, mut storage_write, mut network_peers, mut network_send) =
        (None, None, None, None, None, None, None);
    if version >= 2 && size >= offset_of!(Api, v2) + size_of::<*const ApiV2>() {
        let v2 = (&raw const (*api).v2).read();
        if !v2.is_null() && (&raw const (*v2).version).read() >= 1 && (&raw const (*v2).size).read() as usize >= size_of::<ApiV2>() {
            subscribe = (&raw const (*v2).subscribe).read();
            service_publish = (&raw const (*v2).service_publish).read();
            service_query = (&raw const (*v2).service_query).read();
            storage_read = (&raw const (*v2).storage_read).read();
            storage_write = (&raw const (*v2).storage_write).read();
            network_peers = (&raw const (*v2).network_peers).read();
            network_send = (&raw const (*v2).network_send).read();
        }
    }

    if STATE
        .set(State {
            module: module as usize,
            log,
            mod_dir,
            game_base,
            hook,
            on_present,
            unhook,
            set_status,
            report_fault,
            subscribe,
            service_publish,
            service_query,
            storage_read,
            storage_write,
            network_peers,
            network_send,
        })
        .is_err()
    {
        return 0;
    }

    STATUS_SET.store(false, Ordering::Relaxed);
    let started = std::panic::catch_unwind(bootstrap).unwrap_or_else(|_| {
        self::report_fault();
        false
    });
    if !STATUS_SET.load(Ordering::Relaxed) {
        let status = if started { c"OK" } else { c"failed: see mod log" };
        set_status(module, status.as_ptr());
    }
    c_int::from(started)
}

#[cfg(feature = "logging")]
fn install_panic_hook() {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let message =
            info.payload().downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| info.payload().downcast_ref::<String>().cloned()).unwrap_or_default();
        let at = info.location().map(|l| format!("{}:{}", l.file(), l.line())).unwrap_or_default();
        log(&format!("PANIC: {} at {at} stage={}", message.replace('\n', " "), crate::fault::stage_name(crate::fault::STAGE.load(Ordering::Relaxed))));
        report_fault();
        previous(info);
    }));
}

pub(super) fn start(name: &str, game_build: &str, plugin_build: &str) -> Option<PathBuf> {
    let state = STATE.get()?;
    #[cfg(feature = "logging")]
    install_panic_hook();
    let dir = state.mod_dir.clone().or_else(|| crate::memory::self_module_path().and_then(|p| p.parent().map(PathBuf::from))).unwrap_or_else(|| PathBuf::from("."));
    log(&format!("{name} bootstrap start (SWML) build={game_build} plugin={plugin_build}"));
    let base = state.game_base.map(|f| unsafe { f() }).filter(|&b| b != 0).unwrap_or_else(|| unsafe { GetModuleHandleW(std::ptr::null()) } as usize);
    if base == 0 {
        log("could not resolve the main module base");
        set_status("failed: game base unresolved");
        return None;
    }
    crate::state::MODULE_BASE.store(base, Ordering::SeqCst);
    Some(dir)
}

pub(super) fn log(message: &str) {
    let Some(state) = STATE.get() else { return };
    let Some(f) = state.log else { return };
    let msg = to_cstring(message);
    unsafe { f(state.module as *mut c_void, msg.as_ptr()) };
}

pub(super) fn set_status(text: &str) {
    let Some(state) = STATE.get() else { return };
    STATUS_SET.store(true, Ordering::Relaxed);
    let msg = to_cstring(text);
    unsafe { (state.set_status)(state.module as *mut c_void, msg.as_ptr()) };
}

pub(super) fn report_fault() {
    let Some(state) = STATE.get() else { return };
    if let Some(f) = state.report_fault {
        unsafe { f(state.module as *mut c_void) };
    }
}

/// Reads mod-local storage via SWML v2 `storage_read` (falling back to `<mod_dir>/<file_name>`
/// and then a read-only migration fallback from `%APPDATA%\Stormworks\<file_name>`).
pub(super) fn read_settings(file_name: &str) -> Option<String> {
    let state = STATE.get()?;
    if let Some(read) = state.storage_read {
        let name = to_wide(file_name);
        let mut needed = 0u32;
        let probe = unsafe { read(state.module as *mut c_void, name.as_ptr(), std::ptr::null_mut(), 0, &mut needed) };
        if (probe == SWML_OK || probe == SWML_BUFFER_SMALL) && needed > 0 && needed <= 1024 * 1024 {
            let mut buf = vec![0u8; needed as usize];
            let mut got = 0u32;
            if unsafe { read(state.module as *mut c_void, name.as_ptr(), buf.as_mut_ptr().cast(), needed, &mut got) } == SWML_OK {
                buf.truncate((got as usize).min(buf.len()));
                if let Ok(text) = String::from_utf8(buf) {
                    return Some(text);
                }
            }
        }
    }
    if let Some(dir) = &state.mod_dir {
        if let Ok(text) = std::fs::read_to_string(dir.join(file_name)) {
            return Some(text);
        }
    }
    // Read-only fallback so existing players keep their previous settings on first SWML launch.
    let legacy = crate::plugin::appdata().join(file_name);
    std::fs::read_to_string(legacy).ok()
}

/// Writes mod-local storage via SWML v2 `storage_write` (falling back to `<mod_dir>/<file_name>`).
pub(super) fn write_settings(file_name: &str, text: &str) -> Result<(), String> {
    let Some(state) = STATE.get() else {
        return Err("SWML host not initialized".into());
    };
    if let Some(write) = state.storage_write {
        let name = to_wide(file_name);
        let bytes = text.as_bytes();
        let res = unsafe { write(state.module as *mut c_void, name.as_ptr(), bytes.as_ptr().cast(), bytes.len() as u32) };
        if res == SWML_OK {
            return Ok(());
        }
        return Err(format!("SWML storage_write({file_name}) failed: {res}"));
    }
    let Some(dir) = &state.mod_dir else {
        return Err("SWML mod_dir unavailable".into());
    };
    let path = dir.join(file_name);
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, text)
        .and_then(|_| std::fs::rename(&tmp, &path))
        .map_err(|e| format!("settings not saved to {}: {e}", path.display()))
}

pub(super) unsafe fn hook_create(name: &str, at: usize, detour: *mut c_void, slot: &'static AtomicPtr<c_void>) -> Result<(), String> {
    let Some(state) = STATE.get() else {
        return Err(format!("SWML not initialized for hook {name}"));
    };
    let label = to_cstring(name);
    // SWML retains `slot` and can relink it if a lower detour is removed.
    if (state.hook)(state.module as *mut c_void, at as *mut c_void, detour, slot.as_ptr(), label.as_ptr()) == 0 {
        return Err(format!("SWML could not hook {name}"));
    }
    Ok(())
}

pub(super) unsafe fn hook_enable(_name: &str, _at: usize) -> Result<(), String> {
    // SWML enables hooks together after every mod has initialized.
    Ok(())
}

pub(super) unsafe fn hook_remove(at: usize) {
    if let Some(state) = STATE.get() {
        (state.unhook)(state.module as *mut c_void, at as *mut c_void);
    }
}

pub(super) unsafe fn hook_enable_group(_targets: &[(&str, usize)]) -> Result<(), String> {
    Ok(())
}

/// Publish a static C service table via SWML v2 (`service_publish`).
/// # Safety
/// `header` must point to a `'static` `#[repr(C)]` struct starting with [`ServiceHeader`].
pub unsafe fn service_publish(name: &str, header: *const ServiceHeader) -> bool {
    let Some(state) = STATE.get() else { return false };
    let Some(publish) = state.service_publish else { return false };
    let cname = to_cstring(name);
    publish(state.module as *mut c_void, cname.as_ptr(), header) == SWML_OK
}

/// Query a C service table published by another SWML mod via SWML v2 (`service_query`).
/// # Safety
/// The returned pointer must be cast only to the matching `#[repr(C)]` service struct.
pub unsafe fn service_query(name: &str, version: u32, min_size: u32) -> Option<*const ServiceHeader> {
    let state = STATE.get()?;
    let query = state.service_query?;
    let cname = to_cstring(name);
    let mut out: *const ServiceHeader = std::ptr::null();
    if query(state.module as *mut c_void, cname.as_ptr(), version, min_size, &mut out) == SWML_OK && !out.is_null() {
        Some(out)
    } else {
        None
    }
}

/// Register a render-thread callback invoked by SWML just before each `SwapBuffers`
/// with the game's OpenGL context current.
/// # Safety
/// `cb` and `ctx` must remain valid for the process lifetime.
pub unsafe fn register_present(cb: PresentCb, ctx: *mut c_void) -> bool {
    let Some(state) = STATE.get() else { return false };
    let Some(on_present) = state.on_present else { return false };
    on_present(state.module as *mut c_void, cb, ctx);
    true
}

/// Install a Dear ImGui overlay driven by SWML's `on_present` callback (no `hudhook`/`minhook`).
#[cfg(feature = "bind")]
pub fn install_overlay<T: crate::overlay::OverlayApp>(app: T) -> Result<(), String> {
    super::swml_overlay::install(app)
}

/// Enumerate connected SWML v2 network peers (provided by Network Fixes).
pub fn network_peers() -> Vec<SwmlPeer> {
    let Some(state) = STATE.get() else { return Vec::new() };
    let Some(f) = state.network_peers else { return Vec::new() };
    let mut needed = 0u32;
    let probe = unsafe { f(state.module as *mut c_void, std::ptr::null_mut(), 0, &mut needed) };
    if (probe != SWML_OK && probe != SWML_BUFFER_SMALL) || needed == 0 || needed > 256 {
        return Vec::new();
    }
    let mut out = vec![SwmlPeer::default(); needed as usize];
    let mut got = 0u32;
    if unsafe { f(state.module as *mut c_void, out.as_mut_ptr(), needed, &mut got) } == SWML_OK {
        out.truncate((got as usize).min(out.len()));
        out
    } else {
        Vec::new()
    }
}

/// Send one SWML v2 network packet (`data.len() <= SWML_NET_MAX_PAYLOAD`) to `peer` on `topic`.
pub fn network_send(peer: &SwmlPeer, topic: &str, data: &[u8]) -> bool {
    if data.len() > SWML_NET_MAX_PAYLOAD {
        return false;
    }
    let Some(state) = STATE.get() else { return false };
    let Some(f) = state.network_send else { return false };
    let ctopic = to_cstring(topic);
    let mut op = 0u64;
    let ptr = if data.is_empty() { std::ptr::null() } else { data.as_ptr().cast() };
    unsafe { f(state.module as *mut c_void, peer, ctopic.as_ptr(), ptr, data.len() as u32, &mut op) == SWML_OK }
}

/// Subscribe to an SWML v2 event/network topic.
/// # Safety
/// `cb` and `ctx` must remain valid for the process lifetime.
pub unsafe fn subscribe(topic: &str, cb: EventCb, ctx: *mut c_void) -> bool {
    let Some(state) = STATE.get() else { return false };
    let Some(f) = state.subscribe else { return false };
    let ctopic = to_cstring(topic);
    let mut handle = 0u64;
    f(state.module as *mut c_void, ctopic.as_ptr(), cb, ctx, &mut handle) == SWML_OK
}

#[cfg(target_pointer_width = "64")]
const _: () = assert!(
    offset_of!(Api, log) == 8
        && offset_of!(Api, mod_dir) == 16
        && offset_of!(Api, game_base) == 40
        && offset_of!(Api, hook) == 56
        && offset_of!(Api, on_present) == 72
        && offset_of!(Api, set_status) == 96
        && offset_of!(Api, v2) == 104
        && offset_of!(Api, report_fault) == 136
        && offset_of!(Api, unhook) == 184
        && offset_of!(ApiV2, subscribe) == 32
        && offset_of!(ApiV2, service_publish) == 64
        && offset_of!(ApiV2, service_query) == 72
        && offset_of!(ApiV2, storage_read) == 88
        && offset_of!(ApiV2, storage_write) == 96
        && offset_of!(ApiV2, network_peers) == 104
        && offset_of!(ApiV2, network_send) == 112
        && size_of::<ApiV2>() == 168
        && offset_of!(SwmlEvent, data) == 32
        && offset_of!(SwmlEvent, data_size) == 40
        && size_of::<SwmlEvent>() == 48
        && offset_of!(SwmlPeer, generation) == 16
        && size_of::<SwmlPeer>() == 24
        && offset_of!(SwmlNetworkMessage, data_size) == 24
        && offset_of!(SwmlNetworkMessage, data) == 28
        && size_of::<SwmlNetworkMessage>() == 928
);
