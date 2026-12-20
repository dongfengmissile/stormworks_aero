//! The plugins' own messages to other players through the game's Steam networking
//! (`ISteamNetworkingMessages`, the interface the game uses), on a channel of their own that the
//! game never reads (knowledge/multiplayer.md "Steam networking"). Only over sessions the game
//! already has: nothing here opens a connection.

use crate::hostsync::{Role, Transport};
use crate::logging::log_line;
use crate::state::MODULE_BASE;
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};
use windows_sys::Win32::System::LibraryLoader::{GetModuleHandleA, GetProcAddress};

/// `ISteamNetworkingMessages` vtable slots (Steamworks SDK).
const SLOT_SEND: usize = 0;
const SLOT_RECEIVE: usize = 1;
const SLOT_SESSION_INFO: usize = 5;
/// `SteamNetworkingMessage_t`.
const OFF_MSG_DATA: usize = 0x00;
const OFF_MSG_SIZE: usize = 0x08;
const OFF_MSG_PEER: usize = 0x10;
const OFF_MSG_RELEASE: usize = 0xB8;
const IDENTITY_STEAM_ID: i32 = 16;
const SEND_RELIABLE: i32 = 8;
const SEND_UNRELIABLE_NO_NAGLE: i32 = 1;
const STATE_CONNECTED: i32 = 3;
const MAX_MESSAGE: usize = 1 << 16;

/// `SteamNetworkingIdentity` (136 bytes): type, size of the value, then the value.
#[repr(C)]
struct Identity {
    kind: i32,
    size: i32,
    id: u64,
    rest: [u32; 30],
}

impl Identity {
    fn steam(id: u64) -> Self {
        Identity { kind: IDENTITY_STEAM_ID, size: 8, id, rest: [0; 30] }
    }
}

type GetUser = unsafe extern "C" fn() -> i32;
type FindInterface = unsafe extern "C" fn(i32, *const u8) -> usize;
type Send = unsafe extern "system" fn(usize, *const Identity, *const u8, u32, i32, i32) -> i32;
type Receive = unsafe extern "system" fn(usize, i32, *mut usize, i32) -> i32;
type SessionInfo = unsafe extern "system" fn(usize, *const Identity, usize, usize) -> i32;
type Release = unsafe extern "system" fn(usize);

static IFACE: AtomicUsize = AtomicUsize::new(0);

/// The game's `ISteamNetworkingMessages`, once Steam is up.
fn iface() -> Option<usize> {
    let i = IFACE.load(Ordering::Relaxed);
    if i != 0 {
        return Some(i);
    }
    static WARNED: AtomicBool = AtomicBool::new(false);
    let found = unsafe {
        let m = GetModuleHandleA(c"steam_api64.dll".as_ptr().cast());
        let user = GetProcAddress(m, c"SteamAPI_GetHSteamUser".as_ptr().cast());
        let find = GetProcAddress(m, c"SteamInternal_FindOrCreateUserInterface".as_ptr().cast());
        match (m.is_null(), user, find) {
            (false, Some(user), Some(find)) => {
                let user = std::mem::transmute::<_, GetUser>(user)();
                let find = std::mem::transmute::<_, FindInterface>(find);
                if user != 0 { find(user, c"SteamNetworkingMessages002".as_ptr().cast()) } else { 0 }
            }
            _ => 0,
        }
    };
    if found == 0 || !crate::memory::readable(found, 8) {
        if !WARNED.swap(true, Ordering::Relaxed) {
            log_line("steam net: no SteamNetworkingMessages002 (Steam not up?); plugin messages off");
        }
        return None;
    }
    IFACE.store(found, Ordering::Relaxed);
    log_line(&format!("steam net: SteamNetworkingMessages002 at {found:#x}"));
    Some(found)
}

unsafe fn slot(i: usize, n: usize) -> usize {
    // Network Fixes can swap the whole table after Steam initializes.
    let table = AtomicPtr::from_ptr(i as *mut *mut usize).load(Ordering::Acquire);
    *table.add(n)
}

/// The game has a live session with `peer`.
pub fn connected(peer: u64) -> bool {
    let Some(i) = iface() else { return false };
    unsafe { std::mem::transmute::<usize, SessionInfo>(slot(i, SLOT_SESSION_INFO))(i, &Identity::steam(peer), 0, 0) == STATE_CONNECTED }
}

/// One of the plugin's channels, separate from the game's 0..=7 and 15 and the loader's channels.
pub struct Channel(pub i32);

impl Channel {
    /// Sends `data` to `to` unreliably and at once (a stream whose next message replaces this
    /// one). Check `connected(to)` first: a send to a peer without a session opens one. Returns
    /// Steam's EResult (1 = OK, 0 = no interface).
    pub fn send_unreliable(&self, to: u64, data: &[u8]) -> i32 {
        let Some(i) = iface() else { return 0 };
        unsafe { std::mem::transmute::<usize, Send>(slot(i, SLOT_SEND))(i, &Identity::steam(to), data.as_ptr(), data.len() as u32, SEND_UNRELIABLE_NO_NAGLE, self.0) }
    }
}

impl Transport for Channel {
    fn connected(&self, peer: u64) -> bool {
        connected(peer)
    }

    fn send(&mut self, to: u64, data: &[u8]) -> bool {
        let Some(i) = iface() else { return false };
        if !connected(to) {
            return false;
        }
        let r = unsafe { std::mem::transmute::<usize, Send>(slot(i, SLOT_SEND))(i, &Identity::steam(to), data.as_ptr(), data.len() as u32, SEND_RELIABLE, self.0) };
        if r != 1 {
            log_line(&format!("steam net: send to {to} on channel {:#x} failed (EResult {r})", self.0));
        }
        r == 1
    }

    fn receive(&mut self) -> Vec<(u64, Vec<u8>)> {
        let Some(i) = iface() else { return Vec::new() };
        let mut out = Vec::new();
        loop {
            let mut msgs = [0usize; 16];
            let n = unsafe { std::mem::transmute::<usize, Receive>(slot(i, SLOT_RECEIVE))(i, self.0, msgs.as_mut_ptr(), 16) };
            for &m in &msgs[..n.clamp(0, 16) as usize] {
                unsafe {
                    let data = *((m + OFF_MSG_DATA) as *const usize);
                    let size = *((m + OFF_MSG_SIZE) as *const i32) as usize;
                    let peer = &*((m + OFF_MSG_PEER) as *const Identity);
                    if peer.kind == IDENTITY_STEAM_ID && size <= MAX_MESSAGE && (size == 0 || data != 0) {
                        let bytes = if size == 0 { Vec::new() } else { std::slice::from_raw_parts(data as *const u8, size).to_vec() };
                        out.push((peer.id, bytes));
                    }
                    let release = *((m + OFF_MSG_RELEASE) as *const usize);
                    if release != 0 {
                        std::mem::transmute::<usize, Release>(release)(m);
                    }
                }
            }
            if n < 16 {
                return out;
            }
        }
    }
}

/// The game's session flags `(multiplayer, authoritative)`; None before the game is resolved.
/// They are byte globals at unaligned addresses: only a readability check, never `ptr_ok`.
pub fn session() -> Option<(bool, bool)> {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let addrs = crate::addrs::get();
    let (rva_m, rva_a) = (addrs.net_is_multiplayer?, addrs.net_is_authoritative?);
    let (m_addr, a_addr) = (base.wrapping_add(rva_m), base.wrapping_add(rva_a));
    if base == 0 || !crate::memory::readable(m_addr, 1) || !crate::memory::readable(a_addr, 1) {
        return None;
    }
    unsafe { Some((*(m_addr as *const u8) != 0, *(a_addr as *const u8) != 0)) }
}

/// This game's part in a multiplayer session (listen server; dedicated servers are not analysed).
pub fn role() -> Role {
    match session() {
        Some((true, true)) => Role::Host,
        Some((true, false)) => host_steam_id().map_or(Role::Off, Role::Client),
        _ => Role::Off,
    }
}

/// The game's net object, from its last `net_client_connect`.
static NET: AtomicUsize = AtomicUsize::new(0);
type Connect = unsafe extern "system" fn(usize, u64) -> usize;
static O_CONNECT: crate::hook::Original<Connect> = crate::hook::Original::new();

unsafe extern "system" fn connect_detour(net: usize, host: u64) -> usize {
    let _ = std::panic::catch_unwind(|| {
        NET.store(net, Ordering::Relaxed);
        log_line(&format!("steam net: joining host {host}"));
    });
    O_CONNECT.get().map_or(0, |o| o(net, host))
}

/// Hooks the game's connect, so that a client knows its host. Call once at bootstrap, under
/// `hook::Exclusive`.
/// # Safety
/// Hooks the game.
pub unsafe fn install() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    match crate::hook::install_rva("net_client_connect", base, crate::addrs::get().net_client_connect, connect_detour as *mut std::ffi::c_void, &O_CONNECT) {
        Ok(_) => log_line("steam net: connect hook installed (clients know their host)"),
        Err(e) => log_line(&format!("{e}; a client does not know its host, plugin messages off")),
    }
}

/// Client: the host's SteamID64, as the game connected to it (the game keeps it in the net object).
fn host_steam_id() -> Option<u64> {
    let net = NET.load(Ordering::Relaxed);
    let at = net + crate::offsets::OFF_NET_HOST_STEAM_ID;
    (net != 0 && crate::memory::readable(at, 8)).then(|| unsafe { *(at as *const u64) }).filter(|&id| id != 0)
}
