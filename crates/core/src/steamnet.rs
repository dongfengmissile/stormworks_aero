//! Multiplayer plugin messages over the game's existing session.
//!
//! - `standalone`: talks directly to the game's `ISteamNetworkingMessages` interface on dedicated
//!   plugin channels (never opens a connection; only uses sessions the game already has).
//! - `swml`: routes through SWML SDK v2 (`network_peers`, `network_send`, `subscribe`), using a
//!   bounded chunk envelope to stay within `SWML_NET_MAX_PAYLOAD` (896 bytes) with zero direct
//!   `steam_api64.dll` lookups.

use std::sync::atomic::{AtomicUsize, Ordering};

use crate::hostsync::{Role, Transport};
use crate::logging::log_line;
use crate::state::MODULE_BASE;

/// One logical plugin message channel (`standalone`: Steam channel id; `swml`: namespaced topic).
pub struct Channel(pub i32);

/// The game's session flags `(multiplayer, authoritative)`; `None` before the game is resolved.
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

/// The game's net object, from its last `net_client_connect`.
static NET: AtomicUsize = AtomicUsize::new(0);
type Connect = unsafe extern "system" fn(usize, u64) -> usize;
static O_CONNECT: crate::hook::Original<Connect> = crate::hook::Original::new();

unsafe extern "system" fn connect_detour(net: usize, host: u64) -> usize {
    let _ = std::panic::catch_unwind(|| {
        NET.store(net, Ordering::Relaxed);
        log_line(&format!("steam net: joining host {host}"));
    });
    crate::hook::get_orig(&O_CONNECT).map_or(0, |o| o(net, host))
}

/// Hooks the game's connect, so that a client knows its host. Call once at bootstrap, under
/// `hook::Exclusive`.
/// # Safety
/// Hooks the game.
pub unsafe fn install() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    #[cfg(feature = "standalone")]
    match crate::hook::install_rva("net_client_connect", base, crate::addrs::get().net_client_connect, connect_detour as *mut std::ffi::c_void, &O_CONNECT) {
        Ok(_) => log_line("steam net: connect hook installed (clients know their host)"),
        Err(e) => log_line(&format!("{e}; a client does not know its host, plugin messages off")),
    }
    #[cfg(not(feature = "standalone"))]
    {
        imp::subscribe_all();
        if let Some(rva) = crate::addrs::get().net_client_connect {
            let at = base + rva;
            if crate::hook::verify(at, &[]) && swml::hook_address!(at, connect_detour, O_CONNECT) {
                log_line("steam net: connect hook installed (clients know their host)");
                return;
            }
        }
        log_line("net_client_connect hook failed; a client does not know its host, plugin messages off");
    }
}

/// Client: the host's SteamID64, as the game connected to it (the game keeps it in the net object).
fn host_steam_id() -> Option<u64> {
    let net = NET.load(Ordering::Relaxed);
    let at = net + crate::offsets::OFF_NET_HOST_STEAM_ID;
    (net != 0 && crate::memory::readable(at, 8)).then(|| unsafe { *(at as *const u64) }).filter(|&id| id != 0)
}

/// The game has a live session with `peer`.
pub fn connected(peer: u64) -> bool {
    imp::connected(peer)
}

/// This game's part in a multiplayer session (listen server; dedicated servers are not analysed).
pub fn role() -> Role {
    imp::role()
}

impl Channel {
    /// Sends `data` to `to` unreliably (stream update whose next message replaces this one).
    /// Returns 1 on acceptance, 0 if not sent.
    pub fn send_unreliable(&self, to: u64, data: &[u8]) -> i32 {
        imp::send_unreliable(self.0, to, data)
    }
}

impl Transport for Channel {
    fn connected(&self, peer: u64) -> bool {
        imp::connected(peer)
    }

    fn send(&mut self, to: u64, data: &[u8]) -> bool {
        imp::send_reliable(self.0, to, data)
    }

    fn receive(&mut self) -> Vec<(u64, Vec<u8>)> {
        imp::receive(self.0)
    }
}

#[cfg(feature = "standalone")]
mod imp {
    use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};
    use windows_sys::Win32::System::LibraryLoader::{GetModuleHandleA, GetProcAddress};

    use super::{host_steam_id, session};
    use crate::hostsync::Role;
    use crate::logging::log_line;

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

    pub(super) fn connected(peer: u64) -> bool {
        let Some(i) = iface() else { return false };
        unsafe { std::mem::transmute::<usize, SessionInfo>(slot(i, SLOT_SESSION_INFO))(i, &Identity::steam(peer), 0, 0) == STATE_CONNECTED }
    }

    pub(super) fn role() -> Role {
        match session() {
            Some((true, true)) => Role::Host,
            Some((true, false)) => host_steam_id().map_or(Role::Off, Role::Client),
            _ => Role::Off,
        }
    }

    pub(super) fn send_unreliable(channel: i32, to: u64, data: &[u8]) -> i32 {
        let Some(i) = iface() else { return 0 };
        unsafe { std::mem::transmute::<usize, Send>(slot(i, SLOT_SEND))(i, &Identity::steam(to), data.as_ptr(), data.len() as u32, SEND_UNRELIABLE_NO_NAGLE, channel) }
    }

    pub(super) fn send_reliable(channel: i32, to: u64, data: &[u8]) -> bool {
        let Some(i) = iface() else { return false };
        if !connected(to) {
            return false;
        }
        let r = unsafe { std::mem::transmute::<usize, Send>(slot(i, SLOT_SEND))(i, &Identity::steam(to), data.as_ptr(), data.len() as u32, SEND_RELIABLE, channel) };
        if r != 1 {
            log_line(&format!("steam net: send to {to} on channel {channel:#x} failed (EResult {r})"));
        }
        r == 1
    }

    pub(super) fn receive(channel: i32) -> Vec<(u64, Vec<u8>)> {
        let Some(i) = iface() else { return Vec::new() };
        let mut out = Vec::new();
        loop {
            let mut msgs = [0usize; 16];
            let n = unsafe { std::mem::transmute::<usize, Receive>(slot(i, SLOT_RECEIVE))(i, channel, msgs.as_mut_ptr(), 16) };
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

#[cfg(not(feature = "standalone"))]
mod imp {
    use std::collections::HashMap;
    use std::sync::atomic::{AtomicU8, Ordering};
    use std::sync::{LazyLock, Mutex, Once};

    use super::{host_steam_id, session};
    use crate::hostsync::{chunk, Role};
    use crate::logging::log_line;

    const MAX_INBOX: usize = 256;
    const CH_SYNC: i32 = 0x5357_4145;
    const CH_MOTION: i32 = 0x5357_4146;
    const CH_GLOAD: i32 = 0x5357_4147;
    const CH_FLEX: i32 = 0x5357_4148;
    const CH_MODJET: i32 = 0x5357_414A;

    fn topic_name(channel: i32) -> Option<&'static str> {
        match channel {
            CH_SYNC => Some("sync"),
            CH_MOTION => Some("motion"),
            CH_GLOAD => Some("gload"),
            CH_FLEX => Some("flex"),
            CH_MODJET => Some("modjet"),
            _ => None,
        }
    }

    fn peer_id(peer: &swml::net::Peer) -> u64 {
        let raw: [u8; 24] = unsafe { std::mem::transmute_copy(peer) };
        if raw[8..16] == [0; 8] {
            let low = u64::from_le_bytes(raw[0..8].try_into().unwrap());
            if low != 0 {
                return low;
            }
        }
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for b in &raw[0..16] {
            h ^= *b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        if h == 0 { 1 } else { h }
    }

    fn find_peer(id: u64) -> Option<swml::net::Peer> {
        swml::net::peers().into_iter().find(|p| peer_id(p) == id)
    }

    #[derive(Default)]
    struct Inbox {
        reassembler: chunk::Reassembler,
        messages: Vec<(u64, Vec<u8>)>,
    }

    static INBOXES: LazyLock<Mutex<HashMap<i32, Inbox>>> = LazyLock::new(Default::default);
    static SUBSCRIBED: Once = Once::new();
    static SEQ: AtomicU8 = AtomicU8::new(0);

    fn push_msg(channel: i32, msg: &swml::net::Message<'_>) {
        let from = peer_id(&msg.peer);
        let mut map = INBOXES.lock().unwrap_or_else(|p| p.into_inner());
        let inbox = map.entry(channel).or_default();
        if let Some(full) = inbox.reassembler.push(from, msg.data) {
            if inbox.messages.len() >= MAX_INBOX {
                inbox.messages.remove(0);
            }
            inbox.messages.push((from, full));
        }
    }

    fn on_sync(m: &swml::net::Message<'_>) {
        push_msg(CH_SYNC, m);
    }
    fn on_motion(m: &swml::net::Message<'_>) {
        push_msg(CH_MOTION, m);
    }
    fn on_gload(m: &swml::net::Message<'_>) {
        push_msg(CH_GLOAD, m);
    }
    fn on_flex(m: &swml::net::Message<'_>) {
        push_msg(CH_FLEX, m);
    }
    fn on_modjet(m: &swml::net::Message<'_>) {
        push_msg(CH_MODJET, m);
    }

    pub(super) fn subscribe_all() {
        SUBSCRIBED.call_once(|| {
            let ok = swml::net::on_message("sync", on_sync)
                && swml::net::on_message("motion", on_motion)
                && swml::net::on_message("gload", on_gload)
                && swml::net::on_message("flex", on_flex)
                && swml::net::on_message("modjet", on_modjet);
            if !ok {
                log_line("swml net: failed to subscribe to one or more message topics");
            }
        });
    }

    pub(super) fn connected(peer: u64) -> bool {
        find_peer(peer).is_some()
    }

    pub(super) fn role() -> Role {
        match session() {
            Some((true, true)) => Role::Host,
            Some((true, false)) => {
                let peers = swml::net::peers();
                if let Some(host) = host_steam_id() {
                    if peers.iter().any(|p| peer_id(p) == host) {
                        return Role::Client(host);
                    }
                    if peers.len() == 1 {
                        return Role::Client(peer_id(&peers[0]));
                    }
                    return Role::Client(host);
                }
                if peers.len() == 1 {
                    Role::Client(peer_id(&peers[0]))
                } else {
                    Role::Off
                }
            }
            _ => Role::Off,
        }
    }

    pub(super) fn send_reliable(channel: i32, to: u64, data: &[u8]) -> bool {
        subscribe_all();
        let Some(name) = topic_name(channel) else { return false };
        let Some(peer) = find_peer(to) else { return false };
        let seq = SEQ.fetch_add(1, Ordering::Relaxed);
        let pkts = chunk::encode(seq, data, swml::net::MAX_MESSAGE);
        !pkts.is_empty() && pkts.iter().all(|pkt| swml::net::send(&peer, name, pkt))
    }

    pub(super) fn send_unreliable(channel: i32, to: u64, data: &[u8]) -> i32 {
        i32::from(send_reliable(channel, to, data))
    }

    pub(super) fn receive(channel: i32) -> Vec<(u64, Vec<u8>)> {
        subscribe_all();
        let mut map = INBOXES.lock().unwrap_or_else(|p| p.into_inner());
        map.get_mut(&channel).map(|i| std::mem::take(&mut i.messages)).unwrap_or_default()
    }
}
