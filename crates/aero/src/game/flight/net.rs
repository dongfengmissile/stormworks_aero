//! Global flight settings, host-authority settings sync, and multiplayer motion streaming.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{LazyLock, Mutex};

use super::flex::{CAP_FLEX, FLEX_TO, HOST_FLEX_STIFFNESS, NET_FLEX, WING_FLEX_AERO, WING_FLEX_STIFFNESS};
use super::{f64_at, ENABLED, PROPS_HOOKED, VRS};
use crate::game::editor::ptr_ok;
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;
use crate::physics::model::LiveBody;
use crate::state::MODULE_BASE;

/// Propellers and rotors blade by blade. Off: the game's own thrust and shaft load, with the
/// plugin's wings and fuselage (no propwash on them: the game's propellers have none).
pub(crate) static PROPS: AtomicBool = AtomicBool::new(true);
/// Ground effect on the wings. Off: the same lift and induced drag at any height.
pub(crate) static GROUND: AtomicBool = AtomicBool::new(true);
/// Jet thrust follows speed and altitude as a real engine's (off: thinner air only).
pub(crate) static JET_RAM: AtomicBool = AtomicBool::new(true);
/// The plugin flies vehicles that addons and missions spawn (NPC vehicles). Off: only vehicles a
/// player spawned, or that carry aero designations, unless a vehicle has its own setting.
pub(crate) static ADDON_VEHICLES: AtomicBool = AtomicBool::new(true);
/// G-force effects on seated players: vision, G-LOC, g damage (`gload`).
pub(crate) static G_FORCE: AtomicBool = AtomicBool::new(true);
/// G-force intensity multiplier stored as f32 bits (default 1.0, range 0.25..3.0).
pub(crate) static G_FORCE_INTENSITY: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);
/// Multiplayer client: the host's G-force intensity multiplier, as it last sent it.
static HOST_GFORCE_INTENSITY: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3F80_0000);

pub(crate) fn g_force_intensity() -> f32 {
    let slot = if HOST_KNOWN.load(Ordering::Relaxed) && net_client() { &HOST_GFORCE_INTENSITY } else { &G_FORCE_INTENSITY };
    f32::from_bits(slot.load(Ordering::Relaxed)).clamp(0.25, 3.0)
}

pub(super) fn host_known() -> bool {
    HOST_KNOWN.load(Ordering::Relaxed)
}

/// Flight settings a host sends its clients: flight model, addon vehicles, propellers, vortex ring
/// state, ground effect, jet tweaks, g-force effects, aeroelastic force feedback (indices below),
/// plus g-force intensity and wing stiffness multipliers.
const HOST_SETTINGS: usize = 8;
/// Settings an older host sends; the rest read as off from it.
const HOST_SETTINGS_V1: usize = 6;
pub(crate) const S_FLY: usize = 0;
pub(crate) const S_ADDONS: usize = 1;
pub(crate) const S_PROPS: usize = 2;
pub(crate) const S_VRS: usize = 3;
pub(crate) const S_GROUND: usize = 4;
pub(crate) const S_JET: usize = 5;
pub(crate) const S_GFORCE: usize = 6;
pub(crate) const S_FLEX_AERO: usize = 7;
/// Multiplayer client: the host's flight settings, as it last sent them.
static HOST: [AtomicBool; HOST_SETTINGS] = [const { AtomicBool::new(false) }; HOST_SETTINGS];
static HOST_KNOWN: AtomicBool = AtomicBool::new(false);

fn own_setting(i: usize) -> &'static AtomicBool {
    [&ENABLED, &ADDON_VEHICLES, &PROPS, &VRS, &GROUND, &JET_RAM, &G_FORCE, &WING_FLEX_AERO][i]
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct HostSettings {
    flags: [bool; HOST_SETTINGS],
    g_force_intensity: f32,
    wing_flex_stiffness: f32,
}

/// This game's own flight settings as a host sends them: `0`/`1` per boolean setting, plus
/// `;g=<f32>;k=<f32>` when G-force intensity or wing stiffness differs from 1.0x (keeping the
/// default payload purely `0`/`1` for backwards compatibility with older clients).
fn host_state() -> Vec<u8> {
    let mut out: Vec<u8> = (0..HOST_SETTINGS).map(|i| if own_setting(i).load(Ordering::Relaxed) { b'1' } else { b'0' }).collect();
    let g = f32::from_bits(G_FORCE_INTENSITY.load(Ordering::Relaxed)).clamp(0.25, 3.0);
    let k = f32::from_bits(WING_FLEX_STIFFNESS.load(Ordering::Relaxed)).clamp(0.1, 10.0);
    if (g - 1.0).abs() >= 1e-3 || (k - 1.0).abs() >= 1e-3 {
        out.extend_from_slice(format!(";g={g:.3};k={k:.3}").as_bytes());
    }
    out
}

/// The host's settings from its message; a newer host may send more flags or `;key=val` fields,
/// the known ones come first and unknown keys are ignored.
fn parse_host_state(s: &[u8]) -> Option<HostSettings> {
    let (bits, rest) = match s.iter().position(|&b| b == b';') {
        Some(i) => (&s[..i], &s[i + 1..]),
        None => (s, &[][..]),
    };
    if bits.len() < HOST_SETTINGS_V1 || !bits.iter().all(|&b| b == b'0' || b == b'1') {
        return None;
    }
    let flags = std::array::from_fn(|i| bits.get(i) == Some(&b'1'));
    let (mut g_force_intensity, mut wing_flex_stiffness) = (1.0f32, 1.0f32);
    if !rest.is_empty() {
        let text = std::str::from_utf8(rest).ok()?;
        for part in text.split(';') {
            let (k, v) = part.split_once('=')?;
            match k {
                "g" => g_force_intensity = v.parse::<f32>().ok().filter(|x| x.is_finite())?.clamp(0.25, 3.0),
                "k" => wing_flex_stiffness = v.parse::<f32>().ok().filter(|x| x.is_finite())?.clamp(0.1, 10.0),
                _ => {}
            }
        }
    }
    Some(HostSettings { flags, g_force_intensity, wing_flex_stiffness })
}

/// The flight setting in force: on a multiplayer client the host's (once it sent them; a host
/// without the plugin sends none), else this game's own.
pub(crate) fn setting(i: usize) -> &'static AtomicBool {
    if HOST_KNOWN.load(Ordering::Relaxed) && net_client() {
        &HOST[i]
    } else {
        own_setting(i)
    }
}

pub(super) fn on(i: usize) -> bool {
    setting(i).load(Ordering::Relaxed)
}

/// Whether the plugin flies propellers by default (the workbench draws their blades at its angle).
pub(crate) fn props_on_by_default() -> bool {
    PROPS_HOOKED.load(Ordering::Relaxed) && on(S_PROPS)
}

/// Client: the host's settings arrived.
fn note_host_settings(h: HostSettings) {
    let mut changed = !HOST_KNOWN.swap(true, Ordering::Relaxed);
    changed |= HOST.iter().zip(h.flags).fold(false, |c, (a, v)| c | (a.swap(v, Ordering::Relaxed) != v));
    changed |= HOST_GFORCE_INTENSITY.swap(h.g_force_intensity.to_bits(), Ordering::Relaxed) != h.g_force_intensity.to_bits();
    changed |= HOST_FLEX_STIFFNESS.swap(h.wing_flex_stiffness.to_bits(), Ordering::Relaxed) != h.wing_flex_stiffness.to_bits();
    if changed {
        let names = ["flight model", "addon and mission vehicles", "propellers", "vortex ring state", "ground effect", "jet tweaks", "g-force effects", "aeroelastic feedback"];
        let mut list: Vec<String> = names.iter().zip(h.flags).map(|(n, v)| format!("{n} {}", if v { "on" } else { "off" })).collect();
        list.push(format!("g-force intensity {:.2}x", h.g_force_intensity));
        list.push(format!("wing stiffness {:.2}x", h.wing_flex_stiffness));
        log_line(&format!("flight: the host's settings: {}", list.join(", ")));
    }
}

/// The plugin's own Steam channel ("SWAE"; the game uses 0..=7 and 15).
const SYNC_CHANNEL: i32 = 0x5357_4145;

struct HostLink {
    sync: stormworks_core::hostsync::HostSync,
    role: stormworks_core::hostsync::Role,
    hellos: u32,
}

static LINK: Mutex<HostLink> = Mutex::new(HostLink { sync: stormworks_core::hostsync::HostSync::new(), role: stormworks_core::hostsync::Role::Off, hellos: 0 });
static LINK_MS: AtomicU64 = AtomicU64::new(0);

/// Keeps a multiplayer client's flight settings equal to the host's, over the plugin's own Steam
/// channel: a host sends them to each client with the plugin when it joins and whenever they
/// change. Call from the game's frame and tick hooks; runs at most every 50 ms.
pub(crate) fn poll_host_link() {
    use stormworks_core::hostsync::Role;
    let now = crate::game::editor::now_ms();
    let last = LINK_MS.load(Ordering::Relaxed);
    if now.saturating_sub(last) < 50 || LINK_MS.compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed).is_err() {
        return;
    }
    let Ok(mut link) = LINK.try_lock() else { return };
    let role = stormworks_core::steamnet::role();
    // Single player and menus: Steam networking is left alone.
    if role == Role::Off && link.role == Role::Off {
        return;
    }
    if link.role != role {
        HOST_KNOWN.store(false, Ordering::Relaxed);
        if !matches!(role, Role::Client(_)) {
            NET_STREAM.lock().unwrap_or_else(|p| p.into_inner()).clear();
            NET_FLEX.lock().unwrap_or_else(|p| p.into_inner()).clear();
        }
        link.hellos = 0;
        log_line(&match role {
            Role::Off => "host link: off (left the session)".to_string(),
            Role::Host => "host link: hosting; flight settings go to clients that have the plugin".to_string(),
            Role::Client(h) => format!("host link: client of {h}; asking the host for its flight settings"),
        });
        link.role = role;
    }
    let state = host_state();
    let p = link.sync.poll(&mut stormworks_core::steamnet::Channel(SYNC_CHANNEL), role, now, &state, &[CAP_MOTION, crate::pilot::gload::CAP_GLOAD, CAP_FLEX]);
    let motion = if role == Role::Host { link.sync.clients_with(CAP_MOTION) } else { Vec::new() };
    let flex_clients = if role == Role::Host { link.sync.clients_with(CAP_FLEX) } else { Vec::new() };
    for c in &p.new_clients {
        log_line(&format!(
            "host link: client {c} has the plugin; flight settings sent{}",
            if motion.contains(c) { ", vehicle motion streamed to it" } else { " (an older version: no motion stream)" }
        ));
    }
    *MOTION_TO.lock().unwrap_or_else(|p| p.into_inner()) = motion;
    *FLEX_TO.lock().unwrap_or_else(|p| p.into_inner()) = flex_clients;
    *crate::pilot::gload::SEND_TO.lock().unwrap_or_else(|p| p.into_inner()) = if role == Role::Host { link.sync.clients_with(crate::pilot::gload::CAP_GLOAD) } else { Vec::new() };
    if p.broadcast > 0 {
        log_line(&format!("host link: flight settings changed, sent to {} clients", p.broadcast));
    }
    if p.hello {
        link.hellos += 1;
        if link.hellos == 1 || link.hellos == 30 {
            log_line(&format!(
                "host link: hello {} sent to the host{}",
                link.hellos,
                if HOST_KNOWN.load(Ordering::Relaxed) { "" } else if link.hellos == 30 { "; no answer yet (the host lacks this plugin version?), own settings in use" } else { "" }
            ));
        }
    }
    if let Some(s) = p.state {
        match parse_host_state(&s) {
            Some(h) => note_host_settings(h),
            None => log_line(&format!("host link: unreadable flight settings from the host: {:?}", String::from_utf8_lossy(&s))),
        }
    }
    #[cfg(feature = "logging")]
    if p.ignored > 0 {
        log_line(&format!("host link: {} messages ignored (not from the host, or another version)", p.ignored));
    }
}

/// Net client, per body: the last pose the host sent and the motion between the last two.
pub(super) struct NetBody {
    /// Newest keyframe `host_tick` of that pose; when it arrived (`STEP`).
    stamp: u32,
    arrived: u64,
    /// Ticks between the last two poses: also how far the drawn pose lags the host.
    pub(super) interval: u32,
    com: V3,
    rot: [V3; 3],
    vel: V3,
    omega: V3,
}

/// Net client: newest keyframe `(host_tick, com, rot)` for `body` from its transform-stream keyframe
/// ring (`OFF_BODY_NET_KEYS`). Child bodies store relative poses in the ring, so they use the
/// world-space drawn pose at `OFF_BODY_NET_DRAWN` when valid (falling back to `lb`).
unsafe fn sent_pose(body: usize, lb: &LiveBody) -> Option<(u32, V3, [V3; 3])> {
    let ring = body + OFF_BODY_NET_KEYS;
    if !ptr_ok(ring, 20) {
        return None;
    }
    let ptr = read_usize_at(ring);
    let cap = read_u32_at(ring + 8);
    let head = read_u32_at(ring + 12);
    let count = read_u32_at(ring + 16);
    if ptr == 0 || cap == 0 || count == 0 || count > cap || cap > 1024 {
        return None;
    }
    let idx = (head.wrapping_add(count - 1)) % cap;
    let entry = ptr + idx as usize * BODY_NET_KEY_STRIDE;
    if !ptr_ok(entry, BODY_NET_KEY_STRIDE) {
        return None;
    }
    let stamp = read_u32_at(entry);
    let is_child = *((entry + 0x88) as *const u8) != 0;
    let mat_at = if !is_child {
        entry + 8
    } else if ptr_ok(body + OFF_BODY_NET_DRAWN, 0x81) && *((body + OFF_BODY_NET_DRAWN_VALID) as *const u8) != 0 {
        body + OFF_BODY_NET_DRAWN
    } else {
        return Some((stamp, lb.com, lb.rot));
    };
    let m: [f64; 16] = std::array::from_fn(|k| f64_at(mat_at + 8 * k));
    if !m.iter().all(|x| x.is_finite()) {
        return None;
    }
    let rot = [v3(m[0], m[1], m[2]), v3(m[4], m[5], m[6]), v3(m[8], m[9], m[10])];
    let d = lb.com - lb.trans;
    let com = v3(m[12], m[13], m[14]) + rot[0] * d.dot(lb.rot[0]) + rot[1] * d.dot(lb.rot[1]) + rot[2] * d.dot(lb.rot[2]);
    Some((stamp, com, rot))
}

/// Net client: velocity and spin of `body` from the poses the host sent. The drawn pose glides
/// from one sent pose to the next over the interval between their stamps, so the change between
/// the last two, over that interval, is how the drawn body moves now.
pub(super) unsafe fn sent_motion(net: &mut HashMap<usize, NetBody>, body: usize, lb: &LiveBody, step: u64) -> (V3, V3) {
    let Some((stamp, com, rot)) = sent_pose(body, lb) else { return (V3::ZERO, V3::ZERO) };
    let e = net.entry(body).or_insert(NetBody { stamp, arrived: step, interval: 0, com, rot, vel: V3::ZERO, omega: V3::ZERO });
    if stamp != e.stamp {
        let ticks = stamp.wrapping_sub(e.stamp);
        (e.vel, e.omega) = (V3::ZERO, V3::ZERO);
        if (1..=720).contains(&ticks) {
            let (v, w) = crate::physics::model::pose_motion(e.com, &e.rot, com, &rot, ticks as f64 / 60.0);
            // A jump (respawn, teleport) is not motion.
            if v.len() < 2000.0 && w.len() < 60.0 {
                (e.vel, e.omega) = (v, w);
            }
            e.interval = ticks;
        }
        (e.stamp, e.arrived, e.com, e.rot) = (stamp, step, com, rot);
    }
    // The drawn pose stops at the last sent one, and the host sends none while a body rests.
    if step > e.arrived + 2 * e.interval.max(5) as u64 + 10 {
        return (V3::ZERO, V3::ZERO);
    }
    (e.vel, e.omega)
}

/// The host's motion stream (`hostsync::motion_frame`) on its own channel: unreliable, so a lost
/// message is simply replaced by the next ("SWAF"; the game uses 0..=7 and 15).
pub(super) const MOTION_CHANNEL: i32 = 0x5357_4146;
/// Hello capability: this client takes the motion stream.
pub(super) const CAP_MOTION: u8 = b'M';
/// Host: clients that take the motion stream (from `poll_host_link`).
pub(super) static MOTION_TO: Mutex<Vec<u64>> = Mutex::new(Vec::new());
/// Host: moving vehicles are sent this often, resting ones every `MOTION_REST_MS`.
pub(super) const MOTION_MS: u64 = 50;
pub(super) const MOTION_REST_MS: u64 = 500;
/// Net client, per vehicle id: the host's motion as it arrived (`STEP`, per body velocity and spin
/// in the body's frame), oldest first, kept `MOTION_KEEP` steps (the drawn pose lags up to 720).
pub(super) static NET_STREAM: LazyLock<Mutex<HashMap<u32, std::collections::VecDeque<(u64, Vec<[f32; 6]>)>>>> = LazyLock::new(Default::default);
pub(super) const MOTION_KEEP: u64 = 800;
/// Net client, for the log: body ticks with the host's motion, and with the sent-pose estimate.
pub(super) static NET_MOTION_USED: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];

/// Net client: takes the host's motion messages that arrived (each step, so that when one came
/// matches the game's poses).
pub(super) fn drain_motion(step: u64) {
    use stormworks_core::hostsync::{parse_motion, Role, Transport};
    let mut streams = NET_STREAM.lock().unwrap_or_else(|p| p.into_inner());
    let Role::Client(host) = stormworks_core::steamnet::role() else {
        streams.clear();
        return;
    };
    let msgs = stormworks_core::steamnet::Channel(MOTION_CHANNEL).receive();
    #[cfg(feature = "logging")]
    {
        static FIRST: AtomicBool = AtomicBool::new(true);
        static COUNT: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];
        static LAST_MS: AtomicU64 = AtomicU64::new(0);
        let bad = msgs.iter().filter(|(from, m)| *from != host || parse_motion(m).is_none()).count();
        COUNT[0].fetch_add((msgs.len() - bad) as u64, Ordering::Relaxed);
        COUNT[1].fetch_add(bad as u64, Ordering::Relaxed);
        if let Some((id, b)) = msgs.iter().find_map(|(from, m)| (*from == host).then(|| parse_motion(m)).flatten()) {
            if FIRST.swap(false, Ordering::Relaxed) {
                log_line(&format!("host motion: first message: vehicle {id}, {} bodies", b.len()));
            }
        }
        let ms = crate::game::editor::now_ms();
        if ms.saturating_sub(LAST_MS.load(Ordering::Relaxed)) > 15_000 && COUNT[0].load(Ordering::Relaxed) + COUNT[1].load(Ordering::Relaxed) > 0 {
            LAST_MS.store(ms, Ordering::Relaxed);
            let [ok, bad] = [0, 1].map(|i| COUNT[i].swap(0, Ordering::Relaxed));
            log_line(&format!("host motion: {ok} messages for {} vehicles, {bad} ignored", streams.len()));
        }
    }
    for (from, m) in msgs {
        if from != host {
            continue;
        }
        if let Some((id, bodies)) = parse_motion(&m) {
            let q = streams.entry(id).or_default();
            q.push_back((step, bodies));
            if q.len() > 400 {
                q.pop_front();
            }
        }
    }
    streams.retain(|_, q| {
        while q.front().is_some_and(|s| s.0 + MOTION_KEEP < step) {
            q.pop_front();
        }
        !q.is_empty()
    });
}

/// Net client: the host's motion of vehicle `id` at the moment its drawn pose shows: the one that
/// arrived `delay` steps ago, when the game's pose for it did. None if there is none near then, or
/// it is for another body count.
pub(super) fn stream_sample(streams: &HashMap<u32, std::collections::VecDeque<(u64, Vec<[f32; 6]>)>>, id: u32, step: u64, delay: u64, bodies: usize) -> Option<&Vec<[f32; 6]>> {
    let q = streams.get(&id)?;
    let want = step.saturating_sub(delay);
    let s = q.iter().rev().find(|s| s.0 <= want).or(q.front())?;
    (s.0.abs_diff(want) <= 20 && s.1.len() == bodies).then_some(&s.1)
}

/// A world vector in a body's frame (`rot`: the images of its axes), as the host sends it.
pub(super) fn to_body(v: V3, rot: &[V3; 3]) -> [f32; 3] {
    [v.dot(rot[0]) as f32, v.dot(rot[1]) as f32, v.dot(rot[2]) as f32]
}

pub(super) fn from_body(v: &[f32], rot: &[V3; 3]) -> V3 {
    rot[0] * v[0] as f64 + rot[1] * v[1] as f64 + rot[2] * v[2] as f64
}

/// This game is a multiplayer client: the host flies the vehicles, bodies here only follow its poses.
pub(crate) fn net_client() -> bool {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    if base == 0 || !ptr_ok(base + RVA_NET_IS_MULTIPLAYER, 2) {
        return false;
    }
    unsafe { *((base + RVA_NET_IS_MULTIPLAYER) as *const u8) != 0 && *((base + RVA_NET_IS_AUTHORITATIVE) as *const u8) == 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_state_parses_legacy_and_extended_floats() {
        // Legacy v1 (6 flags) and v2 (7 flags): missing flags default false, floats default 1.0.
        let v1 = parse_host_state(b"101011").unwrap();
        assert_eq!(v1.flags, [true, false, true, false, true, true, false, false]);
        assert_eq!((v1.g_force_intensity, v1.wing_flex_stiffness), (1.0, 1.0));

        let v2 = parse_host_state(b"1110111").unwrap();
        assert_eq!(v2.flags, [true, true, true, false, true, true, true, false]);
        assert_eq!((v2.g_force_intensity, v2.wing_flex_stiffness), (1.0, 1.0));

        // Current 8-flag default payload (no float suffix when both are 1.0).
        let v3_def = parse_host_state(b"11101111").unwrap();
        assert!(v3_def.flags[S_FLEX_AERO]);
        assert_eq!((v3_def.g_force_intensity, v3_def.wing_flex_stiffness), (1.0, 1.0));

        // Extended float payload + forward-compatible unknown key + clamping.
        let ext = parse_host_state(b"11111110;g=1.750;k=0.350;future=99").unwrap();
        assert!(!ext.flags[S_FLEX_AERO]);
        assert!((ext.g_force_intensity - 1.75).abs() < 1e-6);
        assert!((ext.wing_flex_stiffness - 0.35).abs() < 1e-6);

        let clamped = parse_host_state(b"11111111;g=99.0;k=0.01").unwrap();
        assert_eq!(clamped.g_force_intensity, 3.0);
        assert_eq!(clamped.wing_flex_stiffness, 0.1);

        // Malformed inputs are rejected.
        assert!(parse_host_state(b"10101").is_none());
        assert!(parse_host_state(b"101012").is_none());
        assert!(parse_host_state(b"11111111;g=nan").is_none());
        assert!(parse_host_state(b"11111111;bad").is_none());
    }
}

