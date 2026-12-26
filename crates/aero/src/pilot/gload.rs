//! G-force effects on seated players (`gforce` is the physiology model).
//!
//! The host (or single player) works out the g at every occupied seat each tick from the seat's
//! body motion, runs each pilot's model, cuts a passed-out pilot's controls in the game's own
//! seat-input function, and applies g damage through the game's health tick (so the game's health
//! sync carries it). It streams each seated player's state to the clients that have the plugin,
//! and every machine draws its own player's vision with the game's vignette and desaturation.
//! Addresses: knowledge/player.md "G-force / G-LOC RE", build 22e792753489.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{LazyLock, Mutex, RwLock};

use stormworks_core::hostsync::{gload_frame, parse_gload, GState, Role, Transport};

use crate::game::editor::{now_ms, ptr_ok, ring};
use crate::pilot::gforce::{Output, Params, Phase, Pilot};
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;
use crate::state::MODULE_BASE;

// Players (c_scene_object_character) and their data (D).
pub(crate) const OFF_SCENE_CHARACTERS: usize = 0x6430; // ring of D
const OFF_SCENE_LOCAL: usize = 0xbbc10; // record, kind 4 = a character; `**(rec+0x90)` = the local player
const OFF_D_PLAYER: usize = 0x90; // `**` = player, null for NPCs
const OFF_D_CHAR_ID: usize = 0x98; // u32, the same on every machine
const OFF_PLAYER_DATA: usize = 0x258; // D*
const OFF_PLAYER_STATE: usize = 0x28C; // i32, 1 = seated
const OFF_PLAYER_CAPSULE: usize = 0x478; // physics scene object
const OFF_PLAYER_SEAT: usize = 0x2100; // seat component
const OFF_PLAYER_BUTTONS: usize = 0x23A0; // 16 bytes
const OFF_PLAYER_ANALOG: usize = 0x23E0; // u8
const OFF_PLAYER_DAMAGE_RATE: usize = 0x6F4; // f32 hp/s, zeroed by the game after each health tick
// Seat component and definition.
const OFF_SEAT_SMOOTHED: usize = 0x1548; // f32[8]
const OFF_SEAT_RAW: usize = 0x1568; // f32[8]
const OFF_SEAT_DEF_POS: usize = 0x800; // f32x3
const OFF_SEAT_DEF_FORWARD: usize = 0x80C; // f32x3
const OFF_SEAT_DEF_UP: usize = 0x818; // f32x3
// Sim state S and the per-tick view it publishes.
const OFF_SIM_VIEW_SLOT: usize = 0x580;
const OFF_VIEW_COLOR_MODE: usize = 0x870; // i32, 1 = desaturate by the next
const OFF_VIEW_DESAT: usize = 0x874;
const OFF_VIEW_VIGNETTE_MODE: usize = 0x884; // i32, 12 = colour
const OFF_VIEW_VIGNETTE_THR: usize = 0x888;
const OFF_VIEW_VIGNETTE_STRENGTH: usize = 0x88C;
const OFF_VIEW_VIGNETTE_RGBA: usize = 0x890;

/// The plugin's g-state channel ("SWAG"; the game uses 0..=7 and 15).
const GLOAD_CHANNEL: i32 = 0x5357_4147;
/// Hello capability: this client takes the g states.
pub(crate) const CAP_GLOAD: u8 = b'G';
/// Host: clients that take the g states (set by `flight::poll_host_link`).
pub(crate) static SEND_TO: Mutex<Vec<u64>> = Mutex::new(Vec::new());
const SEND_MS: u64 = 50;
/// A client drops the host's states this long after the last message.
const STALE_MS: u64 = 1000;

const DT: f32 = 1.0 / 60.0;
/// Seat g is smoothed over this before the model (single-tick contact spikes).
const INPUT_TAU: f32 = 0.05;
/// A seat speed change above this in one tick (about 90 g) is a teleport or respawn, not motion.
const GLITCH_DV: f64 = 15.0;

/// Per player, by character id: what the hooks apply on this machine.
#[derive(Clone, Copy, Default)]
struct Applied {
    out: bool,
    control: f32,
    damage: f32,
}
static APPLIED: LazyLock<RwLock<HashMap<u32, Applied>>> = LazyLock::new(Default::default);
fn applied(char_id: u32) -> Option<Applied> {
    APPLIED.read().unwrap_or_else(|p| p.into_inner()).get(&char_id).copied()
}

static EXHAUST_DAMAGE: LazyLock<RwLock<HashMap<u32, f32>>> = LazyLock::new(Default::default);

pub(crate) fn set_exhaust_damage(map: HashMap<u32, f32>) {
    *EXHAUST_DAMAGE.write().unwrap_or_else(|p| p.into_inner()) = map;
}

/// This machine's own player's vision: dark, desat, red, out, and when it was set.
#[derive(Clone, Copy, Default)]
struct Vision {
    dark: f32,
    desat: f32,
    red: f32,
    out: bool,
    ms: u64,
}
static VISION: Mutex<Vision> = Mutex::new(Vision { dark: 0.0, desat: 0.0, red: 0.0, out: false, ms: 0 });
/// The local pilot is out cold (key presses blocked), and when that was last refreshed (`now_ms`)
/// so exiting to the menu while unconscious never leaves keys stuck blocked.
static LOCAL_OUT: AtomicBool = AtomicBool::new(false);
static LOCAL_OUT_MS: AtomicU64 = AtomicU64::new(0);

fn clear_applied_state() {
    set_exhaust_damage(HashMap::new());
    clear_g_state();
}

fn clear_g_state() {
    APPLIED.write().unwrap_or_else(|p| p.into_inner()).clear();
    *VISION.lock().unwrap_or_else(|p| p.into_inner()) = Vision::default();
    LOCAL_OUT.store(false, Ordering::Relaxed);
    LOCAL_OUT_MS.store(0, Ordering::Relaxed);
}

/// Host: one pilot's model and the seat motion it was last fed.
struct Track {
    pilot: Pilot,
    /// Seat point velocity last tick, and the physics object it was on.
    prev: Option<(usize, V3)>,
    gz: f32,
    gx: f32,
    out: Output,
    seated: bool,
    /// For the log: extremes since the last report.
    peak: (f32, f32, f32, f32),
    seen: u64,
}

impl Track {
    fn new() -> Self {
        Track { pilot: Pilot::default(), prev: None, gz: 1.0, gx: 0.0, out: Output { control: 1.0, ..Default::default() }, seated: false, peak: (1.0, 1.0, 0.0, 0.0), seen: 0 }
    }
}

struct Host {
    scene: usize,
    tracks: HashMap<u32, Track>,
    tick: u64,
    sent_ms: u64,
}
static HOST: LazyLock<Mutex<Host>> = LazyLock::new(|| Mutex::new(Host { scene: 0, tracks: HashMap::new(), tick: 0, sent_ms: 0 }));
static PARAMS: LazyLock<Params> = LazyLock::new(Params::default);

unsafe fn f32_at(a: usize) -> f32 {
    (a as *const f32).read_unaligned()
}
unsafe fn f64_at(a: usize) -> f64 {
    (a as *const f64).read_unaligned()
}
unsafe fn v3_f32(a: usize) -> V3 {
    v3(f32_at(a) as f64, f32_at(a + 4) as f64, f32_at(a + 8) as f64)
}
unsafe fn v3_f64(a: usize) -> V3 {
    v3(f64_at(a), f64_at(a + 8), f64_at(a + 16))
}

unsafe fn char_id_of(player: usize) -> Option<u32> {
    if !ptr_ok(player + OFF_PLAYER_DATA, 8) {
        return None;
    }
    let d = read_usize_at(player + OFF_PLAYER_DATA);
    ptr_ok(d + OFF_D_CHAR_ID, 4).then(|| read_u32_at(d + OFF_D_CHAR_ID))
}

unsafe fn player_of(d: usize) -> usize {
    if !ptr_ok(d + OFF_D_PLAYER, 8) {
        return 0;
    }
    let p1 = read_usize_at(d + OFF_D_PLAYER);
    if !ptr_ok(p1, 8) {
        return 0;
    }
    let p = read_usize_at(p1);
    if ptr_ok(p, OFF_PLAYER_SEAT + 8) { p } else { 0 }
}

pub(crate) unsafe fn player_data(d: usize) -> Option<(u32, usize)> {
    if !ptr_ok(d, OFF_D_CHAR_ID + 4) {
        return None;
    }
    let player = player_of(d);
    (player != 0).then(|| (read_u32_at(d + OFF_D_CHAR_ID), player))
}

/// This machine's own player.
unsafe fn local_player(scene: usize) -> usize {
    if !ptr_ok(scene + OFF_SCENE_LOCAL, 8) {
        return 0;
    }
    let rec = read_usize_at(scene + OFF_SCENE_LOCAL);
    if !ptr_ok(rec, OFF_D_PLAYER + 8) || read_u32_at(rec) != 4 {
        return 0;
    }
    player_of(rec)
}

/// Row vector times the seat component's voxel rotation (int[9], rows = images of the part's axes).
unsafe fn by_comp_rot(comp: usize, d: V3) -> V3 {
    let r = |i: usize| (comp + OFF_COMP_ROT + 4 * i) as *const i32;
    let row = |i: usize| v3(*r(3 * i) as f64, *r(3 * i + 1) as f64, *r(3 * i + 2) as f64);
    row(0) * d.x + row(1) * d.y + row(2) * d.z
}

struct SeatMotion {
    body: usize,
    obj: usize,
    rb: usize,
    at: V3,
    up: V3,
    fwd: V3,
    v: V3,
}

pub(crate) enum PlayerLocation {
    Seated { body: usize, rb: usize, at: V3 },
    OnFoot { capsule: usize },
}

/// A missing or invalid seat is not permission to push the player's capsule.
pub(crate) unsafe fn player_location(player: usize) -> Option<PlayerLocation> {
    if read_u32_at(player + OFF_PLAYER_STATE) == 1 {
        let SeatMotion { body, rb, at, .. } = seat_motion(player)?;
        Some(PlayerLocation::Seated { body, rb, at })
    } else {
        Some(PlayerLocation::OnFoot { capsule: read_usize_at(player + OFF_PLAYER_CAPSULE) })
    }
}

/// The seated player's seat: occupant up and forward (world, unit) and the seat point's velocity.
unsafe fn seat_motion(player: usize) -> Option<SeatMotion> {
    if *((player + OFF_PLAYER_STATE) as *const i32) != 1 {
        return None;
    }
    let comp = read_usize_at(player + OFF_PLAYER_SEAT);
    if !ptr_ok(comp, OFF_SEAT_RAW + 32) {
        return None;
    }
    let (body, def) = (read_usize_at(comp + OFF_COMP_BODY), read_usize_at(comp + OFF_COMP_DEF));
    if !ptr_ok(body, OFF_BODY_ORIGIN + 12) || !ptr_ok(def, OFF_SEAT_DEF_UP + 12) {
        return None;
    }
    let obj = read_usize_at(body + OFF_BODY_PHYS_OBJ);
    if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) {
        return None;
    }
    let rb = read_usize_at(obj + OFF_OBJ_RIGID_BODY);
    if !ptr_ok(rb, OFF_RB_ANG_VEL + 24) {
        return None;
    }
    let m: [f64; 16] = std::array::from_fn(|k| f64_at(obj + OFF_OBJ_WORLD + 8 * k));
    let rot = [v3(m[0], m[1], m[2]), v3(m[4], m[5], m[6]), v3(m[8], m[9], m[10])];
    let to_world = |d: V3| rot[0] * d.x + rot[1] * d.y + rot[2] * d.z;
    let (up_l, fwd_l) = (v3_f32(def + OFF_SEAT_DEF_UP), v3_f32(def + OFF_SEAT_DEF_FORWARD));
    let up = to_world(by_comp_rot(comp, up_l));
    let fwd = to_world(by_comp_rot(comp, fwd_l));
    let pos = by_comp_rot(comp, v3_f32(def + OFF_SEAT_DEF_POS) + up_l * 0.45);
    let voxel = v3(read_u32_at(comp + OFF_COMP_POS) as i32 as f64, read_u32_at(comp + OFF_COMP_POS + 4) as i32 as f64, read_u32_at(comp + OFF_COMP_POS + 8) as i32 as f64);
    let at = to_world(pos + voxel * 0.25 - v3_f32(body + OFF_BODY_ORIGIN)) + v3(m[12], m[13], m[14]);
    let (com, vel, omega) = (v3_f64(rb + OFF_RB_COM), v3_f64(rb + OFF_RB_LIN_VEL), v3_f64(rb + OFF_RB_ANG_VEL));
    let v = vel + omega.cross(at - com);
    let ok = [up, fwd, v, at].iter().all(|x| x.x.is_finite() && x.y.is_finite() && x.z.is_finite()) && up.len() > 0.5 && fwd.len() > 0.5;
    ok.then(|| SeatMotion { body, obj, rb, at, up: up.norm(), fwd: fwd.norm(), v })
}

fn to_u8(x: f32) -> u8 {
    (x.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// Each tick after the physics step (sim thread).
pub(crate) unsafe fn on_tick(physics_scene: usize) {
    let scene = physics_scene.wrapping_sub(OFF_SCENE_PHYSICS);
    use crate::game::flight::{setting, HOOKED, S_FLY, S_GFORCE};
    // Under the flight model setting, as its UI row is.
    let enabled = HOOKED.load(Ordering::Relaxed) && setting(S_FLY).load(Ordering::Relaxed) && setting(S_GFORCE).load(Ordering::Relaxed);
    let role = stormworks_core::steamnet::role();
    let mut host = HOST.lock().unwrap_or_else(|p| p.into_inner());
    if host.scene != scene {
        host.tracks.clear();
        host.scene = scene;
        clear_applied_state();
    }
    if !enabled {
        host.tracks.clear();
        // Exhaust damage was refreshed by flight this tick, independently of G-force.
        clear_g_state();
        if matches!(role, Role::Client(_)) {
            let _ = stormworks_core::steamnet::Channel(GLOAD_CHANNEL).receive();
        }
        return;
    }
    let local_id = char_id_of(local_player(scene));
    match role {
        Role::Client(h) => {
            host.tracks.clear();
            client_tick(h, local_id)
        }
        _ => host_tick(&mut host, scene, local_id, role == Role::Host),
    }
}

/// Client: the host's states for every seated player.
fn client_tick(host_id: u64, local_id: Option<u32>) {
    static LAST_MS: AtomicU64 = AtomicU64::new(0);
    let now = now_ms();
    let msgs = stormworks_core::steamnet::Channel(GLOAD_CHANNEL).receive();
    let latest = msgs.iter().rev().find_map(|(from, m)| (*from == host_id).then(|| parse_gload(m)).flatten());
    let mut applied = APPLIED.write().unwrap_or_else(|p| p.into_inner());
    let mut vision = VISION.lock().unwrap_or_else(|p| p.into_inner());
    match latest {
        Some(states) => {
            LAST_MS.store(now, Ordering::Relaxed);
            applied.clear();
            *vision = Vision { ms: now, ..Vision::default() };
            for g in &states {
                applied.insert(g.char_id, Applied { out: g.out, control: g.control as f32 / 255.0, damage: 0.0 });
                if Some(g.char_id) == local_id {
                    *vision = Vision { dark: g.dark as f32 / 255.0, desat: g.desat as f32 / 255.0, red: g.red as f32 / 255.0, out: g.out, ms: now };
                }
            }
        }
        None if now.saturating_sub(LAST_MS.load(Ordering::Relaxed)) > STALE_MS => {
            applied.clear();
            *vision = Vision::default();
        }
        None => {}
    }
    let out = vision.out;
    LOCAL_OUT_MS.store(if out { now } else { 0 }, Ordering::Relaxed);
    if LOCAL_OUT.swap(out, Ordering::Relaxed) != out {
        log_line(if out { "g-force: you blacked out (G-LOC), as the host reports" } else { "g-force: you came round" });
    }
}

/// Host or single player: every player's seat g, model and effects.
unsafe fn host_tick(host: &mut Host, scene: usize, local_id: Option<u32>, hosting: bool) {
    let Some(chars) = ring(scene + OFF_SCENE_CHARACTERS, 1 << 16) else {
        clear_applied_state();
        return;
    };
    host.tick += 1;
    let tick = host.tick;
    let p = PARAMS.scaled(crate::game::flight::g_force_intensity());
    for d in chars {
        let Some((id, player)) = player_data(d) else { continue };
        let t = host.tracks.entry(id).or_insert_with(Track::new);
        t.seen = tick;
        let k = 1.0 - (-DT / INPUT_TAU).exp();
        match seat_motion(player) {
            Some(SeatMotion { obj, up, fwd, v, .. }) => {
                t.seated = true;
                match t.prev {
                    Some((o, pv)) if o == obj && (v - pv).len() < GLITCH_DV => {
                        let f = (v - pv) * (1.0 / DT as f64) + v3(0.0, crate::physics::model::G, 0.0);
                        t.gz += ((f.dot(up) / crate::physics::model::G) as f32 - t.gz) * k;
                        t.gx += ((f.dot(fwd) / crate::physics::model::G) as f32 - t.gx) * k;
                    }
                    _ => {}
                }
                t.prev = Some((obj, v));
            }
            None => {
                // On foot: 1 g, so a pilot thrown out of a seat still comes round.
                (t.seated, t.prev) = (false, None);
                t.gz += (1.0 - t.gz) * k;
                t.gx += (0.0 - t.gx) * k;
            }
        }
        let was = t.pilot.phase();
        t.out = t.pilot.step(&p, t.gz, t.gx, DT);
        let now = t.pilot.phase();
        if was != now && (now == Phase::Out || was == Phase::Out) {
            let who = if Some(id) == local_id { "you".to_string() } else { format!("player {id}") };
            log_line(&match now {
                Phase::Out => format!("g-force: {who} blacked out (G-LOC) at {:.1} g, {:.1} g fore-aft", t.gz, t.gx),
                _ => format!("g-force: {who} coming round"),
            });
        }
        let pk = &mut t.peak;
        *pk = (pk.0.max(t.gz), pk.1.min(t.gz), pk.2.max(t.gx.abs()), pk.3.max(t.out.dark.max(t.out.red)));
    }
    host.tracks.retain(|_, t| t.seen == tick);

    let mut applied = APPLIED.write().unwrap_or_else(|p| p.into_inner());
    applied.clear();
    for (&id, t) in &host.tracks {
        applied.insert(id, Applied { out: t.out.out, control: t.out.control, damage: t.out.damage_hps });
    }
    drop(applied);
    let own = local_id.and_then(|id| host.tracks.get(&id)).map(|t| t.out).unwrap_or(Output { control: 1.0, ..Default::default() });
    let now = now_ms();
    *VISION.lock().unwrap_or_else(|p| p.into_inner()) = Vision { dark: own.dark, desat: own.desat, red: own.red, out: own.out, ms: now };
    LOCAL_OUT_MS.store(if own.out { now } else { 0 }, Ordering::Relaxed);
    LOCAL_OUT.store(own.out, Ordering::Relaxed);

    #[cfg(feature = "logging")]
    if tick % 900 == 0 {
        for (&id, t) in host.tracks.iter_mut().filter(|(_, t)| t.seated) {
            let (hi, lo, x, fx) = t.peak;
            log_line(&format!(
                "g-force: {} last 15 s: {:.1} to {:.1} g, fore-aft up to {:.1} g, vision effect up to {:.2}; now {:.1} g, {:?}",
                if Some(id) == local_id { "you".to_string() } else { format!("player {id}") },
                lo,
                hi,
                x,
                fx,
                t.gz,
                t.pilot.phase()
            ));
            t.peak = (t.gz, t.gz, 0.0, 0.0);
        }
    }

    if hosting {
        let now = now_ms();
        if now.saturating_sub(host.sent_ms) >= SEND_MS {
            host.sent_ms = now;
            let states: Vec<GState> = host
                .tracks
                .iter()
                .filter(|(_, t)| t.seated || t.out.out || t.out.dark > 0.0 || t.out.red > 0.0)
                .map(|(&char_id, t)| GState { char_id, dark: to_u8(t.out.dark), desat: to_u8(t.out.desat), red: to_u8(t.out.red), control: to_u8(t.out.control), out: t.out.out })
                .collect();
            let msg = gload_frame(&states);
            let to = SEND_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
            for c in to.into_iter().filter(|&c| stormworks_core::steamnet::connected(c)) {
                stormworks_core::steamnet::Channel(GLOAD_CHANNEL).send_unreliable(c, &msg);
            }
        }
    }
}

// --- Hooks ---

type ApplySeatInput = unsafe extern "system" fn(usize, usize, usize, usize) -> usize;
static O_APPLY_SEAT_INPUT: stormworks_core::hook::Original<ApplySeatInput> = stormworks_core::hook::Original::new();

/// `player_apply_input_to_seat(player, seat)`, every machine, for every seated player. Out cold:
/// no buttons (so no trim change, hotkey or trigger) and no axes, and the seat's smoothed axes
/// cleared, so its outputs are the trim alone. Recovering: the live axes scaled down.
unsafe extern "system" fn apply_seat_input_detour(player: usize, seat: usize, a3: usize, a4: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&O_APPLY_SEAT_INPUT) else { return 0 };
    let state = if seat != 0 && ptr_ok(seat, OFF_SEAT_RAW + 32) { char_id_of(player).and_then(applied) } else { None };
    let Some(s) = state.filter(|s| s.out || s.control < 0.999) else { return orig(player, seat, a3, a4) };
    if !s.out {
        let r = orig(player, seat, a3, a4);
        let raw = (seat + OFF_SEAT_RAW) as *mut f32;
        for i in 0..8 {
            *raw.add(i) *= s.control.clamp(0.0, 1.0);
        }
        return r;
    }
    let buttons = (player + OFF_PLAYER_BUTTONS) as *mut [u8; 16];
    let analog = (player + OFF_PLAYER_ANALOG) as *mut u8;
    let (b, a) = (buttons.read_unaligned(), analog.read());
    buttons.write_unaligned([0; 16]);
    analog.write(0);
    let r = orig(player, seat, a3, a4);
    buttons.write_unaligned(b);
    analog.write(a);
    std::ptr::write_bytes((seat + OFF_SEAT_SMOOTHED) as *mut u8, 0, 32);
    std::ptr::write_bytes((seat + OFF_SEAT_RAW) as *mut u8, 0, 32);
    r
}

type DetachFromSeat = unsafe extern "system" fn(usize, usize, usize, u32, usize) -> usize;
static O_DETACH: stormworks_core::hook::Original<DetachFromSeat> = stormworks_core::hook::Original::new();

/// `sim_apply_detach_character_from_seat(.., peer, char_id, ..)`, every machine: an unconscious
/// pilot does not leave the seat.
unsafe extern "system" fn detach_detour(a1: usize, a2: usize, peer: usize, char_id: u32, a5: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&O_DETACH) else { return 0 };
    if applied(char_id).is_some_and(|s| s.out) {
        return 0;
    }
    orig(a1, a2, peer, char_id, a5)
}

type KeyEvent = unsafe extern "system" fn(usize, usize, usize, usize, usize, i32, i32) -> usize;
static O_KEY_EVENT: stormworks_core::hook::Original<KeyEvent> = stormworks_core::hook::Original::new();

/// `sim_on_key_event` action id for `action_map` (`c_event_logic_to_game_toggle_map`).
const ACTION_TOGGLE_MAP: i32 = 0x6F;

/// `sim_on_key_event(.., action, state)`: this machine's player presses nothing while out cold,
/// except toggling the map.
unsafe extern "system" fn key_event_detour(s: usize, a2: usize, a3: usize, a4: usize, a5: usize, action: i32, state: i32) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&O_KEY_EVENT) else { return 0 };
    if state != 0 && action != ACTION_TOGGLE_MAP && LOCAL_OUT.load(Ordering::Relaxed) && now_ms().saturating_sub(LOCAL_OUT_MS.load(Ordering::Relaxed)) <= STALE_MS {
        return 0;
    }
    orig(s, a2, a3, a4, a5, action, state)
}

type PlayerHealth = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize) -> usize;
static O_PLAYER_HEALTH: stormworks_core::hook::Original<PlayerHealth> = stormworks_core::hook::Original::new();

/// `character_tick_player_health(.., player, ..)`, once per player per tick: host and single
/// player add g and exhaust damage as a health rate (the game zeroes it after each tick, and syncs the
/// result to clients). Only runs with the game's player damage on.
unsafe extern "system" fn player_health_detour(a1: usize, a2: usize, a3: usize, a4: usize, player: usize, a6: usize, a7: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&O_PLAYER_HEALTH) else { return 0 };
    // Validate the aligned player base; the f32 rate field isn't pointer-aligned.
    if !crate::game::flight::net_client() && ptr_ok(player, OFF_PLAYER_DAMAGE_RATE + 4) {
        if let Some(id) = char_id_of(player) {
            let g_damage = applied(id).map_or(0.0, |s| s.damage);
            let exhaust = EXHAUST_DAMAGE.read().unwrap_or_else(|p| p.into_inner()).get(&id).copied().unwrap_or(0.0);
            let damage = g_damage + exhaust;
            if damage > 0.0 {
                // The game's one other writer (a -1200 hp/s kill) must not be softened.
                let rate = (player + OFF_PLAYER_DAMAGE_RATE) as *mut f32;
                rate.write_unaligned(rate.read_unaligned().min(-damage));
            }
        }
    }
    orig(a1, a2, a3, a4, player, a6, a7)
}

/// The sim state while `game_state_in_game_build_frame` runs (set by its hook in `watch`).
static BUILDING: AtomicUsize = AtomicUsize::new(0);

/// Marks `game_state_in_game_build_frame(s, ..)` as running until dropped.
pub(crate) struct BuildFrame;
impl BuildFrame {
    pub(crate) fn enter(s: usize) -> Self {
        BUILDING.store(s, Ordering::Relaxed);
        BuildFrame
    }
}
impl Drop for BuildFrame {
    fn drop(&mut self) {
        BUILDING.store(0, Ordering::Relaxed);
    }
}

type ViewPublish = unsafe extern "system" fn(usize, usize) -> usize;
static O_VIEW_PUBLISH: stormworks_core::hook::Original<ViewPublish> = stormworks_core::hook::Original::new();

/// `view_slot_reset_destroy_old(slot, view)`: build_frame publishing this tick's view to the
/// render thread. Our vision goes into its vignette and desaturation first.
unsafe extern "system" fn view_publish_detour(slot: usize, view: usize) -> usize {
    let Some(orig) = stormworks_core::hook::get_orig(&O_VIEW_PUBLISH) else { return 0 };
    let s = BUILDING.load(Ordering::Relaxed);
    if s != 0 && slot == s + OFF_SIM_VIEW_SLOT && view != 0 && ptr_ok(view + OFF_VIEW_VIGNETTE_RGBA, 4) {
        edit_view(view);
    }
    orig(slot, view)
}

unsafe fn edit_view(view: usize) {
    let v = *VISION.lock().unwrap_or_else(|p| p.into_inner());
    if now_ms().saturating_sub(v.ms) > 500 || (v.dark < 0.004 && v.red < 0.004 && v.desat < 0.004 && !v.out) {
        return;
    }
    let f = |o: usize| (view + o) as *mut f32;
    if v.desat > 0.0 {
        ((view + OFF_VIEW_COLOR_MODE) as *mut i32).write_unaligned(1);
        f(OFF_VIEW_DESAT).write_unaligned(f(OFF_VIEW_DESAT).read_unaligned().max(v.desat));
    }
    let dark = if v.out { 1.0 } else { v.dark };
    // Shader: clarity = 1 - clamp(d² - thr, 0, 1)·strength, d² = 0 at the centre, ~1 at the
    // sides' middle. Tunnel vision closes in from the edges, capping at 80% black (20% visible)
    // at full blackout / G-LOC so the player can still dimly see.
    let (thr, strength, rgba) = if dark >= v.red {
        (1.0 - 2.0 * dark, 0.1 + 0.7 * dark, [0u8, 0, 0, 255])
    } else {
        // Redout: a red veil over the whole view, thickest at the edges.
        (0.6 - 1.6 * v.red, 0.1 + 0.8 * v.red, [190u8, 0, 0, 255])
    };
    ((view + OFF_VIEW_VIGNETTE_MODE) as *mut i32).write_unaligned(12);
    f(OFF_VIEW_VIGNETTE_THR).write_unaligned(thr);
    f(OFF_VIEW_VIGNETTE_STRENGTH).write_unaligned(strength);
    ((view + OFF_VIEW_VIGNETTE_RGBA) as *mut [u8; 4]).write_unaligned(rgba);
}

/// G-force hooks; each may fail on its own (logged). Call under `hook::Exclusive`, with the
/// flight hooks (the per-tick part runs from their post-step hook).
/// # Safety
/// Hooks the game.
pub(crate) unsafe fn install() {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = stormworks_core::addrs::get();
    #[cfg(feature = "standalone")]
    {
        use crate::hook::install_rva;
        use std::ffi::c_void;
        let results = [
            ("seat input", install_rva("player_apply_input_to_seat", base, a.apply_seat_input, apply_seat_input_detour as *mut c_void, &O_APPLY_SEAT_INPUT), "G-LOC does not cut a pilot's controls"),
            ("leave seat", install_rva("sim_apply_detach_character_from_seat", base, a.detach_from_seat, detach_detour as *mut c_void, &O_DETACH), "an unconscious pilot can leave the seat"),
            ("keys", install_rva("sim_on_key_event", base, a.key_event, key_event_detour as *mut c_void, &O_KEY_EVENT), "keys work while unconscious"),
            ("health", install_rva("character_tick_player_health", base, a.player_health, player_health_detour as *mut c_void, &O_PLAYER_HEALTH), "no g damage"),
            ("view", install_rva("view_slot_reset_destroy_old", base, a.view_publish, view_publish_detour as *mut c_void, &O_VIEW_PUBLISH), "no g vision effects"),
        ];
        let mut ok = Vec::new();
        for (name, r, lost) in results {
            match r {
                Ok(_) => ok.push(name),
                Err(e) => log_line(&format!("{e}; {lost}")),
            }
        }
        log_line(&format!("g-force hooks installed: {}", ok.join(", ")));
    }
    #[cfg(not(feature = "standalone"))]
    {
        let mut ok = Vec::new();
        if a.apply_seat_input.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, apply_seat_input_detour, O_APPLY_SEAT_INPUT)) {
            ok.push("seat input");
        } else {
            log_line("player_apply_input_to_seat hook failed; G-LOC does not cut a pilot's controls");
        }
        if a.detach_from_seat.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, detach_detour, O_DETACH)) {
            ok.push("leave seat");
        } else {
            log_line("sim_apply_detach_character_from_seat hook failed; an unconscious pilot can leave the seat");
        }
        if a.key_event.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, key_event_detour, O_KEY_EVENT)) {
            ok.push("keys");
        } else {
            log_line("sim_on_key_event hook failed; keys work while unconscious");
        }
        if a.player_health.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, player_health_detour, O_PLAYER_HEALTH)) {
            ok.push("health");
        } else {
            log_line("character_tick_player_health hook failed; no g damage");
        }
        if a.view_publish.is_some_and(|r| crate::hook::verify(base + r, &[]) && swml::hook_address!(base + r, view_publish_detour, O_VIEW_PUBLISH)) {
            ok.push("view");
        } else {
            log_line("view_slot_reset_destroy_old hook failed; no g vision effects");
        }
        log_line(&format!("g-force hooks installed: {}", ok.join(", ")));
    }
}
