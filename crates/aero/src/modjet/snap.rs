//! Thread-safe visual and audio snapshots for active modular jet engines.
//!
//! Written by the simulation bridge (local host/SP engines) and multiplayer receiver
//! (remote engines); read by the GL exhaust plume renderer, 3D audio mixer, and
//! multiplayer host broadcaster.

use std::collections::HashMap;
use std::sync::{LazyLock, Mutex, OnceLock};
use std::time::Instant;

use crate::marks::{JetIntakeType, JetNozzleMode};
use crate::math::V3;
use crate::modjet::catalog::SizeClass;

/// Entries older than this (milliseconds) are dropped automatically so despawned
/// or unloaded vehicles leave no ghost plumes or stuck audio loops.
pub const STALE_MS: u64 = 1000;

/// Visual state of one active modular jet exhaust nozzle.
#[derive(Clone, Copy, Debug)]
pub struct NozzleVisual {
    pub comp: usize,
    pub vehicle_key: u64,
    pub rb: usize,
    pub world_pos: V3,
    pub exhaust_dir: V3,
    pub radius_m: f32,
    pub n1: f32,
    pub n2: f32,
    pub thrust_n: f32,
    pub dry_frac: f32,
    pub ab_frac: f32,
    pub egt_c: f32,
    pub surge_flash: f32,
    pub smoke_soot: f32,
    pub smoke_white: f32,
    pub contrail: f32,
    pub fire_intensity: f32,
    pub health: f32,
    pub reverser: f32,
    pub nozzle_open: f32,
    pub plume_style: u8,
    pub plume_scale: f32,
    pub mach: f32,
    pub seen_ms: u64,
}

impl Default for NozzleVisual {
    fn default() -> Self {
        Self {
            comp: 0,
            vehicle_key: 0,
            rb: 0,
            world_pos: V3::ZERO,
            exhaust_dir: V3::ZERO,
            radius_m: 0.35,
            n1: 0.0,
            n2: 0.0,
            thrust_n: 0.0,
            dry_frac: 0.0,
            ab_frac: 0.0,
            egt_c: 20.0,
            surge_flash: 0.0,
            smoke_soot: 0.0,
            smoke_white: 0.0,
            contrail: 0.0,
            fire_intensity: 0.0,
            health: 1.0,
            reverser: 0.0,
            nozzle_open: 0.5,
            plume_style: 0,
            plume_scale: 1.0,
            mach: 0.0,
            seen_ms: 0,
        }
    }
}

/// 3D audio state of one modular jet engine assembly.
#[derive(Clone, Copy, Debug)]
pub struct EngineAudioSnap {
    pub engine_key: u64,
    pub rb: usize,
    pub intake_pos: V3,
    pub exhaust_pos: V3,
    pub forward_dir: V3,
    pub exhaust_dir: V3,
    pub intake_size: SizeClass,
    pub fan_size: SizeClass,
    pub intake_type: JetIntakeType,
    pub has_fan: bool,
    pub has_pto: bool,
    pub has_ab: bool,
    pub has_reverser: bool,
    pub is_tvc: bool,
    pub hp_comp_stages: u32,
    pub lp_comp_stages: u32,
    pub hp_high_pr: u32,
    pub lp_high_pr: u32,
    pub hp_turb_stages: u32,
    pub lp_turb_stages: u32,
    pub duct_loss: f32,
    pub ab_boost: f32,
    pub nozzle_count: u32,
    pub nozzle_mode: JetNozzleMode,
    pub lit: bool,
    pub starter_active: bool,
    pub fuel_valve: f32,
    pub ab_prime: f32,
    pub egt_c: f32,
    pub nozzle_open: f32,
    pub mach: f32,
    pub distortion: f32,
    pub surge_state: f32,
    pub airflow_norm: f32,
    pub pto_power: f32,
    pub pto_speed: f32,
    pub light_event: u16,
    pub ab_light_event: u16,
    pub size_scale: f32,
    pub bpr: f32,
    pub n1: f32,
    pub n2: f32,
    pub thrust_frac: f32,
    pub ab_frac: f32,
    pub reverser: f32,
    pub surge_event: u32,
    pub running: bool,
    pub igniter: bool,
    pub seen_ms: u64,
}

impl Default for EngineAudioSnap {
    fn default() -> Self {
        Self {
            engine_key: 0,
            rb: 0,
            intake_pos: V3::ZERO,
            exhaust_pos: V3::ZERO,
            forward_dir: V3::ZERO,
            exhaust_dir: V3::ZERO,
            intake_size: SizeClass::Medium,
            fan_size: SizeClass::Medium,
            intake_type: JetIntakeType::Pitot,
            has_fan: false,
            has_pto: false,
            has_ab: false,
            has_reverser: false,
            is_tvc: false,
            hp_comp_stages: 1,
            lp_comp_stages: 0,
            hp_high_pr: 0,
            lp_high_pr: 0,
            hp_turb_stages: 1,
            lp_turb_stages: 0,
            duct_loss: 0.0,
            ab_boost: 1.6,
            nozzle_count: 1,
            nozzle_mode: JetNozzleMode::VariableCd,
            lit: false,
            starter_active: false,
            fuel_valve: 0.0,
            ab_prime: 0.0,
            egt_c: 20.0,
            nozzle_open: 0.58,
            mach: 0.0,
            distortion: 0.0,
            surge_state: 0.0,
            airflow_norm: 0.0,
            pto_power: 0.0,
            pto_speed: 0.0,
            light_event: 0,
            ab_light_event: 0,
            size_scale: 1.0,
            bpr: 0.0,
            n1: 0.0,
            n2: 0.0,
            thrust_frac: 0.0,
            ab_frac: 0.0,
            reverser: 0.0,
            surge_event: 0,
            running: false,
            igniter: false,
            seen_ms: 0,
        }
    }
}

/// Active live Rope-linked flexible duct pair for bellows tunnel rendering.
#[derive(Clone, Copy, Debug)]
pub struct FlexTunnelSnap {
    pub comp_a: usize,
    pub comp_b: usize,
    pub vehicle_key: u64,
    pub size: SizeClass,
    pub show_tunnel: bool,
    pub seen_ms: u64,
}

#[derive(Default)]
struct Store {
    local_visuals: HashMap<usize, NozzleVisual>,
    local_audio: HashMap<u64, EngineAudioSnap>,
    local_tunnels: HashMap<usize, FlexTunnelSnap>,
    remote_visuals: Vec<NozzleVisual>,
    remote_audio: Vec<EngineAudioSnap>,
    remote_seen_ms: u64,
}

static STORE: LazyLock<Mutex<Store>> = LazyLock::new(Default::default);

/// Monotonic millisecond clock shared across snapshot producers and consumers.
pub fn now_ms() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_millis() as u64
}

/// Publish or update one local nozzle visual snapshot.
pub fn upsert_local_visual(mut v: NozzleVisual) {
    let now = now_ms();
    if v.seen_ms == 0 {
        v.seen_ms = now;
    }
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    if s.local_visuals.len() > 512 {
        s.local_visuals.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    }
    s.local_visuals.insert(v.comp, v);
}

/// Publish or update one local engine audio snapshot.
pub fn upsert_local_audio(mut a: EngineAudioSnap) {
    let now = now_ms();
    if a.seen_ms == 0 {
        a.seen_ms = now;
    }
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    if s.local_audio.len() > 256 {
        s.local_audio.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    }
    s.local_audio.insert(a.engine_key, a);
}

/// Replace remote multiplayer visuals and audio snapshots received from the host.
pub fn push_remote_visuals(mut visuals: Vec<NozzleVisual>, mut audio: Vec<EngineAudioSnap>) {
    let now = now_ms();
    for v in &mut visuals {
        if v.seen_ms == 0 {
            v.seen_ms = now;
        }
    }
    for a in &mut audio {
        if a.seen_ms == 0 {
            a.seen_ms = now;
        }
    }
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.remote_visuals = visuals;
    s.remote_audio = audio;
    s.remote_seen_ms = now;
}

/// All live nozzle visuals (local + remote), pruning stale entries.
pub fn snapshot_visuals() -> Vec<NozzleVisual> {
    let now = now_ms();
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_visuals.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    if now.saturating_sub(s.remote_seen_ms) > STALE_MS {
        s.remote_visuals.clear();
        s.remote_audio.clear();
    }
    let mut out = Vec::with_capacity(s.local_visuals.len() + s.remote_visuals.len());
    out.extend(s.local_visuals.values().copied());
    out.extend(s.remote_visuals.iter().copied());
    out
}

/// All live engine audio snapshots (local + remote), pruning stale entries.
pub fn snapshot_audio() -> Vec<EngineAudioSnap> {
    let now = now_ms();
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_audio.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    if now.saturating_sub(s.remote_seen_ms) > STALE_MS {
        s.remote_visuals.clear();
        s.remote_audio.clear();
    }
    let mut out = Vec::with_capacity(s.local_audio.len() + s.remote_audio.len());
    out.extend(s.local_audio.values().copied());
    out.extend(s.remote_audio.iter().copied());
    out
}

/// Only locally simulated nozzle visuals (for multiplayer host broadcast).
pub fn snapshot_local_visuals() -> Vec<NozzleVisual> {
    let now = now_ms();
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_visuals.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    s.local_visuals.values().copied().collect()
}

/// Only locally simulated engine audio snapshots (for multiplayer host broadcast).
pub fn snapshot_local_audio() -> Vec<EngineAudioSnap> {
    let now = now_ms();
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_audio.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    s.local_audio.values().copied().collect()
}

/// Publish or update one live flex-duct tunnel pairing (keyed by primary endpoint `comp_a`).
pub fn upsert_local_tunnel(mut t: FlexTunnelSnap) {
    let now = now_ms();
    if t.seen_ms == 0 {
        t.seen_ms = now;
    }
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    if s.local_tunnels.len() > 512 {
        s.local_tunnels.retain(|_, e| now.saturating_sub(e.seen_ms) <= STALE_MS);
    }
    s.local_tunnels.insert(t.comp_a, t);
}

/// Remove a live flex-duct tunnel entry (e.g. if severed past 6 m).
pub fn remove_local_tunnel(comp_a: usize) {
    STORE.lock().unwrap_or_else(|p| p.into_inner()).local_tunnels.remove(&comp_a);
}

/// Look up an active live flex-duct tunnel whose primary endpoint is `comp_a`.
pub fn local_tunnel_for(comp_a: usize) -> Option<FlexTunnelSnap> {
    let now = now_ms();
    let s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_tunnels
        .get(&comp_a)
        .copied()
        .filter(|e| now.saturating_sub(e.seen_ms) <= STALE_MS)
}

/// Look up an active live flex-duct partner for either endpoint `comp` (`comp_a` or `comp_b`).
pub fn local_tunnel_partner(comp: usize) -> Option<(usize, SizeClass, bool)> {
    let now = now_ms();
    let s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    for e in s.local_tunnels.values() {
        if now.saturating_sub(e.seen_ms) > STALE_MS {
            continue;
        }
        if e.comp_a == comp {
            return Some((e.comp_b, e.size, e.show_tunnel));
        }
        if e.comp_b == comp {
            return Some((e.comp_a, e.size, e.show_tunnel));
        }
    }
    None
}

/// Drop local visuals and audio entries belonging to despawned or respawned bodies immediately.
pub fn remove_local(
    dead_bodies: &std::collections::HashSet<u64>,
    dead_audio: &std::collections::HashSet<u64>,
) {
    if dead_bodies.is_empty() && dead_audio.is_empty() {
        return;
    }
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    if !dead_bodies.is_empty() {
        s.local_visuals.retain(|_, v| !dead_bodies.contains(&v.vehicle_key));
        s.local_tunnels.retain(|_, t| !dead_bodies.contains(&t.vehicle_key));
    }
    if !dead_audio.is_empty() {
        s.local_audio.retain(|k, _| !dead_audio.contains(k));
    }
}

/// Clear all local and remote snapshots (world unload / scene reset).
pub fn clear() {
    let mut s = STORE.lock().unwrap_or_else(|p| p.into_inner());
    s.local_visuals.clear();
    s.local_audio.clear();
    s.local_tunnels.clear();
    s.remote_visuals.clear();
    s.remote_audio.clear();
    s.remote_seen_ms = 0;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    #[test]
    fn local_and_remote_snapshots_round_trip() {
        clear();
        upsert_local_visual(NozzleVisual {
            comp: 101,
            vehicle_key: 7,
            world_pos: v3(1.0, 2.0, 3.0),
            exhaust_dir: v3(0.0, 0.0, -1.0),
            ab_frac: 0.75,
            ..Default::default()
        });
        upsert_local_audio(EngineAudioSnap {
            engine_key: 77,
            n1: 0.8,
            n2: 0.92,
            running: true,
            ..Default::default()
        });
        push_remote_visuals(
            vec![NozzleVisual { comp: 202, ab_frac: 0.5, ..Default::default() }],
            vec![EngineAudioSnap { engine_key: 88, running: true, ..Default::default() }],
        );
        assert_eq!(snapshot_local_visuals().len(), 1);
        assert_eq!(snapshot_local_audio().len(), 1);
        assert_eq!(snapshot_visuals().len(), 2);
        assert_eq!(snapshot_audio().len(), 2);
        clear();
        assert!(snapshot_visuals().is_empty());
        assert!(snapshot_audio().is_empty());
    }
}
