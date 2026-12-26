//! Semi-procedural spatial audio. The bank is registered once; engine geometry,
//! spool orders and gas state control independent native 3D voices.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::marks::{JetIntakeType, JetNozzleMode};
use crate::math::V3;
use crate::modjet::catalog::SizeClass;
use crate::modjet::sim::ideal_nozzle_area;
use crate::modjet::snap::EngineAudioSnap;

pub static VOLUME: AtomicU32 = AtomicU32::new(0x3F80_0000);
pub static MUTED: AtomicBool = AtomicBool::new(false);

pub fn master_volume() -> f32 {
    if MUTED.load(Ordering::Relaxed) {
        return 0.0;
    }
    finite(f32::from_bits(VOLUME.load(Ordering::Relaxed)), 1.0).clamp(0.0, 2.0)
}

const MAX_ENGINES: usize = 24;
const LOOP_BUDGET: usize = 88;
const SHOT_BUDGET: usize = 8;

#[derive(Clone, Copy)]
enum Source {
    Inlet,
    Mid,
    Exit,
}

struct LayerSpec {
    name: &'static str,
    #[cfg(all(windows, feature = "standalone"))]
    bytes: &'static [u8],
    source: Source,
    range: [f32; 3],
    peak: f32,
    absorption: f32,
    tau: f32,
}

macro_rules! bank {
    ($($id:ident, $name:literal, $src:ident, $range:expr, $peak:literal, $air:literal, $tau:literal;)+) => {
        #[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, PartialOrd, Ord)]
        enum Layer { $($id),+ }
        const LAYERS: &[Layer] = &[$(Layer::$id),+];
        const LAYER_SPECS: [LayerSpec; LAYERS.len()] = [$(LayerSpec {
            name: concat!("jet_", $name),
            #[cfg(all(windows, feature = "standalone"))]
            bytes: include_bytes!(concat!("../../assets/audio/jet_", $name, ".ogg")),
            source: Source::$src, range: $range, peak: $peak, absorption: $air, tau: $tau,
        }),+];
    };
}

// Native radii in metres; 4x decoded true peak rounded up (igniter retains its guard);
// additional air loss in dB/m; gain time constant in seconds.
bank! {
    Starter, "starter", Mid, [8.,28.,145.], 0.27528, 0.009, 0.060;
    Intake, "intake", Inlet, [28.,95.,530.], 0.63760, 0.004, 0.080;
    Howl, "howl", Inlet, [30.,105.,610.], 0.64665, 0.009, 0.080;
    Fan, "fan", Inlet, [40.,130.,740.], 0.65196, 0.009, 0.090;
    Buzz, "buzz", Inlet, [36.,120.,690.], 0.67703, 0.009, 0.065;
    Core, "core", Mid, [32.,110.,580.], 0.65827, 0.009, 0.075;
    Stage, "stage", Mid, [18.,65.,390.], 0.65233, 0.016, 0.070;
    Lp, "lp", Inlet, [24.,85.,510.], 0.64079, 0.009, 0.080;
    Turbine, "turbine", Exit, [15.,60.,390.], 0.64471, 0.009, 0.075;
    Combustor, "combustor", Mid, [20.,70.,430.], 0.70460, 0.004, 0.110;
    Pto, "pto", Mid, [12.,40.,260.], 0.33659, 0.009, 0.075;
    Bass, "bass", Exit, [58.,195.,1500.], 0.90465, 0.001, 0.140;
    Roar, "roar", Exit, [48.,160.,1300.], 0.85345, 0.004, 0.085;
    Crackle, "crackle", Exit, [52.,180.,1400.], 0.95929, 0.016, 0.060;
    Screech, "screech", Exit, [16.,60.,410.], 0.37934, 0.016, 0.060;
    Ab, "ab", Exit, [60.,200.,1500.], 0.93746, 0.004, 0.110;
    Reverse, "reverse", Exit, [24.,90.,710.], 0.66854, 0.004, 0.075;
    Igniter, "igniter", Mid, [10.,32.,140.], 1.29, 0.009, 0.012;
    Light, "light", Mid, [20.,70.,420.], 0.70478, 0.004, 0.0;
    AbLight, "ab_light", Exit, [60.,200.,1500.], 0.93863, 0.004, 0.0;
    Surge, "surge", Inlet, [30.,110.,850.], 0.96192, 0.004, 0.0;
}
use Layer::*;

impl Layer {
    fn spec(self) -> &'static LayerSpec {
        &LAYER_SPECS[self as usize]
    }

    fn stop_time(self) -> Option<f32> {
        match self {
            Light => Some(0.90),
            AbLight => Some(1.22),
            Surge => Some(0.95),
            _ => None,
        }
    }

    fn peak(self, age: f32) -> f32 {
        // Remaining decoded maxima after 100/230/430/700 ms of source audio.
        // Leave an extra audio block before releasing any reservation.
        let tail = match self {
            Light => [0.47, 0.19, 0.07, 0.0],
            AbLight => [0.91, 0.83, 0.68, 0.36],
            Surge => [0.80, 0.39, 0.07, 0.01],
            _ => return self.spec().peak,
        };
        match age {
            x if x >= 0.75 => tail[3],
            x if x >= 0.48 => tail[2],
            x if x >= 0.28 => tail[1],
            x if x >= 0.15 => tail[0],
            _ => self.spec().peak,
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
struct LayerMix {
    pos: [f64; 3],
    volume: f32,
    pitch: f32,
    distance: f32,
}

#[derive(Default)]
pub struct JetMix {
    layers: [LayerMix; LAYERS.len()],
}

fn smoothstep(lo: f32, hi: f32, x: f32) -> f32 {
    let t = ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn finite(x: f32, fallback: f32) -> f32 {
    if x.is_finite() {
        x
    } else {
        fallback
    }
}

fn unit(x: f32) -> f32 {
    finite(x, 0.0).clamp(0.0, 1.0)
}

fn shaft(size: SizeClass) -> f32 {
    match size {
        SizeClass::Small => 1.35,
        SizeClass::Medium => 1.0,
        SizeClass::Large => 0.72,
    }
}

fn detune(key: u64, family: Layer, depth: f32) -> f32 {
    let mut x = key ^ (family as u64 + 1).wrapping_mul(0x9e3779b97f4a7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    1.0 + depth * ((x >> 40) as f32 / 8388608.0 - 1.0)
}

/// Source levels before native attenuation. Only excess atmospheric losses
/// and a soft fade into the native cutoff belong in the control signal.
pub fn compute_mix(s: &EngineAudioSnap, eye: Option<V3>, master: f32) -> Option<JetMix> {
    let master = finite(master, 0.0).clamp(0.0, 2.0);
    let u = finite(s.n1, 0.0).clamp(0.0, 1.08);
    let v = finite(s.n2, 0.0).clamp(0.0, 1.08);
    if master <= 0.001
        || !s.intake_pos.len().is_finite()
        || !s.exhaust_pos.len().is_finite()
        || (!s.lit && !s.igniter && !s.starter_active && !s.running && u.max(v) <= 0.025)
    {
        return None;
    }
    let eye = eye.filter(|cam| cam.len().is_finite());
    let mid = (s.intake_pos + s.exhaust_pos) * 0.5;
    let axis = |pos: V3, dir: V3| eye.map_or(0.0, |cam| finite((cam - pos).norm().dot(dir.norm()) as f32, 0.0));
    let f = axis(s.intake_pos, s.forward_dir);
    let exhaust = if s.exhaust_dir.len() > 1e-4 { s.exhaust_dir } else { -s.forward_dir };
    let e = axis(s.exhaust_pos, exhaust);
    let front = 0.52 + 0.48 * smoothstep(-0.65, 0.75, f);
    let core = 0.72 + 0.28 * front;
    let aft = 0.22 + 0.78 * smoothstep(-0.5, 0.707, e) - 0.16 * smoothstep(0.707, 1.0, e);
    let aft_ab = 0.87 + 0.13 * smoothstep(-0.75, 0.45, e);
    let shock = 0.40 + 0.60 * (-((e - 0.55) / 0.58).powi(2)).exp();
    let bass = 0.80 + 0.20 * aft_ab;
    let reverse = 0.60 + 0.40 * smoothstep(-0.5, 0.65, f);
    let (pc, pj, size_gain) = if s.size_scale < 0.8 {
        (1.35, 1.19, 0.79)
    } else if s.size_scale > 1.25 {
        (0.72, 0.83, 1.15)
    } else {
        (1.0, 1.0, 1.0)
    };
    // The idle fuel schedule still turns the compressor at over half speed.
    // Reduce steady-state radiation without burying ignition or the starter.
    let idle = if s.lit { 0.81 + 0.19 * smoothstep(0.55, 0.91, v) } else { 1.0 };
    let mut mix = JetMix::default();
    let mut set = |layer: Layer, gain: f32, pitch: f32| {
        let spec = layer.spec();
        let pos = match spec.source {
            Source::Inlet => s.intake_pos,
            Source::Mid => mid,
            Source::Exit => s.exhaust_pos,
        };
        let distance = eye.map_or(0.0, |cam| (cam - pos).len() as f32);
        if distance >= spec.range[2] {
            mix.layers[layer as usize].distance = distance;
            return;
        }
        let outer = spec.range[2];
        let fade = 1.0 - smoothstep(0.75 * outer, outer, distance);
        let air = 10.0_f32.powf(-spec.absorption * (distance - 35.0).max(0.0) / 20.0);
        let family = if layer == Buzz { Fan } else { layer };
        let pitch = match layer {
            Igniter => pitch,
            Starter | Howl | Fan | Buzz | Core | Stage | Lp | Turbine | Pto => {
                (pitch * detune(s.engine_key, family, 0.006)).clamp(0.20, 1.95)
            }
            _ => (pitch * detune(s.engine_key, family, 0.012)).clamp(0.55, 1.60),
        };
        let level = match layer {
            Igniter | Starter | Light | AbLight | Surge => gain,
            _ => gain * idle,
        };
        mix.layers[layer as usize] = LayerMix {
            pos: [pos.x, pos.y, pos.z],
            distance,
            pitch,
            volume: unit(master * size_gain * level * fade * air),
        };
    };

    let jet = s.lit && s.nozzle_count > 0;
    let t = if jet { finite(s.thrust_frac, 0.0).clamp(0.0, 1.2) } else { 0.0 };
    let a = if jet && s.has_ab { unit(s.ab_frac) } else { 0.0 };
    let r =
        if jet && (s.has_reverser || s.nozzle_mode == JetNozzleMode::Reverser) { unit(s.reverser) } else { 0.0 };
    let bpr = if s.has_fan { finite(s.bpr, 0.0).clamp(0.0, 12.0) } else { 0.0 };
    let b = bpr / (bpr + 1.5);
    let high = smoothstep(1.5, 6.0, bpr);
    let d = unit(s.duct_loss / 0.25);
    let boost = unit((s.ab_boost - 1.3) / 0.7);
    let hp = unit((s.hp_comp_stages as f32 - 1.0) / 3.0);
    let lp = unit(s.lp_comp_stages as f32 / 3.0);
    let p = unit(s.hp_high_pr as f32 / s.hp_comp_stages.max(1) as f32);
    let q = unit(s.lp_high_pr as f32 / s.lp_comp_stages.max(1) as f32);
    let temp = smoothstep(150.0, 1000.0, finite(s.egt_c, 20.0));
    let whine = smoothstep(0.025, 0.48, v);
    let spin = smoothstep(0.025, 0.65, u);
    let valve = finite(s.fuel_valve, 0.0).clamp(0.0, 1.35);
    let surge = unit(s.surge_state);
    let open = unit(s.nozzle_open);
    let error = ideal_nozzle_area(v as f64, a as f64) as f32 - open;
    let choke = smoothstep(0.0, 0.20, error - 0.12);
    let mismatch = smoothstep(0.03, 0.25, error.abs());
    let j = if jet {
        (0.78 * t.sqrt() + 0.22 * smoothstep(0.27, 0.96, v)).min(1.1) * (1.0 - 0.36 * surge)
    } else {
        0.0
    };
    let wet = a.sqrt() * (1.0 - r);
    // Reheat partly masks machinery aft, but the spool remains audible all around.
    let mask = 1.0 - 0.35 * wet * aft;
    let (rush, howl, inlet_pitch) = match s.intake_type {
        JetIntakeType::Pitot => (1.12, 0.70, 0.91),
        JetIntakeType::ShockCone => (0.91, 1.24, 1.13),
        JetIntakeType::VariableRamp => (1.0, 1.14, 1.04),
        JetIntakeType::Dsi => (0.94, 0.86, 0.97),
    };
    let flow = finite(s.airflow_norm, 0.0).clamp(0.0, 1.5);
    let ram = 1.0 + 0.52 * unit(s.distortion) + 0.16 * unit(s.mach / 2.0);
    let inlet = front * mask * (1.0 - 0.24 * d);
    let pi = shaft(s.intake_size);
    if s.igniter {
        set(Igniter, 0.78 * (1.0 - smoothstep(0.25, 0.48, v)), 0.78 + 0.22 * pc);
    }
    if s.starter_active {
        set(Starter, core * 0.45 * (1.0 - 0.6 * smoothstep(0.28, 0.45, v)), pc * (0.42 + 1.4 * v));
    }
    set(Intake, 0.30 * flow.sqrt() * rush * ram * inlet, pi * (0.70 + 0.38 * u.max(v)));
    set(
        Howl,
        0.22 * whine * (1.0 - 0.45 * high) * howl * inlet,
        pi * (0.32 + 0.78 * v) * inlet_pitch * (1.0 - 0.12 * d),
    );
    if s.has_fan {
        let pitch = shaft(s.fan_size) * (0.12 + 0.94 * u) * (1.0 - 0.19 * b);
        set(Fan, (0.42 + 0.48 * b) * spin.sqrt() * inlet, pitch);
        set(Buzz, (0.16 + 0.42 * high) * smoothstep(0.69, 0.94, u) * inlet, pitch);
    }
    if s.hp_comp_stages > 0 {
        let hp_gain = whine * core * mask * (1.0 - 0.45 * surge) * (0.60 + 0.40 * v);
        set(
            Core,
            0.34 * hp_gain * (1.0 - 0.43 * b) * (1.0 - 0.22 * d),
            pc * (0.12 + 0.94 * v) * (1.0 + 0.035 * hp),
        );
        set(
            Stage,
            (0.06 + 0.23 * hp + 0.18 * p) * hp_gain * (1.0 - 0.42 * d),
            pc * (0.11 + 0.97 * v) * (1.0 + 0.075 * p + 0.04 * hp),
        );
    }
    if s.lp_comp_stages > 0 {
        set(Lp, (0.16 + 0.17 * lp + 0.12 * q) * spin * inlet, pc * (0.13 + 0.90 * u) * (1.0 + 0.07 * q));
    }
    let turbines = s.hp_turb_stages as f32 + s.lp_turb_stages as f32;
    if turbines > 0.0 {
        let spool = (s.hp_turb_stages as f32 * v + s.lp_turb_stages as f32 * u) / turbines;
        set(
            Turbine,
            (0.11 + 0.12 * unit(turbines / 4.0))
                * smoothstep(0.025, 0.48, spool)
                * (0.55 + 0.45 * temp)
                * aft
                * mask,
            pc * (0.15 + 0.90 * spool),
        );
    }
    if s.lit {
        set(
            Combustor,
            (0.22 + 0.16 * valve.sqrt()) * (1.0 - 0.35 * j) * core * mask,
            pj * (0.80 + 0.19 * temp + 0.06 * valve),
        );
    }
    if s.has_pto {
        set(
            Pto,
            whine * (0.13 + 0.30 * unit(s.pto_power)) * core,
            0.52 + 0.65 * finite(s.pto_speed, 0.0).clamp(0.0, 1.5),
        );
    }
    let mode = match s.nozzle_mode {
        JetNozzleMode::VariableCd => 1.0,
        JetNozzleMode::Convergent => 0.70,
        JetNozzleMode::Reverser => 0.65,
        JetNozzleMode::Turboshaft => 0.08,
    };
    let ports = (s.nozzle_count.max(1) as f32).sqrt();
    let dry_shock = smoothstep(0.66, 0.98, j) * (1.0 - 0.86 * high) * (1.0 + 0.20 * choke) * mode;
    let prime = if jet && s.has_ab { unit(s.ab_prime) * (1.0 - wet) * (1.0 - r) } else { 0.0 };
    set(
        Bass,
        ((0.43 - 0.14 * b) * j * (1.0 - 0.25 * r) + 0.59 * wet + 0.14 * prime).min(1.0) * bass,
        pj * (0.78 + 0.22 * j - 0.06 * a),
    );
    set(
        Roar,
        0.70 * j
            * (1.0 - 0.22 * b)
            * (1.0 - 0.55 * r)
            * (1.0 - 0.35 * wet)
            * aft
            * (1.0 + 0.05 * (1.0 - 1.0 / ports)),
        pj * (0.76 + 0.30 * j + 0.13 * choke),
    );
    set(
        Crackle,
        (0.26 * dry_shock * (1.0 - wet) * (1.0 - r) + 0.92 * wet) * (0.85 + 0.15 * boost) * shock,
        pj * (0.92 + 0.11 * j + 0.12 * a),
    );
    set(
        Screech,
        j * (0.33 * choke + 0.11 * mismatch) * mode / ports * aft,
        pj * (0.82 + 0.45 * (1.0 - open) + 0.16 * v),
    );
    set(Ab, ((1.0 + 0.25 * boost) * wet + 0.16 * prime) * aft_ab, pj * (0.88 + 0.12 * a + 0.06 * boost));
    set(Reverse, 0.95 * r.sqrt() * t.sqrt() * reverse, pj * (0.89 + 0.23 * j + 0.12 * r));

    set(Light, 0.86 * core, pj);
    if s.has_ab && s.nozzle_count > 0 {
        set(AbLight, 0.98 * (0.35 + 0.65 * aft_ab), pj);
    }
    set(Surge, 0.94 * (0.65 + 0.35 * front), 0.36 + 0.64 * pc);
    Some(mix)
}

type VoiceId = (u64, Layer);

#[derive(Clone, Copy)]
struct Playing {
    id: VoiceId,
    mix: LayerMix,
    start_ms: u64,
    score: f32,
    reserved: bool,
}

impl Playing {
    fn age(self, now: u64) -> f32 {
        now.saturating_sub(self.start_ms) as f32 * 0.001 * self.mix.pitch
    }

    fn peak(self, now: u64) -> f32 {
        self.mix.volume * self.id.1.peak(self.age(now))
    }
}

fn bus_gain(peak: f32, reheat: f32, previous: f32, dt: f32) -> f32 {
    // Budget the combined source power *before* native 3D panning and attenuation.
    // A fixed dry ceiling would normalize away the rise in pressure on light-off.
    let budget = 0.85 + 0.99 * reheat;
    (budget / peak.max(budget)).min(1.0 - (1.0 - previous) * (-dt / 0.22).exp())
}

#[derive(Default)]
struct Planner {
    active: HashMap<VoiceId, Playing>,
    events: HashMap<u64, [u32; 3]>,
    last_ms: Option<u64>,
    gain: f32,
}

impl Planner {
    fn candidate(&self, id: VoiceId, mut mix: LayerMix, fired: bool, now: u64, dt: f32) -> Option<Playing> {
        let layer = id.1;
        let spec = layer.spec();
        let old = self.active.get(&id);
        let mut start_ms = now;
        let mut weight = mix.volume;
        if mix.distance >= spec.range[2] {
            return None;
        }
        // A module may disengage between ticks. Fade its previous parameters
        // rather than moving the voice to the origin at zero pitch.
        if mix.pitch == 0.0 {
            mix = LayerMix { volume: 0.0, ..old?.mix };
        }
        if let Some(stop) = layer.stop_time() {
            if !fired {
                let current = old?;
                if current.age(now) >= stop {
                    return None;
                }
                mix.pitch = current.mix.pitch;
                start_ms = current.start_ms;
                weight *= layer.peak(current.age(now)) / spec.peak;
            }
            if mix.volume < 0.002 {
                return None;
            }
        } else {
            let prev = old.map(|v| v.mix).unwrap_or(LayerMix { volume: 0.0, ..mix });
            if old.is_none() && mix.volume < 0.006 {
                return None;
            }
            if let Some(current) = old {
                start_ms = current.start_ms;
                // Separate entry/exit thresholds and a short bias for recently
                // started voices prevent repeated starts around the LOD boundary.
                weight = weight.max(prev.volume) * if now.saturating_sub(start_ms) < 180 { 1.36 } else { 1.15 };
            }
            let tau = if layer == Ab && mix.volume > prev.volume { 0.04 } else { spec.tau };
            mix.volume += (prev.volume - mix.volume) * (-dt / tau).exp();
            if mix.volume < 0.002 && weight < 0.006 {
                return None;
            }
            mix.pitch += (prev.pitch - mix.pitch) * (-dt / 0.055).exp();
        }
        // Estimate native distance attenuation for ranking, not for bus gain.
        let proximity = spec.range[0] / mix.distance.max(spec.range[0]);
        let priority = match layer {
            Ab | Roar | Reverse | Igniter => 1.45,
            Bass | Fan | Core | Crackle => 1.15,
            _ => 1.0,
        };
        let score = weight * proximity * priority;
        Some(Playing { id, mix, start_ms, score, reserved: false })
    }

    fn update(
        &mut self,
        snaps: &[EngineAudioSnap],
        eye: Option<V3>,
        master: f32,
        now: u64,
        available: &[bool; LAYERS.len()],
    ) {
        let dt =
            self.last_ms.map_or(1.0 / 60.0, |prev| (now.saturating_sub(prev) as f32 * 0.001).clamp(0.001, 0.10));
        if self.last_ms.is_none() {
            self.gain = 1.0;
        }
        self.last_ms = Some(now);
        let mut groups = Vec::new();
        let mut history = HashMap::with_capacity(snaps.len());
        for s in snaps {
            let key = s.engine_key;
            let events = [s.light_event as u32, s.ab_light_event as u32, s.surge_event];
            if history.insert(key, events).is_some() {
                continue;
            }
            // Baseline new engines even if muted by distance or the voice cap.
            let previous = self.events.get(&key).copied().unwrap_or(events);
            let Some(target) = compute_mix(s, eye, master) else { continue };
            let mut candidates = Vec::with_capacity(LAYERS.len());
            for &layer in LAYERS {
                if !available[layer as usize] {
                    continue;
                }
                let fired = match layer {
                    Light => events[0] != previous[0],
                    AbLight => events[1] != previous[1],
                    Surge => events[2] != previous[2],
                    _ => false,
                };
                if let Some(voice) = self.candidate((key, layer), target.layers[layer as usize], fired, now, dt) {
                    candidates.push(voice);
                }
            }
            if !candidates.is_empty() {
                candidates.sort_unstable_by(|a, b| b.score.total_cmp(&a.score));
                groups.push((candidates[0].score, key, candidates));
            }
        }
        self.events = history;
        groups.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let mut loops = Vec::new();
        let mut shots = Vec::new();
        for (_, _, group) in groups.into_iter().take(MAX_ENGINES) {
            let distance = group[0].mix.distance;
            let limit = if distance > 360.0 {
                2
            } else if distance > 125.0 {
                6
            } else {
                16
            };
            let mut count = 0;
            for mut voice in group {
                if voice.id.1.stop_time().is_some() {
                    shots.push(voice);
                } else if count < limit {
                    voice.reserved = count < 2;
                    count += 1;
                    loops.push(voice);
                }
            }
        }
        let rank = |a: &Playing, b: &Playing| {
            b.reserved.cmp(&a.reserved).then_with(|| b.score.total_cmp(&a.score)).then(a.id.cmp(&b.id))
        };
        loops.sort_unstable_by(rank);
        shots.sort_unstable_by(rank);
        self.active.clear();
        let mut peak_sq = 0.0;
        let mut reheat = 0.0_f32;
        let mut coherent = [0.0; LAYERS.len()];
        for voice in loops.into_iter().take(LOOP_BUDGET).chain(shots.into_iter().take(SHOT_BUDGET)) {
            let p = voice.peak(now);
            let layer = voice.id.1;
            // Detuned loops add in power. Simultaneous shots and the undetuned
            // igniter can still arrive in phase across several engines.
            if layer == Igniter || layer.stop_time().is_some() {
                peak_sq += 2.0 * coherent[layer as usize] * p;
                coherent[layer as usize] += p;
            }
            peak_sq += p * p;
            match layer {
                Ab => reheat = reheat.max(voice.mix.volume),
                AbLight => reheat = reheat.max(0.65 * p),
                _ => {}
            }
            self.active.insert(voice.id, voice);
        }
        let transient = coherent.into_iter().fold(0.94_f32, f32::max);
        self.gain = bus_gain(peak_sq.sqrt() * 1.15, reheat, self.gain, dt).min(0.94 / transient);
    }
}

#[cfg(windows)]
mod runtime {
    use super::*;
    use crate::rotor::audio::{Api, Voice};
    use std::sync::{LazyLock, Mutex, OnceLock};

    #[derive(Default)]
    struct Mixer {
        planner: Planner,
        voices: HashMap<VoiceId, (u64, Voice)>,
    }
    static API: OnceLock<Api> = OnceLock::new();
    static MIXER: LazyLock<Mutex<Mixer>> = LazyLock::new(Default::default);

    pub(crate) unsafe fn install(base: usize) -> Result<(), String> {
        if API.get().is_none() {
            let api = Api::resolve(base).ok_or_else(|| "missing mm_audio function".to_string())?;
            let _ = API.set(api);
        }
        Ok(())
    }

    fn enabled() -> bool {
        !stormworks_core::ui_pass::pause_open() && !crate::game::editor::editor_active() && master_volume() > 0.001
    }

    pub(crate) fn reset() {
        *MIXER.lock().unwrap_or_else(|p| p.into_inner()) = Mixer::default();
    }

    pub(crate) fn watchdog() {
        if API.get().is_none() {
            return;
        }
        let mut mixer = MIXER.lock().unwrap_or_else(|p| p.into_inner());
        if !enabled()
            || mixer.planner.last_ms.is_some_and(|last| crate::game::editor::now_ms().saturating_sub(last) > 250)
        {
            *mixer = Mixer::default();
        }
    }

    fn register(api: &Api, spec: &LayerSpec) -> Option<usize> {
        #[cfg(feature = "standalone")]
        let data = spec.bytes;
        #[cfg(not(feature = "standalone"))]
        let owned = swml::assets::read(&format!("audio/{}.ogg", spec.name))?;
        #[cfg(not(feature = "standalone"))]
        let data = owned.as_slice();
        if data.is_empty() {
            return None;
        }
        let mut name = format!("aero_{}.ogg\0", spec.name).into_bytes();
        api.register_ogg(&mut name, data)
    }

    pub(crate) fn tick() {
        static BANK: OnceLock<[Option<usize>; LAYERS.len()]> = OnceLock::new();
        let Some(api) = API.get() else { return };
        if !enabled() {
            reset();
            return;
        }
        let snaps = crate::modjet::snap::snapshot_audio();
        if BANK.get().is_none() && (snaps.is_empty() || !api.initialized()) {
            return;
        }
        let bank = BANK.get_or_init(|| {
            LAYER_SPECS.map(|spec| {
                let descriptor = register(api, &spec);
                if descriptor.is_none() {
                    crate::logging::log_line(&format!("modjet audio: unavailable descriptor {}", spec.name));
                }
                descriptor
            })
        });
        let eye = crate::game::flight::main_viewproj().and_then(|vp| crate::math::camera_eye(&vp));
        let now = crate::game::editor::now_ms();
        let mut mixer = MIXER.lock().unwrap_or_else(|p| p.into_inner());
        let Mixer { planner, voices } = &mut *mixer;
        planner.update(&snaps, eye, master_volume(), now, &bank.map(|d| d.is_some()));
        // Release losers before starting replacements, including re-triggered shots.
        voices.retain(|id, (start, _)| planner.active.get(id).is_some_and(|v| v.start_ms == *start));
        for (&id, current) in &planner.active {
            let layer = id.1;
            let LayerMix { pos, pitch, volume, .. } = current.mix;
            if let std::collections::hash_map::Entry::Vacant(slot) = voices.entry(id) {
                // A failed shot start must not be retried against a decayed peak envelope.
                if layer.stop_time().is_some() && current.start_ms != now {
                    continue;
                }
                let Some(desc) = bank[layer as usize] else {
                    continue;
                };
                let [inner, spread, outer] = layer.spec().range;
                if let Some(voice) = Voice::start_spatial(api, desc, pos, pitch, inner, spread, outer) {
                    slot.insert((current.start_ms, voice));
                }
            }
            if let Some((_, voice)) = voices.get_mut(&id) {
                voice.update(pos, volume * planner.gain, pitch);
            }
        }
    }
}

#[cfg(windows)]
pub(crate) use runtime::{install, reset, tick, watchdog};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    const ALL: [bool; LAYERS.len()] = [true; LAYERS.len()];
    const AFT: V3 = v3(8.0, 0.0, -9.0);
    const FRONT: V3 = v3(0.0, 0.0, 9.0);

    fn fighter() -> EngineAudioSnap {
        EngineAudioSnap {
            engine_key: 42,
            intake_pos: v3(0.0, 0.0, 1.0),
            exhaust_pos: v3(0.0, 0.0, -1.0),
            forward_dir: v3(0.0, 0.0, 1.0),
            exhaust_dir: v3(0.0, 0.0, -1.0),
            has_fan: true,
            bpr: 0.6,
            intake_type: JetIntakeType::VariableRamp,
            hp_comp_stages: 2,
            lp_comp_stages: 1,
            hp_turb_stages: 2,
            lp_turb_stages: 1,
            lit: true,
            running: true,
            n1: 1.0,
            n2: 1.0,
            thrust_frac: 1.0,
            has_ab: true,
            ab_boost: 1.75,
            fuel_valve: 1.0,
            airflow_norm: 1.0,
            egt_c: 940.0,
            ..Default::default()
        }
    }

    fn at(s: &EngineAudioSnap, eye: V3, layer: Layer) -> LayerMix {
        compute_mix(s, Some(eye), 1.0).unwrap().layers[layer as usize]
    }

    // RMS of the decoded fighter loops, before native distance and pan.
    fn power(planner: &Planner) -> f32 {
        planner
            .active
            .values()
            .map(|voice| {
                let db = match voice.id.1 {
                    Intake => -14.973,
                    Howl => -14.470,
                    Fan => -13.789,
                    Buzz => -14.099,
                    Core => -14.892,
                    Stage => -15.075,
                    Lp => -14.757,
                    Turbine => -14.926,
                    Combustor => -14.637,
                    Bass => -11.489,
                    Roar => -13.399,
                    Crackle => -12.638,
                    Screech => -19.577,
                    Ab => -9.485,
                    layer => panic!("unexpected steady layer: {layer:?}"),
                };
                (voice.mix.volume * planner.gain).powi(2) * 10_f32.powf(db / 10.0)
            })
            .sum()
    }

    #[test]
    fn fighter_spool_and_reheat_surround_the_aircraft() {
        let dry = fighter();
        let wet = EngineAudioSnap { ab_frac: 1.0, nozzle_open: 1.0, ..dry };
        let side = v3(9.0, 0.0, 0.0);
        let chase = v3(0.0, 4.0, -48.0);
        for eye in [FRONT, side, -FRONT, AFT, chase] {
            for layer in [Fan, Buzz, Core, Howl, Intake] {
                assert!(at(&dry, eye, layer).volume >= 0.50 * at(&dry, FRONT, layer).volume);
                assert!(at(&wet, eye, layer).volume >= 0.32 * at(&dry, FRONT, layer).volume);
            }
            assert!(at(&dry, eye, Fan).volume >= 0.28);
            assert!(at(&wet, eye, Bass).volume > 2.0 * at(&dry, eye, Bass).volume);
            assert!(at(&wet, eye, Roar).volume > 0.60 * at(&dry, eye, Roar).volume);
            assert!(at(&wet, eye, Ab).volume >= 0.95);
            assert!(at(&wet, eye, Crackle).volume >= 0.34);
            let mut planner = Planner::default();
            let mut settle = |s, start| {
                for ms in (start..start + 2000).step_by(20) {
                    planner.update(&[s], Some(eye), 1.0, ms, &ALL);
                }
                10.0 * power(&planner).log10()
            };
            let mil = settle(dry, 0);
            let ab = settle(wet, 2000);
            assert!((-16.0..-12.5).contains(&mil), "MIL {mil} dBFS");
            assert!((-7.5..-5.5).contains(&ab), "AB {ab} dBFS");
            assert!(ab - mil >= 6.0, "MIL {mil}, AB {ab} dBFS");
        }
    }

    #[test]
    fn stacked_engines_limit_power_and_synchronous_transients() {
        let mut engines = [EngineAudioSnap { ab_frac: 1.0, nozzle_open: 1.0, ..fighter() }; 8];
        for (i, s) in engines.iter_mut().enumerate() {
            s.engine_key = i as u64;
        }
        let mut planner = Planner::default();
        for ms in (0..2000).step_by(20) {
            planner.update(&engines, Some(AFT), 2.0, ms, &ALL);
            for voice in planner.active.values() {
                assert!((0.0..=1.0).contains(&(planner.gain * voice.peak(ms))));
                assert!(voice.mix.pitch.is_finite() && voice.mix.pitch > 0.0);
            }
        }
        assert!((0.0..0.4).contains(&planner.gain));
        assert!(power(&planner) < 0.30);
        for s in &mut engines {
            s.ab_light_event += 1;
        }
        planner.update(&engines, Some(AFT), 2.0, 2000, &ALL);
        let shots = planner.active.values().filter(|v| v.id.1 == AbLight);
        let sum = shots.map(|v| v.peak(2000)).sum::<f32>();
        assert!(sum > 7.0 && planner.gain * sum <= 0.94001);
    }

    #[test]
    fn invalid_inputs_cannot_reach_the_native_mixer() {
        let s = EngineAudioSnap {
            n1: f32::NAN,
            n2: f32::INFINITY,
            ab_frac: f32::NAN,
            bpr: f32::NAN,
            fuel_valve: f32::NAN,
            airflow_norm: f32::NAN,
            egt_c: f32::INFINITY,
            ..fighter()
        };
        let bad = v3(f64::NAN, 0.0, 0.0);
        assert!(compute_mix(&s, None, f32::NAN).is_none());
        assert!(compute_mix(&EngineAudioSnap { exhaust_pos: bad, ..s }, None, 1.0).is_none());
        let mix = compute_mix(&s, Some(bad), 2.0).unwrap();
        for layer in mix.layers {
            assert!(layer.pitch.is_finite() && layer.distance.is_finite());
            assert!((0.0..=1.0).contains(&layer.volume));
        }
    }

    #[test]
    fn separate_orders_and_archetypes() {
        let f = fighter();
        let turbo = EngineAudioSnap {
            has_fan: false,
            bpr: 0.0,
            hp_comp_stages: 3,
            hp_high_pr: 3,
            lp_comp_stages: 0,
            intake_type: JetIntakeType::Pitot,
            ..f
        };
        let large = EngineAudioSnap {
            bpr: 7.5,
            size_scale: 1.55,
            intake_size: SizeClass::Large,
            fan_size: SizeClass::Large,
            has_reverser: true,
            ..f
        };
        let micro = EngineAudioSnap { size_scale: 0.55, intake_size: SizeClass::Small, ..turbo };
        for layer in [Fan, Buzz, Lp] {
            assert_eq!(at(&turbo, FRONT, layer).volume, 0.0);
            assert!(at(&f, FRONT, layer).volume > 0.0);
        }
        assert!(at(&turbo, FRONT, Stage).volume > 2.0 * at(&f, FRONT, Stage).volume);
        assert!(at(&large, FRONT, Buzz).volume > 2.0 * at(&f, FRONT, Buzz).volume);
        assert!(at(&large, FRONT, Fan).pitch < at(&f, FRONT, Fan).pitch);
        assert!(at(&large, AFT, Crackle).volume < 0.2 * at(&f, AFT, Crackle).volume);
        assert!(at(&micro, FRONT, Core).pitch > 1.3 * at(&turbo, FRONT, Core).pitch);
        assert!(at(&micro, AFT, Roar).pitch > 1.15 * at(&turbo, AFT, Roar).pitch);
        assert!(at(&micro, AFT, Bass).volume < at(&turbo, AFT, Bass).volume);
        let slow = EngineAudioSnap { n1: 0.4, ..large };
        assert_eq!(at(&slow, FRONT, Buzz).volume, 0.0);
        assert!(at(&slow, FRONT, Lp).pitch < at(&large, FRONT, Lp).pitch);
        assert!(at(&slow, AFT, Turbine).pitch < at(&large, AFT, Turbine).pitch);
        assert_eq!(at(&slow, FRONT, Core).pitch, at(&large, FRONT, Core).pitch);
        assert_eq!(at(&f, FRONT, Fan).pitch, at(&f, FRONT, Buzz).pitch);
        assert_ne!(at(&f, FRONT, Fan).pitch, at(&EngineAudioSnap { engine_key: 43, ..f }, FRONT, Fan).pitch);
    }

    #[test]
    fn unlit_and_shaft_only_engines_cannot_make_a_jet() {
        let pto = EngineAudioSnap {
            nozzle_count: 0,
            has_pto: true,
            pto_power: 0.82,
            pto_speed: 0.94,
            ab_frac: 1.0,
            hp_comp_stages: 0,
            ..fighter()
        };
        assert!(at(&pto, FRONT, Pto).volume > 0.3);
        assert!(at(&pto, FRONT, Combustor).volume > 0.0);
        assert_eq!(at(&pto, FRONT, Core).volume, 0.0);
        let windmill = EngineAudioSnap { lit: false, ab_frac: 1.0, ..fighter() };
        assert_eq!(at(&windmill, FRONT, Combustor).volume, 0.0);
        for s in [pto, windmill] {
            for layer in [Bass, Roar, Crackle, Screech, Ab, Reverse] {
                assert_eq!(at(&s, AFT, layer).volume, 0.0);
            }
        }
    }

    #[test]
    fn starter_and_igniter_are_independent() {
        let mut s = EngineAudioSnap {
            igniter: true,
            intake_pos: FRONT * 0.5,
            exhaust_pos: -FRONT * 0.5,
            forward_dir: FRONT.norm(),
            ..Default::default()
        };
        let pulse = at(&s, FRONT, Igniter);
        assert_eq!(pulse.pos, [0.0; 3]);
        assert_eq!(pulse.volume, 0.78);
        assert_eq!(at(&s, FRONT, Starter).volume, 0.0);
        s.starter_active = true;
        s.n2 = 0.26;
        assert!(at(&s, FRONT, Starter).volume > 0.4);
        assert!(at(&s, FRONT, Core).volume > 0.0);
        s.n2 = 0.38;
        assert!(at(&s, FRONT, Igniter).volume < pulse.volume);
        assert_eq!(at(&s, FRONT, Igniter).pitch, pulse.pitch);
        s.n2 = 0.5;
        assert_eq!(at(&s, FRONT, Igniter).volume, 0.0);
        assert_eq!(Igniter.spec().peak, 1.29);
        assert_eq!(Igniter.spec().name, "jet_igniter");
    }

    #[test]
    fn nozzle_feedback_reverse_and_deflected_radiation() {
        let f = fighter();
        assert_eq!(at(&f, AFT, Screech).volume, 0.0);
        let choke = EngineAudioSnap { nozzle_open: 0.2, ..f };
        assert!(at(&choke, AFT, Screech).volume > 0.4);
        assert!(at(&choke, AFT, Roar).pitch > at(&f, AFT, Roar).pitch);
        let multi = EngineAudioSnap { nozzle_count: 4, ..choke };
        assert_eq!(at(&multi, AFT, Screech).volume, 0.5 * at(&choke, AFT, Screech).volume);
        let rev = EngineAudioSnap { reverser: 1.0, has_reverser: true, ..f };
        assert!(at(&rev, FRONT, Reverse).volume > at(&rev, AFT, Reverse).volume);
        assert!(at(&rev, AFT, Roar).volume < at(&f, AFT, Roar).volume);
        assert_eq!(at(&rev, AFT, Crackle).volume, 0.0);
        let tvc = EngineAudioSnap { is_tvc: true, exhaust_dir: v3(0.0, 1.0, 0.0), ..f };
        assert!(at(&f, FRONT, Fan).volume > at(&f, AFT, Fan).volume);
        assert!(at(&f, AFT, Roar).volume > at(&f, -FRONT, Roar).volume);
        assert!(at(&f, AFT, Crackle).volume > 1.4 * at(&tvc, AFT, Crackle).volume);
        assert_eq!(at(&f, FRONT, Intake).volume, at(&tvc, FRONT, Intake).volume);
        let far = v3(190., 0., -191.);
        let ratio = |layer| at(&f, far, layer).volume / at(&f, AFT, layer).volume;
        assert!(ratio(Crackle) < ratio(Roar) && ratio(Roar) < ratio(Bass));
        let long = EngineAudioSnap { exhaust_pos: v3(0.0, 0.0, -1500.0), ..f };
        assert_eq!(at(&long, FRONT, Roar).volume, 0.0);
        assert_eq!(at(&long, FRONT, Fan).volume, at(&f, FRONT, Fan).volume);
    }

    #[test]
    fn pilot_and_shots_baseline_wrap_retrigger_and_retire_in_source_time() {
        let mut s = EngineAudioSnap {
            light_event: u16::MAX,
            ab_light_event: 1,
            surge_event: 1,
            ab_prime: 0.8,
            size_scale: 0.55,
            ..fighter()
        };
        assert!(at(&s, AFT, Ab).volume > 0.0);
        let pilot = EngineAudioSnap { ab_frac: 0.08, ..s };
        assert!(at(&pilot, AFT, Ab).volume > 3.0 * at(&s, AFT, Ab).volume);
        for layer in [Light, AbLight, Surge] {
            let mut planner = Planner::default();
            let id = (s.engine_key, layer);
            planner.update(&[s], Some(AFT), 1.0, 0, &ALL);
            assert!(!planner.active.contains_key(&id));
            let fire = |s: &mut EngineAudioSnap| match layer {
                Light => s.light_event = s.light_event.wrapping_add(1),
                AbLight => s.ab_light_event = s.ab_light_event.wrapping_add(1),
                _ => s.surge_event = s.surge_event.wrapping_add(1),
            };
            fire(&mut s);
            planner.update(&[s], Some(AFT), 1.0, 20, &ALL);
            assert_eq!(planner.active[&id].mix.volume, at(&s, AFT, layer).volume);
            fire(&mut s);
            planner.update(&[s], Some(AFT), 1.0, 60, &ALL);
            let shot = planner.active[&id];
            assert_eq!(shot.start_ms, 60);
            let stop = 60 + (1000.0 * layer.stop_time().unwrap() / shot.mix.pitch).ceil() as u64;
            let changed = EngineAudioSnap { size_scale: 1.55, ..s };
            planner.update(&[changed], Some(AFT), 1.0, stop - 1, &ALL);
            assert_eq!(planner.active[&id].mix.pitch, shot.mix.pitch);
            assert!(planner.active[&id].peak(stop - 1) < shot.peak(60));
            planner.update(&[changed], Some(AFT), 1.0, stop, &ALL);
            assert!(!planner.active.contains_key(&id));
            fire(&mut s);
            planner.update(&[s], Some(FRONT * 200.), 1.0, stop + 20, &ALL);
            planner.update(&[s], Some(AFT), 1.0, stop + 40, &ALL);
            assert!(!planner.active.contains_key(&id));
        }
    }

    #[test]
    fn voice_budget_filters_before_truncating_and_reserves_representatives() {
        let mut snaps = Vec::new();
        for key in 0..40 {
            snaps.push(EngineAudioSnap { engine_key: key, ..Default::default() });
            snaps.push(EngineAudioSnap {
                engine_key: key + 50,
                intake_pos: FRONT * 200.,
                exhaust_pos: FRONT * 200.,
                ..fighter()
            });
        }
        for key in 100..130 {
            let shift = -FRONT * (key - 100) as f64;
            snaps.push(EngineAudioSnap { engine_key: key, intake_pos: shift, exhaust_pos: shift, ..fighter() });
        }
        let mut p = Planner::default();
        p.update(&snaps, Some(AFT), 1.0, 0, &ALL);
        assert_eq!(p.active.len(), LOOP_BUDGET);
        for key in 100..124 {
            assert!(p.active.keys().filter(|(k, _)| *k == key).count() >= 2);
        }
        for s in &mut snaps {
            s.surge_event += 1;
        }
        p.update(&snaps, Some(AFT), 1.0, 16, &ALL);
        assert_eq!(p.active.len(), 96);
        assert_eq!(p.active.keys().filter(|(_, l)| *l == Surge).count(), SHOT_BUDGET);
        assert!(p.active.contains_key(&(100, Surge)));
        let shots = p.active.values().filter(|v| v.id.1 == Surge);
        assert!(p.gain * shots.map(|v| v.peak(16)).sum::<f32>() <= 0.94);
        let mut available = ALL;
        available[Roar as usize] = false;
        p.update(&snaps, Some(AFT), 1.0, 32, &available);
        assert!(!p.active.keys().any(|(_, l)| *l == Roar));
        assert!(p.active.contains_key(&(100, Bass)));
        let mut single = Planner::default();
        for (now, distance, limit) in [(0, 9.0, 16), (20, 200.0, 6), (40, 440.0, 2)] {
            single.update(&[fighter()], Some(-FRONT.norm() * distance), 1.0, now, &ALL);
            assert!((2..=limit).contains(&single.active.len()));
        }
    }

    #[test]
    fn smooth_by_elapsed_time_and_recover_without_overload() {
        let mut p = Planner::default();
        let f = fighter();
        let id = (f.engine_key, Roar);
        let target = at(&f, AFT, Roar).volume;
        p.update(&[f], Some(AFT), 1.0, 0, &ALL);
        let initial = p.active[&id].mix.volume;
        p.update(&[f], Some(AFT), 1.0, 85, &ALL);
        let next = p.active[&id].mix.volume;
        assert!((next - target - (initial - target) * (-1.0f32).exp()).abs() < 1e-5);
        for (start, s) in [(100, f), (2100, EngineAudioSnap { ab_frac: 1.0, nozzle_open: 1.0, ..f })] {
            for ms in (start..start + 2000).step_by(20) {
                p.update(&[s], Some(AFT), 1.0, ms, &ALL);
                let rss = p.active.values().map(|v| v.peak(ms).powi(2)).sum::<f32>().sqrt();
                let wet = p.active.get(&(f.engine_key, Ab)).map_or(0.0, |v| v.mix.volume);
                assert!(p.gain * rss * 1.15 <= 0.85001 + 0.99 * wet);
            }
            assert!(p.gain >= 0.70);
        }
        let reduced = bus_gain(2.0, 0.0, 1.0, 0.01);
        assert_eq!(reduced, 0.425);
        assert!((reduced..1.0).contains(&bus_gain(0.1, 0.0, reduced, 0.02)));
    }
}
