//! In-flight wing flexibility: settings, multiplayer flex stream (`SWAH`), per-craft stepping,
//! one-shot static pre-bend collision, and publishing live visual flex states to `stormworks_core::flex`.

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{LazyLock, Mutex};

use stormworks_core::hostsync::{flex_frame, parse_flex, FlexSample, Role, Transport};

use super::debug::VehicleDebug;
use super::net::{host_known, net_client, MOTION_KEEP};
use crate::flex::FlexBody;
use crate::math::V3;
use crate::physics::flex::WingFlexState;
use crate::physics::model::{LiveBody, Model};

/// Visual wing flexibility and aeroelastic flutter (local Display toggle; never changes physics).
pub(crate) static WING_FLEX: AtomicBool = AtomicBool::new(true);
/// Feed wing elastic twist, plunge damping, sweep washout, and flutter back into aerodynamics (host-authoritative).
pub(crate) static WING_FLEX_AERO: AtomicBool = AtomicBool::new(true);
/// Global wing stiffness multiplier stored as f32 bits (default 1.0, range 0.1..10.0; host-authoritative).
pub(crate) static WING_FLEX_STIFFNESS: AtomicU32 = AtomicU32::new(0x3F80_0000);
/// Multiplayer client: the host's wing stiffness multiplier, as it last sent it.
pub(super) static HOST_FLEX_STIFFNESS: AtomicU32 = AtomicU32::new(0x3F80_0000);

pub(crate) fn wing_flex_stiffness() -> f64 {
    let slot = if host_known() && net_client() { &HOST_FLEX_STIFFNESS } else { &WING_FLEX_STIFFNESS };
    f32::from_bits(slot.load(Ordering::Relaxed)).clamp(0.1, 10.0) as f64
}

/// The host's live wing-flex stream (`hostsync::flex_frame`) on its own unreliable channel ("SWAH").
const FLEX_CHANNEL: i32 = 0x5357_4148;
/// Hello capability: this client takes the live wing-flex stream.
pub(super) const CAP_FLEX: u8 = b'F';
/// Host: clients that take the live wing-flex stream (from `poll_host_link`).
pub(super) static FLEX_TO: Mutex<Vec<u64>> = Mutex::new(Vec::new());
/// Host: flexing wings are sent at ~30 Hz (33 ms); flat/resting wings every 500 ms.
const FLEX_MS: u64 = 33;
const FLEX_REST_MS: u64 = 500;
/// Net client, per vehicle id: the host's active wing-flex states as they arrived (`STEP`).
pub(super) static NET_FLEX: LazyLock<Mutex<HashMap<u32, VecDeque<(u64, Vec<FlexSample>)>>>> = LazyLock::new(Default::default);

/// Net client: drain wing-flex messages from the host.
pub(super) fn drain_flex(step: u64) {
    let mut streams = NET_FLEX.lock().unwrap_or_else(|p| p.into_inner());
    let Role::Client(host) = stormworks_core::steamnet::role() else {
        streams.clear();
        return;
    };
    for (from, m) in stormworks_core::steamnet::Channel(FLEX_CHANNEL).receive() {
        if from != host {
            continue;
        }
        if let Some((id, wings)) = parse_flex(&m) {
            let q = streams.entry(id).or_default();
            q.push_back((step, wings));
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

/// Net client: time-aligned host wing-flex states for vehicle `id` at `step - delay`, linearly
/// interpolated between bracketing arrival frames for smooth 60 Hz playback.
fn flex_stream_sample(
    streams: &HashMap<u32, VecDeque<(u64, Vec<FlexSample>)>>,
    id: u32,
    step: u64,
    delay: u64,
    n_active: usize,
) -> Option<Vec<FlexSample>> {
    let q = streams.get(&id)?;
    let want = step.saturating_sub(delay);
    let idx = q.iter().rposition(|s| s.0 <= want);
    match idx {
        Some(i) => {
            let a = &q[i];
            if a.0.abs_diff(want) > 60 || a.1.len() != n_active {
                return None;
            }
            if let Some(b) = q.get(i + 1).filter(|b| b.1.len() == n_active && b.0 > a.0 && b.0 - a.0 <= 45) {
                let t = (want - a.0) as f32 / (b.0 - a.0) as f32;
                let out = a
                    .1
                    .iter()
                    .zip(&b.1)
                    .map(|(x, y)| FlexSample {
                        tip_h: x.tip_h + (y.tip_h - x.tip_h) * t,
                        tip_alpha: x.tip_alpha + (y.tip_alpha - x.tip_alpha) * t,
                        flutter: x.flutter.max(y.flutter),
                        strain: x.strain.max(y.strain),
                    })
                    .collect();
                Some(out)
            } else {
                Some(a.1.clone())
            }
        }
        None => {
            let first = q.front()?;
            (first.0.abs_diff(want) <= 60 && first.1.len() == n_active).then(|| first.1.clone())
        }
    }
}

/// Per-craft wing-flex state carried on `Craft`.
#[derive(Default)]
pub(super) struct CraftFlex {
    pub states: Vec<WingFlexState>,
    /// Low-pass filtered world acceleration for wing-flex inertial G-load (removes 60 Hz solver jitter).
    pub accel: V3,
    /// True once static pre-bend collision deformation has been applied to Bullet compound shapes on spawn.
    pub prebend_coll: bool,
    /// Host: when its live wing flex last went to clients (`editor::now_ms`).
    pub stream_ms: u64,
}

impl CraftFlex {
    pub(super) fn reset_for_rebuild(&mut self) {
        self.states.clear();
        self.prebend_coll = false;
    }

    /// Apply one-shot static pre-bend collision on spawn, advance aeroelastic states (or apply
    /// host MP stream on clients), add aeroelastic AoA feedback into `deflect`, stream host flex
    /// to MP clients, and append visual flex descriptors into `flex_visual`.
    #[allow(clippy::too_many_arguments)]
    pub(super) unsafe fn step(
        &mut self,
        id: u32,
        craft_key: u64,
        model: &Model,
        bodies: &[usize],
        lbs: &[LiveBody],
        main: usize,
        mb: &LiveBody,
        dt: f64,
        prev_vel: Option<V3>,
        stall: &[f64],
        deflect: &mut [f64],
        client: bool,
        step: u64,
        client_delay: u64,
        now_ms: u64,
        flex_visual_on: bool,
        flex_aero_on: bool,
        flex_stiff: f64,
        flex_to: &[u64],
        flex_streams: &HashMap<u32, VecDeque<(u64, Vec<FlexSample>)>>,
        flex_visual: &mut HashMap<usize, FlexBody>,
    ) {
        if self.states.len() != model.panels.len() {
            self.states = model.fresh_flex();
        }
        let n_active_wings = model.flex_specs.iter().filter(|s| s.active).count();
        let has_prebend = model.flex_specs.iter().any(|s| s.active && s.prebend_h.abs() > 1e-4);
        if !self.prebend_coll {
            self.prebend_coll = true;
            if has_prebend {
                let rest_flex = model.fresh_flex();
                let prebend_map: HashMap<usize, FlexBody> = model
                    .flex_visual_bodies(lbs, &rest_flex, craft_key)
                    .into_iter()
                    .filter_map(|(b_idx, fb)| bodies.get(b_idx).map(|&b_ptr| (b_ptr, fb)))
                    .collect();
                let _moved = crate::flex::apply_static_prebend_collision(&prebend_map);
                #[cfg(feature = "logging")]
                if _moved > 0 {
                    crate::logging::log_line(&format!("flight: vehicle {id}: pre-bent {_moved} Bullet collision shapes"));
                }
            }
        }
        let run_flex_sim = n_active_wings > 0 && (flex_aero_on || flex_visual_on || (!client && !flex_to.is_empty()));
        if run_flex_sim {
            let synced_client = if client {
                flex_stream_sample(flex_streams, id, step, client_delay, n_active_wings)
                    .map(|samples| {
                        let mut si = 0usize;
                        for (spec, st) in model.flex_specs.iter().zip(&mut self.states) {
                            if !spec.active {
                                continue;
                            }
                            let s = samples[si];
                            si += 1;
                            st.prev_q = st.q;
                            st.q[0] = s.tip_h as f64;
                            st.q[1] = s.tip_alpha as f64;
                            st.flutter = s.flutter as f64 * 0.01;
                            st.strain = s.strain as f64 * 0.01;
                        }
                    })
                    .is_some()
            } else {
                false
            };
            if !synced_client {
                let dt_flex = dt.clamp(1.0 / 240.0, 0.05);
                let raw_acc = prev_vel.map_or(V3::ZERO, |pv| (mb.vel - pv) * (1.0 / dt_flex));
                let acc_len = raw_acc.len();
                let clamped_acc = if acc_len.is_finite() && acc_len > 150.0 {
                    raw_acc * (150.0 / acc_len)
                } else if acc_len.is_finite() {
                    raw_acc
                } else {
                    V3::ZERO
                };
                let acc_alpha = (dt_flex / 0.06).clamp(0.05, 1.0);
                self.accel = self.accel + (clamped_acc - self.accel) * acc_alpha;
                let flex_defl = model.step_flex(lbs, main, dt_flex, self.accel, stall, deflect, &mut self.states, flex_stiff);
                if flex_aero_on {
                    for (d, fd) in deflect.iter_mut().zip(flex_defl) {
                        *d += fd;
                    }
                }
            }
            if !client && !flex_to.is_empty() {
                let active_motion = model
                    .flex_specs
                    .iter()
                    .zip(&self.states)
                    .filter(|(sp, _)| sp.active)
                    .any(|(_, st)| st.q[0].abs() > 5e-4 || st.q[1].abs() > 5e-4 || (st.q[0] - st.prev_q[0]).abs() > 2e-4);
                if now_ms.saturating_sub(self.stream_ms) >= if active_motion { FLEX_MS } else { FLEX_REST_MS } {
                    self.stream_ms = now_ms;
                    let samples: Vec<FlexSample> = model
                        .flex_specs
                        .iter()
                        .zip(&self.states)
                        .filter(|(sp, _)| sp.active)
                        .map(|(_, st)| FlexSample {
                            tip_h: st.q[0] as f32,
                            tip_alpha: st.q[1] as f32,
                            flutter: (st.flutter.clamp(0.0, 2.55) * 100.0).round() as u8,
                            strain: (st.strain.clamp(0.0, 2.55) * 100.0).round() as u8,
                        })
                        .collect();
                    let msg = flex_frame(id, &samples);
                    for &c in flex_to {
                        let _ = stormworks_core::steamnet::Channel(FLEX_CHANNEL).send_unreliable(c, &msg);
                    }
                }
            }
        } else if self.states.iter().any(|f| f.q[0].abs() > 1e-6 || f.q[1].abs() > 1e-6) {
            self.states.iter_mut().for_each(|f| f.reset());
        }
        if n_active_wings > 0 && (flex_visual_on || flex_aero_on || has_prebend) {
            for (b_idx, fb) in model.flex_visual_bodies(lbs, &self.states, craft_key) {
                if let Some(&b_ptr) = bodies.get(b_idx) {
                    flex_visual.insert(b_ptr, fb);
                }
            }
        }
    }

    pub(super) fn fill_debug(&self, model: &Model, d: &mut VehicleDebug) {
        for (spec, st) in model.flex_specs.iter().zip(&self.states) {
            if spec.active {
                if st.q[0].abs() > d.flex_tip_m.abs() {
                    d.flex_tip_m = st.q[0];
                }
                let tw = st.q[1].to_degrees();
                if tw.abs() > d.flex_twist_deg.abs() {
                    d.flex_twist_deg = tw;
                }
                d.flex_flutter = d.flex_flutter.max(st.flutter);
                d.flex_strain = d.flex_strain.max(st.strain);
            }
        }
    }
}

pub(super) fn log_model_flex(_id: u32, _m: &Model) {
    #[cfg(feature = "logging")]
    {
        let flex_info: Vec<String> = _m
            .panels
            .iter()
            .zip(&_m.flex_specs)
            .enumerate()
            .filter(|(_, (_, s))| s.active)
            .map(|(i, (p, s))| {
                format!(
                    "P{i}(b={},span={:.1}/{:.1}m,ar={:.1},k_h={:.0},k_a={:.0})",
                    _m.panel_body(p),
                    s.span,
                    s.visual_span,
                    p.ar,
                    s.k_hh,
                    s.k_aa
                )
            })
            .collect();
        if !flex_info.is_empty() {
            crate::logging::log_line(&format!(
                "flight: vehicle {_id}: flex {} active, {} followers, {} rides: {}",
                flex_info.len(),
                _m.flex_followers.len(),
                _m.flex_rides.len(),
                flex_info.join(" ")
            ));
        }
    }
}

pub(super) fn on_world_reset() {
    NET_FLEX.lock().unwrap_or_else(|p| p.into_inner()).clear();
    crate::flex::publish(HashMap::new());
    crate::flex::on_world_reset();
}

pub(super) fn clear_visual() {
    crate::flex::publish(HashMap::new());
}

pub(super) fn connected_flex_clients(client: bool) -> Vec<u64> {
    if client {
        Vec::new()
    } else {
        let to = FLEX_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
        to.into_iter().filter(|&c| stormworks_core::steamnet::connected(c)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flex_stream_sample_interpolates_between_host_packets() {
        let mut streams = HashMap::new();
        let mut q = VecDeque::new();
        q.push_back((100, vec![FlexSample { tip_h: 0.10, tip_alpha: 0.02, flutter: 20, strain: 40 }]));
        q.push_back((104, vec![FlexSample { tip_h: 0.30, tip_alpha: 0.06, flutter: 80, strain: 60 }]));
        streams.insert(7u32, q);

        let mid = flex_stream_sample(&streams, 7, 107, 5, 1).unwrap();
        assert!((mid[0].tip_h - 0.20).abs() < 1e-6);
        assert!((mid[0].tip_alpha - 0.04).abs() < 1e-6);
        assert_eq!((mid[0].flutter, mid[0].strain), (80, 60));

        assert!(flex_stream_sample(&streams, 7, 107, 5, 2).is_none());
        assert!(flex_stream_sample(&streams, 7, 200, 5, 1).is_none());
    }
}
