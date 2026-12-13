//! Propeller and rotor load/pose caches, shaft torque application, and live state reading.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{LazyLock, Mutex};

use crate::game::editor::ptr_ok;
use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;

/// The propeller tick hook is in: the plugin may take over propellers (else the game's stay).
pub(crate) static PROPS_HOOKED: AtomicBool = AtomicBool::new(false);
/// Vortex ring state on (F7 Settings tab; a vehicle may override it): rotors sinking into their own wake lose lift.
pub(crate) static VRS: AtomicBool = AtomicBool::new(false);
/// Physics steps seen (prop load freshness).
pub(super) static STEP: AtomicU64 = AtomicU64::new(0);

/// A propeller the plugin flies, by component pointer: the air's torque against the spin (N·m),
/// the shaft-speed direction it opposes (±1), the speed drop per N·m and tick, and the step.
#[derive(Clone, Copy)]
pub(super) struct PropLoad {
    pub(super) torque: f64,
    pub(super) sign: f64,
    pub(super) per_nm: f64,
    pub(super) step: u64,
}
static PROP_LOADS: std::sync::LazyLock<Mutex<HashMap<usize, PropLoad>>> = std::sync::LazyLock::new(Default::default);

pub(super) fn prop_loads() -> std::sync::MutexGuard<'static, HashMap<usize, PropLoad>> {
    PROP_LOADS.lock().unwrap_or_else(|p| p.into_inner())
}

/// Flapping rotors the plugin flies, by component pointer: how their blades ride (`blur`), and
/// the step it was taken.
static ROTOR_POSES: std::sync::LazyLock<Mutex<HashMap<usize, (crate::rotor::bladepose::RotorPose, u64)>>> = std::sync::LazyLock::new(Default::default);

pub(super) fn rotor_poses() -> std::sync::MutexGuard<'static, HashMap<usize, (crate::rotor::bladepose::RotorPose, u64)>> {
    ROTOR_POSES.lock().unwrap_or_else(|p| p.into_inner())
}

/// A rotor's blade pose from the last half second of flight, if the plugin flies it.
pub(crate) fn rotor_pose(comp: usize) -> Option<crate::rotor::bladepose::RotorPose> {
    let step = STEP.load(Ordering::Relaxed);
    rotor_poses().get(&comp).filter(|p| p.1 + 30 >= step).map(|p| p.0)
}

/// The plugin flies this propeller now: the game's own thrust for it is dropped.
pub(crate) fn prop_modeled(comp: usize) -> bool {
    prop_loads().get(&comp).is_some_and(|l| l.step + 30 >= STEP.load(Ordering::Relaxed))
}
pub(crate) fn any_prop_modeled() -> bool {
    !prop_loads().is_empty()
}

/// After the game's propeller tick: the shaft speed loses what our blades' torque takes (or gains
/// what the air gives a windmilling rotor), instead of the game's own speed drop.
/// `w_in`: the speed the tick started from (shaft network speed when linked).
pub(crate) unsafe fn prop_after_tick(comp: usize, w_in: f32) {
    let Some(l) = prop_loads().get(&comp).copied() else {
        return;
    };
    if l.step + 30 < STEP.load(Ordering::Relaxed) || !w_in.is_finite() {
        return;
    }
    let w = w_in as f64 * 0.9999;
    let mut next = w - l.per_nm * l.torque * l.sign;
    // Drag stops a shaft, it does not reverse it.
    if l.torque > 0.0 && next * l.sign < 0.0 {
        next = 0.0;
    }
    ((comp + OFF_PROP_SPEED) as *mut f32).write_unaligned(next as f32);
}

/// F9 open: log when a propeller's slipstream state changes (shown or why not).
pub(super) fn note_wash(comp: usize, def: &str, why: &'static str) {
    static SEEN: LazyLock<Mutex<HashMap<usize, &'static str>>> = LazyLock::new(Default::default);
    let mut seen = SEEN.lock().unwrap_or_else(|p| p.into_inner());
    if seen.len() > 4096 {
        seen.clear();
    }
    if seen.insert(comp, why) != Some(why) {
        log_line(&format!("propwash: {def} {comp:#x} {why}"));
    }
}

/// A propeller part's shaft speed (game units, signed). Linked, comp+0x150 is the speed handed back
/// to the network (after our load), not the shaft's.
pub(crate) unsafe fn prop_shaft_speed(comp: usize) -> f64 {
    let linked = read_usize_at(comp + OFF_PROP_LINK) != 0;
    f32::from_bits(read_u32_at(comp + if linked { OFF_PROP_SHAFT } else { OFF_PROP_SPEED })) as f64
}

/// Live state of a propeller part.
pub(super) unsafe fn prop_live_state(comp: usize, rotor: bool) -> Option<(crate::physics::model::PropLive, bool, bool)> {
    let a = stormworks_core::addrs::get();
    let off_force_acc = a.off_prop_force_acc.unwrap_or(OFF_PROP_FORCE_ACC);
    let off_reverse = a.off_prop_reverse.unwrap_or(OFF_PROP_REVERSE);
    if !ptr_ok(comp, off_force_acc) {
        return None;
    }
    let f = |o: usize| f32::from_bits(read_u32_at(comp + o)) as f64;
    if *((comp + OFF_PROP_FOLDED) as *const u8) != 0 {
        return None;
    }
    let count = read_u32_at(comp + OFF_PROP_BLADES).clamp(2, 8);
    let mask = read_u32_at(comp + OFF_PROP_ACTIVE) & ((1u32 << count) - 1);
    let active = mask.count_ones();
    let angle = f(OFF_PROP_ANGLE);
    let pitch = (read_u32_at(comp + OFF_PROP_PITCH) as i32 as f64 + f(OFF_PROP_COLLECTIVE)).clamp(-1.0, 1.0);
    let linked = read_usize_at(comp + OFF_PROP_LINK) != 0;
    let live = crate::physics::model::PropLive {
        w: prop_shaft_speed(comp),
        pitch,
        cyclic: if rotor { [f(OFF_PROP_CYCLIC), f(OFF_PROP_CYCLIC + 4)] } else { [0.0; 2] },
        blades: active,
        total_blades: count,
        active_mask: mask,
        angle: if angle.is_finite() { angle } else { 0.0 },
        length: f(OFF_PROP_LENGTH),
        reversed: *((comp + off_reverse) as *const u8) != 0,
        flip: crate::rotor::blur::hinge_against(comp),
    };
    let ok = [live.w, live.pitch, live.cyclic[0], live.cyclic[1], live.length].iter().all(|v| v.is_finite()) && active > 0;
    ok.then_some((live, linked, read_usize_at(comp + OFF_PROP_HINGE) != 0))
}
