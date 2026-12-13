//! Jet nozzle spooling, turboshaft/fan scaling, and engine force capture.

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(feature = "logging")]
use std::sync::atomic::AtomicU64;
use std::sync::{LazyLock, Mutex};

use super::{jet_ram_obj, touch, v3_f64, FLOWN};
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;

/// A jet nozzle's spool model and where its thrust acts (last game call), keyed by nozzle definition and
/// grid position so it survives respawning the vehicle.
pub(super) struct Jet {
    spool: crate::physics::spool::Spool,
    rb: usize,
    rel: [f64; 3],
    dir: [f64; 3],
    called: bool,
    seen_ms: u64,
}
pub(super) static JETS: LazyLock<Mutex<HashMap<usize, Jet>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

/// A nozzle queued thrust `f` (world axes) at `rel` (from the centre of mass) on `phys_obj`'s rigid body:
/// feed its spool model and return the thrust to queue instead. None = not a nozzle we can read.
pub(crate) unsafe fn jet_sample(this: usize, phys_obj: usize, f: [f32; 3], rel: *const f32) -> Option<[f32; 3]> {
    use crate::game::editor::{ptr_ok, ring};
    let def_type = |c: usize| -> Option<u32> {
        let def = ptr_ok(c, 0x60).then(|| read_usize_at(c + 0x58))?;
        ptr_ok(def, OFF_JET_DEF_TYPE + 4).then(|| read_u32_at(def + OFF_JET_DEF_TYPE))
    };
    if def_type(this)? != 4 || !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    // Shaft RPS from the spooling parts upstream (compressor / combustor / turbine share it).
    let rps = ring(this + OFF_JET_UPSTREAM, 64)?
        .into_iter()
        .filter(|&n| matches!(def_type(n), Some(1..=3)) && ptr_ok(n, OFF_JET_RPS + 4))
        .map(|n| f32::from_bits(read_u32_at(n + OFF_JET_RPS)) as f64)
        .fold(f64::NAN, f64::max);
    if !rps.is_finite() {
        return None;
    }
    // The game scales jet thrust by its own linear altitude factor; use its air density curve instead
    // (what its propellers, rotors and the plugin's aerodynamics use): thrust ∝ air mass flow. A chain that
    // also turns a shaft already had its combustor's air scaled (`turboshaft_air`): only the game's factor goes.
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let (lapse, linear) = jet_air(phys_obj)?;
    let lapse = if drives_shaft(this) { 1.0 } else { lapse };
    let k = if linear > 0.01 { lapse / linear } else { 0.0 };
    let f = f.map(|x| (x as f64 * k) as f32);
    let n = f.iter().map(|&x| (x as f64).powi(2)).sum::<f64>().sqrt();
    let key = this;
    let now = crate::game::editor::now_ms();
    let mut jets = JETS.lock().unwrap_or_else(|p| p.into_inner());
    if jets.len() > 512 {
        jets.retain(|_, j| now.saturating_sub(j.seen_ms) <= 2000);
        if jets.len() > 512 {
            jets.clear();
        }
    }
    let j = jets.entry(key).or_insert(Jet { spool: Default::default(), rb: 0, rel: [0.0; 3], dir: [0.0; 3], called: false, seen_ms: 0 });
    j.spool.sample(rps, n);
    if n > 1e-6 {
        j.dir = f.map(|x| x as f64 / n);
    }
    j.rb = rb;
    if !rel.is_null() {
        j.rel = [0, 1, 2].map(|k| rel.add(k).read_unaligned() as f64);
    }
    j.called = true;
    j.seen_ms = now;
    let out = j.spool.output();
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            log_line(&format!("jet spool: nozzle {this:#x} shaft {rps:.1} RPS, game thrust {n:.0} N, applied {out:.0} N"));
        }
    }
    Some(j.dir.map(|d| (d * out) as f32))
}

/// A jet on `phys_obj`: the air it takes against sea level standing still (density, and with the
/// ram air setting `jet_thrust_lapse`'s speed term too), and the game's own linear altitude factor.
unsafe fn jet_air(phys_obj: usize) -> Option<(f64, f64)> {
    use crate::game::editor::ptr_ok;
    if !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let h = if ptr_ok(rb + OFF_RB_COM, 24) { f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64) } else { 0.0 };
    let linear = (1.0 - h * 1.5 / 40_000.0).clamp(0.0, 1.0);
    let density = crate::physics::model::atmosphere(h).rho / f64::from_bits(crate::physics::model::SEA_LEVEL_RHO.load(Ordering::Relaxed)).max(1e-6);
    let lapse = if jet_ram_obj(phys_obj) && ptr_ok(rb + OFF_RB_LIN_VEL, 24) {
        crate::physics::model::jet_thrust_lapse(v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a, h)
    } else {
        density
    };
    lapse.is_finite().then_some((lapse, linear))
}

/// A turboshaft on `phys_obj`: its air mass flow against sea level standing still
/// (`turboshaft_flow_lapse`; at rest without the ram air setting).
unsafe fn turboshaft_lapse(phys_obj: usize) -> Option<f64> {
    use crate::game::editor::ptr_ok;
    if !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return None;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    let h = if ptr_ok(rb + OFF_RB_COM, 24) { f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64) } else { 0.0 };
    let mach = if jet_ram_obj(phys_obj) && ptr_ok(rb + OFF_RB_LIN_VEL, 24) { v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a } else { 0.0 };
    let lapse = crate::physics::model::turboshaft_flow_lapse(mach, h);
    lapse.is_finite().then_some(lapse)
}

/// Jet stage `comp`'s chain (neighbours both ways) holds a turbine linked to a shaft network.
unsafe fn drives_shaft(comp: usize) -> bool {
    use crate::game::editor::{ptr_ok, ring};
    let def_type = |c: usize| -> Option<u32> {
        let def = ptr_ok(c, 0x60).then(|| read_usize_at(c + 0x58))?;
        ptr_ok(def, OFF_JET_DEF_TYPE + 4).then(|| read_u32_at(def + OFF_JET_DEF_TYPE))
    };
    let (mut todo, mut seen) = (vec![comp], Vec::new());
    while let Some(c) = todo.pop() {
        if seen.contains(&c) || seen.len() >= 32 {
            continue;
        }
        seen.push(c);
        if def_type(c) == Some(3) && ptr_ok(c, OFF_JET_SHAFT_NET + 8) && read_usize_at(c + OFF_JET_SHAFT_NET) != 0 {
            return true;
        }
        for at in [OFF_JET_UPSTREAM, OFF_JET_DOWNSTREAM] {
            todo.extend(ring(c + at, 64).unwrap_or_default());
        }
    }
    false
}

/// Throttle factor for combustor `comp` this tick (`phys_obj` from the tick's fifth argument), when its
/// chain turns a shaft on a vehicle the plugin flies: the game's compressor, combustor and turbine have no
/// altitude or airspeed term, so without an exhaust the jets' air correction never reached them. Their
/// factor is the air mass flow (`turboshaft_lapse`), not a jet's net thrust lapse. Scaling
/// the throttle the combustor reads scales its added air and its fuel alike (`air += thr·spool·1600`).
pub(crate) unsafe fn turboshaft_air(comp: usize, phys_obj: usize) -> Option<f64> {
    use crate::game::editor::ptr_ok;
    let def = ptr_ok(comp, 0x60).then(|| read_usize_at(comp + 0x58))?;
    if !ptr_ok(def, OFF_JET_DEF_TYPE + 4) || read_u32_at(def + OFF_JET_DEF_TYPE) != 2 {
        return None;
    }
    // Only a physics object this tick knows: guards the argument's meaning, and the per-vehicle switch.
    let known = FLOWN.read().unwrap_or_else(|p| p.into_inner()).get(&phys_obj).map(|f| f.0);
    #[cfg(feature = "logging")]
    {
        static NOTED: AtomicBool = AtomicBool::new(false);
        if known.is_none() && drives_shaft(comp) && !NOTED.swap(true, Ordering::Relaxed) {
            log_line(&format!("turboshaft: combustor {comp:#x} tick argument 5 ({phys_obj:#x}) is not a flown physics object: no air correction"));
        }
    }
    if known != Some(true) || !drives_shaft(comp) {
        return None;
    }
    let lapse = turboshaft_lapse(phys_obj)?;
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        let now = crate::game::editor::now_ms();
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            log_line(&format!("turboshaft: combustor {comp:#x} throttle x{lapse:.3}"));
        }
    }
    Some(lapse.clamp(0.0, 2.0))
}

/// What to multiply a large intake's fan thrust on `phys_obj` by: the fan's lapse with speed and
/// altitude in place of the game's linear altitude factor.
pub(crate) unsafe fn fan_scale(phys_obj: usize) -> f64 {
    use crate::game::editor::ptr_ok;
    if !jet_ram_obj(phys_obj) || !ptr_ok(phys_obj + OFF_OBJ_RIGID_BODY, 8) {
        return 1.0;
    }
    let rb = read_usize_at(phys_obj + OFF_OBJ_RIGID_BODY);
    if !ptr_ok(rb + OFF_RB_COM, 24) || !ptr_ok(rb + OFF_RB_LIN_VEL, 24) {
        return 1.0;
    }
    let h = f64::from_bits(read_usize_at(rb + OFF_RB_COM + 8) as u64);
    let linear = (1.0 - h * 1.5 / 40_000.0).clamp(0.0, 1.0);
    let mach = v3_f64(rb + OFF_RB_LIN_VEL).len() / crate::physics::model::atmosphere(h).a;
    if linear > 0.01 { crate::physics::model::fan_thrust_lapse(mach, h) / linear } else { 0.0 }
}

/// Once per physics step for a vehicle's rigid bodies `rbs`: nozzles whose combustion queued nothing since
/// the last step get their smoothed thrust applied here (else a PID chopping throttle drops thrust to 0 for
/// those ticks). Returns the thrust filled in (world, summed).
pub(super) unsafe fn fill_jets(rbs: &HashSet<usize>, apply: unsafe extern "system" fn(usize, *const f64, *const f64)) -> (V3, u32, V3, f64) {
    let now = crate::game::editor::now_ms();
    let mut sum = (V3::ZERO, 0, V3::ZERO, 0.0);
    for j in JETS.lock().unwrap_or_else(|p| p.into_inner()).values_mut().filter(|j| rbs.contains(&j.rb)) {
        if std::mem::replace(&mut j.called, false) || now.saturating_sub(j.seen_ms) > 2000 {
            continue;
        }
        j.spool.idle();
        let out = j.spool.output();
        if out < 1.0 {
            continue;
        }
        let f = [j.dir[0] * out, j.dir[1] * out, j.dir[2] * out, 0.0];
        let r = [j.rel[0], j.rel[1], j.rel[2], 0.0];
        apply(j.rb, f.as_ptr(), r.as_ptr());
        touch(j.rb, 1);
        note_flex_force(j.rb, [f[0], f[1], f[2]], [r[0], r[1], r[2]], 0.0, 0.0);
        let at = if crate::game::editor::ptr_ok(j.rb + OFF_RB_COM, 24) { v3_f64(j.rb + OFF_RB_COM) } else { V3::ZERO } + v3(r[0], r[1], r[2]);
        sum = (sum.0 + v3(f[0], f[1], f[2]), sum.1 + 1, sum.2 + at * out, sum.3 + out);
    }
    sum
}

/// Engine thrust queued per rigid body since our last tick: (sum, calls, source bits).
/// Value: (force sum, calls, source bits, Σ|F|·point, Σ|F|) — the last two give the centre of thrust.
pub(super) static ENGINE_FORCES: LazyLock<Mutex<HashMap<usize, (V3, u32, u8, V3, f64)>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

/// Local forces queued per rigid body since our last tick, for wing-flex loads: (force, point from
/// the centre of mass), both world axes. Engines, wheels and the plugin's filled-in jets.
pub(super) static FLEX_LOCAL_FORCES: LazyLock<Mutex<HashMap<usize, Vec<(V3, V3)>>>> = LazyLock::new(Default::default);

/// Note a local force for wing flex, capped as the queue-force wrapper caps it (`|F| <= max·|scale|`;
/// `scale` 0: no cap).
pub(crate) fn note_flex_force(rb: usize, f: [f64; 3], rel: [f64; 3], max: f32, scale: f32) {
    let (mut f, rel) = (v3(f[0], f[1], f[2]), v3(rel[0], rel[1], rel[2]));
    let cap = max as f64 * (scale as f64).abs();
    if scale.abs() > 1e-9 && cap.is_finite() && cap > 0.0 && f.len() > cap {
        f = f * (cap / f.len());
    }
    if f.len().is_finite() && rel.len().is_finite() {
        FLEX_LOCAL_FORCES.lock().unwrap_or_else(|p| p.into_inner()).entry(rb).or_default().push((f, rel));
    }
}

pub(crate) fn note_engine_force(rb: usize, f: [f64; 3], source: u8, rel: Option<[f64; 3]>, max: f32, scale: f32) {
    if !f.iter().all(|x| x.is_finite()) {
        return;
    }
    note_flex_force(rb, f, rel.unwrap_or([0.0; 3]), max, scale);
    // The wrapper clamps |F|/scale to max: log the first time a capture would exceed it (then ours reads high).
    static WARNED: AtomicBool = AtomicBool::new(false);
    let n = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
    if scale.abs() > 1e-9 && n / scale.abs() as f64 > max as f64 && !WARNED.swap(true, Ordering::Relaxed) {
        log_line(&format!("thrust: engine force {n:.0} N over the wrapper cap ({max} × {scale}); the reading may be high"));
    }
    let mut m = ENGINE_FORCES.lock().unwrap_or_else(|p| p.into_inner());
    let com = unsafe {
        if crate::game::editor::ptr_ok(rb + OFF_RB_COM, 24) {
            v3_f64(rb + OFF_RB_COM)
        } else {
            V3::ZERO
        }
    };
    let at = com + rel.map_or(V3::ZERO, |r| v3(r[0], r[1], r[2]));
    let e = m.entry(rb).or_insert((V3::ZERO, 0, 0, V3::ZERO, 0.0));
    e.0 += v3(f[0], f[1], f[2]);
    e.1 += 1;
    e.2 |= source;
    e.3 += at * n;
    e.4 += n;
}
