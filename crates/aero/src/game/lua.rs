//! The `aero` table in the game's component-mod Lua state: air data for modded sensor parts.
//!
//! - `aero.aoa()`: angle of attack in the sensor's X-Z plane, turns (+Z forward, +X up).
//! - `aero.stall()`: the nearest wing panel within 0.75 m is stalled.
//! - `aero.pitot()`: IAS, TAS, Mach, dynamic pressure, density, static pressure, outside air °C.
//! - `aero.gload()`: proper acceleration along the sensor's X, Y, Z and in total, G (1 at rest).
//! - `aero.strain()`: the nearest wing panel's tip bending (m), twist (turns), bending rate (m/s)
//!   and strain (1 at design yield); zeros with wing flex off.
//!
//! Not undone on unload: the functions already in the game's Lua states. A script calling one
//! after the plugin is gone crashes the game, so unload with no vehicles spawned.

#![cfg_attr(not(windows), allow(dead_code))]

use std::f64::consts::TAU;

use crate::math::V3;
use crate::physics::flex::WingFlexState;

/// Airflow over 1 m/s in the sensor's plane gives the full angle; still air reads 0.
fn fade(speed: f64) -> f64 {
    let t = speed.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Angle of attack, turns: positive when the air arrives from the sensor's −X side (nose up for
/// a sensor with +X up). `rel_vel`: the sensor's velocity through the air.
fn aoa_turns(rel_vel: V3, x_axis: V3, z_axis: V3) -> f64 {
    let (vx, vz) = (rel_vel.dot(x_axis), rel_vel.dot(z_axis));
    (-vx).atan2(vz) / TAU * fade((vx * vx + vz * vz).sqrt())
}

/// Pitot-static readings along `z_axis`: (IAS, TAS, Mach, dynamic pressure).
fn pitot(rel_vel: V3, z_axis: V3, rho: f64, speed_of_sound: f64) -> [f64; 4] {
    let tas = rel_vel.dot(z_axis).max(0.0);
    let q = 0.5 * rho * tas * tas;
    let mach = if speed_of_sound > 1.0 { tas / speed_of_sound } else { 0.0 };
    [(2.0 * q / 1.225).sqrt(), tas, mach, q]
}

const G0: f64 = 9.80665;
/// A velocity jump over this in one tick is a teleport or respawn, not acceleration, m/s.
const MAX_TICK_DV: f64 = 15.0;

/// Proper acceleration along `axes` and in total, G. `dv`: the sensor's velocity change over one
/// 60 Hz tick, None on its first tick.
fn gload(dv: Option<V3>, axes: [V3; 3]) -> [f64; 4] {
    let a_lin = dv.filter(|d| d.len() <= MAX_TICK_DV).map_or(V3::ZERO, |d| d * 60.0);
    let a = a_lin + V3 { x: 0.0, y: G0, z: 0.0 };
    [a.dot(axes[0]) / G0, a.dot(axes[1]) / G0, a.dot(axes[2]) / G0, a.len() / G0]
}

/// `aero.strain()`'s readings of a wing panel's flex: tip bending (m), twist (turns), bending rate
/// (m/s), strain (1 at design yield).
pub(crate) fn strain_readings(s: &WingFlexState) -> [f64; 4] {
    [s.q[0], s.q[1] / TAU, s.qd[0], s.strain]
}

/// A panel within this distance of the stall sensor is the one it watches, m.
const STALL_REACH_M: f64 = 0.75;
/// The panel's stall fraction above which the sensor reports a stall.
const STALL_THRESHOLD: f64 = 0.15;

#[cfg(windows)]
pub(crate) use game::install;

#[cfg(windows)]
mod game {
    use std::ffi::c_void;
    use std::panic::{catch_unwind, AssertUnwindSafe};
    #[cfg(feature = "logging")]
    use std::sync::atomic::AtomicBool;
    use std::sync::atomic::Ordering;
    use std::collections::HashMap;
    use std::sync::{LazyLock, Mutex};

    use super::*;
    use crate::game::editor::ptr_ok;
    use crate::game::flight::{sample_sensor_air, sample_sensor_vel, sample_wing_stall, sample_wing_strain};
    use crate::logging::log_line;
    use crate::math::v3;
    use crate::memory::read_usize_at;
    use crate::offsets::OFF_COMP_BODY;
    use crate::state::MODULE_BASE;

    /// Lua pseudo-index of a C function's first upvalue (the component handle).
    const FIRST_UPVALUE_INDEX: i32 = 0xfff0b9d7u32 as i32;
    /// The component's world matrix, f64[16] column-major.
    const OFF_COMP_MATRIX: usize = 0x1e8;

    #[repr(C)]
    struct FnPair {
        name: *const u8,
        func: usize,
    }

    unsafe fn game_fn<T: Copy>(rva: usize) -> T {
        std::mem::transmute_copy(&(MODULE_BASE.load(Ordering::Relaxed) + rva))
    }

    unsafe fn lua_arg_slot(lua: usize, index: i32) -> *mut u8 {
        let Some(rva) = stormworks_core::addrs::get().lua_arg_slot else {
            return std::ptr::null_mut();
        };
        game_fn::<unsafe extern "C" fn(usize, i32) -> *mut u8>(rva)(lua, index)
    }

    /// Read a numeric or boolean Lua argument (1-based index); missing or non-numeric returns 0.
    unsafe fn lua_arg_number(lua: usize, index: i32) -> f64 {
        let slot = lua_arg_slot(lua, index);
        if slot.is_null() || !ptr_ok(slot as usize, 16) {
            return 0.0;
        }
        let raw_tag = *(slot.add(8) as *const u32);
        match raw_tag & 0x3f {
            0x03 => {
                let v = f64::from_bits(*(slot as *const u64));
                if v.is_finite() { v } else { 0.0 }
            }
            0x13 => *(slot as *const i64) as f64,
            0x01 => {
                if *(slot as *const u32) != 0 {
                    1.0
                } else {
                    0.0
                }
            }
            _ => 0.0,
        }
    }

    unsafe fn lua_push(lua: usize, value: u64, tag: u32) {
        let top = *(lua as *const usize).add(2);
        *(top as *mut u64) = value;
        *((top + 8) as *mut u32) = tag;
        *(lua as *mut usize).add(2) = top + 0x10;
    }

    unsafe fn lua_push_number(lua: usize, value: f64) {
        lua_push(lua, value.to_bits(), 3);
    }

    /// Pushes `values`, non-finite ones as 0; returns their count.
    unsafe fn lua_push_numbers(lua: usize, values: &[f64]) -> i32 {
        for &v in values {
            lua_push_number(lua, if v.is_finite() { v } else { 0.0 });
        }
        values.len() as i32
    }

    unsafe fn lua_push_boolean(lua: usize, value: bool) {
        lua_push(lua, value as u64, 1);
    }

    /// The component a component-mod function was called for: its first upvalue, a light (tag 2)
    /// or full (tag 7, payload at +0x28) userdata holding the component handle.
    unsafe fn lua_component(lua: usize) -> usize {
        let slot = lua_arg_slot(lua, FIRST_UPVALUE_INDEX);
        if slot.is_null() {
            return 0;
        }
        let handle = match *(slot.add(8) as *const u32) & 0xf {
            2 => *(slot as *const usize),
            7 => *(slot as *const usize) + 0x28,
            _ => 0,
        };
        if handle == 0 || !ptr_ok(handle, 8) {
            return 0;
        }
        read_usize_at(handle)
    }

    /// The calling sensor's body and world matrix; None unless it is a component in the game image.
    unsafe fn sensor(lua: usize) -> Option<(usize, [f64; 16])> {
        let comp = lua_component(lua);
        if !ptr_ok(comp, OFF_COMP_MATRIX + 128) {
            return None;
        }
        let (vtable, base) = (read_usize_at(comp), MODULE_BASE.load(Ordering::Relaxed));
        if base == 0 || !(base..base + 0x1000_0000).contains(&vtable) {
            return None;
        }
        let m = std::array::from_fn(|k| *((comp + OFF_COMP_MATRIX + 8 * k) as *const f64));
        Some((read_usize_at(comp + OFF_COMP_BODY), m))
    }

    fn col(m: &[f64; 16], c: usize) -> V3 {
        v3(m[4 * c], m[4 * c + 1], m[4 * c + 2])
    }

    /// A panic must never unwind into the game's Lua: it would abort.
    fn guarded(lua: *mut c_void, f: fn(usize) -> i32) -> i32 {
        catch_unwind(AssertUnwindSafe(|| f(lua as usize))).unwrap_or(0)
    }

    #[cfg(feature = "logging")]
    static LOGGED_AOA: AtomicBool = AtomicBool::new(false);
    #[cfg(feature = "logging")]
    static LOGGED_STALL: AtomicBool = AtomicBool::new(false);
    #[cfg(feature = "logging")]
    static LOGGED_PITOT: AtomicBool = AtomicBool::new(false);
    #[cfg(feature = "logging")]
    static LOGGED_GLOAD: AtomicBool = AtomicBool::new(false);
    #[cfg(feature = "logging")]
    static LOGGED_STRAIN: AtomicBool = AtomicBool::new(false);

    /// Each G sensor's velocity at its last `aero.gload()` call, by component.
    /// shortcut: one call per tick is assumed (a second call in the same tick reads 1 G at rest);
    /// key by game step if scripts need several reads per tick.
    static PREV_VEL: LazyLock<Mutex<HashMap<usize, V3>>> = LazyLock::new(Default::default);

    /// Logs a function's first call: the component, body and point it resolved, and its reading.
    #[cfg(feature = "logging")]
    unsafe fn log_first(once: &AtomicBool, lua: usize, s: Option<(usize, [f64; 16])>, reading: String) {
        if once.swap(true, Ordering::Relaxed) {
            return;
        }
        let (body, pos) = s.map_or((0, V3::ZERO), |(body, m)| (body, col(&m, 3)));
        log_line(&format!("aero Lua: comp={:#x} body={body:#x} pos=({:.2},{:.2},{:.2}) {reading}", lua_component(lua), pos.x, pos.y, pos.z));
    }

    extern "C" fn aero_aoa(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let s = sensor(lua);
            let aoa = s.and_then(|(body, m)| {
                let air = sample_sensor_air(body, col(&m, 3))?;
                Some(aoa_turns(air.rel_vel, col(&m, 0).norm(), col(&m, 2).norm()))
            });
            #[cfg(feature = "logging")]
            log_first(&LOGGED_AOA, lua, s, format!("aoa={aoa:?}"));
            lua_push_number(lua, aoa.filter(|a| a.is_finite()).unwrap_or(0.0));
            1
        })
    }

    extern "C" fn aero_stall(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let s = sensor(lua);
            let stall = s.and_then(|(body, m)| sample_wing_stall(body, col(&m, 3), STALL_REACH_M));
            #[cfg(feature = "logging")]
            log_first(&LOGGED_STALL, lua, s, format!("stall={stall:?}"));
            lua_push_boolean(lua, stall.unwrap_or(0.0) > STALL_THRESHOLD);
            1
        })
    }

    extern "C" fn aero_pitot(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let s = sensor(lua);
            let air = s.and_then(|(body, m)| Some((sample_sensor_air(body, col(&m, 3))?, col(&m, 2).norm())));
            let out = air.map_or([0.0; 7], |(a, z)| {
                let [ias, tas, mach, q] = pitot(a.rel_vel, z, a.rho, a.speed_of_sound);
                [ias, tas, mach, q, a.rho, a.pressure, a.temp_c]
            });
            #[cfg(feature = "logging")]
            log_first(&LOGGED_PITOT, lua, s, format!("pitot={out:.2?}"));
            lua_push_numbers(lua, &out)
        })
    }

    extern "C" fn aero_gload(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let s = sensor(lua);
            let vel = s.and_then(|(body, m)| Some((sample_sensor_vel(body, col(&m, 3))?, m)));
            let out = vel.map_or([0.0; 4], |(v, m)| {
                let mut prev = PREV_VEL.lock().unwrap_or_else(|p| p.into_inner());
                // Freed components leave entries behind: drop them all now and then.
                if prev.len() > 4096 {
                    prev.clear();
                }
                let dv = prev.insert(lua_component(lua), v).map(|p| v - p);
                gload(dv, [col(&m, 0).norm(), col(&m, 1).norm(), col(&m, 2).norm()])
            });
            #[cfg(feature = "logging")]
            log_first(&LOGGED_GLOAD, lua, s, format!("gload={out:.2?}"));
            lua_push_numbers(lua, &out)
        })
    }

    extern "C" fn aero_strain(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let s = sensor(lua);
            let strain = s.and_then(|(body, m)| sample_wing_strain(body, col(&m, 3), STALL_REACH_M));
            #[cfg(feature = "logging")]
            log_first(&LOGGED_STRAIN, lua, s, format!("strain={strain:.3?}"));
            lua_push_numbers(lua, &strain.map_or([0.0; 4], |w| [w.bend_m, w.twist_turns, w.bend_rate, w.ratio]))
        })
    }

    extern "C" fn aero_jet_step(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let comp = lua_component(lua);
            let Some((body, m)) = sensor(lua) else {
                return lua_push_numbers(lua, &[0.0; 8]);
            };
            let args = std::array::from_fn(|i| lua_arg_number(lua, (i + 1) as i32));
            let out = crate::modjet::bridge::lua_jet_step(comp, body, m, args);
            lua_push_numbers(lua, &out)
        })
    }

    extern "C" fn aero_jet_telem(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let comp = lua_component(lua);
            let out = crate::modjet::bridge::lua_jet_telem(comp);
            lua_push_numbers(lua, &out)
        })
    }

    extern "C" fn aero_jet_render(lua: *mut c_void) -> i32 {
        guarded(lua, |lua| unsafe {
            let comp = lua_component(lua);
            let out = crate::modjet::bridge::lua_jet_render(comp);
            lua_push_numbers(lua, &out)
        })
    }

    /// Registers the `aero` global the way the game registers its own `component` table.
    unsafe fn register(context: usize) {
        let a = stormworks_core::addrs::get();
        let (Some(alloc), Some(fill), Some(reg)) = (a.lua_string_alloc, a.lua_string_fill, a.lua_register_table) else {
            return;
        };
        let alloc = game_fn::<unsafe extern "C" fn(*mut usize, u32)>(alloc);
        let fill = game_fn::<unsafe extern "C" fn(usize, *const u8, u32)>(fill);
        let reg = game_fn::<unsafe extern "C" fn(usize, *const usize, *const FnPair, usize)>(reg);
        let mut name: usize = 0;
        alloc(&mut name, 5);
        if name == 0 {
            return;
        }
        fill(name, b"aero\0".as_ptr(), 5);
        let pairs = [
            FnPair { name: b"aoa\0".as_ptr(), func: aero_aoa as *const () as usize },
            FnPair { name: b"stall\0".as_ptr(), func: aero_stall as *const () as usize },
            FnPair { name: b"pitot\0".as_ptr(), func: aero_pitot as *const () as usize },
            FnPair { name: b"gload\0".as_ptr(), func: aero_gload as *const () as usize },
            FnPair { name: b"strain\0".as_ptr(), func: aero_strain as *const () as usize },
            FnPair { name: b"jet_step\0".as_ptr(), func: aero_jet_step as *const () as usize },
            FnPair { name: b"jet_telem\0".as_ptr(), func: aero_jet_telem as *const () as usize },
            FnPair { name: b"jet_render\0".as_ptr(), func: aero_jet_render as *const () as usize },
            FnPair { name: std::ptr::null(), func: 0 },
        ];
        reg(context, &name, pairs.as_ptr(), context + 0x28);
    }

    type Registrar = unsafe extern "system" fn(usize);
    static ORIGINAL_REGISTRAR: stormworks_core::hook::Original<Registrar> = stormworks_core::hook::Original::new();

    unsafe extern "system" fn registrar_detour(context: usize) {
        if let Some(original) = stormworks_core::hook::get_orig(&ORIGINAL_REGISTRAR) {
            original(context);
        }
        if context != 0 && !stormworks_core::unload::STOP.load(Ordering::Relaxed) {
            let _ = catch_unwind(AssertUnwindSafe(|| register(context)));
        }
    }

    pub(crate) unsafe fn install() {
        let base = MODULE_BASE.load(Ordering::SeqCst);
        let a = stormworks_core::addrs::get();
        if a.lua_arg_slot.is_none() || a.lua_string_alloc.is_none() || a.lua_string_fill.is_none() || a.lua_register_table.is_none() {
            return log_line("component Lua helpers not resolved: no `aero` Lua table for sensor parts");
        }
        #[cfg(feature = "standalone")]
        match crate::hook::install_rva("component Lua registrar", base, a.component_lua_registrar, registrar_detour as *mut c_void, &ORIGINAL_REGISTRAR) {
            Ok(at) => log_line(&format!("`aero` Lua table for sensor parts registered through {at:#x}")),
            Err(e) => log_line(&format!("{e}: no `aero` Lua table for sensor parts")),
        }
        #[cfg(not(feature = "standalone"))]
        {
            if let Some(rva) = a.component_lua_registrar {
                let at = base + rva;
                if crate::hook::verify(at, &[]) && swml::hook_address!(at, registrar_detour, ORIGINAL_REGISTRAR) {
                    log_line(&format!("`aero` Lua table for sensor parts registered through {at:#x}"));
                    return;
                }
            }
            log_line("component Lua registrar hook failed: no `aero` Lua table for sensor parts");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;
    use crate::physics::wing::{Panel, Role};

    const X: V3 = v3(1.0, 0.0, 0.0);
    const Y: V3 = v3(0.0, 1.0, 0.0);
    const Z: V3 = v3(0.0, 0.0, 1.0);

    #[test]
    fn aoa_in_turns_with_low_speed_fade() {
        // Flying along +Z, sinking along −X (nose up): air from below, +45° = +0.125 turn.
        assert!((aoa_turns(v3(-50.0, 0.0, 50.0), X, Z) - 0.125).abs() < 1e-12);
        assert!((aoa_turns(v3(50.0, 0.0, 50.0), X, Z) + 0.125).abs() < 1e-12);
        // Flow along Y (out of the plane) and still air read nothing.
        assert_eq!(aoa_turns(v3(0.0, 30.0, 0.0), X, Z), 0.0);
        // Half a metre per second in the plane: half the angle (smoothstep midpoint).
        assert!((aoa_turns(v3(-0.5_f64.sqrt() / 2.0, 0.0, 0.5_f64.sqrt() / 2.0), X, Z) - 0.0625).abs() < 1e-12);
        // The sensor turned 90° about +Z (X now along world Y) measures sideslip instead.
        assert!((aoa_turns(v3(0.0, -10.0, 10.0), Y, Z) - 0.125).abs() < 1e-12);
        assert_eq!(aoa_turns(v3(-10.0, 0.0, 10.0), Y, Z), 0.0);
    }

    #[test]
    fn pitot_readings() {
        let [ias, tas, mach, q] = pitot(v3(3.0, 0.0, 100.0), Z, 1.225, 340.0);
        assert_eq!(tas, 100.0);
        assert!((q - 6125.0).abs() < 1e-9);
        assert!((ias - 100.0).abs() < 1e-9 && (mach - 100.0 / 340.0).abs() < 1e-12);
        // Thin air: IAS falls with √(ρ/ρ0); backwards flow reads zero.
        let [ias, ..] = pitot(v3(0.0, 0.0, 100.0), Z, 0.30625, 300.0);
        assert!((ias - 50.0).abs() < 1e-9);
        assert_eq!(pitot(v3(0.0, 0.0, -20.0), Z, 1.225, 340.0), [0.0; 4]);
    }

    #[test]
    fn gload_readings() {
        let axes = [X, Y, Z];
        // At rest, first tick and steady: +1 G on Y.
        assert_eq!(gload(None, axes), [0.0, 1.0, 0.0, 1.0]);
        assert_eq!(gload(Some(V3::ZERO), axes), [0.0, 1.0, 0.0, 1.0]);
        // Freefall: falling at G0 cancels gravity.
        let g = gload(Some(v3(0.0, -G0 / 60.0, 0.0)), axes);
        assert!(g.iter().all(|v| v.abs() < 1e-12), "{g:?}");
        // Pull-up at 4 G of climb acceleration: +5 G on Y; a sensor upside down reads −5 G.
        let g = gload(Some(v3(0.0, 4.0 * G0 / 60.0, 0.0)), axes);
        assert!((g[1] - 5.0).abs() < 1e-12 && (g[3] - 5.0).abs() < 1e-12, "{g:?}");
        assert!((gload(Some(v3(0.0, 4.0 * G0 / 60.0, 0.0)), [X, -Y, Z])[1] + 5.0).abs() < 1e-12);
        // A teleport (over 15 m/s in a tick) is ignored.
        assert_eq!(gload(Some(v3(0.0, 0.0, 15.1)), axes), [0.0, 1.0, 0.0, 1.0]);
        assert!(gload(Some(v3(0.0, 0.0, 15.0)), axes)[2] > 90.0);
    }

    #[test]
    fn strain_readings_units() {
        let s = WingFlexState { q: [0.4, -TAU / 100.0], qd: [1.5, 0.3], strain: 0.8, ..Default::default() };
        let r = strain_readings(&s);
        assert_eq!([r[0], r[2], r[3]], [0.4, 1.5, 0.8]);
        assert!((r[1] + 0.01).abs() < 1e-15, "{r:?}");
        assert_eq!(strain_readings(&WingFlexState::default()), [0.0; 4]);
    }

    /// A panel along +Y (chord +X, normal +Z) with a 1 m MAC and a 4 m semispan.
    fn panel(cells: Vec<usize>, centroid: V3) -> Panel {
        Panel {
            cells,
            role: Role::None,
            n: Z,
            camber_sign: -1.0,
            u: X,
            s: Y,
            planform: 0,
            section_mac: 1.0,
            system_span: 8.0,
            ground: 1.0,
            wake: Vec::new(),
            min_t_c: 0.0,
            b: 4.0,
            mac: 1.0,
            area: 4.0,
            taper: 1.0,
            tan_sweep: 0.0,
            centroid,
            ar: 4.0,
            root_covered: 1.0,
            tip_covered: 0.0,
            tip_next: None,
            fwd: Vec::new(),
            aft: Vec::new(),
            interference: 1.0,
            ctrl_sign: 1.0,
            foil: 0,
        }
    }

    #[test]
    fn panel_distance_is_to_its_rectangle() {
        let p = panel(Vec::new(), v3(0.0, 2.0, 0.0));
        let no_cells = |_: usize| unreachable!();
        // Near the tip, far from the centroid: on the panel, then above and off its edges.
        assert_eq!(p.distance(v3(0.3, 3.9, 0.0), no_cells), 0.0);
        assert!((p.distance(v3(0.3, 3.9, 0.5), no_cells) - 0.5).abs() < 1e-12);
        assert!((p.distance(v3(1.5, 5.0, 0.0), no_cells) - 2.0_f64.sqrt()).abs() < 1e-12);
        assert!((p.distance(v3(0.0, -1.0, 0.0), no_cells) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn swept_panel_distance_is_to_its_cells() {
        // 45° swept wing, 4 cells of chord by 16 of span: cell 4j + k at x = 0.25(k − j), y = 0.25j.
        let cell_pos = |c: usize| v3(0.25 * ((c % 4) as f64 - (c / 4) as f64), 0.25 * (c / 4) as f64, 0.0);
        let p = panel((0..64).collect(), v3(-1.5, 1.875, 0.0));
        // Ahead of the root's leading edge: over a metre off the unswept rectangle, but within
        // reach of the leading-edge cube (centre x 0.75, faces ±0.125).
        let at = v3(1.2, 0.0, 0.3);
        let rect = panel(Vec::new(), p.centroid).distance(at, cell_pos);
        assert!(rect > 1.0 && rect < 3.0, "{rect}");
        let d = p.distance(at, cell_pos);
        assert!((d - (0.325_f64.powi(2) + 0.175_f64.powi(2)).sqrt()).abs() < 1e-12 && d <= STALL_REACH_M, "{d}");
        // Inside the rectangle near the tip, where the swept wing has no cells: out of reach.
        let at = v3(-1.0, 3.75, 0.0);
        assert_eq!(panel(Vec::new(), p.centroid).distance(at, cell_pos), 0.0);
        assert!(p.distance(at, cell_pos) > 1.0);
    }
}
