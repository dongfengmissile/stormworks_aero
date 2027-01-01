//! Dual-spool Brayton-cycle modular jet engine simulation.
//!
//! Pure platform-independent physics for turbojets, low/high-bypass turbofans,
//! afterburners, free power turbines (PTO), and 2D/3D/VTOL
//! thrust-vectoring nozzles.
//!
//! All engines run manual ECU fuel control and manual nozzle aperture control so
//! players can build their own FADEC/ECU microcontrollers via logic nodes.

use crate::marks::{JetIntakeType, JetNozzleMode, JetVectorMode};
use crate::math::V3;
use crate::modjet::catalog::SizeClass;
use crate::physics::model::atmosphere;

/// Internal status bits in `EngineOutput::flags`.
pub const FLAG_RUNNING: u32 = 1 << 0;
pub const FLAG_STARTING: u32 = 1 << 1;
pub const FLAG_AB_LIT: u32 = 1 << 2;
pub const FLAG_SURGING: u32 = 1 << 3;
pub const FLAG_OVERTEMP: u32 = 1 << 4;
pub const FLAG_FLAMEOUT: u32 = 1 << 5;
pub const FLAG_VALID: u32 = 1 << 6;
pub const FLAG_OVERSPEED: u32 = 1 << 7;
pub const FLAG_DAMAGED: u32 = 1 << 8;
pub const FLAG_FIRE: u32 = 1 << 9;
pub const FLAG_SEIZED: u32 = 1 << 10;
pub const FLAG_UNSTART: u32 = 1 << 11;

const RATED_FUEL: f64 = 0.78;
const REHEAT_C: f64 = 420.0;

/// Aperture reported by nozzles without a variable throat.
const FIXED_NOZZLE_OPEN: f64 = 0.58;

fn smooth_ramp(x: f64, start: f64, end: f64) -> f64 {
    let t = ((x - start) / (end - start)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn hp_speed(effective_fuel: f64) -> f64 {
    0.36 + 0.64 * (effective_fuel / RATED_FUEL).powf(0.72)
}

fn ab_authority(n2: f64, fuel: f64) -> f64 {
    smooth_ramp(n2, 0.78, 0.96) * ((fuel - 0.40) / 0.25).clamp(0.0, 1.0)
}

/// Target manual nozzle area schedule (`0.35..=1.0`) for optimal expansion and surge margin:
/// Idle ~0.46 (at N2 ~0.25) .. ~0.51 (at N2 ~0.55), Mil ~0.58, Full AB ~1.00.
pub fn ideal_nozzle_area(n2: f64, ab_frac: f64) -> f64 {
    (0.42 + 0.16 * n2 + 0.42 * ab_frac).clamp(0.35, 1.0)
}

/// Static physical configuration of one assembled modular jet engine.
#[derive(Clone, Debug)]
pub struct EngineSpec {
    pub core_size: SizeClass,
    pub intake_size: SizeClass,
    pub intake_type: JetIntakeType,
    pub has_fan: bool,
    pub fan_size: SizeClass,
    /// Effective bypass ratio (`0.0` for pure turbojet; `0.3..=10.0` for turbofan).
    pub bpr: f64,
    pub hp_comp_stages: u32,
    pub lp_comp_stages: u32,
    pub hp_avg_stage_pr: f64,
    pub lp_avg_stage_pr: f64,
    pub hp_high_pr: u32,
    pub lp_high_pr: u32,
    pub hp_turb_stages: u32,
    pub lp_turb_stages: u32,
    /// Size-normalized HP turbine work capacity (`0.0` falls back to `hp_turb_stages as f64`).
    pub hp_turb_cap: f64,
    /// Size-normalized LP turbine work capacity (`0.0` falls back to `lp_turb_stages as f64`).
    pub lp_turb_cap: f64,
    /// True when an LP compressor is placed downstream of an HP compressor.
    pub comp_order_inverted: bool,
    /// True when an HP turbine is placed downstream of an LP turbine.
    pub turb_order_inverted: bool,
    /// Combustor fuel trim multiplier (`0.7..=1.3`).
    pub fuel_trim: f64,
    pub spool_rate: f64,
    pub has_pto: bool,
    pub pto_gear_ratio: f64,
    pub pto_gov_rps: f64,
    pub has_ab: bool,
    /// Afterburner thrust multiplier (`1.3..=2.0`).
    pub ab_boost: f64,
    pub plume_style: u8,
    pub plume_scale: f32,
    pub nozzle_count: u32,
    pub nozzle_mode: JetNozzleMode,
    /// Whether any nozzle's aperture follows `EngineInputs::nozzle_area_cmd`.
    pub nozzle_variable_area: bool,
    pub is_tvc: bool,
    pub vec_mode: JetVectorMode,
    pub max_angle_deg: f64,
    /// Fractional total-pressure loss from ducts, bends, and splitters (`0.0..=0.25`).
    pub duct_loss: f64,
    /// Whether the engine topology meets minimum requirements to run.
    pub valid: bool,
}

impl Default for EngineSpec {
    fn default() -> Self {
        Self {
            core_size: SizeClass::Medium,
            intake_size: SizeClass::Medium,
            intake_type: JetIntakeType::Pitot,
            has_fan: false,
            fan_size: SizeClass::Medium,
            bpr: 0.0,
            hp_comp_stages: 4,
            lp_comp_stages: 0,
            hp_avg_stage_pr: 1.26,
            lp_avg_stage_pr: 1.26,
            hp_high_pr: 0,
            lp_high_pr: 0,
            hp_turb_stages: 2,
            lp_turb_stages: 0,
            hp_turb_cap: 0.0,
            lp_turb_cap: 0.0,
            comp_order_inverted: false,
            turb_order_inverted: false,
            fuel_trim: 1.0,
            spool_rate: 1.0,
            has_pto: false,
            pto_gear_ratio: 1.0,
            pto_gov_rps: 20.0,
            has_ab: false,
            ab_boost: 1.6,
            plume_style: 0,
            plume_scale: 1.0,
            nozzle_count: 1,
            nozzle_mode: JetNozzleMode::VariableCd,
            nozzle_variable_area: true,
            is_tvc: false,
            vec_mode: JetVectorMode::Pitch2D,
            max_angle_deg: 20.0,
            duct_loss: 0.0,
            valid: true,
        }
    }
}

/// Predicted sea-level static performance summary for the workbench analyzer.
#[derive(Clone, Copy, Debug, Default)]
pub struct StaticSpec {
    pub opr: f32,
    pub bpr: f32,
    pub dry_thrust_kn: f32,
    pub wet_thrust_kn: f32,
    pub fuel_dry_lps: f32,
    pub fuel_wet_lps: f32,
    /// Thrust-specific fuel consumption at SL static max dry, kg / (kN * h).
    pub tsfc_dry: f32,
    pub pto_max_kw: f32,
    /// Peak exhaust gas temperature at SL static max power (wet if AB present, else dry), °C.
    pub max_egt_c: f32,
}

/// Per-tick environmental and pilot control inputs.
#[derive(Clone, Copy, Debug)]
pub struct EngineInputs {
    pub dt: f64,
    pub mach: f64,
    pub alt_m: f64,
    /// Angle between intake forward axis and relative airflow, radians.
    pub aoa_rad: f64,
    /// Ambient relative humidity (`0..=fx::MAX_RH`).
    pub humidity: f64,
    /// Submergence fraction (`0.0` dry, `1.0` underwater).
    pub submerged: f64,
    /// Combustor direct fuel valve command (`0..1`).
    pub throttle: f64,
    /// Combustor igniter spark switch.
    pub ignition: bool,
    /// Dedicated compressor electric starter switch.
    pub starter: bool,
    /// Afterburner throttle (`0..1`).
    pub ab_throttle: f64,
    /// Jet-A fuel available in the combustor buffer, litres.
    pub fuel_core_avail: f64,
    /// Jet-A fuel available in the afterburner buffer, litres.
    pub fuel_ab_avail: f64,
    /// Electric battery charge factor (`0..1`) connected to compressor/turbine.
    pub elec_frac: f64,
    /// PTO governor throttle (`0..1`).
    pub pto_gov_throttle: f64,
    /// Current mechanical shaft RPS on the PTO port.
    pub pto_shaft_rps: f64,
    /// Manual nozzle aperture (`0..1`); ignored by fixed-area nozzles.
    pub nozzle_area_cmd: f64,
    /// TVC pitch command (`-1..1`).
    pub tvc_pitch: f64,
    /// TVC yaw command (`-1..1`).
    pub tvc_yaw: f64,
    /// TVC VTOL swivel command (`0..1`, `1` = 90 deg downward).
    pub tvc_vtol: f64,
}

impl Default for EngineInputs {
    fn default() -> Self {
        Self {
            dt: 1.0 / 60.0,
            mach: 0.0,
            alt_m: 0.0,
            aoa_rad: 0.0,
            humidity: crate::fx::MAX_RH,
            submerged: 0.0,
            throttle: 0.0,
            ignition: false,
            starter: false,
            ab_throttle: 0.0,
            fuel_core_avail: 100.0,
            fuel_ab_avail: 100.0,
            elec_frac: 1.0,
            pto_gov_throttle: 1.0,
            pto_shaft_rps: 0.0,
            nozzle_area_cmd: 0.58,
            tvc_pitch: 0.0,
            tvc_yaw: 0.0,
            tvc_vtol: 0.0,
        }
    }
}

/// Persistent dynamic state of one running modular jet engine.
#[derive(Clone, Debug)]
pub struct EngineState {
    /// LP spool speed fraction (`0..1.40`).
    pub n1: f64,
    /// HP spool speed fraction (`0..1.40`).
    pub n2: f64,
    /// Smoothed core fuel valve position (`0..1.35`).
    pub fuel_valve: f64,
    /// Smoothed afterburner light fraction (`0..1`).
    pub ab_frac: f64,
    /// Afterburner manifold fill / ignition prime progress (`0..1`).
    pub ab_prime: f64,
    /// Exhaust gas temperature, °C.
    pub egt_c: f64,
    /// Combustor flame is lit.
    pub lit: bool,
    /// Residual surge disruption (`0..1`, decays over ~0.8 s).
    pub surge_state: f64,
    /// Bright nozzle surge flame flash (`0..1`, decays over ~0.35 s).
    pub surge_flash: f64,
    /// Cooldown preventing back-to-back surge event increments every tick, s.
    pub surge_cooldown: f64,
    /// Monotonic counter incremented on each surge bang (for 3D audio trigger).
    pub surge_event: u32,
    /// Accumulated severe overtemp exposure, s.
    pub overtemp_s: f64,
    pub overspeed_s: f64,
    pub health: f64,
    pub seized: bool,
    pub on_fire: bool,
    pub fire_intensity: f64,
    /// Increments once per uncontained failure, not once per tick of fire.
    pub explosion_event: u32,
    pub pooled_fuel: f64,
    pub hot_start_flash: f64,
    pub unstart_state: f64,
    pub unburnt_vapor: f64,
    /// Latched flameout indicator (cleared on relight).
    pub flameout: bool,
    /// Smoothed nozzle iris opening (`0..1`).
    pub nozzle_open: f64,
    /// Smoothed TVC pitch deflection, radians.
    pub tvc_pitch_rad: f64,
    /// Smoothed TVC yaw deflection, radians.
    pub tvc_yaw_rad: f64,
    /// Visual shaft rotation angles (rad) for LP (fan/intake) and HP (compressor/turbine).
    pub angle_lp: f64,
    pub angle_hp: f64,
}

impl Default for EngineState {
    fn default() -> Self {
        Self {
            n1: 0.0,
            n2: 0.0,
            fuel_valve: 0.0,
            ab_frac: 0.0,
            ab_prime: 0.0,
            egt_c: 20.0,
            lit: false,
            surge_state: 0.0,
            surge_flash: 0.0,
            surge_cooldown: 0.0,
            surge_event: 0,
            overtemp_s: 0.0,
            overspeed_s: 0.0,
            health: 1.0,
            seized: false,
            on_fire: false,
            fire_intensity: 0.0,
            explosion_event: 0,
            pooled_fuel: 0.0,
            hot_start_flash: 0.0,
            unstart_state: 0.0,
            unburnt_vapor: 0.0,
            flameout: false,
            nozzle_open: 0.45,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            angle_lp: 0.0,
            angle_hp: 0.0,
        }
    }
}

/// Output of one simulation tick.
#[derive(Clone, Copy, Debug, Default)]
pub struct EngineOutput {
    /// Net total thrust (N).
    pub thrust_n: f64,
    /// Dry thrust component before afterburner (N).
    pub dry_thrust_n: f64,
    /// Normalized dry thrust fraction (`0..1`) for VFX/audio.
    pub dry_frac: f64,
    /// Active afterburner fraction (`0..1`).
    pub ab_frac: f64,
    /// Core fuel burned this tick, litres.
    pub fuel_core_burn_l: f64,
    /// Afterburner fuel burned this tick, litres.
    pub fuel_ab_burn_l: f64,
    /// Total fuel burn rate, litres/s.
    pub fuel_lps: f64,
    /// Total air mass flow, kg/s.
    pub airflow_kg_s: f64,
    /// Instantaneous overall pressure ratio.
    pub opr: f64,
    /// Surge margin (`> 0` healthy, `<= 0` surging).
    pub surge_margin: f64,
    /// Compressor electric starter draw this tick (`<= 0`, Stormworks charge units).
    pub starter_elec_delta: f64,
    /// Turbine generator charge this tick (`>= 0`, Stormworks charge units).
    pub gen_elec_delta: f64,
    /// PTO coupling mass for `slotTorqueApplyMomentum`.
    pub pto_mass: f64,
    /// PTO target shaft RPS for `slotTorqueApplyMomentum`.
    pub pto_rps: f64,
    /// Estimated PTO shaft power, kW.
    pub pto_kw: f64,
    /// Gas-path stagnation temperatures (°C) and total pressure at the intake (atm).
    pub temp_intake_c: f64,
    pub pressure_intake_atm: f64,
    pub temp_fan_c: f64,
    pub temp_comp_c: f64,
    pub temp_comb_c: f64,
    pub temp_turb_c: f64,
    pub temp_ab_c: f64,
    /// Exhaust heater temperature, °C.
    pub heater_temp_c: f64,
    pub combustion_eff: f64,
    pub smoke_soot: f64,
    pub smoke_white: f64,
    pub contrail: f64,
    pub health: f64,
    pub fire_intensity: f64,
    pub explosion_event: u32,
    /// Status flag bitmask (`FLAG_*`).
    pub flags: u32,
}

/// Total-pressure recovery, flow distortion and shock unstart severity.
pub fn intake_recovery(kind: JetIntakeType, mach: f64, aoa_rad: f64) -> (f64, f64, f64) {
    let m = mach.max(0.0);
    let base = match kind {
        JetIntakeType::Pitot => {
            if m <= 0.95 {
                0.985 - 0.015 * m
            } else {
                // Normal shock recovery drops rapidly past Mach 1.2 (MIL-E-5007D).
                (0.971 - 0.20 * (m - 0.95).powf(1.50)).clamp(0.35, 0.985)
            }
        }
        JetIntakeType::Airliner => {
            // Rounded lip tuned for subsonic cruise, with a steep transonic loss.
            0.985 + 0.005 * smooth_ramp(m, 0.0, 0.8) - 0.38 * smooth_ramp(m, 0.88, 1.45)
        }
        JetIntakeType::Industrial => {
            // A bellmouth admits still air efficiently but spills flow at speed.
            0.990 - 0.43 * smooth_ramp(m, 0.10, 1.10)
        }
        JetIntakeType::ShockCone => {
            if m <= 0.8 {
                0.935 + 0.025 * m
            } else if m <= 2.4 {
                0.955 - 0.030 * (m - 0.8).powf(1.25)
            } else {
                (0.901 - 0.14 * (m - 2.4).powf(1.3)).clamp(0.45, 0.96)
            }
        }
        JetIntakeType::VariableRamp => {
            if m <= 1.0 {
                0.965
            } else if m <= 2.5 {
                0.965 - 0.028 * (m - 1.0).powf(1.3)
            } else {
                (0.918 - 0.13 * (m - 2.5).powf(1.3)).clamp(0.45, 0.965)
            }
        }
        JetIntakeType::Dsi => {
            if m <= 1.1 {
                0.982 - 0.010 * m
            } else if m <= 1.85 {
                0.971 - 0.045 * (m - 1.1).powf(1.3)
            } else {
                (0.940 - 0.16 * (m - 1.85).powf(1.35)).clamp(0.42, 0.982)
            }
        }
    };
    let aoa_deg = aoa_rad.abs().to_degrees();
    let aoa_loss = if aoa_deg <= 15.0 {
        0.0
    } else {
        ((aoa_deg - 15.0) / 55.0).powf(1.6).min(0.45)
    };
    // High AoA introduces inlet flow distortion that eats into compressor surge margin.
    let distortion = if aoa_deg <= 20.0 {
        0.0
    } else {
        ((aoa_deg - 20.0) / 40.0).powf(1.4).min(0.60)
    };
    let (onset, full, incidence) = match kind {
        JetIntakeType::Pitot => (1.42, 1.65, 0.0),
        JetIntakeType::Airliner => (1.12, 1.40, 0.0),
        JetIntakeType::Industrial => (0.85, 1.15, 0.0),
        JetIntakeType::Dsi => (1.92, 2.15, 0.0),
        JetIntakeType::ShockCone => (2.55, 2.85, if m > 1.8 { smooth_ramp(aoa_deg, 10.0, 19.0) } else { 0.0 }),
        JetIntakeType::VariableRamp => (2.65, 3.05, if m > 2.0 { smooth_ramp(aoa_deg, 12.0, 22.0) } else { 0.0 }),
    };
    let unstart = smooth_ramp(m, onset, full).max(incidence);
    let recovery = (base * (1.0 - aoa_loss)).clamp(0.25, 0.99);
    (recovery * (1.0 - 0.62 * unstart), distortion, unstart)
}

impl EngineSpec {
    /// Effective HP compressor pressure ratio at 100% N2.
    pub fn hp_design_pr(&self) -> f64 {
        let stages = self.hp_comp_stages.min(16) as f64;
        if stages <= 0.0 {
            return 1.0;
        }
        let pr = self.hp_avg_stage_pr.clamp(1.15, 1.45);
        // Mild temperature-rise loading drop across long axial spools.
        pr.powf(stages.powf(0.95)).clamp(1.15, 42.0)
    }

    fn fan_pr(&self) -> f64 {
        if self.has_fan { (2.85 - 0.14 * self.effective_bpr()).max(1.25) } else { 1.0 }
    }

    /// Effective LP (fan + LP booster) pressure ratio at 100% N1.
    pub fn lp_design_pr(&self) -> f64 {
        let lp_stages = self.lp_comp_stages.min(8) as f64;
        let lp_pr = if lp_stages <= 0.0 {
            1.0
        } else {
            // LP booster spins on the slower fan shaft (~80% of HP per-stage pressure rise).
            let pr = 1.0 + 0.80 * (self.lp_avg_stage_pr.clamp(1.15, 1.45) - 1.0);
            pr.powf(lp_stages.powf(0.95))
        };
        (self.fan_pr() * lp_pr).clamp(1.0, 6.5)
    }

    /// Overall design pressure ratio at sea-level static max dry.
    pub fn design_opr(&self) -> f64 {
        (self.hp_design_pr() * self.lp_design_pr()).clamp(1.0, 62.0)
    }

    /// Bypass mass-flow thrust multiplier when a wider front fan feeds a smaller core.
    fn fan_bypass_boost(&self) -> f64 {
        if !self.has_fan {
            return 1.0;
        }
        let eff_front = self.fan_size.thrust_scale().min(self.intake_size.thrust_scale());
        (eff_front / self.core_size.thrust_scale()).clamp(1.0, 6.0).sqrt()
    }

    /// Effective bypass ratio: computed dynamically from fan/core annulus area ratio whenever
    /// the turbofan is wider than the core; same-size fans use the internal low-bypass setting.
    pub fn effective_bpr(&self) -> f64 {
        if !self.has_fan {
            return 0.0;
        }
        if self.fan_size > self.core_size {
            let d_ratio = self.fan_size.bore_diameter_m() / self.core_size.bore_diameter_m();
            return (1.23 * d_ratio * d_ratio - 1.0).clamp(0.3, 18.0);
        }
        self.bpr.clamp(0.3, 3.0)
    }

    /// Size-normalized HP turbine capacity vs HP compressor demand (in core-sized turbine stages).
    pub fn hp_turb_load(&self) -> (f64, f64) {
        let cap = if self.hp_turb_cap > 0.0 { self.hp_turb_cap } else { self.hp_turb_stages as f64 };
        let need = if self.hp_comp_stages == 0 {
            0.0
        } else {
            let pr_load = ((self.hp_avg_stage_pr.clamp(1.15, 1.45) - 1.0) / 0.26).powf(0.85);
            (self.hp_comp_stages.min(16) as f64) * pr_load / 4.2
        };
        (cap, need)
    }

    /// Size-normalized LP turbine capacity vs fan + LP booster demand (in core-sized turbine stages).
    pub fn lp_turb_load(&self) -> (f64, f64) {
        let cap = if self.lp_turb_cap > 0.0 { self.lp_turb_cap } else { self.lp_turb_stages as f64 };
        let fan_need = if !self.has_fan {
            0.0
        } else if self.fan_size > self.core_size {
            0.90 * (self.fan_size.thrust_scale() / self.core_size.thrust_scale())
        } else {
            0.55 + 0.40 * self.effective_bpr()
        };
        let lp_comp_need = 0.25 * (self.lp_comp_stages.min(8) as f64);
        (cap, fan_need + lp_comp_need)
    }

    fn hp_turb_ratio(&self) -> f64 {
        let (cap, need) = self.hp_turb_load();
        if need > 0.0 { (cap / need).clamp(0.0, 1.0) } else { 1.0 }
    }

    fn lp_turb_ratio(&self) -> f64 {
        let (cap, need) = self.lp_turb_load();
        if need > 0.0 { (cap / need).clamp(0.0, 1.0) } else { 1.0 }
    }

    /// HP spool drive authority (`<= 1.0`): undersized HP turbines cannot pull full N2.
    fn hp_speed_drive(&self) -> f64 {
        let r = self.hp_turb_ratio();
        let mut d = (0.30 + 0.70 * r.powf(0.55)).clamp(0.25, 1.0);
        if self.turb_order_inverted {
            d *= 0.84;
        }
        d
    }

    /// Extra core EGT (°C) from driving an overloaded turbine or inverted turbine order.
    fn overload_egt_c(&self, n2: f64) -> f64 {
        let hp_ov = 1.0 - self.hp_turb_ratio();
        let (lp_cap, lp_need) = self.lp_turb_load();
        let lp_ov = if lp_need <= 0.0 {
            0.0
        } else if lp_cap <= 0.0 && lp_need <= 1.5 {
            // Single-spool small low-bypass fan without a dedicated LP turbine runs warm, not instant meltdown.
            0.30 * (lp_need / 1.5)
        } else {
            1.0 - self.lp_turb_ratio()
        };
        let inv = if self.turb_order_inverted { 120.0 } else { 0.0 };
        (380.0 * hp_ov + 420.0 * lp_ov + inv) * n2
    }

    /// Turbine-to-compressor/fan matching factor (`0.25..=1.0`).
    pub fn turbine_match(&self) -> f64 {
        let total_turb = self.hp_turb_stages + self.lp_turb_stages;
        if total_turb == 0 {
            return 0.0;
        }
        let (hp_cap, hp_need) = self.hp_turb_load();
        let (lp_cap, lp_need) = self.lp_turb_load();
        let hp_r = self.hp_turb_ratio();
        let lp_r = self.lp_turb_ratio();
        let mut hp_f = 0.50 + 0.50 * hp_r;
        if self.hp_comp_stages > 0 && self.hp_turb_stages == 0 {
            hp_f *= 0.78;
        }
        let mut lp_f = if lp_need > 0.0 { 0.55 + 0.45 * lp_r } else { 1.0 };
        if (self.has_fan || self.lp_comp_stages > 0) && self.lp_turb_stages == 0 {
            lp_f *= 0.82;
        }
        let mut factor = (hp_f * lp_f).clamp(0.25, 1.0);
        // Mild over-extraction penalty when stacking far more turbine stages than needed.
        let excess = (hp_cap + lp_cap - hp_need - lp_need - 3.0).max(0.0);
        if excess > 0.0 {
            factor *= (1.0 - 0.02 * excess).max(0.85);
        }
        if self.comp_order_inverted {
            factor *= 0.72;
        }
        if self.turb_order_inverted {
            factor *= 0.74;
        }
        factor
    }

    /// Reference dry core thrust at SL static max power (Newtons), before bypass fan or PTO extraction.
    fn ref_core_thrust_n(&self) -> f64 {
        let size = self.core_size.thrust_scale();
        // Fan pressure rise is accounted for in the shaft power split, not twice as core work.
        let opr_gain = 1.0 + 0.14 * (self.design_opr() / self.fan_pr() / 5.0).max(0.5).ln();
        let intake_match = (self.intake_size.thrust_scale() / size).clamp(0.45, 1.15).powf(0.35);
        let duct_eff = (1.0 - self.duct_loss.clamp(0.0, 0.25)).max(0.70);
        51_500.0 * size * opr_gain * intake_match * duct_eff * self.turbine_match()
    }

    fn lp_speed(&self, n2: f64) -> f64 {
        let (lp_cap, lp_need) = self.lp_turb_load();
        let mut drive = if lp_need <= 0.0 {
            1.0
        } else if lp_cap <= 0.0 {
            if lp_need <= 1.5 {
                0.78
            } else {
                (0.78 / (lp_need / 1.5).sqrt()).clamp(0.16, 0.78)
            }
        } else {
            let r = (lp_cap / lp_need).clamp(0.0, 1.0);
            (0.18 + 0.82 * r.powf(0.58)).clamp(0.18, 1.0)
        };
        if self.turb_order_inverted {
            drive *= 0.78;
        }
        let gas = ((n2 - 0.15) / 0.85).clamp(0.0, 1.0);
        drive * (gas.powf(1.55) + 1.1 * (n2 - 1.0).max(0.0))
    }

    fn compressor(&self, n1: f64, n2: f64, t_t2: f64) -> (f64, f64, f64) {
        let order_eff = if self.comp_order_inverted { 0.75 } else { 1.0 };
        let pr_hp = 1.0 + (self.hp_design_pr() - 1.0) * order_eff * n2.powf(2.35);
        let pr_lp = 1.0 + (self.lp_design_pr() - 1.0) * order_eff * n1.powf(2.15);
        let opr = (pr_hp * pr_lp).clamp(1.0, 65.0);
        let t_t25 = t_t2 * (1.0 + (pr_lp.powf(0.2857) - 1.0) / 0.86);
        let t_t3 = t_t2 * (1.0 + (opr.powf(0.2857) - 1.0) / 0.84);
        (opr, t_t25, t_t3)
    }

    fn shaft_drive(&self, ram_p: f64, shaft_rps: f64, governor: f64) -> f64 {
        let ram = 0.22 * ((ram_p - 1.0).max(0.0) / 6.0).min(1.3);
        // As the external shaft catches the governor, its resisting torque falls away.
        let unload = if self.has_pto {
            let demand = self.pto_gov_rps * self.pto_gear_ratio * (0.15 + 0.85 * governor);
            1.0 - governor * (1.0 - smooth_ramp(shaft_rps.abs() / demand.max(0.01), 0.70, 1.0))
        } else {
            0.0
        };
        1.0 + ram + 0.18 * unload
    }

    // Only the inspector governs fuel. The live valve can travel well beyond this setting.
    fn governed_fuel(&self, drive: f64) -> f64 {
        RATED_FUEL * self.fuel_trim.clamp(0.0, 1.075) / drive
    }

    /// Evaluate steady-state performance at `mach` and `alt_m` with ideal manual nozzle area.
    ///
    /// Both `predict_static` and `predict_at_mach` delegate here so sea-level static table
    /// figures and the Mach 0.00 point of the sea-level curve always agree identically.
    pub fn predict_steady(&self, mach: f64, alt_m: f64, wet: bool) -> EngineOutput {
        if !self.valid {
            return EngineOutput::default();
        }
        let mach = mach.clamp(0.0, 5.0);
        let temp_k = atmosphere(alt_m).temp.max(180.0);
        let ram_t = 1.0 + 0.2 * mach * mach;
        let ram_p = ram_t.powf(3.5) * intake_recovery(self.intake_type, mach, 0.0).0;
        let drive = self.shaft_drive(ram_p, self.pto_gov_rps, 1.0);
        let fuel_valve = self.governed_fuel(drive);
        let lit = fuel_valve > 0.04;
        let n2 = if lit { hp_speed(fuel_valve * drive) * self.hp_speed_drive() } else { 0.0 };
        let n1 = self.lp_speed(n2).max((0.48 * (mach - 0.08)).clamp(0.0, 0.55));
        let use_wet = wet && self.has_ab && self.nozzle_count > 0 && lit;
        let ab_frac = if use_wet { ab_authority(n2, fuel_valve * drive) } else { 0.0 };
        let area = ideal_nozzle_area(n2, ab_frac);

        let mut st = EngineState {
            n1,
            n2,
            fuel_valve,
            ab_frac,
            ab_prime: if ab_frac > 0.0 { 1.0 } else { 0.0 },
            lit,
            nozzle_open: area,
            ..Default::default()
        };
        let t_t2 = temp_k * ram_t;
        let (_, _, t_t3) = self.compressor(n1, n2, t_t2);
        st.egt_c = st.core_target_c(self, temp_k, t_t2, t_t3, fuel_valve, 0.0, false) + REHEAT_C * ab_frac;
        let inp = EngineInputs {
            dt: 1.0 / 60.0,
            mach,
            alt_m,
            throttle: fuel_valve / self.fuel_trim.max(0.01),
            ignition: true,
            ab_throttle: if use_wet { 1.0 } else { 0.0 },
            nozzle_area_cmd: area,
            fuel_core_avail: 100.0,
            fuel_ab_avail: 100.0,
            elec_frac: 1.0,
            pto_gov_throttle: 1.0,
            pto_shaft_rps: self.pto_gov_rps,
            ..Default::default()
        };
        st.step(self, &inp)
    }

    /// Predicted steady-state net thrust (kN) at `mach` and `alt_m` with ideal manual nozzle area.
    pub fn predict_at_mach(&self, mach: f64, alt_m: f64, wet: bool) -> f64 {
        if !self.valid || self.nozzle_count == 0 {
            return 0.0;
        }
        (self.predict_steady(mach, alt_m, wet).thrust_n / 1000.0).max(0.0)
    }

    /// Compute predicted SL static max dry & wet thrust, fuel flow, TSFC, EGT, and PTO power.
    pub fn predict_static(&self) -> StaticSpec {
        if !self.valid {
            return StaticSpec {
                opr: self.design_opr() as f32,
                bpr: self.effective_bpr() as f32,
                ..Default::default()
            };
        }
        let dry = self.predict_steady(0.0, 0.0, false);
        let wet = if self.has_ab && self.nozzle_count > 0 {
            self.predict_steady(0.0, 0.0, true)
        } else {
            dry
        };
        // Jet-A density ~0.80 kg/L -> TSFC [kg / (kN * h)] = (fuel_lps * 0.80 * 3600) / thrust_kn.
        let dry_kn = (dry.thrust_n / 1000.0).max(0.0);
        let wet_kn = (wet.thrust_n / 1000.0).max(0.0);
        let tsfc = if dry_kn > 0.1 {
            (dry.fuel_lps * 0.80 * 3600.0) / dry_kn
        } else {
            0.0
        };
        StaticSpec {
            opr: self.design_opr() as f32,
            bpr: self.effective_bpr() as f32,
            dry_thrust_kn: dry_kn as f32,
            wet_thrust_kn: wet_kn as f32,
            fuel_dry_lps: dry.fuel_lps as f32,
            fuel_wet_lps: wet.fuel_lps as f32,
            tsfc_dry: tsfc as f32,
            pto_max_kw: dry.pto_kw as f32,
            max_egt_c: wet.heater_temp_c.max(dry.heater_temp_c) as f32,
        }
    }
}

impl EngineState {
    pub fn damaged(&self) -> bool {
        self.health < 0.85 || self.seized
    }

    pub(super) fn repairable(&self) -> bool {
        self.health < 1.0 || self.seized
    }

    pub(super) fn burning(&self) -> bool {
        self.on_fire || self.fire_intensity > 0.0
    }

    pub fn repair_near(&mut self, world_pos: V3, amount: i32, mut parts: impl Iterator<Item = V3>) {
        if self.repairable() && parts.any(|pos| (pos - world_pos).len() <= 3.5) {
            self.apply_repair((amount.max(1) as f64 * 0.05).clamp(0.05, 0.25));
        }
    }

    pub fn extinguish_near(&mut self, body: u32, voxel: [i32; 3], parts: &[(u32, [i32; 3])]) {
        if self.burning() && parts.iter().any(|&(bi, pos)| {
            bi == body && (0..3).all(|i| pos[i].abs_diff(voxel[i]) <= 16)
        }) {
            self.apply_extinguish(0.35);
        }
    }

    pub fn apply_repair(&mut self, amount: f64) {
        let amount = amount.clamp(0.0, 1.0);
        self.health = (self.health + amount).min(1.0);
        self.overtemp_s = (self.overtemp_s - 14.0 * amount).max(0.0);
        self.overspeed_s = (self.overspeed_s - 18.0 * amount).max(0.0);
        if self.seized && self.health >= 0.25 {
            self.seized = false;
            self.overtemp_s = 0.0;
            self.overspeed_s = 0.0;
        }
    }

    pub fn apply_extinguish(&mut self, amount: f64) {
        self.fire_intensity = (self.fire_intensity - amount.max(0.0)).max(0.0);
        if self.fire_intensity <= 0.02 {
            self.fire_intensity = 0.0;
            self.on_fire = false;
        }
    }

    fn core_target_c(&self, spec: &EngineSpec, temp_k: f64, t_t2: f64, t_t3: f64, fuel: f64, choke: f64, hung: bool) -> f64 {
        let fire = 350.0 * self.fire_intensity;
        if !self.lit {
            return temp_k - 273.15 + (t_t3 - temp_k) * 0.25 + fire;
        }
        let mixture = fuel / (RATED_FUEL * self.n2.max(0.20));
        let compression = 0.50 * (t_t3 - 273.15) + 1.85 * (t_t2 - 450.0).max(0.0);
        let combustion = 120.0 + 515.0 * mixture.powf(0.84);
        let faults = 210.0 * self.surge_state
            + choke * 380.0 * self.n2
            + 120.0 * (1.0 - self.health)
            + spec.overload_egt_c(self.n2);
        let hung_heat = if hung { 580.0 * mixture.min(1.0) } else { 0.0 };
        // A pool burns independently of the metering valve until the casing clears.
        let torch = (320.0 + 230.0 * self.pooled_fuel) * self.hot_start_flash;
        let flame = combustion.max(830.0 * self.hot_start_flash.sqrt());
        (compression + flame + faults + hung_heat + torch + fire).min(1700.0)
    }

    fn wear(&mut self, dt: f64, core_c: f64, fed: bool) -> bool {
        if self.seized {
            return false;
        }
        let over = (self.n2 - 1.04).max(self.n1 - 1.05).max(0.0);
        if over >= 0.06 {
            self.overspeed_s += dt;
        } else {
            self.overspeed_s = (self.overspeed_s - dt * 0.5).max(0.0);
        }
        if core_c > 1180.0 {
            self.overtemp_s += dt;
        } else {
            self.overtemp_s = (self.overtemp_s - dt * 0.5).max(0.0);
        }
        let stress = 0.35 * over + 17.0 * over * over;
        let creep = 0.055 * ((core_c - 1020.0).max(0.0) / 180.0).powi(2);
        let burn = if fed { 0.04 * self.fire_intensity } else { 0.0 };
        self.health = (self.health - dt * (stress + creep + burn)).max(0.0);
        if fed && core_c > 1020.0 && (self.overtemp_s > 3.5 || self.health < 0.30) {
            self.on_fire = true;
            self.fire_intensity = self.fire_intensity.max(0.15);
        }

        let burst = self.n2.max(self.n1) > 1.18 || self.overspeed_s > 4.5;
        if burst || self.health <= 0.0 {
            let uncontained = burst || self.n2 > 0.70
                || (fed && self.fuel_valve > 0.25 && self.fire_intensity > 0.75);
            self.health = 0.0;
            self.seized = true;
            self.on_fire = true;
            self.fire_intensity = 1.0;
            self.lit = false;
            self.flameout = true;
            self.ab_frac = 0.0;
            self.ab_prime = 0.0;
            self.n2 *= 0.25;
            self.n1 *= 0.35;
            if uncontained {
                self.explosion_event = self.explosion_event.wrapping_add(1);
                self.surge_event = self.surge_event.wrapping_add(1);
                self.surge_flash = 1.0;
            }
        }
        over > 0.0
    }

    /// Advance the engine simulation by `inp.dt` seconds.
    pub fn step(&mut self, spec: &EngineSpec, inp: &EngineInputs) -> EngineOutput {
        let dt = inp.dt.clamp(0.002, 0.05);
        let atmo = atmosphere(inp.alt_m);
        let temp_k = atmo.temp.max(180.0);
        let p0 = (atmo.rho * 287.058 * temp_k).max(500.0);
        let theta0 = temp_k / 288.15;
        let delta0 = p0 / 101_325.0;
        let ambient_c = temp_k - 273.15;
        let mach = inp.mach.clamp(0.0, 5.0);
        let (eta_r, aoa_distortion, unstart) = intake_recovery(spec.intake_type, mach, inp.aoa_rad);
        let ram_t = 1.0 + 0.2 * mach * mach;
        let t_t2 = temp_k * ram_t;
        let ram_p = ram_t.powf(3.5) * eta_r;

        if !spec.valid {
            self.n1 = (self.n1 - dt * 0.4).max(0.0);
            self.n2 = (self.n2 - dt * 0.4).max(0.0);
            self.ab_frac = 0.0;
            self.lit = false;
            self.egt_c += (ambient_c - self.egt_c) * (dt * 0.5).min(1.0);
            self.apply_extinguish(if inp.submerged > 0.4 { 1.0 } else { dt * 0.16 });
            return EngineOutput {
                temp_intake_c: t_t2 - 273.15,
                pressure_intake_atm: delta0 * ram_p,
                temp_fan_c: ambient_c,
                temp_comp_c: ambient_c,
                temp_comb_c: self.egt_c,
                temp_turb_c: self.egt_c,
                temp_ab_c: self.egt_c,
                heater_temp_c: self.egt_c,
                health: self.health,
                fire_intensity: self.fire_intensity,
                explosion_event: self.explosion_event,
                ..Default::default()
            };
        }

        let submerged = inp.submerged.clamp(0.0, 1.0);
        // A compressor bang briefly spills the inlet flow before the shock detaches again.
        let buzz = unstart * (1.0 - 0.30 * self.surge_state);
        self.unstart_state += (buzz - self.unstart_state) * (dt * 8.0).min(1.0);
        let bpr = spec.effective_bpr();
        let size = spec.core_size.thrust_scale();

        // Manual starter engagement (electric compressor starter cranks N2 toward ~26%).
        let throttle = inp.throttle.clamp(0.0, 1.0);
        let wants_start = !self.seized && inp.starter && self.n2 < 0.45;
        let starter_active = wants_start && inp.elec_frac > 0.02 && submerged < 0.5;

        // Windmill equilibrium speeds from ram airspeed (allows in-flight airstart).
        let windmill_n2 = (0.34 * (mach - 0.12).max(0.0)).min(0.45);
        let windmill_n1 = (0.48 * (mach - 0.08).max(0.0)).min(0.55);

        // Direct manual ECU fuel valve (no auto idle floor, no auto acceleration/EGT limiter).
        let target_fuel = if throttle > 0.005 && inp.fuel_core_avail > 1e-6 && submerged < 0.25 {
            throttle * spec.fuel_trim
        } else {
            0.0
        };
        self.fuel_valve += (target_fuel - self.fuel_valve) * (dt * 10.0).min(1.0);

        let was_lit = self.lit;
        let fed = self.fuel_valve > 0.02 && inp.fuel_core_avail > 1e-6 && submerged < 0.25;
        if self.on_fire {
            if fed {
                self.fire_intensity = (self.fire_intensity + dt * 0.65).min(1.0);
            } else {
                self.apply_extinguish(dt * 0.16 * (1.0 + 1.5 * mach));
            }
        }

        let has_fuel = fed && self.fuel_valve > 0.04;
        self.hot_start_flash = (self.hot_start_flash - dt * 0.5).max(0.0);
        if self.seized {
            self.lit = false;
        } else if !self.lit {
            let warm = self.egt_c > 150.0 && self.fuel_valve > 0.35;
            let ignition_speed = if warm { 0.10 } else { 0.12 };
            if inp.ignition && has_fuel && self.n2 >= ignition_speed && submerged < 0.2 {
                self.lit = true;
                self.flameout = false;
                if self.pooled_fuel > 0.12 || (self.fuel_valve > 0.32 && self.n2 < 0.30) {
                    self.hot_start_flash = 1.0;
                }
            }
        } else if !has_fuel || self.n2 < 0.10 {
            self.lit = false;
            self.flameout = submerged >= 0.25 || (inp.fuel_core_avail <= 1e-6 && throttle > 0.05);
        }

        // Manual nozzle aperture tracking and physically meaningful choking backpressure.
        // Fixed-area nozzles are sized for the engine: they never choke, unload or mismatch.
        let fixed_area = !spec.nozzle_variable_area || spec.nozzle_mode == JetNozzleMode::Turboshaft;
        if fixed_area {
            self.nozzle_open = FIXED_NOZZLE_OPEN;
        } else {
            let target_area = inp.nozzle_area_cmd.clamp(0.10, 1.0);
            self.nozzle_open += (target_area - self.nozzle_open) * (dt * 3.5).min(1.0);
        }

        let ideal_area = ideal_nozzle_area(self.n2, self.ab_frac);
        let choke = if spec.nozzle_count > 0 && !fixed_area {
            (ideal_area - 0.12 - self.nozzle_open).max(0.0)
        } else {
            0.0
        };
        let choke_penalty = if choke > 0.0 && self.n2 > 0.30 {
            (choke / 0.24) * (0.45 + 0.85 * self.n2)
        } else {
            0.0
        };

        // Compressor surge margin.
        let fuel_surge_limit = 0.34 + 1.18 * self.n2 * self.n2;
        let overfuel_excess = if self.lit {
            (self.fuel_valve - fuel_surge_limit).max(0.0) * 1.45
        } else {
            0.0
        };
        let high_pr_sensitivity = 1.0
            + 0.025 * (spec.hp_high_pr.min(12) as f64)
            + 1.8 * (spec.hp_avg_stage_pr - 1.28).max(0.0);
        let water_penalty = submerged * 1.3;
        let order_surge_penalty = if spec.comp_order_inverted { 0.28 * self.n2 } else { 0.0 };
        let raw_margin = 0.38
            - overfuel_excess * high_pr_sensitivity
            - choke_penalty
            - aoa_distortion * 0.55
            - 0.55 * self.unstart_state
            - 0.18 * (1.0 - self.health)
            - order_surge_penalty
            - water_penalty;
        let surge_margin = raw_margin.clamp(-0.5, 1.0);

        self.surge_cooldown = (self.surge_cooldown - dt).max(0.0);
        if !self.seized && surge_margin <= 0.0 && self.n2 > 0.28 && self.surge_cooldown <= 0.0 {
            self.surge_event = self.surge_event.wrapping_add(1);
            self.health = (self.health - 0.025 - 0.03 * self.n2).max(0.0);
            self.surge_state = 1.0;
            self.surge_flash = 1.0;
            self.surge_cooldown = 0.65;
            self.n2 = (self.n2 - 0.10).max(0.15);
            self.n1 = (self.n1 - 0.08).max(0.05);
        }
        self.surge_state = (self.surge_state - dt * 1.25).max(0.0);
        self.surge_flash = (self.surge_flash - dt * 2.85).max(0.0);

        // Metered fuel leaves the tank even on a wet crank. The pool is
        // already paid for when a subsequent ignition burns it off.
        let opr_design = spec.design_opr();
        let ref_core = spec.ref_core_thrust_n();
        let fan_boost = spec.fan_bypass_boost();
        let opr_sfc_factor = (5.0 / opr_design.max(3.0)).powf(0.055);
        let air_density_factor = (delta0 / theta0.sqrt()) * (0.35 + 0.65 * ram_p.powf(0.65));
        // Reference TSFC in kg/(kN h), converted at 0.80 kg/L.
        let sfc = 83.0 * opr_sfc_factor * (1.0 - 0.12 * smooth_ramp(bpr, 1.0, 5.0));
        let fuel_scale = 1.0 + 0.65 * (fan_boost - 1.0);
        let base_fuel_lps = ref_core * fuel_scale * sfc / 2_880_000.0 * air_density_factor.clamp(0.04, 3.2);
        let fuel_flow = if has_fuel && !self.seized {
            self.fuel_valve / RATED_FUEL * (0.25 + 0.75 * self.n2)
        } else {
            0.0
        };
        let fire_flow = if fed { self.fire_intensity * self.fuel_valve } else { 0.0 };
        let desired_core_l = base_fuel_lps * (fuel_flow + fire_flow) * dt;
        let burned_core_l = desired_core_l.min(inp.fuel_core_avail.max(0.0));
        let fuel_ratio = if desired_core_l > 1e-9 {
            (burned_core_l / desired_core_l).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if self.lit && desired_core_l > 1e-7 && fuel_ratio < 0.05 {
            self.lit = false;
            self.flameout = true;
        }

        if self.lit {
            self.pooled_fuel = (self.pooled_fuel - dt * 0.5).max(0.0);
        } else if has_fuel && !self.seized {
            let pooling = 0.45 * self.fuel_valve * fuel_ratio * (1.0 - 0.90 * self.n2.min(1.0));
            self.pooled_fuel = (self.pooled_fuel + dt * pooling).min(1.0);
        } else {
            self.pooled_fuel = (self.pooled_fuel - dt * (0.02 + self.n2)).max(0.0);
        }

        // HP spool (N2) dynamics.
        let spool_rate = spec.spool_rate.clamp(0.5, 2.0);
        let n2_tau = (0.80 + 0.85 * size.powf(0.32) + 0.05 * spec.hp_comp_stages.min(16) as f64)
            .clamp(0.75, 4.5) / spool_rate;
        let governor = inp.pto_gov_throttle.clamp(0.0, 1.0);
        let mut drive = spec.shaft_drive(ram_p, inp.pto_shaft_rps, governor);
        if spec.nozzle_count > 0 && !fixed_area {
            drive += 0.15 * smooth_ramp(self.nozzle_open - ideal_area, 0.02, 0.42);
        }
        let hung = self.lit && !starter_active && windmill_n2 < 0.25 && self.n2 < 0.25;
        let n2_target_comb = if hung {
            0.20 + 0.04 * (self.fuel_valve / 0.25).min(1.0)
        } else if self.lit {
            hp_speed(self.fuel_valve * fuel_ratio * drive)
                * spec.hp_speed_drive()
                * (1.0 - 0.38 * self.surge_state)
        } else {
            0.0
        };
        let starter = if starter_active { 0.26 } else { 0.0 };
        let n2_target = n2_target_comb.max(starter).max(windmill_n2);
        let n2_rate = if n2_target > self.n2 {
            1.0 / (n2_tau * (1.0 + 25.0 * (self.n2 - 1.20).max(0.0).powi(2)))
        } else {
            (1.35 + 2.5 * submerged) / n2_tau
        };
        self.n2 = if self.seized {
            (self.n2 - dt * 1.8).max(0.0)
        } else {
            (self.n2 + (n2_target - self.n2) * (dt * n2_rate).min(1.0)).clamp(0.0, 1.40)
        };

        // LP spool follows the gas generator with additional fan inertia.
        let n1_tau = (0.85 + 0.9 * size.powf(0.32) + 0.24 * bpr.sqrt()).clamp(0.8, 5.5) / spool_rate;
        let n1_target = (spec.lp_speed(self.n2) * (1.0 - 0.35 * self.surge_state)).max(windmill_n1);
        let n1_rate = if n1_target > self.n1 {
            1.0 / n1_tau
        } else {
            (1.25 + 2.5 * submerged) / n1_tau
        };
        self.n1 = if self.seized {
            (self.n1 - dt * 1.4).max(0.0)
        } else {
            (self.n1 + (n1_target - self.n1) * (dt * n1_rate).min(1.0)).clamp(0.0, 1.40)
        };

        // Reheat is downstream of the turbine. Remove the previous tick's
        // contribution before filtering, then add the new one after AB staging.
        let (opr, t_t25, t_t3) = spec.compressor(self.n1, self.n2, t_t2);
        let fuel = self.fuel_valve * fuel_ratio;
        let target_egt = self.core_target_c(spec, temp_k, t_t2, t_t3, fuel, choke, hung);
        let egt_tau = if !self.lit { 3.5 } else if self.hot_start_flash > 0.0 { 0.22 } else { 0.85 };
        let old_core = (self.egt_c - REHEAT_C * self.ab_frac).max(ambient_c);
        let core_egt = old_core + (target_egt - old_core) * (dt / egt_tau).min(1.0);
        let overtemp = core_egt > 1020.0;
        let overspeed = self.wear(dt, core_egt, fed);
        if submerged > 0.4 {
            self.apply_extinguish(1.0);
        }
        let thermal_derate = (1.0 - (core_egt - 1130.0).max(0.0) / 1400.0).max(0.65);
        if was_lit && !self.lit {
            self.unburnt_vapor = (core_egt / 750.0).clamp(0.0, 1.0);
        } else {
            self.unburnt_vapor = (self.unburnt_vapor - dt * 0.40).max(0.0);
        }

        // Afterburner logic: requires high core spool and core fuel flow, with a brief
        // manifold-fill ignition delay and staged ramp-up instead of instant full flame.
        let ab_cmd = inp.ab_throttle.clamp(0.0, 1.0);
        let ab_authority = ab_authority(self.n2, fuel * drive) * (1.0 - 0.70 * self.surge_state);
        let can_ab = spec.has_ab
            && spec.nozzle_count > 0
            && self.lit
            && ab_authority > 0.02
            && submerged < 0.15
            && inp.fuel_ab_avail > 1e-6;
        let ab_want = can_ab && ab_cmd > 0.05;
        if ab_want {
            self.ab_prime = (self.ab_prime + dt / 0.30).min(1.0);
        } else {
            self.ab_prime = (self.ab_prime - dt / 0.25).max(0.0);
        }
        let ab_ignited = self.ab_frac >= 0.03 || self.ab_prime >= 1.0;
        let target_ab = if ab_want && ab_ignited {
            ab_cmd * ab_authority
        } else {
            0.0
        };
        if target_ab > self.ab_frac {
            // Soft pilot-zone ignition step on initial light-off, then staged ramp (~2 s to max).
            if self.ab_frac < 0.03 {
                self.ab_frac = target_ab.min(0.08);
            }
            let delta = ((target_ab - self.ab_frac) * (dt * 1.5).min(1.0)).min(dt * 0.55);
            self.ab_frac = (self.ab_frac + delta).min(target_ab);
        } else {
            // Cutting fuel drops the flame faster than lighting staged spray rings.
            let delta = ((self.ab_frac - target_ab) * (dt * 3.2).min(1.0)).min(dt * 1.6);
            self.ab_frac = (self.ab_frac - delta).max(target_ab);
        }
        if self.ab_frac < 0.01 && target_ab == 0.0 {
            self.ab_frac = 0.0;
        }
        let desired_ab_lps = if self.ab_frac > 0.01 {
            let boost_scale = (spec.ab_boost - 1.0) / 0.60;
            base_fuel_lps * 2.60 * boost_scale.clamp(0.5, 1.8) * self.ab_frac * self.n2
        } else {
            0.0
        };
        let desired_ab_l = desired_ab_lps * dt;
        let burned_ab_l = desired_ab_l.min(inp.fuel_ab_avail.max(0.0));
        if desired_ab_l > 1e-9 && burned_ab_l < desired_ab_l * 0.2 {
            self.ab_frac *= (burned_ab_l / desired_ab_l).clamp(0.0, 1.0);
        }

        self.egt_c = core_egt + REHEAT_C * self.ab_frac;

        // TVC gimbal angles.
        let max_rad = spec.max_angle_deg.clamp(5.0, 30.0).to_radians();
        let (target_pitch, target_yaw) = if spec.is_tvc {
            match spec.vec_mode {
                JetVectorMode::Pitch2D => (inp.tvc_pitch.clamp(-1.0, 1.0) * max_rad, 0.0),
                JetVectorMode::Full3D => (
                    inp.tvc_pitch.clamp(-1.0, 1.0) * max_rad,
                    inp.tvc_yaw.clamp(-1.0, 1.0) * max_rad,
                ),
                JetVectorMode::Vtol90 => {
                    let vtol_rad = inp.tvc_vtol.clamp(0.0, 1.0) * std::f64::consts::FRAC_PI_2;
                    let trim_p = inp.tvc_pitch.clamp(-1.0, 1.0) * 10.0_f64.to_radians();
                    let trim_y = inp.tvc_yaw.clamp(-1.0, 1.0) * 10.0_f64.to_radians();
                    ((vtol_rad + trim_p).clamp(-max_rad, std::f64::consts::FRAC_PI_2), trim_y)
                }
            }
        } else {
            (0.0, 0.0)
        };
        let tvc_rate = if spec.vec_mode == JetVectorMode::Vtol90 { 2.0 } else { 8.0 };
        self.tvc_pitch_rad += (target_pitch - self.tvc_pitch_rad) * (dt * tvc_rate).min(1.0);
        self.tvc_yaw_rad += (target_yaw - self.tvc_yaw_rad) * (dt * tvc_rate).min(1.0);

        let damage = 1.0 - self.health;
        let rich = (fuel / self.n2.max(0.25) - 0.85).max(0.0)
            * (1.0 + 0.5 * (1.0 - delta0).max(0.0));
        let clean = 0.68 + 0.23 * smooth_ramp(opr_design, 4.0, 21.0) + 0.08 * smooth_ramp(bpr, 0.0, 0.8);
        let combustion_eff = if self.lit {
            (clean - 0.48 * rich - 0.65 * choke - 0.32 * self.surge_state
                - 0.25 * damage - 0.35 * self.hot_start_flash).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let health_perf = 0.45 + 0.55 * self.health.sqrt();
        let efficiency = health_perf * (0.85 + 0.15 * combustion_eff);
        let density_ratio = atmo.rho / 1.225;
        // Ram drag dominates until transonic pressure recovery. Expansion
        // gains saturate around Mach 2 rather than compounding indefinitely.
        let bucket = 1.0 - 0.105 * (1.0 - ((mach - 0.5) / 0.5).powi(2)).max(0.0);
        let recovery = smooth_ramp(mach, 0.85, 2.0);
        let nozzle_supersonic = match spec.nozzle_mode {
            JetNozzleMode::VariableCd if !spec.is_tvc || spec.vec_mode != JetVectorMode::Vtol90 => {
                1.0 + 0.31 * recovery
            }
            JetNozzleMode::Convergent => (1.0 - 0.24 * (mach - 1.15).max(0.0)).max(0.55),
            _ => 1.0 + 0.15 * recovery,
        };
        // Manual area mismatch efficiency penalty (variable-area nozzles only).
        let area_eff = if fixed_area {
            1.0
        } else {
            (1.0 - 0.55 * (self.nozzle_open - ideal_area).abs()).clamp(0.60, 1.0)
        };

        let spool_core = if self.lit {
            self.n2.powf(3.0) * (0.25 + 0.75 * fuel_ratio)
        } else {
            0.0
        };
        let surge_mult = 1.0 - 0.65 * self.surge_state;
        let core_lapse = density_ratio.powf(0.75) * eta_r * bucket * nozzle_supersonic;
        let core_extract = 1.0 / (1.0 + 0.32 * bpr.powf(0.75));
        let static_gain = 1.0 + 0.70 * bpr / (4.8 + bpr);
        let mut core_thrust_n = ref_core * spool_core * core_lapse * area_eff
            * thermal_derate * surge_mult * efficiency * core_extract;

        // The fan recovers extracted turbine work at a lower exhaust velocity.
        // Small bypass streams retain more of the core's supersonic capability.
        let fan_thrust_n = if spec.has_fan && self.lit {
            let fan_drag = smooth_ramp(bpr, 0.3, 5.0);
            let fan_lapse = (1.0 - 0.30 * mach - 0.75 * (mach - 0.90).max(0.0)).max(0.05);
            let fan_mach = (1.0 - fan_drag) * bucket * (1.0 + 0.18 * recovery) + fan_drag * fan_lapse;
            ref_core * (static_gain - core_extract) * fan_boost * self.n1.powf(2.85) * density_ratio.powf(0.80)
                * eta_r * fan_mach * surge_mult * efficiency * fuel_ratio
        } else {
            0.0
        };

        // Free Power Turbine (PTO) gas power extraction.
        let (pto_mass, pto_rps, pto_kw) = if spec.has_pto {
            let avail_kw = 1800.0
                * size
                * (opr_design / 8.0).powf(0.35)
                * density_ratio.powf(0.78)
                * eta_r
                * spool_core
                * thermal_derate
                * efficiency
                * surge_mult;
            let target_rps = if self.lit && self.n2 > 0.35 {
                spec.pto_gov_rps * (0.15 + 0.85 * governor) * spec.pto_gear_ratio
            } else {
                0.0
            };
            let mass = if avail_kw > 5.0 {
                (avail_kw / 45.0 / spec.pto_gear_ratio.max(0.25)).clamp(0.5, 80.0)
            } else {
                0.0
            };
            let residual = match spec.nozzle_mode {
                JetNozzleMode::Turboshaft => 0.12,
                _ if spec.nozzle_count == 0 => 0.0,
                _ => 0.45,
            };
            core_thrust_n *= residual;
            (mass, target_rps, avail_kw * (1.0 - residual))
        } else {
            (0.0, 0.0, 0.0)
        };

        let dry_thrust_n = if spec.nozzle_count > 0 {
            core_thrust_n + fan_thrust_n
        } else {
            0.0
        };

        let ab_ram_bonus = 1.0 + 0.80 * recovery;
        let ab_extra_n = if self.ab_frac > 0.005 && spec.nozzle_count > 0 {
            core_thrust_n * (spec.ab_boost - 1.0) * self.ab_frac * ab_ram_bonus
        } else {
            0.0
        };

        let thrust_n = dry_thrust_n + ab_extra_n;

        // Airflow estimate (kg/s) and normalized dry fraction for VFX/audio.
        let airflow_kg_s = 42.0
            * size
            * (1.0 + 0.45 * bpr)
            * self.n1.max(self.n2 * 0.6)
            * density_ratio
            * (1.0 + 0.45 * mach)
            * eta_r;
        let max_ref_dry = (ref_core * static_gain).max(1.0);
        let dry_frac = (dry_thrust_n / max_ref_dry).clamp(0.0, 1.5);

        // Electric starter draw (negative) and turbine generator output (positive), in SW charge units/tick.
        let starter_elec_delta = if starter_active {
            -0.06 * size.powf(0.6) * (dt * 60.0)
        } else {
            0.0
        };
        let gen_elec_delta = if self.lit && self.n2 > 0.45 {
            0.04 * size.powf(0.6) * self.n2 * (dt * 60.0)
        } else {
            0.0
        };

        // Visual shaft rotation angles (wrapped modulo 2*PI).
        let tau = std::f64::consts::TAU;
        let rpm_scale = spec.core_size.shaft_scale();
        self.angle_lp = (self.angle_lp + self.n1 * 28.0 * rpm_scale * tau * dt).rem_euclid(tau);
        self.angle_hp = (self.angle_hp + self.n2 * 45.0 * rpm_scale * tau * dt).rem_euclid(tau);

        // Assemble status flag bitmask.
        let mut flags = FLAG_VALID;
        if self.lit && self.n2 >= 0.40 {
            flags |= FLAG_RUNNING;
        }
        if starter_active {
            flags |= FLAG_STARTING;
        }
        if self.ab_frac > 0.05 {
            flags |= FLAG_AB_LIT;
        }
        if self.surge_state > 0.15 || surge_margin <= 0.0 {
            flags |= FLAG_SURGING;
        }
        if overtemp {
            flags |= FLAG_OVERTEMP;
        }
        if self.flameout {
            flags |= FLAG_FLAMEOUT;
        }

        if overspeed {
            flags |= FLAG_OVERSPEED;
        }
        if self.damaged() {
            flags |= FLAG_DAMAGED;
        }
        if self.on_fire {
            flags |= FLAG_FIRE;
        }
        if self.seized {
            flags |= FLAG_SEIZED;
        }
        if self.unstart_state > 0.15 {
            flags |= FLAG_UNSTART;
        }

        let smoke_soot = if self.lit && self.n2 > 0.15 {
            let load = (fuel / RATED_FUEL * self.n2).min(1.0);
            let ab_clear = 1.0 - 0.88 * self.ab_frac;
            (1.0 - combustion_eff) * load * ab_clear + 0.8 * damage + 0.75 * self.hot_start_flash
        } else {
            0.0
        };
        let smoke_white = if !self.lit && has_fuel && self.n2 > 0.05 {
            self.unburnt_vapor.max((2.5 * fuel).min(1.0))
        } else {
            self.unburnt_vapor
        };
        let contrail = if self.lit {
            let rh = smooth_ramp(inp.humidity, 0.12, crate::fx::MAX_RH);
            let t_lo = 26.0 + 10.0 * (1.0 - rh);
            rh * smooth_ramp(-ambient_c, t_lo, 42.0) * (fuel / RATED_FUEL + 0.35 * self.ab_frac).min(1.0)
        } else {
            0.0
        };

        let temp_comp_c = t_t3 - 273.15 + 140.0 * self.surge_state;
        let temp_comb_c = if self.lit {
            core_egt + 260.0 * fuel.clamp(0.0, 1.4) + 200.0 * self.hot_start_flash
        } else {
            temp_comp_c
        } + 350.0 * self.fire_intensity;

        EngineOutput {
            thrust_n,
            dry_thrust_n,
            dry_frac,
            ab_frac: self.ab_frac,
            fuel_core_burn_l: burned_core_l,
            fuel_ab_burn_l: burned_ab_l,
            fuel_lps: (burned_core_l + burned_ab_l) / dt,
            airflow_kg_s,
            opr,
            surge_margin,
            starter_elec_delta,
            gen_elec_delta,
            pto_mass,
            pto_rps,
            pto_kw,
            temp_intake_c: t_t2 - 273.15,
            pressure_intake_atm: delta0 * ram_p,
            temp_fan_c: t_t25 - 273.15,
            temp_comp_c,
            temp_comb_c,
            temp_turb_c: core_egt,
            temp_ab_c: self.egt_c,
            heater_temp_c: self.egt_c,
            combustion_eff,
            smoke_soot: (smoke_soot + self.fire_intensity).min(1.0),
            smoke_white,
            contrail,
            health: self.health,
            fire_intensity: self.fire_intensity,
            explosion_event: self.explosion_event,
            flags,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn welding_applies_once_in_range_without_suppressing_fire() {
        use crate::math::v3;
        let mut st = EngineState { health: 0.0, seized: true, on_fire: true, fire_intensity: 0.8, ..Default::default() };
        let hit = v3(1.0, 2.0, 3.0);
        st.repair_near(hit, 5, [v3(4.5, 2.1, 3.0)].into_iter());
        assert_eq!(st.health, 0.0);
        st.repair_near(hit, 0, [v3(4.5, 2.0, 3.0), hit].into_iter());
        assert_eq!(st.health, 0.05);
        assert!(st.seized);
        st.repair_near(hit, 99, [hit].into_iter());
        assert_eq!(st.health, 0.30);
        assert!(!st.seized && st.on_fire);
        assert_eq!(st.fire_intensity, 0.8);
    }

    #[test]
    fn suppression_requires_same_body_and_inclusive_voxel_range() {
        let mut st = EngineState { on_fire: true, fire_intensity: 0.7, ..Default::default() };
        let parts = [(0, [0; 3]), (1, [17, 0, 0]), (1, [i32::MIN, 0, 0])];
        st.extinguish_near(1, [0; 3], &parts);
        assert_eq!(st.fire_intensity, 0.7);
        st.extinguish_near(1, [1, -16, 16], &parts);
        assert_eq!(st.fire_intensity, 0.35);
        assert!(st.on_fire);
        st.extinguish_near(1, [17, 0, 0], &parts);
        assert!(!st.on_fire);
        assert_eq!(st.fire_intensity, 0.0);
    }

    fn run_for(spec: &EngineSpec, st: &mut EngineState, inp: &EngineInputs, seconds: f64) -> EngineOutput {
        let steps = (seconds / inp.dt).round() as usize;
        let mut out = EngineOutput::default();
        for _ in 0..steps {
            out = st.step(spec, inp);
        }
        out
    }

    fn rated() -> (EngineSpec, EngineState, EngineInputs) {
        let spec = EngineSpec { hp_comp_stages: 8, has_ab: true, ..Default::default() };
        let st = EngineState {
            n1: 0.84,
            n2: 1.0,
            lit: true,
            egt_c: 745.0,
            fuel_valve: RATED_FUEL,
            nozzle_open: 0.58,
            ..Default::default()
        };
        (spec, st, EngineInputs { throttle: RATED_FUEL, ..Default::default() })
    }

    #[test]
    fn gas_path_stations_follow_compression_reheat_and_inlet_unstart() {
        let (mut spec, mut st, mut inp) = rated();
        spec.has_fan = true;
        spec.lp_turb_stages = 1;
        spec.intake_type = JetIntakeType::ShockCone;
        let dry = run_for(&spec, &mut st, &inp, 3.0);
        assert!(dry.temp_intake_c < dry.temp_fan_c && dry.temp_fan_c < dry.temp_comp_c);
        assert!(dry.temp_comp_c < dry.temp_turb_c && dry.temp_turb_c < dry.temp_comb_c);
        assert_eq!(dry.temp_ab_c, dry.temp_turb_c);

        inp.ab_throttle = 1.0;
        inp.nozzle_area_cmd = 1.0;
        let wet = run_for(&spec, &mut st, &inp, 4.0);
        assert!(wet.temp_ab_c > wet.temp_turb_c);

        inp.mach = 2.2;
        let ram = st.step(&spec, &inp);
        assert!(ram.temp_intake_c > dry.temp_intake_c + 200.0);
        assert!(ram.pressure_intake_atm > dry.pressure_intake_atm);
        inp.aoa_rad = 20.0_f64.to_radians();
        let unstarted = run_for(&spec, &mut st, &inp, 0.1);
        assert_ne!(unstarted.flags & FLAG_UNSTART, 0);
        assert!(unstarted.pressure_intake_atm < 0.5 * ram.pressure_intake_atm);
    }

    #[test]
    fn rated_power_is_sustainable_but_unrestricted_fuel_bursts_the_rotor_once() {
        let (spec, mut st, mut inp) = rated();
        let dry = run_for(&spec, &mut st, &inp, 60.0);
        assert!((st.n2 - 1.0).abs() < 1e-6);
        assert_eq!(dry.health, 1.0);
        assert_eq!(dry.flags, FLAG_VALID | FLAG_RUNNING);
        assert!((dry.thrust_n * 0.001 - spec.predict_at_mach(0.0, 0.0, false)).abs() < 0.01);

        inp.throttle = 1.0;
        let over = run_for(&spec, &mut st, &inp, 3.0);
        assert!(st.n2 > 1.08 && over.flags & FLAG_OVERSPEED != 0);
        assert!((0.5..1.0).contains(&st.health));
        let failed = run_for(&spec, &mut st, &inp, 8.0);
        let faults = FLAG_DAMAGED | FLAG_SEIZED | FLAG_FIRE | FLAG_FLAMEOUT;
        assert_eq!(failed.flags & faults, faults);
        assert_eq!(failed.health, 0.0);
        assert_eq!((failed.explosion_event, st.surge_event), (1, 1));
        assert_eq!(failed.thrust_n, 0.0);
        assert!(failed.fuel_lps > 0.0 && failed.fire_intensity == 1.0);
        inp.starter = true;
        inp.ignition = true;
        let locked = run_for(&spec, &mut st, &inp, 2.0);
        assert_eq!((st.n1, st.n2, locked.starter_elec_delta), (0.0, 0.0, 0.0));
        assert!(!st.lit && st.explosion_event == 1);
        inp.throttle = 0.0;
        run_for(&spec, &mut st, &inp, 7.0);
        assert!(!st.on_fire && st.fire_intensity == 0.0);
        st.apply_repair(0.24);
        assert!(st.seized);
        st.apply_repair(0.01);
        assert!(!st.seized && st.overspeed_s == 0.0);
        st.apply_repair(1.0);
        inp.throttle = 0.18;
        run_for(&spec, &mut st, &inp, 7.0);
        assert!(st.lit && st.health == 1.0 && st.explosion_event == 1);
    }

    #[test]
    fn low_speed_thermal_melt_only_explodes_with_an_established_fuel_fire() {
        let (spec, _, _) = rated();
        for (throttle, intensity, event) in [(0.0, 0.9, 0), (0.50, 0.15, 0), (0.50, 0.9, 1)] {
            let mut st = EngineState {
                health: 0.0001, n2: 0.4, lit: true, fuel_valve: throttle, egt_c: 1300.0,
                on_fire: true, fire_intensity: intensity, ..Default::default()
            };
            let out = st.step(&spec, &EngineInputs { throttle, ..Default::default() });
            assert!(st.seized && st.flameout && !st.lit);
            assert_eq!(out.explosion_event, event);
        }
    }

    #[test]
    fn damage_and_external_load_affect_running_performance() {
        let (mut spec, st, mut inp) = rated();
        let healthy = st.clone().step(&spec, &inp);
        let mut worn = EngineState { health: 0.5, ..st.clone() };
        let low = run_for(&spec, &mut worn, &inp, 5.0);
        assert!((0.80..0.86).contains(&(low.thrust_n / healthy.thrust_n)));
        assert!(low.heater_temp_c > healthy.heater_temp_c + 40.0);
        assert!(low.smoke_soot > healthy.smoke_soot && low.surge_margin < healthy.surge_margin);
        for (mach, area, pto) in [(1.95, 0.58, false), (0.0, 1.0, false), (0.0, 0.58, true)] {
            spec.has_pto = pto;
            spec.intake_type = JetIntakeType::VariableRamp;
            inp.mach = mach;
            inp.nozzle_area_cmd = area;
            inp.pto_shaft_rps = spec.pto_gov_rps;
            let out = run_for(&spec, &mut st.clone(), &inp, 3.0);
            assert_ne!(out.flags & FLAG_OVERSPEED, 0);
        }
    }

    #[test]
    fn wet_cranking_pools_fuel_which_can_be_purged_or_torched() {
        let (spec, _, _) = rated();
        let mut st = EngineState::default();
        let mut inp = EngineInputs { starter: true, throttle: 0.50, ..Default::default() };
        let wet = run_for(&spec, &mut st, &inp, 6.0);
        assert!(wet.smoke_white > 0.5 && wet.fuel_lps > 0.0 && !st.lit && st.pooled_fuel > 0.9);
        let mut dry = st.clone();
        let purge = EngineInputs { throttle: 0.0, ..inp };
        run_for(&spec, &mut dry, &purge, 6.0);
        assert_eq!(dry.pooled_fuel, 0.0);

        inp.ignition = true;
        inp.throttle = 0.18;
        let hot = run_for(&spec, &mut st, &inp, 0.6);
        let clean = run_for(&spec, &mut dry, &inp, 0.6);
        assert!(st.lit && st.hot_start_flash > 0.6 && hot.smoke_soot > 0.5);
        assert!(st.egt_c > 1020.0 && hot.health < 1.0, "{st:?}");
        assert!(dry.lit && dry.hot_start_flash == 0.0 && clean.heater_temp_c < 750.0);
        run_for(&spec, &mut st, &inp, 2.0);
        assert_eq!((st.pooled_fuel, st.hot_start_flash), (0.0, 0.0));
    }

    #[test]
    fn premature_starter_cut_hangs_and_cooks_the_core_unless_assisted() {
        let (spec, _, _) = rated();
        let mut st = EngineState { n2: 0.17, fuel_valve: 0.18, ..Default::default() };
        let inp = EngineInputs { ignition: true, throttle: 0.18, ..Default::default() };
        run_for(&spec, &mut st, &inp, 0.5);
        let mut rescued = st.clone();
        run_for(&spec, &mut rescued, &EngineInputs { starter: true, ..inp }, 6.0);
        assert!(rescued.n2 > 0.5 && rescued.egt_c < 550.0);
        let early = st.egt_c;
        let hot = run_for(&spec, &mut st, &inp, 6.0);
        assert!(st.lit && (0.20..0.25).contains(&st.n2));
        assert!(st.egt_c > early && hot.flags & FLAG_OVERTEMP != 0);
        assert!(st.on_fire && st.health < 1.0);
        st.apply_extinguish(1.0);
        assert!(!st.on_fire && st.fire_intensity == 0.0);
        run_for(&spec, &mut st, &inp, 12.0);
        assert!(st.seized && st.on_fire && st.explosion_event == 0);
        let water = EngineInputs { submerged: 0.5, ..inp };
        st.step(&spec, &water);
        assert!(!st.on_fire);
    }

    #[test]
    fn shock_loss_is_intake_specific_and_ram_heat_limits_high_mach_power() {
        let (mut spec, st, mut inp) = rated();
        inp.mach = 1.8;
        inp.alt_m = 9000.0;
        for kind in [JetIntakeType::Pitot, JetIntakeType::ShockCone, JetIntakeType::VariableRamp] {
            spec.intake_type = kind;
            let mut engine = st.clone();
            let out = run_for(&spec, &mut engine, &inp, 1.6);
            if kind == JetIntakeType::Pitot {
                assert!(out.flags & FLAG_UNSTART != 0 && engine.surge_event >= 2 && engine.health < 0.92);
                let slow = EngineInputs { mach: 0.8, ..inp };
                assert_eq!(run_for(&spec, &mut engine, &slow, 1.0).flags & FLAG_UNSTART, 0);
            } else {
                assert_eq!(out.flags & FLAG_UNSTART, 0);
                assert_eq!(engine.surge_event, 0);
                assert!(intake_recovery(kind, 2.2, 22.0_f64.to_radians()).2 > 0.9);
            }
        }
        assert_eq!(intake_recovery(JetIntakeType::Dsi, 2.15, 0.0).2, 1.0);
        inp.mach = 2.8;
        let hot = run_for(&spec, &mut st.clone(), &inp, 2.0);
        assert!(hot.flags & FLAG_OVERTEMP != 0 && hot.health < 1.0);
        inp.throttle = 0.35;
        let cool = run_for(&spec, &mut st.clone(), &inp, 5.0);
        assert!(cool.heater_temp_c < 1020.0 && cool.health == 1.0);
    }

    #[test]
    fn exhaust_tracks_design_reheat_shutdown_and_ambient_temperature() {
        let (spec, mut st, inp) = rated();
        let fan = EngineSpec {
            hp_comp_stages: 12, has_fan: true, bpr: 1.0, hp_turb_stages: 3, lp_turb_stages: 1, ..spec.clone()
        };
        let smoky = spec.predict_steady(0.0, 0.0, false);
        let clean = fan.predict_steady(0.0, 0.0, false);
        let wet = spec.predict_steady(0.0, 0.0, true);
        assert!((0.68..0.82).contains(&smoky.combustion_eff));
        assert!(clean.combustion_eff > 0.94 && clean.smoke_soot < 0.1);
        assert!(wet.smoke_soot < 0.15 * smoky.smoke_soot);
        assert_eq!(wet.flags & FLAG_OVERTEMP, 0);
        for (alt_m, expected) in [(6300.0, 0.0), (7538.46, 0.5), (8800.0, 1.0)] {
            let out = spec.predict_steady(0.0, alt_m, false);
            assert!((out.contrail - expected).abs() < 0.001);
        }
        let dry_hi = st.clone().step(&spec, &EngineInputs { alt_m: 9000.0, humidity: 0.0, ..inp });
        let mod_hi = st.clone().step(&spec, &EngineInputs { alt_m: 9000.0, humidity: 0.4, ..inp });
        let wet_hi = st.clone().step(&spec, &EngineInputs { alt_m: 9000.0, humidity: crate::fx::MAX_RH, ..inp });
        assert_eq!(dry_hi.contrail, 0.0);
        assert!(mod_hi.contrail > 0.1 && mod_hi.contrail < wet_hi.contrail);
        assert!(wet_hi.contrail > 0.99);
        let cut = EngineInputs { fuel_core_avail: 0.0, alt_m: 9000.0, ..inp };
        let out = st.step(&spec, &cut);
        assert!(out.smoke_white > 0.8 && out.contrail == 0.0 && out.smoke_soot == 0.0);
        assert_eq!(run_for(&spec, &mut st, &cut, 3.0).smoke_white, 0.0);
    }

    #[test]
    fn thrust_bucket_supersonic_gain_and_specific_fuel_consumption() {
        let (mut jet, _, _) = rated();
        jet.intake_type = JetIntakeType::VariableRamp;
        let base = jet.predict_static();
        for (bpr, size, gain, tsfc) in [
            (0.0, SizeClass::Medium, 1.0..=1.0, 80.0..=95.0),
            (0.8, SizeClass::Medium, 1.08..=1.18, 65.0..=80.0),
            (6.0, SizeClass::Huge, 1.35..=1.70, 35.0..=55.0),
        ] {
            let spec = EngineSpec {
                has_fan: bpr > 0.0,
                bpr,
                fan_size: size,
                lp_turb_stages: if size > SizeClass::Medium { 4 } else { u32::from(bpr > 0.0) },
                ..jet.clone()
            };
            let s = spec.predict_static();
            assert!(gain.contains(&(s.dry_thrust_kn / base.dry_thrust_kn)), "{s:?}");
            assert!(tsfc.contains(&s.tsfc_dry), "{s:?}");
            if bpr < 1.0 {
                let ratio = |m, wet| spec.predict_at_mach(m, 0.0, wet) / spec.predict_at_mach(0.0, 0.0, wet);
                let wet_sfc = s.fuel_wet_lps * 2880.0 / s.wet_thrust_kn;
                assert!((170.0..=220.0).contains(&wet_sfc), "{wet_sfc}");
                assert!((0.88..=0.94).contains(&ratio(0.5, false)));
                assert!((1.15..=1.30).contains(&ratio(2.0, false)), "{}", ratio(2.0, false));
                assert!((1.45..=1.75).contains(&ratio(2.0, true)), "{}", ratio(2.0, true));
            }
        }
    }

    #[test]
    fn stage_counts_and_loading_scale_opr_monotonically_on_both_shafts() {
        let mut spec = EngineSpec { hp_comp_stages: 4, lp_comp_stages: 3, ..Default::default() };
        spec.hp_avg_stage_pr = 1.28;
        spec.lp_avg_stage_pr = 1.28;
        let base_hp = spec.hp_design_pr();
        let base_lp = spec.lp_design_pr();
        assert!((2.4..=2.7).contains(&base_hp), "4 HP @ 1.28 = {base_hp}");
        assert!((1.7..=2.0).contains(&base_lp), "3 LP @ 1.28 = {base_lp}");
        spec.hp_comp_stages = 10;
        spec.hp_avg_stage_pr = 1.34;
        assert!(spec.hp_design_pr() > 12.0 && spec.hp_design_pr() < 16.0);
        spec.lp_comp_stages = 5;
        spec.lp_avg_stage_pr = 1.34;
        assert!(spec.lp_design_pr() > base_lp * 1.3);
    }

    #[test]
    fn spool_rate_changes_both_transients_but_not_idle_speed() {
        let response = |spool_rate| {
            let spec = EngineSpec { spool_rate, ..Default::default() };
            let mut st = EngineState::default();
            let idle = EngineInputs { starter: true, ignition: true, throttle: 0.18, nozzle_area_cmd: 0.5, ..Default::default() };
            run_for(&spec, &mut st, &idle, 5.0);
            let start = (st.n1, st.n2);
            run_for(&spec, &mut st, &idle, 50.0);
            let steady = (st.n1, st.n2);
            assert!(st.lit && st.surge_event == 0);
            run_for(&spec, &mut st, &EngineInputs::default(), 2.0);
            (start, steady, (st.n1, st.n2))
        };
        let (slow, idle_s, down_s) = response(0.5);
        let (fast, idle_f, down_f) = response(2.0);
        assert!(slow.0 < fast.0 && slow.1 < fast.1);
        assert!((idle_s.0 - idle_f.0).abs() < 1e-4 && (idle_s.1 - idle_f.1).abs() < 1e-4);
        assert!(down_s.0 > down_f.0 && down_s.1 > down_f.1);
    }

    #[test]
    fn manual_ecu_starts_idles_ramps_and_shuts_down() {
        let spec = EngineSpec {
            core_size: SizeClass::Medium,
            hp_comp_stages: 8,
            hp_turb_stages: 2,
            has_ab: true,
            ab_boost: 1.6,
            ..Default::default()
        };
        let mut st = EngineState::default();
        // Crank with starter + igniter + idle fuel valve (0.18) + idle nozzle area (0.50).
        let out_idle = run_for(
            &spec,
            &mut st,
            &EngineInputs { starter: true, ignition: true, throttle: 0.18, nozzle_area_cmd: 0.50, ..Default::default() },
            6.0,
        );
        assert!(out_idle.flags & FLAG_RUNNING != 0, "should reach running idle: {out_idle:?}");
        assert!((0.50..0.62).contains(&st.n2), "idle N2={}", st.n2);
        assert_eq!(st.surge_event, 0, "gentle manual start should not surge");

        // Controlled ramp up to mil dry with matching nozzle area (0.58).
        for step in 0..300 {
            let f = 0.18 + (RATED_FUEL - 0.18) * (step as f64 / 300.0);
            st.step(&spec, &EngineInputs { throttle: f, nozzle_area_cmd: 0.58, ..Default::default() });
        }
        let out_dry = run_for(&spec, &mut st, &EngineInputs { throttle: RATED_FUEL, nozzle_area_cmd: 0.58, ..Default::default() }, 8.0);
        assert_eq!(st.surge_event, 0, "controlled manual ramp should not surge");
        let dry_kn = out_dry.thrust_n / 1000.0;
        assert!((44.0..=56.0).contains(&dry_kn), "3x3 dry thrust {dry_kn:.1} kN out of expected range");

        // Open nozzle to 1.0 and light afterburner: hits 72..92 kN wet range without surging.
        let out_wet = run_for(
            &spec,
            &mut st,
            &EngineInputs { throttle: RATED_FUEL, ab_throttle: 1.0, nozzle_area_cmd: 1.0, ..Default::default() },
            4.0,
        );
        let wet_kn = out_wet.thrust_n / 1000.0;
        assert!((72.0..=92.0).contains(&wet_kn), "3x3 wet thrust {wet_kn:.1} kN out of expected range");
        assert!(out_wet.flags & FLAG_AB_LIT != 0);
        assert!(out_wet.fuel_lps > out_dry.fuel_lps * 2.0);
        assert_eq!(st.surge_event, 0, "opening nozzle to 1.0 for AB should avoid surge");

        // Cut fuel valve to 0: shuts down cleanly (no auto idle floor).
        let out_off = run_for(&spec, &mut st, &EngineInputs { throttle: 0.0, nozzle_area_cmd: 0.5, ..Default::default() }, 10.0);
        assert!(out_off.flags & FLAG_RUNNING == 0);
        assert!(!st.lit && st.n2 < 0.15);
    }

    #[test]
    fn choking_nozzle_under_afterburner_causes_surge_and_egt_spike() {
        let spec = EngineSpec {
            core_size: SizeClass::Medium,
            hp_comp_stages: 8,
            hp_turb_stages: 1,
            has_ab: true,
            ab_boost: 1.6,
            ..Default::default()
        };
        let mut st_open = EngineState { n1: 1.0, n2: 1.0, fuel_valve: 1.0, lit: true, nozzle_open: 1.0, ..Default::default() };
        let mut st_choked = EngineState { n1: 1.0, n2: 1.0, fuel_valve: 1.0, lit: true, nozzle_open: 0.50, ..Default::default() };

        let out_open = run_for(
            &spec,
            &mut st_open,
            &EngineInputs { throttle: 1.0, ab_throttle: 1.0, nozzle_area_cmd: 1.0, ..Default::default() },
            1.5,
        );
        let out_choked = run_for(
            &spec,
            &mut st_choked,
            &EngineInputs { throttle: 1.0, ab_throttle: 1.0, nozzle_area_cmd: 0.50, ..Default::default() },
            1.5,
        );
        assert_eq!(st_open.surge_event, 0);
        assert!(st_choked.surge_event >= 1, "leaving nozzle choked under AB must trigger surge");
        assert!(out_choked.surge_margin < out_open.surge_margin);
    }

    #[test]
    fn only_variable_nozzles_respond_to_the_area_command() {
        use crate::marks::{JetNozzleStyle as N, JetTvcStyle as T};
        let var = |s: N| (s.token(), s.mode(), s.has_variable_area(), false);
        let tvc = |s: T| (s.token(), JetNozzleMode::VariableCd, s.has_variable_area(), true);
        let run = |mode, variable, is_tvc, ab_throttle: f64, nozzle_area_cmd: f64| {
            let (spec, mut st, inp) = rated();
            let spec = EngineSpec { nozzle_mode: mode, nozzle_variable_area: variable, is_tvc, ..spec };
            let out = run_for(&spec, &mut st, &EngineInputs { ab_throttle, nozzle_area_cmd, ..inp }, 4.0);
            (out, st)
        };
        for (name, mode, variable, is_tvc) in
            [var(N::Plain), var(N::Plug), var(N::Chevron), var(N::Industrial), tvc(T::Gimbal)]
        {
            assert!(!variable, "{name}");
            for ab in [0.0, 1.0] {
                let (base, st) = run(mode, variable, is_tvc, ab, 0.5);
                assert_eq!((st.nozzle_open, st.surge_event), (FIXED_NOZZLE_OPEN, 0), "{name}");
                assert!(base.thrust_n > 0.0);
                for cmd in [0.0, 1.0] {
                    let (out, other) = run(mode, variable, is_tvc, ab, cmd);
                    assert_eq!(
                        (out.thrust_n, other.egt_c, other.n1, other.n2, out.surge_margin),
                        (base.thrust_n, st.egt_c, st.n1, st.n2, base.surge_margin),
                        "{name} ab={ab} cmd={cmd}"
                    );
                }
            }
        }
        for (name, mode, variable, is_tvc) in [var(N::F100), tvc(T::Al31)] {
            assert!(variable, "{name}");
            let (matched, st) = run(mode, variable, is_tvc, 0.0, 0.58);
            let (wide, _) = run(mode, variable, is_tvc, 0.0, 1.0);
            let (_, shut) = run(mode, variable, is_tvc, 0.0, 0.0);
            assert!(wide.thrust_n < matched.thrust_n * 0.95, "{name}: over-open nozzle must lose thrust");
            assert_eq!(st.surge_event, 0, "{name}");
            assert!(shut.surge_event > 0, "{name}: choked nozzle must surge");
        }
    }

    #[test]
    fn afterburner_requires_high_spool_and_ramps_gradually() {
        let spec = EngineSpec {
            core_size: SizeClass::Medium,
            hp_comp_stages: 8,
            hp_turb_stages: 2,
            has_ab: true,
            ab_boost: 1.6,
            ..Default::default()
        };
        // Low spool (idle/mid): afterburner stays dark even when commanded.
        let mut st_low = EngineState { n1: 0.55, n2: 0.68, fuel_valve: 0.40, lit: true, nozzle_open: 0.85, ..Default::default() };
        let out_low = run_for(
            &spec,
            &mut st_low,
            &EngineInputs { throttle: 0.40, ab_throttle: 1.0, nozzle_area_cmd: 0.85, ..Default::default() },
            1.0,
        );
        assert!(out_low.ab_frac < 0.05, "AB should stay off/negligible at low spool, got {}", out_low.ab_frac);

        // Partial high spool (~84% N2): afterburner lights weak rather than jumping to full flame.
        let mut st_mid = EngineState { n1: 0.82, n2: 0.84, fuel_valve: 0.72, lit: true, nozzle_open: 0.90, ..Default::default() };
        let out_mid = run_for(
            &spec,
            &mut st_mid,
            &EngineInputs { throttle: 0.72, ab_throttle: 1.0, nozzle_area_cmd: 0.90, ..Default::default() },
            0.8,
        );
        assert!(out_mid.ab_frac > 0.02 && out_mid.ab_frac < 0.55, "partial spool AB should be weak, got {}", out_mid.ab_frac);

        // Full MIL spool: brief manifold delay, gradual staged build, full reheat after ~3 s.
        let mut st_mil = EngineState { nozzle_open: 1.0, ..rated().1 };
        let inp = EngineInputs { throttle: RATED_FUEL, ab_throttle: 1.0, nozzle_area_cmd: 1.0, ..Default::default() };
        let out_early = run_for(&spec, &mut st_mil, &inp, 0.20);
        assert!(out_early.ab_frac < 0.01, "AB should still be priming at 0.20 s, got {}", out_early.ab_frac);
        let out_ramp = run_for(&spec, &mut st_mil, &inp, 0.60);
        assert!(out_ramp.ab_frac > 0.15 && out_ramp.ab_frac < 0.60, "AB should ramp gradually at 0.80 s, got {}", out_ramp.ab_frac);
        let out_full = run_for(&spec, &mut st_mil, &inp, 2.50);
        assert!(out_full.ab_frac > 0.92, "AB should reach full power after ~3.3 s, got {}", out_full.ab_frac);
        let wet = run_for(&spec, &mut st_mil, &inp, 45.0);
        assert!(wet.heater_temp_c > 1100.0 && wet.health == 1.0);
        assert_eq!(wet.flags & FLAG_OVERTEMP, 0);
        let dry = run_for(&spec, &mut st_mil, &EngineInputs { ab_throttle: 0.0, ..inp }, 0.5);
        assert_eq!(dry.flags & FLAG_OVERTEMP, 0);
    }

    #[test]
    fn size_classes_match_stormworks_thrust_targets() {
        for (sz, dry_lo, dry_hi, wet_lo, wet_hi) in [
            (SizeClass::Small, 5.5, 7.5, 9.0, 12.5),
            (SizeClass::Compact, 20.0, 25.5, 32.0, 42.0),
            (SizeClass::Medium, 44.0, 56.0, 72.0, 92.0),
            (SizeClass::Large, 100.0, 130.0, 160.0, 210.0),
        ] {
            let spec = EngineSpec {
                core_size: sz,
                intake_size: sz,
                hp_comp_stages: 8,
                hp_turb_stages: 2,
                has_ab: true,
                ab_boost: 1.6,
                ..Default::default()
            };
            let s = spec.predict_static();
            assert!(
                (dry_lo..=dry_hi).contains(&s.dry_thrust_kn),
                "{sz:?} dry thrust {:.1} kN outside {dry_lo}..{dry_hi}",
                s.dry_thrust_kn
            );
            assert!(
                (wet_lo..=wet_hi).contains(&s.wet_thrust_kn),
                "{sz:?} wet thrust {:.1} kN outside {wet_lo}..{wet_hi}",
                s.wet_thrust_kn
            );
            assert!(s.max_egt_c > 500.0);
        }
    }

    #[test]
    fn high_bypass_turbofan_has_better_tsfc_and_mach_lapse() {
        let jet = EngineSpec { hp_comp_stages: 8, hp_turb_stages: 2, ..Default::default() };
        let fan = EngineSpec {
            has_fan: true,
            fan_size: SizeClass::Huge,
            hp_comp_stages: 8,
            hp_turb_stages: 2,
            lp_turb_stages: 4,
            ..Default::default()
        };
        let sj = jet.predict_static();
        let sf = fan.predict_static();
        assert!(sf.dry_thrust_kn > sj.dry_thrust_kn, "turbofan should boost static thrust");
        assert!(sf.tsfc_dry < sj.tsfc_dry, "high-BPR turbofan TSFC ({:.1}) should beat turbojet ({:.1})", sf.tsfc_dry, sj.tsfc_dry);

        let jet_m15 = jet.predict_at_mach(1.5, 8000.0, false);
        let fan_m15 = fan.predict_at_mach(1.5, 8000.0, false);
        let fan_ratio = fan_m15 / sf.dry_thrust_kn as f64;
        let jet_ratio = jet_m15 / sj.dry_thrust_kn as f64;
        assert!(fan_ratio < jet_ratio, "high-BPR fan ({fan_ratio:.2}) should lapse faster at M1.5 than turbojet ({jet_ratio:.2})");
    }

    #[test]
    fn intake_types_differ_at_supersonic_mach() {
        let (pitot_m2, _, _) = intake_recovery(JetIntakeType::Pitot, 2.0, 0.0);
        let (cone_m2, _, _) = intake_recovery(JetIntakeType::ShockCone, 2.0, 0.0);
        let (ramp_m2, _, _) = intake_recovery(JetIntakeType::VariableRamp, 2.0, 0.0);
        let (dsi_m15, _, _) = intake_recovery(JetIntakeType::Dsi, 1.5, 0.0);
        assert!(cone_m2 > pitot_m2 + 0.1, "shock cone {cone_m2:.3} should outperform pitot {pitot_m2:.3} at M2");
        assert!(ramp_m2 > pitot_m2 + 0.1, "variable ramp {ramp_m2:.3} should outperform pitot {pitot_m2:.3} at M2");
        assert!(dsi_m15 > 0.92, "DSI should stay clean at M1.5: {dsi_m15:.3}");
    }

    #[test]
    fn manual_ecu_surges_when_overfueled_at_low_n2() {
        let spec = EngineSpec {
            hp_comp_stages: 2,
            hp_high_pr: 2,
            hp_turb_stages: 1,
            ..Default::default()
        };
        let mut st = EngineState { n1: 0.25, n2: 0.42, fuel_valve: 0.18, lit: true, nozzle_open: 0.50, ..Default::default() };
        let out = run_for(&spec, &mut st, &EngineInputs { throttle: 1.0, ignition: true, nozzle_area_cmd: 0.50, ..Default::default() }, 1.0);
        assert!(st.surge_event >= 1, "slamming manual fuel at low N2 should trigger compressor surge");
        assert!(out.surge_margin <= 0.0 || st.surge_flash > 0.0 || st.surge_state > 0.0);
    }

    #[test]
    fn pto_turboshaft_extracts_shaft_power_and_reduces_jet_thrust() {
        let spec = EngineSpec {
            has_pto: true,
            pto_gear_ratio: 1.5,
            pto_gov_rps: 20.0,
            nozzle_mode: JetNozzleMode::Turboshaft,
            hp_comp_stages: 2,
            hp_turb_stages: 1,
            ..Default::default()
        };
        let mut st = EngineState { n1: 1.0, n2: 1.0, fuel_valve: 1.0, lit: true, ..Default::default() };
        let out = run_for(&spec, &mut st, &EngineInputs { throttle: 1.0, ignition: true, pto_gov_throttle: 1.0, ..Default::default() }, 2.0);
        assert!(out.pto_mass > 1.0 && out.pto_kw > 500.0, "PTO should deliver strong shaft power: {out:?}");
        assert!((out.pto_rps - 30.0).abs() < 0.5, "governor 20 * gear 1.5 = 30 RPS, got {}", out.pto_rps);
        assert!(out.thrust_n < 15_000.0, "turboshaft mode should leave only modest residual jet thrust: {}", out.thrust_n);
    }

    #[test]
    fn subsonic_intakes_and_high_bypass_fans() {
        use JetIntakeType::{Airliner, Industrial, Pitot};
        let recovery = |kind, m| intake_recovery(kind, m, 0.0).0;
        assert!(recovery(Industrial, 0.0) > recovery(Airliner, 0.0));
        assert!(recovery(Airliner, 0.85) > recovery(Pitot, 0.85));
        assert!(recovery(Pitot, 0.85) > recovery(Industrial, 0.85));
        assert!(recovery(Pitot, 1.3) > recovery(Airliner, 1.3));
        let mut fan = EngineSpec {
            has_fan: true, bpr: 15.0, fan_size: SizeClass::Large, core_size: SizeClass::Large,
            ..Default::default()
        };
        assert_eq!(fan.effective_bpr(), 3.0);
        fan.fan_size = SizeClass::Mega;
        assert!((fan.effective_bpr() - 10.6).abs() < 0.15, "13x13/5x5 BPR={}", fan.effective_bpr());
        fan.core_size = SizeClass::Small;
        assert_eq!(fan.effective_bpr(), 18.0);
        assert_eq!(fan.fan_pr(), 1.25);
    }

    #[test]
    fn compact_widebody_turbofans_reach_high_opr_and_scale_thrust_with_fan_size() {
        let build = |front: SizeClass, lp: u32, hp: u32, pr: f64, hp_t: u32, lp_t: u32| EngineSpec {
            intake_type: JetIntakeType::Airliner,
            intake_size: front,
            has_fan: true,
            fan_size: front,
            core_size: SizeClass::Large,
            hp_comp_stages: hp,
            lp_comp_stages: lp,
            hp_avg_stage_pr: pr,
            lp_avg_stage_pr: pr,
            hp_turb_stages: hp_t,
            lp_turb_stages: lp_t,
            nozzle_mode: JetNozzleMode::Convergent,
            ..Default::default()
        };
        let s9 = build(SizeClass::Wide, 3, 9, 1.30, 3, 3).predict_static();
        let s11 = build(SizeClass::Jumbo, 4, 10, 1.30, 3, 5).predict_static();
        let s13 = build(SizeClass::Mega, 3, 11, 1.38, 4, 6).predict_static();
        assert!((38.0..=50.0).contains(&s11.opr), "GEnx-class OPR={}", s11.opr);
        assert!(s13.opr >= 55.0 && s13.opr <= 62.0, "GE9X-class OPR={}", s13.opr);
        assert!((230.0..=290.0).contains(&s9.dry_thrust_kn), "9x9 thrust={}", s9.dry_thrust_kn);
        assert!((300.0..=380.0).contains(&s11.dry_thrust_kn), "11x11 thrust={}", s11.dry_thrust_kn);
        assert!((410.0..=525.0).contains(&s13.dry_thrust_kn), "13x13 thrust={}", s13.dry_thrust_kn);
        assert!(s13.dry_thrust_kn > s11.dry_thrust_kn && s11.dry_thrust_kn > s9.dry_thrust_kn);
        assert!(s11.tsfc_dry < 48.0, "high-BPR TSFC={}", s11.tsfc_dry);
        // High-BPR widebody thrust lapses sharply past transonic Mach.
        let genx = build(SizeClass::Jumbo, 4, 10, 1.30, 3, 5);
        let cruise = genx.predict_at_mach(0.85, 10_500.0, false);
        let sup = genx.predict_at_mach(1.5, 10_500.0, false);
        assert!(cruise > 50.0 && sup < cruise * 0.7, "cruise={cruise:.1} sup={sup:.1}");

        // Undersized core/turbine driving a 13x13 fan stalls N1 and overheats EGT.
        let mismatch = EngineSpec {
            intake_type: JetIntakeType::Airliner,
            intake_size: SizeClass::Mega,
            has_fan: true,
            fan_size: SizeClass::Mega,
            core_size: SizeClass::Small,
            hp_comp_stages: 4,
            hp_turb_stages: 2,
            lp_turb_stages: 6,
            nozzle_mode: JetNozzleMode::Convergent,
            ..Default::default()
        };
        let mut st = EngineState { n1: 0.4, n2: 0.9, fuel_valve: 0.78, lit: true, nozzle_open: 0.58, ..Default::default() };
        let out = run_for(&mismatch, &mut st, &EngineInputs { throttle: 0.78, ignition: true, nozzle_area_cmd: 0.58, ..Default::default() }, 4.0);
        assert!(st.n1 < 0.45, "1x1 core driving 13x13 fan must stall N1, got {:.2}", st.n1);
        assert!(out.heater_temp_c > 1020.0, "overloaded core should overheat EGT, got {:.0}C", out.heater_temp_c);

        // Inverted compressor spool order cuts thrust and sharply drops surge margin.
        let ok = build(SizeClass::Wide, 3, 8, 1.28, 2, 3);
        let inv = EngineSpec { comp_order_inverted: true, ..ok.clone() };
        let ok_out = ok.predict_steady(0.0, 0.0, false);
        let inv_out = inv.predict_steady(0.0, 0.0, false);
        assert!(inv_out.thrust_n < ok_out.thrust_n * 0.80, "inverted comp thrust should drop heavily");
        assert!(inv_out.surge_margin < ok_out.surge_margin - 0.20, "inverted comp should lose surge margin");
    }

    #[test]
    fn water_ingestion_causes_surge_and_flameout() {
        let spec = EngineSpec::default();
        let mut st = EngineState { n1: 0.9, n2: 0.95, fuel_valve: 0.9, lit: true, nozzle_open: 0.58, ..Default::default() };
        let out = run_for(&spec, &mut st, &EngineInputs { throttle: 0.9, ignition: true, nozzle_area_cmd: 0.58, submerged: 0.8, ..Default::default() }, 1.0);
        assert!(!st.lit, "submergence should flame out combustor");
        assert!(out.flags & FLAG_FLAMEOUT != 0);
        assert!(st.surge_event >= 1);
    }

    #[test]
    fn static_spec_matches_mach_zero_curve_and_long_run_steady_state() {
        let cases = [
            EngineSpec {
                hp_comp_stages: 10,
                hp_avg_stage_pr: 1.36,
                hp_turb_stages: 1,
                fuel_trim: 1.25,
                spool_rate: 0.5,
                has_ab: true,
                ab_boost: 1.75,
                ..Default::default()
            },
            EngineSpec {
                hp_comp_stages: 8,
                hp_turb_stages: 1,
                fuel_trim: 0.72,
                spool_rate: 2.0,
                has_ab: true,
                ab_boost: 1.6,
                ..Default::default()
            },
            EngineSpec {
                has_fan: true,
                fan_size: SizeClass::Large,
                hp_comp_stages: 8,
                hp_turb_stages: 1,
                lp_turb_stages: 0,
                fuel_trim: 1.10,
                spool_rate: 0.6,
                has_ab: true,
                ab_boost: 1.5,
                ..Default::default()
            },
        ];
        for spec in &cases {
            let st_spec = spec.predict_static();
            let curve_dry = spec.predict_at_mach(0.0, 0.0, false);
            let curve_wet = spec.predict_at_mach(0.0, 0.0, true);
            assert!(
                (st_spec.dry_thrust_kn as f64 - curve_dry).abs() < 1e-4,
                "static dry {:.4} kN != Mach 0 dry {:.4} kN",
                st_spec.dry_thrust_kn,
                curve_dry
            );
            assert!(
                (st_spec.wet_thrust_kn as f64 - curve_wet).abs() < 1e-4,
                "static wet {:.4} kN != Mach 0 wet {:.4} kN",
                st_spec.wet_thrust_kn,
                curve_wet
            );
            assert!(curve_wet >= curve_dry, "wet {curve_wet:.2} < dry {curve_dry:.2}");

            // Changing spool_rate must not alter steady-state thrust predictions.
            let faster = EngineSpec { spool_rate: 2.0, ..spec.clone() };
            assert!((faster.predict_at_mach(0.0, 0.0, false) - curve_dry).abs() < 1e-9);
            assert!((faster.predict_at_mach(0.0, 0.0, true) - curve_wet).abs() < 1e-9);
        }

        // Verify steady-state prediction matches a long-running simulation with ideal nozzle area.
        let spec = EngineSpec {
            has_fan: true,
            fan_size: SizeClass::Medium,
            bpr: 1.2,
            hp_comp_stages: 2,
            hp_turb_stages: 1,
            lp_turb_stages: 0,
            fuel_trim: 1.15,
            has_ab: true,
            ab_boost: 1.65,
            ..Default::default()
        };
        let mut st = EngineState { n1: 0.7, n2: 0.7, fuel_valve: 0.7, lit: true, egt_c: 650.0, nozzle_open: 0.58, ..Default::default() };
        let mut out = EngineOutput::default();
        for _ in 0..2400 {
            let area = ideal_nozzle_area(st.n2, st.ab_frac);
            out = st.step(&spec, &EngineInputs { throttle: spec.governed_fuel(1.0) / spec.fuel_trim, ignition: true, ab_throttle: 1.0, nozzle_area_cmd: area, ..Default::default() });
        }
        let pred_wet = spec.predict_at_mach(0.0, 0.0, true);
        assert!(
            ((out.thrust_n / 1000.0) - pred_wet).abs() < 0.05,
            "simulated steady wet {:.3} kN != predicted {:.3} kN",
            out.thrust_n / 1000.0,
            pred_wet
        );
    }
}
