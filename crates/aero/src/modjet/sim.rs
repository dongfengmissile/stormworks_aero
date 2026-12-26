//! Dual-spool Brayton-cycle modular jet engine simulation.
//!
//! Pure platform-independent physics for turbojets, low/high-bypass turbofans,
//! afterburners, free power turbines (PTO), thrust reversers, and 2D/3D/VTOL
//! thrust-vectoring nozzles.
//!
//! All engines run manual ECU fuel control and manual nozzle aperture control so
//! players can build their own FADEC/ECU microcontrollers via logic nodes.

use crate::marks::{JetIntakeType, JetNozzleMode, JetVectorMode};
use crate::modjet::catalog::SizeClass;
use crate::physics::model::atmosphere;

/// Status flag bits returned in `EngineOutput::flags` and the Lua ABI.
pub const FLAG_RUNNING: u32 = 1 << 0;
pub const FLAG_STARTING: u32 = 1 << 1;
pub const FLAG_AB_LIT: u32 = 1 << 2;
pub const FLAG_SURGING: u32 = 1 << 3;
pub const FLAG_OVERTEMP: u32 = 1 << 4;
pub const FLAG_FLAMEOUT: u32 = 1 << 5;
pub const FLAG_VALID: u32 = 1 << 6;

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
    pub has_reverser: bool,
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
            hp_comp_stages: 1,
            lp_comp_stages: 0,
            hp_avg_stage_pr: 2.2,
            lp_avg_stage_pr: 2.2,
            hp_high_pr: 0,
            lp_high_pr: 0,
            hp_turb_stages: 1,
            lp_turb_stages: 0,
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
            has_reverser: false,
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
    /// Manual nozzle aperture (`0..1`).
    pub nozzle_area_cmd: f64,
    /// Thrust reverser command (`0..1`), used when `NozzleMode::Reverser`.
    pub reverser_cmd: f64,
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
            reverser_cmd: 0.0,
            tvc_pitch: 0.0,
            tvc_yaw: 0.0,
            tvc_vtol: 0.0,
        }
    }
}

/// Persistent dynamic state of one running modular jet engine.
#[derive(Clone, Debug)]
pub struct EngineState {
    /// LP spool speed fraction (`0..1.08`).
    pub n1: f64,
    /// HP spool speed fraction (`0..1.08`).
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
    /// Latched flameout indicator (cleared on relight).
    pub flameout: bool,
    /// Smoothed thrust reverser deployment (`0..1`).
    pub reverser: f64,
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
            flameout: false,
            reverser: 0.0,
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
    /// Net total thrust (N); negative when thrust reverser is deployed.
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
    /// Exhaust heater temperature, °C.
    pub heater_temp_c: f64,
    /// Status flag bitmask (`FLAG_*`).
    pub flags: u32,
}

/// Intake total-pressure recovery `eta_r` as a function of Mach number and AoA.
pub fn intake_recovery(kind: JetIntakeType, mach: f64, aoa_rad: f64) -> (f64, f64) {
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
    ((base * (1.0 - aoa_loss)).clamp(0.25, 0.99), distortion)
}

impl EngineSpec {
    /// Effective HP compressor pressure ratio at 100% N2.
    pub fn hp_design_pr(&self) -> f64 {
        let stages = self.hp_comp_stages.min(4);
        if stages == 0 {
            return 1.0;
        }
        // Calibrate both shafts through the original 2.2 (standard) and 2.8 (high) ratings.
        let avg_stage = 2.15 + (self.hp_avg_stage_pr.clamp(1.5, 4.0) - 2.2) * (0.40 / 0.60);
        let eff_stages = match stages {
            1 => 1.25,
            2 => 2.15,
            3 => 2.85,
            _ => 3.35,
        };
        avg_stage.powf(eff_stages).clamp(2.2, 26.0)
    }

    /// Effective LP (fan + LP compressor) pressure ratio at 100% N1.
    pub fn lp_design_pr(&self) -> f64 {
        let fan_pr = if self.has_fan {
            (2.85 - 0.14 * self.bpr.clamp(0.3, 10.0)).clamp(1.45, 2.85)
        } else {
            1.0
        };
        let lp_stages = self.lp_comp_stages.min(3);
        let lp_pr = if lp_stages == 0 {
            1.0
        } else {
            let avg = 1.55 + (self.lp_avg_stage_pr.clamp(1.5, 4.0) - 2.2) * (0.25 / 0.60);
            avg.powf(lp_stages as f64 * 0.85)
        };
        (fan_pr * lp_pr).clamp(1.0, 5.0)
    }

    /// Overall design pressure ratio at sea-level static max dry.
    pub fn design_opr(&self) -> f64 {
        (self.hp_design_pr() * self.lp_design_pr()).clamp(1.0, 48.0)
    }

    /// Effective bypass ratio, accounting for fan size vs core size.
    pub fn effective_bpr(&self) -> f64 {
        if !self.has_fan {
            return 0.0;
        }
        let size_ratio = (self.fan_size.thrust_scale() / self.core_size.thrust_scale()).clamp(0.5, 3.0);
        let scaled = self.bpr.clamp(0.3, 10.0) * size_ratio.powf(0.25);
        scaled.clamp(0.3, 12.0)
    }

    /// Turbine-to-compressor matching factor (`0.55..=1.0`).
    pub fn turbine_match(&self) -> f64 {
        let total_comp = self.hp_comp_stages + self.lp_comp_stages;
        let total_turb = self.hp_turb_stages + self.lp_turb_stages;
        if total_turb == 0 {
            return 0.0;
        }
        let needed = (total_comp + 1) / 2;
        let mut factor = if total_turb >= needed {
            1.0
        } else {
            (0.65 + 0.35 * (total_turb as f64 / needed.max(1) as f64)).clamp(0.55, 1.0)
        };
        if self.hp_comp_stages > 0 && self.hp_turb_stages == 0 {
            factor *= 0.80;
        }
        if (self.has_fan || self.lp_comp_stages > 0) && self.lp_turb_stages == 0 {
            factor *= 0.82;
        }
        factor
    }

    /// Reference dry core thrust at SL static max power (Newtons), before bypass fan or PTO extraction.
    fn ref_core_thrust_n(&self) -> f64 {
        let size = self.core_size.thrust_scale();
        let opr = self.design_opr();
        // Base 3x3: 1-stage ~61 kN, 2-stage ~65 kN, 3-4 stages ~71-75 kN.
        let opr_gain = 0.86 + 0.15 * (opr / 3.5).max(0.5).ln().max(0.0);
        let intake_match = (self.intake_size.thrust_scale() / size).clamp(0.45, 1.15).powf(0.35);
        let duct_eff = (1.0 - self.duct_loss.clamp(0.0, 0.25)).max(0.70);
        71_000.0 * size * opr_gain * intake_match * duct_eff * self.turbine_match()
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
        let atmo = atmosphere(alt_m);
        let temp_k = atmo.temp.max(180.0);
        let ambient_c = temp_k - 273.15;

        let fuel_valve = self.fuel_trim.max(0.0);
        let lit = fuel_valve > 0.04;
        let windmill_n2 = (0.34 * (mach - 0.12).max(0.0)).min(0.45);
        let windmill_n1 = (0.48 * (mach - 0.08).max(0.0)).min(0.55);

        let n2 = if lit {
            let eff_fuel = fuel_valve.clamp(0.0, 1.35);
            let raw = 0.36 + 0.64 * eff_fuel.powf(0.62);
            raw.clamp(0.25, 1.06).max(windmill_n2)
        } else {
            windmill_n2
        }
        .clamp(0.0, 1.08);

        let lp_drive_eff = if self.lp_turb_stages > 0 { 1.0 } else { 0.84 };
        let n1_gas = if n2 > 0.15 {
            let g = ((n2 - 0.15) / 0.85).clamp(0.0, 1.15);
            (g.powf(1.55) * lp_drive_eff).clamp(0.0, 1.06)
        } else {
            0.0
        };
        let n1 = n1_gas.max(windmill_n1).clamp(0.0, 1.08);

        let use_wet = wet && self.has_ab && self.nozzle_count > 0 && lit;
        let ab_frac = if use_wet {
            let spool_t = ((n2 - 0.78) / 0.18).clamp(0.0, 1.0);
            let spool_gate = spool_t * spool_t * (3.0 - 2.0 * spool_t);
            let fuel_gate = ((fuel_valve - 0.45) / 0.40).clamp(0.0, 1.0);
            let ab_authority = spool_gate * fuel_gate;
            if ab_authority > 0.02 { ab_authority } else { 0.0 }
        } else {
            0.0
        };
        let area = ideal_nozzle_area(n2, ab_frac);

        let ram_t = 1.0 + 0.2 * mach * mach;
        let t_t2 = temp_k * ram_t;
        let pr_hp = 1.0 + (self.hp_design_pr() - 1.0) * n2.powf(2.35);
        let pr_lp = 1.0 + (self.lp_design_pr() - 1.0) * n1.powf(2.15);
        let opr = (pr_hp * pr_lp).clamp(1.0, 50.0);
        let t_t3 = t_t2 * (1.0 + (opr.powf(0.2857) - 1.0) / 0.84);
        let egt_c = if lit {
            let fuel_to_air = fuel_valve / n2.max(0.20);
            let comb_rise = 560.0 * fuel_to_air.powf(0.85);
            let ab_rise = 420.0 * ab_frac;
            ((t_t3 - 273.15) * 0.55 + comb_rise + ab_rise).clamp(ambient_c, 1650.0)
        } else {
            ambient_c + (t_t3 - temp_k) * 0.25
        };

        let mut st = EngineState {
            n1,
            n2,
            fuel_valve,
            ab_frac,
            ab_prime: if ab_frac > 0.0 { 1.0 } else { 0.0 },
            lit,
            egt_c,
            nozzle_open: area,
            ..Default::default()
        };
        let inp = EngineInputs {
            dt: 1.0 / 60.0,
            mach,
            alt_m,
            throttle: 1.0,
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
    /// Advance the engine simulation by `inp.dt` seconds.
    pub fn step(&mut self, spec: &EngineSpec, inp: &EngineInputs) -> EngineOutput {
        let dt = inp.dt.clamp(0.002, 0.05);
        let atmo = atmosphere(inp.alt_m);
        let temp_k = atmo.temp.max(180.0);
        let p0 = (atmo.rho * 287.058 * temp_k).max(500.0);
        let theta0 = temp_k / 288.15;
        let delta0 = p0 / 101_325.0;
        let ambient_c = temp_k - 273.15;

        if !spec.valid {
            self.n1 = (self.n1 - dt * 0.4).max(0.0);
            self.n2 = (self.n2 - dt * 0.4).max(0.0);
            self.ab_frac = 0.0;
            self.lit = false;
            self.egt_c += (ambient_c - self.egt_c) * (dt * 0.5).min(1.0);
            return EngineOutput {
                heater_temp_c: self.egt_c,
                ..Default::default()
            };
        }

        let mach = inp.mach.clamp(0.0, 5.0);
        let submerged = inp.submerged.clamp(0.0, 1.0);
        let (eta_r, aoa_distortion) = intake_recovery(spec.intake_type, mach, inp.aoa_rad);
        let bpr = spec.effective_bpr();
        let size = spec.core_size.thrust_scale();

        // Ram stagnation temperature and pressure.
        let ram_t = 1.0 + 0.2 * mach * mach;
        let t_t2 = temp_k * ram_t;
        let ram_p = ram_t.powf(3.5) * eta_r;

        // Manual starter engagement (electric compressor starter cranks N2 toward ~26%).
        let throttle = inp.throttle.clamp(0.0, 1.0);
        let wants_start = inp.starter && self.n2 < 0.45;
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

        // Manual igniter light-off & flameout logic.
        let has_fuel = inp.fuel_core_avail > 1e-6 && self.fuel_valve > 0.04;
        if !self.lit {
            if inp.ignition && has_fuel && self.n2 >= 0.12 && submerged < 0.2 {
                self.lit = true;
                self.flameout = false;
            }
        } else {
            let starved = !has_fuel;
            let sub_out = submerged > 0.25;
            let low_speed = self.n2 < 0.24 && !inp.ignition;
            let thermal_out = self.overtemp_s > 3.5;
            if starved || sub_out || low_speed || thermal_out {
                self.lit = false;
                if sub_out || thermal_out || (inp.fuel_core_avail <= 1e-6 && throttle > 0.05) {
                    self.flameout = true;
                }
            }
        }

        // Manual nozzle aperture tracking and physically meaningful choking backpressure.
        let target_area = inp.nozzle_area_cmd.clamp(0.10, 1.0);
        self.nozzle_open += (target_area - self.nozzle_open) * (dt * 3.5).min(1.0);

        let ideal_area = ideal_nozzle_area(self.n2, self.ab_frac);
        let choke = if spec.nozzle_count > 0 && spec.nozzle_mode != JetNozzleMode::Turboshaft {
            (ideal_area - 0.12 - self.nozzle_open).max(0.0)
        } else {
            0.0
        };
        let choke_penalty = if choke > 0.0 && self.n2 > 0.30 {
            (choke / 0.24) * (0.45 + 0.85 * self.n2)
        } else {
            0.0
        };
        let choke_egt_bump = if self.lit { choke * 380.0 * self.n2 } else { 0.0 };

        // Compressor surge margin.
        let fuel_surge_limit = 0.34 + 1.18 * self.n2 * self.n2;
        let overfuel_excess = if self.lit {
            (self.fuel_valve - fuel_surge_limit).max(0.0) * 1.45
        } else {
            0.0
        };
        let high_pr_sensitivity = 1.0 + 0.08 * (spec.hp_high_pr as f64);
        let water_penalty = submerged * 1.3;
        let raw_margin = 0.38
            - overfuel_excess * high_pr_sensitivity
            - choke_penalty
            - aoa_distortion * 0.55
            - water_penalty;
        let surge_margin = raw_margin.clamp(-0.5, 1.0);

        self.surge_cooldown = (self.surge_cooldown - dt).max(0.0);
        if surge_margin <= 0.0 && self.n2 > 0.28 {
            if self.surge_cooldown <= 0.0 {
                self.surge_event = self.surge_event.wrapping_add(1);
                self.surge_state = 1.0;
                self.surge_flash = 1.0;
                self.surge_cooldown = 0.65;
                self.n2 = (self.n2 - 0.10).max(0.15);
                self.n1 = (self.n1 - 0.08).max(0.05);
            }
        }
        self.surge_state = (self.surge_state - dt * 1.25).max(0.0);
        self.surge_flash = (self.surge_flash - dt * 2.85).max(0.0);

        // Actual core fuel burn (litres/s at SL static 100% dry ~ 0.56 * size_scale * OPR_eff).
        let opr_design = spec.design_opr();
        let opr_sfc_factor = (10.0 / opr_design.max(3.0)).powf(0.18).clamp(0.72, 1.18);
        let air_density_factor = (delta0 / theta0.sqrt()) * (0.35 + 0.65 * ram_p.powf(0.65));
        let base_fuel_lps = 0.56 * size * opr_sfc_factor * air_density_factor.clamp(0.04, 3.2);
        let desired_core_lps = if self.lit {
            base_fuel_lps * self.fuel_valve * (0.25 + 0.75 * self.n2)
        } else {
            0.0
        };
        let desired_core_l = desired_core_lps * dt;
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

        // HP spool (N2) dynamics.
        let spool_rate = spec.spool_rate.clamp(0.5, 2.0);
        let n2_tau = (0.80 + 0.85 * size.powf(0.32) + 0.20 * spec.hp_comp_stages.min(4) as f64)
            .clamp(0.75, 4.2) / spool_rate;
        let n2_target_comb = if self.lit {
            let eff_fuel = (self.fuel_valve * fuel_ratio).clamp(0.0, 1.35);
            // Maps fuel 0.18 -> idle ~0.55, fuel 1.0 -> 1.00, fuel 1.3 -> 1.05.
            let raw = 0.36 + 0.64 * eff_fuel.powf(0.62);
            (raw * (1.0 - 0.38 * self.surge_state)).clamp(0.25, 1.06)
        } else {
            0.0
        };
        let n2_starter = if starter_active { 0.26 } else { 0.0 };
        let n2_target = n2_target_comb.max(n2_starter).max(windmill_n2);
        let n2_rate = if n2_target > self.n2 {
            1.0 / n2_tau
        } else {
            (1.35 + 2.5 * submerged) / n2_tau
        };
        self.n2 = (self.n2 + (n2_target - self.n2) * (dt * n2_rate).min(1.0)).clamp(0.0, 1.08);

        // LP spool (N1) dynamics: driven by gas generator N2, inertia scales with BPR.
        let lp_drive_eff = if spec.lp_turb_stages > 0 { 1.0 } else { 0.84 };
        let n1_tau = (0.85 + 0.9 * size.powf(0.32) + 0.24 * bpr.sqrt()).clamp(0.8, 5.5) / spool_rate;
        let n1_target_gas = if self.n2 > 0.15 {
            let g = ((self.n2 - 0.15) / 0.85).clamp(0.0, 1.15);
            (g.powf(1.55) * lp_drive_eff * (1.0 - 0.35 * self.surge_state)).clamp(0.0, 1.06)
        } else {
            0.0
        };
        let n1_target = n1_target_gas.max(windmill_n1);
        let n1_rate = if n1_target > self.n1 {
            1.0 / n1_tau
        } else {
            (1.25 + 2.5 * submerged) / n1_tau
        };
        self.n1 = (self.n1 + (n1_target - self.n1) * (dt * n1_rate).min(1.0)).clamp(0.0, 1.08);

        // Instantaneous OPR and temperatures.
        let pr_hp = 1.0 + (spec.hp_design_pr() - 1.0) * self.n2.powf(2.35);
        let pr_lp = 1.0 + (spec.lp_design_pr() - 1.0) * self.n1.powf(2.15);
        let opr = (pr_hp * pr_lp).clamp(1.0, 50.0);
        let eta_c = 0.84;
        let t_t3 = t_t2 * (1.0 + (opr.powf(0.2857) - 1.0) / eta_c);

        // Exhaust gas temperature (EGT), including nozzle choking backpressure rise.
        let target_egt = if self.lit {
            let fuel_to_air = (self.fuel_valve * fuel_ratio) / self.n2.max(0.20);
            let comb_rise = 560.0 * fuel_to_air.powf(0.85) + 210.0 * self.surge_state + choke_egt_bump;
            let ab_rise = 420.0 * self.ab_frac;
            (t_t3 - 273.15) * 0.55 + comb_rise + ab_rise
        } else {
            ambient_c + (t_t3 - temp_k) * 0.25
        };
        let egt_tau = if self.lit { 0.85 } else { 3.5 };
        self.egt_c += (target_egt.clamp(ambient_c, 1650.0) - self.egt_c) * (dt / egt_tau).min(1.0);

        // Thermal derating / overtemp tracking on core turbine temperature.
        let core_egt = self.egt_c - 420.0 * self.ab_frac;
        let overtemp = core_egt > 1050.0;
        if overtemp {
            self.overtemp_s += dt * ((core_egt - 1050.0) / 150.0).clamp(0.2, 2.5);
        } else {
            self.overtemp_s = (self.overtemp_s - dt * 0.5).max(0.0);
        }
        let thermal_derate = if overtemp {
            (1.0 - (core_egt - 1050.0) / 600.0).clamp(0.65, 1.0)
        } else {
            1.0
        };

        // Afterburner logic: requires high core spool and core fuel flow, with a brief
        // manifold-fill ignition delay and staged ramp-up instead of instant full flame.
        let ab_cmd = inp.ab_throttle.clamp(0.0, 1.0);
        let spool_t = ((self.n2 - 0.78) / 0.18).clamp(0.0, 1.0);
        let spool_gate = spool_t * spool_t * (3.0 - 2.0 * spool_t);
        let fuel_gate = ((self.fuel_valve - 0.45) / 0.40).clamp(0.0, 1.0);
        let ab_authority = spool_gate * fuel_gate * (1.0 - 0.70 * self.surge_state).clamp(0.0, 1.0);
        let can_ab = spec.has_ab
            && spec.nozzle_count > 0
            && self.lit
            && ab_authority > 0.02
            && self.reverser < 0.05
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
            base_fuel_lps * 2.55 * boost_scale.clamp(0.5, 1.8) * self.ab_frac * self.n2
        } else {
            0.0
        };
        let desired_ab_l = desired_ab_lps * dt;
        let burned_ab_l = desired_ab_l.min(inp.fuel_ab_avail.max(0.0));
        if desired_ab_l > 1e-9 && burned_ab_l < desired_ab_l * 0.2 {
            self.ab_frac *= (burned_ab_l / desired_ab_l).clamp(0.0, 1.0);
        }

        // Thrust reverser deployment (interlocked with afterburner).
        let target_rev = if (spec.has_reverser || spec.nozzle_mode == JetNozzleMode::Reverser)
            && !spec.is_tvc
            && self.ab_frac < 0.05
        {
            inp.reverser_cmd.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.reverser += (target_rev - self.reverser) * (dt * 2.2).min(1.0);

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

        // Core & bypass thrust calculation.
        let ref_core = spec.ref_core_thrust_n();
        let density_ratio = atmo.rho / 1.225;
        let nozzle_supersonic = match spec.nozzle_mode {
            JetNozzleMode::VariableCd | JetNozzleMode::Reverser
                if !spec.is_tvc || spec.vec_mode != JetVectorMode::Vtol90 =>
            {
                1.0 + 0.36 * mach.min(2.6).powf(1.35)
            }
            JetNozzleMode::Convergent => {
                if mach <= 1.15 {
                    1.0 + 0.18 * mach
                } else {
                    (1.207 - 0.24 * (mach - 1.15)).clamp(0.55, 1.21)
                }
            }
            _ => 1.0 + 0.25 * mach.min(2.2),
        };
        // Manual area mismatch efficiency penalty (always active for non-turboshaft nozzles).
        let area_eff = if spec.nozzle_mode == JetNozzleMode::Turboshaft {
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
        let core_lapse = density_ratio.powf(0.75) * eta_r * nozzle_supersonic;
        let mut core_thrust_n =
            ref_core * spool_core * core_lapse * area_eff * thermal_derate * surge_mult;

        // Cold bypass fan thrust (scales with BPR and lapses at high Mach for high-BPR fans).
        let fan_thrust_n = if spec.has_fan && self.lit {
            let bpr_gain = 0.42 * bpr.powf(0.55);
            let m_knee = (1.65 - 0.10 * bpr.min(10.0)).clamp(0.70, 1.55);
            let fan_mach_lapse = if mach <= m_knee {
                1.0 - 0.22 * (mach / m_knee).powf(1.6)
            } else {
                (0.78 - 0.62 * (mach - m_knee)).clamp(0.05, 0.78)
            };
            ref_core
                * bpr_gain
                * self.n1.powf(2.85)
                * density_ratio.powf(0.80)
                * eta_r
                * fan_mach_lapse
                * surge_mult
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
                * surge_mult;
            let gov_cmd = inp.pto_gov_throttle.clamp(0.0, 1.0);
            let target_rps = if self.lit && self.n2 > 0.35 {
                spec.pto_gov_rps * (0.15 + 0.85 * gov_cmd) * spec.pto_gear_ratio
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

        // Afterburner boosts core gas stream (strong ram gain at supersonic speed).
        let ab_ram_bonus = 1.0 + 0.35 * mach.min(2.2);
        let ab_extra_n = if self.ab_frac > 0.005 && spec.nozzle_count > 0 {
            core_thrust_n * (spec.ab_boost - 1.0) * self.ab_frac * ab_ram_bonus
        } else {
            0.0
        };

        // Apply thrust reverser deflection (full deployment yields ~50% reverse thrust).
        let raw_thrust_n = dry_thrust_n + ab_extra_n;
        let thrust_n = if self.reverser > 0.005 {
            raw_thrust_n * (1.0 - 1.50 * self.reverser)
        } else {
            raw_thrust_n
        };

        // Airflow estimate (kg/s) and normalized dry fraction for VFX/audio.
        let airflow_kg_s = 42.0
            * size
            * (1.0 + 0.45 * bpr)
            * self.n1.max(self.n2 * 0.6)
            * density_ratio
            * (1.0 + 0.45 * mach)
            * eta_r;
        let max_ref_dry = (ref_core * (1.0 + 0.42 * bpr.powf(0.55))).max(1.0);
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
        let rpm_scale = match spec.core_size {
            SizeClass::Small => 1.35,
            SizeClass::Medium => 1.0,
            SizeClass::Large => 0.72,
        };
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
            heater_temp_c: self.egt_c,
            flags,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run_for(spec: &EngineSpec, st: &mut EngineState, inp: &EngineInputs, seconds: f64) -> EngineOutput {
        let steps = (seconds / inp.dt).round() as usize;
        let mut out = EngineOutput::default();
        for _ in 0..steps {
            out = st.step(spec, inp);
        }
        out
    }

    #[test]
    fn pressure_sliders_preserve_legacy_calibration_on_both_shafts() {
        let mut spec = EngineSpec { lp_comp_stages: 1, ..Default::default() };
        for (pr, hp, lp) in [(2.2, 2.15_f64, 1.55_f64), (2.8, 2.55, 1.80)] {
            spec.hp_avg_stage_pr = pr;
            spec.lp_avg_stage_pr = pr;
            assert!((spec.hp_design_pr() - hp.powf(1.25)).abs() < 1e-12);
            assert!((spec.lp_design_pr() - lp.powf(0.85)).abs() < 1e-12);
        }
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
            hp_comp_stages: 2,
            hp_turb_stages: 1,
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
            let f = 0.18 + 0.82 * (step as f64 / 300.0);
            st.step(&spec, &EngineInputs { throttle: f, nozzle_area_cmd: 0.58, ..Default::default() });
        }
        let out_dry = run_for(&spec, &mut st, &EngineInputs { throttle: 1.0, nozzle_area_cmd: 0.58, ..Default::default() }, 4.0);
        assert_eq!(st.surge_event, 0, "controlled manual ramp should not surge");
        let dry_kn = out_dry.thrust_n / 1000.0;
        assert!((55.0..=75.0).contains(&dry_kn), "3x3 dry thrust {dry_kn:.1} kN out of expected range");

        // Open nozzle to 1.0 and light afterburner: hits 95..125 kN wet range without surging.
        let out_wet = run_for(
            &spec,
            &mut st,
            &EngineInputs { throttle: 1.0, ab_throttle: 1.0, nozzle_area_cmd: 1.0, ..Default::default() },
            4.0,
        );
        let wet_kn = out_wet.thrust_n / 1000.0;
        assert!((95.0..=125.0).contains(&wet_kn), "3x3 wet thrust {wet_kn:.1} kN out of expected range");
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
            hp_comp_stages: 2,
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
    fn afterburner_requires_high_spool_and_ramps_gradually() {
        let spec = EngineSpec {
            core_size: SizeClass::Medium,
            hp_comp_stages: 2,
            hp_turb_stages: 1,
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
        let mut st_mil = EngineState { n1: 1.0, n2: 1.0, fuel_valve: 1.0, lit: true, nozzle_open: 1.0, ..Default::default() };
        let inp = EngineInputs { throttle: 1.0, ab_throttle: 1.0, nozzle_area_cmd: 1.0, ..Default::default() };
        let out_early = run_for(&spec, &mut st_mil, &inp, 0.20);
        assert!(out_early.ab_frac < 0.01, "AB should still be priming at 0.20 s, got {}", out_early.ab_frac);
        let out_ramp = run_for(&spec, &mut st_mil, &inp, 0.60);
        assert!(out_ramp.ab_frac > 0.15 && out_ramp.ab_frac < 0.60, "AB should ramp gradually at 0.80 s, got {}", out_ramp.ab_frac);
        let out_full = run_for(&spec, &mut st_mil, &inp, 2.50);
        assert!(out_full.ab_frac > 0.92, "AB should reach full power after ~3.3 s, got {}", out_full.ab_frac);
    }

    #[test]
    fn size_classes_match_stormworks_thrust_targets() {
        for (sz, dry_lo, dry_hi, wet_lo, wet_hi) in [
            (SizeClass::Small, 8.0, 12.0, 14.0, 19.0),
            (SizeClass::Medium, 55.0, 75.0, 95.0, 125.0),
            (SizeClass::Large, 145.0, 190.0, 240.0, 310.0),
        ] {
            let spec = EngineSpec {
                core_size: sz,
                intake_size: sz,
                hp_comp_stages: 2,
                hp_turb_stages: 1,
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
        let jet = EngineSpec { hp_comp_stages: 2, hp_turb_stages: 1, ..Default::default() };
        let fan = EngineSpec {
            has_fan: true,
            fan_size: SizeClass::Large,
            bpr: 6.0,
            hp_comp_stages: 2,
            hp_turb_stages: 1,
            lp_turb_stages: 1,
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
        let (pitot_m2, _) = intake_recovery(JetIntakeType::Pitot, 2.0, 0.0);
        let (cone_m2, _) = intake_recovery(JetIntakeType::ShockCone, 2.0, 0.0);
        let (ramp_m2, _) = intake_recovery(JetIntakeType::VariableRamp, 2.0, 0.0);
        let (dsi_m15, _) = intake_recovery(JetIntakeType::Dsi, 1.5, 0.0);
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
    fn thrust_reverser_produces_negative_thrust() {
        let spec = EngineSpec {
            nozzle_mode: JetNozzleMode::Reverser,
            hp_comp_stages: 2,
            hp_turb_stages: 1,
            ..Default::default()
        };
        let mut st = EngineState { n1: 1.0, n2: 1.0, fuel_valve: 1.0, lit: true, nozzle_open: 0.58, ..Default::default() };
        let fwd = run_for(&spec, &mut st, &EngineInputs { throttle: 1.0, ignition: true, nozzle_area_cmd: 0.58, reverser_cmd: 0.0, ..Default::default() }, 1.0);
        let rev = run_for(&spec, &mut st, &EngineInputs { throttle: 1.0, ignition: true, nozzle_area_cmd: 0.58, reverser_cmd: 1.0, ..Default::default() }, 3.0);
        assert!(fwd.thrust_n > 50_000.0);
        assert!(rev.thrust_n < -20_000.0, "reverser should reverse thrust: {}", rev.thrust_n);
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
                hp_comp_stages: 3,
                hp_avg_stage_pr: 3.4,
                hp_turb_stages: 1,
                fuel_trim: 1.25,
                spool_rate: 0.5,
                has_ab: true,
                ab_boost: 1.75,
                ..Default::default()
            },
            EngineSpec {
                hp_comp_stages: 2,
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
                bpr: 5.0,
                hp_comp_stages: 2,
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
            out = st.step(&spec, &EngineInputs { throttle: 1.0, ignition: true, ab_throttle: 1.0, nozzle_area_cmd: area, ..Default::default() });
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
