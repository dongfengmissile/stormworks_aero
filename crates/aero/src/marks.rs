//! Designations stored on the components themselves: the `aero` attribute on each `<c>` of the
//! vehicle XML, and in memory a table keyed by component pointer. Marks follow their part through
//! save/load, copy/paste and undo, wherever it ends up.

pub use stormworks_core::marks::GEN;
use stormworks_core::marks as raw;

use crate::modjet::catalog::SizeClass;
use crate::physics::model::{Designations, Switches};
use crate::physics::prop::Hub;
use crate::vehicle::Comp;
use crate::physics::wing::{aerofoil_index, FoilKind, Role, AEROFOILS};

/// One component's marks. Vehicle-wide defaults ride on the vehicle's first component.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mark {
    pub wing: bool,
    /// Separate wing number (`s` is wing 1, `s:<n>` wing n).
    pub split: Option<u32>,
    pub role: Option<Role>,
    pub foil: Option<usize>,
    pub default_foil: Option<usize>,
    pub default_fin: Option<usize>,
    pub sw: Switches,
    /// Propeller/rotor blade width, x the part's own (`BLADE_WIDTH_RANGE`).
    pub blade_width: Option<f32>,
    /// Rotor mast tilt, degrees (`MAST_TILT_RANGE`; a tail rotor's cant, `TAIL_CANT_RANGE`): + leans
    /// the shaft toward the part's +z, the way forward cyclic tilts the disc.
    pub mast_tilt: Option<f32>,
    /// Rotor hub type (None: auto).
    pub hub: Option<Hub>,
    /// Tail rotor head (None: by blade count, `TailStyle::of`).
    pub tail: Option<TailStyle>,
    /// Rotor blade stiffness, x a typical blade's (`BLADE_STIFFNESS_RANGE`).
    pub blade_stiffness: Option<f32>,
    /// Rotor lag damping, x the hub's own (`LAG_DAMPING_RANGE`).
    pub lag_damping: Option<f32>,
    /// Vehicle wing stiffness, x the default (`FLEX_STIFFNESS_RANGE`).
    pub flex_stiffness: Option<f32>,
    /// Aircraft Propeller look and mounting (None: all defaults).
    pub prop: Option<PropStyle>,
    /// Modular jet part settings (None: all defaults).
    pub jet: Option<JetMark>,
    /// A player spawned the vehicle (set by the host on each body's first part as it spawns).
    /// Not a designation: a vehicle with only this still has its wings found automatically.
    pub player: bool,
    /// Tokens this version does not know (a newer plugin's, or the mechanisms plugin's joint
    /// settings in older files), written back unchanged.
    pub other: Vec<String>,
}

/// The vanilla Aircraft Propeller (vehicle XML `d`), the only part whose Blade Pitch setting the
/// plugin owns. Exact match: boat propellers, the tail rotor and workshop props stay vanilla.
pub fn aircraft_propeller(name: &str) -> bool {
    name == "aircraft_propeller"
}

/// The vanilla tail rotor: flown as a small rotor with a symmetric pitch range, not a propeller.
pub fn tail_rotor(name: &str) -> bool {
    name == "tail_rotor"
}

/// A choice with a token for the marks and a label for the part panel; the first is the default.
macro_rules! choice {
    ($(#[$m:meta])* $name:ident { $($v:ident = $tok:literal, $label:literal;)+ }) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum $name { $($v),+ }
        impl $name {
            pub const ALL: &'static [$name] = &[$($name::$v),+];
            pub fn token(self) -> &'static str { match self { $($name::$v => $tok),+ } }
            pub fn label(self) -> &'static str { match self { $($name::$v => $label),+ } }
            pub fn parse(s: &str) -> Option<$name> { Self::ALL.iter().copied().find(|v| v.token() == s) }
            pub fn index(self) -> usize { Self::ALL.iter().position(|&v| v == self).unwrap_or(0) }
        }
        impl Default for $name {
            fn default() -> Self { Self::ALL[0] }
        }
    };
}

choice! {
    /// Aircraft Propeller blade planform (drawn only; the flight model's blade is the same).
    BladeShape { Tapered = "tapered", "Tapered"; Paddle = "paddle", "Paddle"; Scimitar = "scimitar", "Scimitar"; Straight = "straight", "Straight"; }
}
choice! {
    /// Spinner shape; a pass-through one is a flat-topped octagon whose front power connection
    /// drives a propeller stacked on it.
    SpinnerShape { Bullet = "bullet", "Rounded"; Cone = "cone", "Pointy"; Blunt = "blunt", "Blunt"; PassThrough = "pass", "Pass-through"; }
}
choice! {
    /// Compact: the whole head a block back, its spinner from the part's back face. Full: the
    /// head at the game's height, its spinner reaching back over the part's block.
    SpinnerMount { Compact = "compact", "Compact"; Full = "full", "Full"; }
}
choice! {
    /// Tail rotor head: teetering and scissor heads fix the blade count.
    TailStyle { Teetering = "teeter", "Teetering"; Scissor = "scissor", "Scissor"; Crossbeam = "crossbeam", "Crossbeam"; Articulated = "articulated", "Articulated"; }
}

impl TailStyle {
    /// A tail rotor's head: its setting, else by blade count.
    pub fn of(setting: Option<TailStyle>, blades: u32) -> TailStyle {
        setting.unwrap_or(match blades {
            2 => TailStyle::Teetering,
            4 => TailStyle::Crossbeam,
            _ => TailStyle::Articulated,
        })
    }

    /// The blade count the head is built for, if it fixes one.
    pub fn locked_blades(self) -> Option<u32> {
        match self {
            TailStyle::Teetering => Some(2),
            TailStyle::Scissor => Some(4),
            TailStyle::Crossbeam | TailStyle::Articulated => None,
        }
    }
}

choice! {
    SpinnerPaint { Plain = "plain", "Plain"; Spiral = "spiral", "Spiral"; Quartered = "quartered", "Quartered"; Halves = "halves", "Two-tone"; Band = "band", "Tip band"; }
}

/// Spinner size, whole blocks; thrust line offsets, degrees either way.
pub const SPINNER_BLOCKS: (u16, u16) = (1, 3);
pub const THRUST_OFFSET_MAX: f32 = 5.0;

/// An Aircraft Propeller's look and mounting (`aircraft_propeller` parts only).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PropStyle {
    pub blade: BladeShape,
    pub spinner: SpinnerShape,
    /// Spinner size across its flats, blocks.
    pub spinner_size: u16,
    pub mount: SpinnerMount,
    pub paint: SpinnerPaint,
    /// Thrust line, tenths of a degree: the spinner turned toward the vehicle's right (`side`)
    /// and down (`down`).
    pub side: i16,
    pub down: i16,
}

impl Default for PropStyle {
    fn default() -> Self {
        PropStyle { blade: BladeShape::default(), spinner: SpinnerShape::default(), spinner_size: 1, mount: SpinnerMount::default(), paint: SpinnerPaint::default(), side: 0, down: 0 }
    }
}

impl PropStyle {
    /// What changes the drawn meshes (not the thrust line or the port).
    pub fn look(self) -> PropStyle {
        PropStyle { side: 0, down: 0, ..self }
    }
    /// A front power connection drives a propeller stacked on it.
    pub fn pass(self) -> bool {
        self.spinner == SpinnerShape::PassThrough
    }

    fn tokens(&self, t: &mut Vec<String>) {
        let d = PropStyle::default();
        let deg = |v: i16| format!("{}", v as f32 / 10.0);
        if self.blade != d.blade {
            t.push(format!("pb:{}", self.blade.token()));
        }
        if self.spinner != d.spinner {
            t.push(format!("sp:{}", self.spinner.token()));
        }
        if self.spinner_size != d.spinner_size {
            t.push(format!("sd:{}", self.spinner_size));
        }
        if self.mount != d.mount {
            t.push(format!("sm:{}", self.mount.token()));
        }
        if self.paint != d.paint {
            t.push(format!("spt:{}", self.paint.token()));
        }
        if self.side != 0 {
            t.push(format!("st:{}", deg(self.side)));
        }
        if self.down != 0 {
            t.push(format!("dt:{}", deg(self.down)));
        }
    }

    /// One token into `self`; false if it is not one of these.
    fn parse_token(&mut self, k: &str, v: Option<&str>) -> bool {
        let deg = |v: &str| v.parse::<f32>().ok().filter(|d| d.is_finite()).map(|d| (d.clamp(-THRUST_OFFSET_MAX, THRUST_OFFSET_MAX) * 10.0).round() as i16);
        match (k, v) {
            ("pb", Some(v)) if BladeShape::parse(v).is_some() => self.blade = BladeShape::parse(v).unwrap_or_default(),
            ("sp", Some(v)) if SpinnerShape::parse(v).is_some() => self.spinner = SpinnerShape::parse(v).unwrap_or_default(),
            ("sm", Some(v)) if SpinnerMount::parse(v).is_some() => self.mount = SpinnerMount::parse(v).unwrap_or_default(),
            ("spt", Some(v)) if SpinnerPaint::parse(v).is_some() => self.paint = SpinnerPaint::parse(v).unwrap_or_default(),
            ("sd", Some(v)) if v.parse::<u16>().is_ok() => self.spinner_size = v.parse::<u16>().unwrap_or(1).clamp(SPINNER_BLOCKS.0, SPINNER_BLOCKS.1),
            ("st", Some(v)) if deg(v).is_some() => self.side = deg(v).unwrap_or(0),
            ("dt", Some(v)) if deg(v).is_some() => self.down = deg(v).unwrap_or(0),
            _ => return false,
        }
        true
    }
}

/// Blade width multiplier range.
pub const BLADE_WIDTH_RANGE: (f32, f32) = (0.25, 2.0);

// --- Modular jet part configuration (`aj_*` parts).

choice! {
    /// Modular jet intake aerodynamic & visual style (`aj_intake_*`).
    JetIntakeType {
        Pitot = "pitot", "Pitot";
        ShockCone = "cone", "Shock Cone";
        VariableRamp = "ramp", "Variable Ramp";
        Dsi = "dsi", "DSI";
        Airliner = "airliner", "Airliner Lip";
        Industrial = "industrial", "Industrial Bellmouth";
    }
}
choice! {
    /// Selectable exhaust nozzle visual/functional style (`aj_nozzle_var_*`).
    JetNozzleStyle {
        Plain = "plain", "Plain Convergent";
        Plug = "plug", "Concentric Core + Plug";
        Chevron = "chevron", "Chevron Cowl";
        Industrial = "industrial", "Industrial Exhaust";
        F100 = "f100", "P&W F100 (Bare)";
        F100Feathered = "f100f", "P&W F100 (Feathered)";
        F110 = "f110", "GE F110";
        F404 = "f404", "GE F404/F414";
        Tf30 = "tf30", "P&W TF30";
        Ej200 = "ej200", "Eurojet EJ200";
        J79 = "j79", "GE J79";
        Rd33 = "rd33", "Klimov RD-33";
        R25 = "r25", "Tumansky R-25 / R-13";
        D30f6 = "d30f6", "Soloviev D-30F6";
    }
}
choice! {
    /// Selectable thrust-vectoring nozzle visual/functional style (`aj_nozzle_tvc_*`).
    JetTvcStyle {
        Al31 = "al31", "Saturn AL-31F/FP (3D)";
        F119 = "f119", "P&W F119 (2D)";
        F135 = "f135", "P&W F135 (Stealth)";
        Iz30 = "iz30", "AL-41F1S / Izdeliye 30 (3D)";
        Gimbal = "gimbal", "Industrial Gimbal";
    }
}

macro_rules! sized_styles {
    ($style:ident, $($size:ident => [$($choice:ident),+]),+) => {
        impl $style {
            pub const fn for_size(size: SizeClass) -> &'static [Self] {
                match size {
                    $(SizeClass::$size => &[$(Self::$choice),+],)+
                    _ => Self::ALL,
                }
            }

            pub fn clamp_for_size(self, size: SizeClass) -> Self {
                let styles = Self::for_size(size);
                if styles.contains(&self) { self } else { styles[0] }
            }
        }
    };
}

sized_styles!(JetIntakeType,
    Small => [Pitot, Airliner, Industrial],
    Huge => [Airliner, Industrial, Pitot],
    Wide => [Airliner, Industrial, Pitot],
    Jumbo => [Airliner, Industrial, Pitot],
    Mega => [Airliner, Industrial, Pitot]
);
sized_styles!(JetNozzleStyle, Small => [Plain, Plug, Industrial]);
sized_styles!(JetTvcStyle, Small => [Gimbal]);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JetNozzleMode {
    VariableCd,
    Convergent,
    Turboshaft,
}

impl JetNozzleStyle {
    pub const fn mode(self) -> JetNozzleMode {
        match self {
            Self::Plain | Self::Plug | Self::Chevron => JetNozzleMode::Convergent,
            Self::Industrial => JetNozzleMode::Turboshaft,
            Self::F100 | Self::F100Feathered | Self::F110 | Self::F404 | Self::Tf30
            | Self::Ej200 | Self::J79 | Self::Rd33 | Self::R25 | Self::D30f6 => JetNozzleMode::VariableCd,
        }
    }

    /// Whether the nozzle follows the Nozzle Area input.
    pub const fn has_variable_area(self) -> bool {
        matches!(self.mode(), JetNozzleMode::VariableCd)
    }
}

impl JetTvcStyle {
    pub const fn is_2d(self) -> bool {
        matches!(self, JetTvcStyle::F119)
    }

    pub const fn allow_vtol(self) -> bool {
        matches!(self, Self::F135 | Self::Gimbal)
    }

    /// Whether the nozzle follows the Nozzle Area input.
    pub const fn has_variable_area(self) -> bool {
        !matches!(self, Self::Gimbal)
    }

    pub const fn default_vec_mode(self) -> JetVectorMode {
        match self {
            JetTvcStyle::Al31 | JetTvcStyle::Iz30 => JetVectorMode::Full3D,
            JetTvcStyle::F119 => JetVectorMode::Pitch2D,
            JetTvcStyle::F135 | JetTvcStyle::Gimbal => JetVectorMode::Vtol90,
        }
    }
}
choice! {
    /// Compressor / turbine drive shaft assignment.
    JetSpool { Hp = "hp", "Core Shaft"; Lp = "lp", "Fan Shaft"; }
}
impl JetSpool {
    pub fn comp_label(self) -> &'static str {
        match self {
            JetSpool::Hp => "High Pressure",
            JetSpool::Lp => "Low Pressure",
        }
    }
}
choice! {
    /// Afterburner exhaust flame colour palette.
    JetPlumeStyle { FighterBlue = "blue", "Fighter Blue"; BrightAmber = "amber", "Bright Amber"; LowVis = "lowvis", "Low-Vis"; WhiteBlue = "whiteblue", "Ice White-Blue"; }
}
choice! {
    /// Thrust-vectoring nozzle gimbal mode.
    JetVectorMode { Pitch2D = "2d", "Pitch Only"; Full3D = "3d", "Pitch + Yaw"; Vtol90 = "vtol", "VTOL Hover (90 deg)"; }
}

pub const JET_BPR_RANGE: (f32, f32) = (0.3, 3.0);
pub const JET_HP_STAGES_RANGE: (u8, u8) = (1, 12);
pub const JET_LP_STAGES_RANGE: (u8, u8) = (1, 6);
pub const JET_TURB_STAGES_RANGE: (u8, u8) = (1, 6);
pub const JET_STAGE_PR_RANGE: (f32, f32) = (1.15, 1.45);
pub const JET_SPOOL_RATE_RANGE: (f32, f32) = (0.5, 2.0);
pub const JET_PLUME_SCALE_RANGE: (f32, f32) = (0.5, 1.75);
pub const JET_FUEL_TRIM_RANGE: (f32, f32) = (0.7, 1.3);
pub const JET_GEAR_RANGE: (f32, f32) = (0.25, 4.0);
pub const JET_GOV_RPS_RANGE: (f32, f32) = (5.0, 60.0);
pub const JET_REHEAT_RANGE: (f32, f32) = (1.3, 2.0);
pub const JET_MAX_ANGLE_RANGE: (f32, f32) = (10.0, 25.0);
pub const JET_NOZZLE_OFFSET_RANGE: (f32, f32) = (-0.5, 0.5);
pub const JET_NOZZLE_OFFSET_STEP: f32 = 0.125;
pub const JET_NOZZLE_CANT_RANGE: (f32, f32) = (-15.0, 15.0);

/// Per-component Select-menu settings for modular jet parts (`aj_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JetMark {
    /// None selects the first allowed style for this intake's size.
    pub intake: Option<JetIntakeType>,
    /// Internal fan bypass ratio in tenths (`3..=30` -> `0.3..=3.0`); ignored when fan > core.
    pub bpr_x10: u16,
    /// Compressor type / turbine shaft assignment (`Hp` High Pressure / Core Shaft, `Lp` Low Pressure / Fan Shaft).
    pub spool: JetSpool,
    /// Axial stages on this compressor block (`1..=12` HP, `1..=6` LP, default `4`).
    pub comp_stages: u8,
    /// Axial stages on this turbine block (`1..=6`, default `2`).
    pub turb_stages: u8,
    /// Per-stage compressor pressure ratio in hundredths (`115..=145` -> `1.15..=1.45`).
    pub stage_pr_x100: u16,
    /// Combustor fuel trim in hundredths (`70..=130` -> `0.70..=1.30`).
    pub fuel_trim_x100: u16,
    pub spool_rate_x100: u16,
    /// PTO gear ratio in hundredths (`25..=400` -> `0.25..=4.00`).
    pub gear_x100: u16,
    /// PTO governor target RPS (`5..=60`).
    pub gov_rps: u16,
    /// Afterburner thrust boost multiplier in hundredths (`130..=200` -> `1.30..=2.00`).
    pub reheat_x100: u16,
    pub plume: JetPlumeStyle,
    pub plume_scale_x100: u16,
    /// Exhaust nozzle style (`aj_nozzle_var_*`).
    pub nozzle_style: JetNozzleStyle,
    /// Vectoring nozzle style (`aj_nozzle_tvc_*`).
    pub tvc_style: JetTvcStyle,
    /// TVC vector mode override (`None` uses the chosen TVC style's default).
    pub vec_mode: Option<JetVectorMode>,
    /// Max thrust-vectoring deflection angle in degrees (`10..=25`).
    pub max_angle: u16,
    /// Upward nozzle width scale steps (`0` = base, `1` = +1 block, `2` = +2 blocks on 5x5).
    pub nozzle_size_extra: u8,
    /// Nozzle fine offset in 0.125 m (half-block) steps (`-4..=4` -> `-0.500..=0.500 m`).
    pub nozzle_off_x: i8,
    pub nozzle_off_y: i8,
    pub nozzle_off_z: i8,
    /// Nozzle cant angles in 0.5 deg steps (`-30..=30` -> `-15.0..=15.0 deg`).
    pub nozzle_cant_p: i8,
    pub nozzle_cant_y: i8,
    /// Flex Duct option to hide the rendered bellows tunnel (`false` = show tunnel).
    pub hide_tunnel: bool,
    /// Nozzle interior bulkhead override (`None` = auto when offset/canted/scaled).
    pub nozzle_cap: Option<bool>,
}

impl Default for JetMark {
    fn default() -> Self {
        Self {
            intake: None,
            bpr_x10: 10,
            spool: JetSpool::Hp,
            comp_stages: 4,
            turb_stages: 2,
            stage_pr_x100: 126,
            spool_rate_x100: 100,
            fuel_trim_x100: 100,
            gear_x100: 100,
            gov_rps: 20,
            reheat_x100: 160,
            plume: JetPlumeStyle::FighterBlue,
            plume_scale_x100: 100,
            nozzle_style: JetNozzleStyle::Plain,
            tvc_style: JetTvcStyle::Al31,
            vec_mode: None,
            max_angle: 20,
            nozzle_size_extra: 0,
            nozzle_off_x: 0,
            nozzle_off_y: 0,
            nozzle_off_z: 0,
            nozzle_cant_p: 0,
            nozzle_cant_y: 0,
            hide_tunnel: false,
            nozzle_cap: None,
        }
    }
}

impl JetMark {
    pub fn intake_for_size(self, size: SizeClass) -> JetIntakeType {
        self.intake.map_or(JetIntakeType::for_size(size)[0], |style| style.clamp_for_size(size))
    }

    pub fn bpr(self) -> f32 {
        self.bpr_x10 as f32 / 10.0
    }
    pub fn set_bpr(&mut self, v: f32) {
        self.bpr_x10 = (v.clamp(JET_BPR_RANGE.0, JET_BPR_RANGE.1) * 10.0).round() as u16;
    }
    pub fn comp_stages_range(self) -> (u8, u8) {
        match self.spool {
            JetSpool::Hp => JET_HP_STAGES_RANGE,
            JetSpool::Lp => JET_LP_STAGES_RANGE,
        }
    }
    pub fn comp_stages(self) -> u8 {
        let (lo, hi) = self.comp_stages_range();
        self.comp_stages.clamp(lo, hi)
    }
    pub fn set_comp_stages(&mut self, v: f32) {
        let (lo, hi) = self.comp_stages_range();
        self.comp_stages = (v.round() as i32).clamp(lo as i32, hi as i32) as u8;
    }
    pub fn set_comp_spool(&mut self, spool: JetSpool) {
        self.spool = spool;
        self.comp_stages = self.comp_stages();
    }
    pub fn turb_stages(self) -> u8 {
        self.turb_stages.clamp(JET_TURB_STAGES_RANGE.0, JET_TURB_STAGES_RANGE.1)
    }
    pub fn set_turb_stages(&mut self, v: f32) {
        let (lo, hi) = JET_TURB_STAGES_RANGE;
        self.turb_stages = (v.round() as i32).clamp(lo as i32, hi as i32) as u8;
    }
    pub fn stage_pr(self) -> f32 {
        self.stage_pr_x100 as f32 / 100.0
    }
    pub fn set_stage_pr(&mut self, v: f32) {
        self.stage_pr_x100 = (v.clamp(JET_STAGE_PR_RANGE.0, JET_STAGE_PR_RANGE.1) * 100.0).round() as u16;
    }
    pub fn spool_rate(self) -> f32 {
        self.spool_rate_x100 as f32 / 100.0
    }
    pub fn set_spool_rate(&mut self, v: f32) {
        self.spool_rate_x100 = (v.clamp(JET_SPOOL_RATE_RANGE.0, JET_SPOOL_RATE_RANGE.1) * 10.0).round() as u16 * 10;
    }
    pub fn plume_scale(self) -> f32 {
        self.plume_scale_x100 as f32 / 100.0
    }
    pub fn set_plume_scale(&mut self, v: f32) {
        self.plume_scale_x100 = (v.clamp(JET_PLUME_SCALE_RANGE.0, JET_PLUME_SCALE_RANGE.1) * 20.0).round() as u16 * 5;
    }
    pub fn fuel_trim(self) -> f32 {
        self.fuel_trim_x100 as f32 / 100.0
    }
    pub fn set_fuel_trim(&mut self, v: f32) {
        self.fuel_trim_x100 = (v.clamp(JET_FUEL_TRIM_RANGE.0, JET_FUEL_TRIM_RANGE.1) * 100.0).round() as u16;
    }
    pub fn gear_ratio(self) -> f32 {
        self.gear_x100 as f32 / 100.0
    }
    pub fn set_gear_ratio(&mut self, v: f32) {
        self.gear_x100 = (v.clamp(JET_GEAR_RANGE.0, JET_GEAR_RANGE.1) * 100.0).round() as u16;
    }
    pub fn gov_rps_f32(self) -> f32 {
        self.gov_rps as f32
    }
    pub fn set_gov_rps(&mut self, v: f32) {
        self.gov_rps = v.clamp(JET_GOV_RPS_RANGE.0, JET_GOV_RPS_RANGE.1).round() as u16;
    }
    pub fn reheat_boost(self) -> f32 {
        self.reheat_x100 as f32 / 100.0
    }
    pub fn set_reheat_boost(&mut self, v: f32) {
        self.reheat_x100 = (v.clamp(JET_REHEAT_RANGE.0, JET_REHEAT_RANGE.1) * 100.0).round() as u16;
    }
    pub fn max_angle_deg(self) -> f32 {
        self.max_angle as f32
    }
    pub fn set_max_angle(&mut self, v: f32) {
        self.max_angle = v.clamp(JET_MAX_ANGLE_RANGE.0, JET_MAX_ANGLE_RANGE.1).round() as u16;
    }
    pub fn set_nozzle_size_extra(&mut self, v: u8) {
        self.nozzle_size_extra = v.min(2);
    }
    /// True when the nozzle is offset, canted, or scaled away from its upstream mount face.
    pub fn nozzle_is_displaced(self) -> bool {
        self.nozzle_size_extra != 0
            || self.nozzle_off_x != 0
            || self.nozzle_off_y != 0
            || self.nozzle_off_z != 0
            || self.nozzle_cant_p != 0
            || self.nozzle_cant_y != 0
    }
    /// Whether the nozzle interior bulkhead should be rendered (`None` defaults to displaced).
    pub fn nozzle_cap_enabled(self) -> bool {
        self.nozzle_cap.unwrap_or_else(|| self.nozzle_is_displaced())
    }
    pub fn nozzle_offset_m(self) -> [f32; 3] {
        [
            self.nozzle_off_x as f32 * JET_NOZZLE_OFFSET_STEP,
            self.nozzle_off_y as f32 * JET_NOZZLE_OFFSET_STEP,
            self.nozzle_off_z as f32 * JET_NOZZLE_OFFSET_STEP,
        ]
    }
    fn quant_offset(v: f32) -> i8 {
        (v.clamp(JET_NOZZLE_OFFSET_RANGE.0, JET_NOZZLE_OFFSET_RANGE.1) / JET_NOZZLE_OFFSET_STEP).round() as i8
    }
    pub fn set_nozzle_off_x(&mut self, v: f32) {
        self.nozzle_off_x = Self::quant_offset(v);
    }
    pub fn set_nozzle_off_y(&mut self, v: f32) {
        self.nozzle_off_y = Self::quant_offset(v);
    }
    pub fn set_nozzle_off_z(&mut self, v: f32) {
        self.nozzle_off_z = Self::quant_offset(v);
    }
    pub fn nozzle_cant_pitch_deg(self) -> f32 {
        self.nozzle_cant_p as f32 * 0.5
    }
    pub fn nozzle_cant_yaw_deg(self) -> f32 {
        self.nozzle_cant_y as f32 * 0.5
    }
    fn quant_cant(v: f32) -> i8 {
        (v.clamp(JET_NOZZLE_CANT_RANGE.0, JET_NOZZLE_CANT_RANGE.1) * 2.0).round() as i8
    }
    pub fn set_nozzle_cant_pitch(&mut self, v: f32) {
        self.nozzle_cant_p = Self::quant_cant(v);
    }
    pub fn set_nozzle_cant_yaw(&mut self, v: f32) {
        self.nozzle_cant_y = Self::quant_cant(v);
    }

    fn tokens(&self, t: &mut Vec<String>) {
        let d = JetMark::default();
        if let Some(intake) = self.intake {
            t.push(format!("ji:{}", intake.token()));
        }
        if self.bpr_x10 != d.bpr_x10 {
            t.push(format!("jb:{:.1}", self.bpr()));
        }
        if self.spool != d.spool {
            t.push(format!("jsp:{}", self.spool.token()));
        }
        if self.comp_stages != d.comp_stages {
            t.push(format!("jcs:{}", self.comp_stages()));
        }
        if self.turb_stages != d.turb_stages {
            t.push(format!("jtb:{}", self.turb_stages()));
        }
        if self.stage_pr_x100 != d.stage_pr_x100 {
            t.push(format!("jsl:{:.2}", self.stage_pr()));
        }
        if self.spool_rate_x100 != d.spool_rate_x100 {
            t.push(format!("jsr:{:.1}", self.spool_rate()));
        }
        if self.fuel_trim_x100 != d.fuel_trim_x100 {
            t.push(format!("jft:{:.2}", self.fuel_trim()));
        }
        if self.gear_x100 != d.gear_x100 {
            t.push(format!("jg:{:.2}", self.gear_ratio()));
        }
        if self.gov_rps != d.gov_rps {
            t.push(format!("jgr:{}", self.gov_rps));
        }
        if self.reheat_x100 != d.reheat_x100 {
            t.push(format!("jrb:{:.2}", self.reheat_boost()));
        }
        if self.plume != d.plume {
            t.push(format!("jpl:{}", self.plume.token()));
        }
        if self.plume_scale_x100 != d.plume_scale_x100 {
            t.push(format!("jps:{:.2}", self.plume_scale()));
        }
        if self.nozzle_style != d.nozzle_style {
            t.push(format!("jns:{}", self.nozzle_style.token()));
        }
        if self.tvc_style != d.tvc_style {
            t.push(format!("jts:{}", self.tvc_style.token()));
        }
        if let Some(vm) = self.vec_mode {
            t.push(format!("jvm:{}", vm.token()));
        }
        if self.max_angle != d.max_angle {
            t.push(format!("jma:{}", self.max_angle));
        }
        if self.nozzle_size_extra != 0 {
            t.push(format!("jnx:{}", self.nozzle_size_extra));
        }
        if self.nozzle_off_x != 0 {
            t.push(format!("jox:{:.3}", self.nozzle_offset_m()[0]));
        }
        if self.nozzle_off_y != 0 {
            t.push(format!("joy:{:.3}", self.nozzle_offset_m()[1]));
        }
        if self.nozzle_off_z != 0 {
            t.push(format!("joz:{:.3}", self.nozzle_offset_m()[2]));
        }
        if self.nozzle_cant_p != 0 {
            t.push(format!("jcp:{:.1}", self.nozzle_cant_pitch_deg()));
        }
        if self.nozzle_cant_y != 0 {
            t.push(format!("jcy:{:.1}", self.nozzle_cant_yaw_deg()));
        }
        if self.hide_tunnel {
            t.push("jht:1".into());
        }
        if let Some(cap) = self.nozzle_cap {
            t.push(if cap { "jnc:1".into() } else { "jnc:0".into() });
        }
    }

    fn parse_token(&mut self, k: &str, v: Option<&str>) -> bool {
        let f = |s: &str| s.parse::<f32>().ok().filter(|x| x.is_finite());
        match (k, v) {
            // Drop retired FADEC, auto-area and nozzle override tokens from older saves.
            ("jc" | "jac", Some(_)) | ("jnm", _) => {}
            ("ji", Some(v)) if JetIntakeType::parse(v).is_some() => self.intake = JetIntakeType::parse(v),
            ("jb", Some(v)) if f(v).is_some() => self.set_bpr(f(v).unwrap()),
            ("jsp", Some(v)) if JetSpool::parse(v).is_some() => self.spool = JetSpool::parse(v).unwrap_or_default(),
            ("jcs", Some(v)) if f(v).is_some() => {
                self.comp_stages = (f(v).unwrap().round() as i32)
                    .clamp(JET_HP_STAGES_RANGE.0 as i32, JET_HP_STAGES_RANGE.1 as i32) as u8;
            }
            ("jtb", Some(v)) if f(v).is_some() => self.set_turb_stages(f(v).unwrap()),
            // Legacy split-stage compressor tokens upgrade cleanly to single-type stages.
            ("jhs", Some(v)) if f(v).is_some() => {
                let n = f(v).unwrap().round() as i32;
                if n > 0 {
                    self.spool = JetSpool::Hp;
                    self.comp_stages = n.clamp(JET_HP_STAGES_RANGE.0 as i32, JET_HP_STAGES_RANGE.1 as i32) as u8;
                }
            }
            ("jls", Some(v)) if f(v).is_some() => {
                let n = f(v).unwrap().round() as i32;
                if n > 0 {
                    self.spool = JetSpool::Lp;
                    self.comp_stages = n.clamp(JET_LP_STAGES_RANGE.0 as i32, JET_LP_STAGES_RANGE.1 as i32) as u8;
                }
            }
            ("jsl", Some(v)) if f(v).is_some() => self.set_stage_pr(f(v).unwrap()),
            // Legacy per-block pressure tokens upgrade to equivalent per-stage loading.
            ("jpr", Some("std")) => self.stage_pr_x100 = 126,
            ("jpr", Some("hipr")) => self.stage_pr_x100 = 136,
            ("jcr", Some(v)) if f(v).is_some() => {
                self.set_stage_pr(1.26 + (f(v).unwrap() - 2.2) * (0.10 / 0.60));
            }
            ("jsr", Some(v)) if f(v).is_some() => self.set_spool_rate(f(v).unwrap()),
            ("jps", Some(v)) if f(v).is_some() => self.set_plume_scale(f(v).unwrap()),
            ("jft", Some(v)) if f(v).is_some() => self.set_fuel_trim(f(v).unwrap()),
            ("jg", Some(v)) if f(v).is_some() => self.set_gear_ratio(f(v).unwrap()),
            ("jgr", Some(v)) if f(v).is_some() => self.set_gov_rps(f(v).unwrap()),
            ("jrb", Some(v)) if f(v).is_some() => self.set_reheat_boost(f(v).unwrap()),
            ("jpl", Some(v)) if JetPlumeStyle::parse(v).is_some() => self.plume = JetPlumeStyle::parse(v).unwrap_or_default(),
            ("jns", Some(v)) if JetNozzleStyle::parse(v).is_some() => self.nozzle_style = JetNozzleStyle::parse(v).unwrap_or_default(),
            ("jts", Some(v)) if JetTvcStyle::parse(v).is_some() => self.tvc_style = JetTvcStyle::parse(v).unwrap_or_default(),
            ("jvm", Some(v)) if JetVectorMode::parse(v).is_some() => self.vec_mode = JetVectorMode::parse(v),
            ("jma", Some(v)) if f(v).is_some() => self.set_max_angle(f(v).unwrap()),
            ("jnx", Some(v)) if v.parse::<u8>().is_ok() => self.set_nozzle_size_extra(v.parse().unwrap()),
            ("jox", Some(v)) if f(v).is_some() => self.set_nozzle_off_x(f(v).unwrap()),
            ("joy", Some(v)) if f(v).is_some() => self.set_nozzle_off_y(f(v).unwrap()),
            ("joz", Some(v)) if f(v).is_some() => self.set_nozzle_off_z(f(v).unwrap()),
            ("jcp", Some(v)) if f(v).is_some() => self.set_nozzle_cant_pitch(f(v).unwrap()),
            ("jcy", Some(v)) if f(v).is_some() => self.set_nozzle_cant_yaw(f(v).unwrap()),
            ("jht", Some("1" | "true")) => self.hide_tunnel = true,
            ("jht", Some("0" | "false")) => self.hide_tunnel = false,
            ("jnc", Some("1" | "true")) => self.nozzle_cap = Some(true),
            ("jnc", Some("0" | "false")) => self.nozzle_cap = Some(false),
            _ => return false,
        }
        true
    }
}
/// Rotor mast tilt range, degrees.
pub const MAST_TILT_RANGE: (f32, f32) = (-20.0, 20.0);
/// Tail rotor cant range, degrees (stored as `mast_tilt`).
pub const TAIL_CANT_RANGE: (f32, f32) = (-30.0, 30.0);
/// Rotor blade stiffness multiplier range.
pub const BLADE_STIFFNESS_RANGE: (f32, f32) = (0.5, 2.0);
/// Rotor lag damping multiplier range.
pub const LAG_DAMPING_RANGE: (f32, f32) = (0.0, 2.0);
/// Wing stiffness multiplier range.
pub const FLEX_STIFFNESS_RANGE: (f32, f32) = (0.1, 3.0);

fn foil_id(i: usize) -> &'static str {
    AEROFOILS[i.min(AEROFOILS.len() - 1)].id
}

impl Mark {
    pub fn is_empty(&self) -> bool {
        *self == Mark::default()
    }

    /// Attribute value: space-separated `w`, `s` / `s:<n>`, `r:<role>`, `f:<foil>`, `fd:<foil>`, `ff:<foil>`,
    /// `fm:on|off`, `vrs:on|off`, `pm:on|off`, `ge:on|off`, `js:on|off`, `bw:<width>`, `sh:prop|rotor`, `mt:<deg>`,
    /// `hub:teeter|hinged|hingeless|coax_lower|coax_upper`, `tr:<tail style>`, `bs:<stiffness>`, `ld:<lag damping>`, `fs:<wing stiffness>`, `pl`.
    pub fn encode(&self) -> String {
        let mut t: Vec<String> = Vec::new();
        if self.wing {
            t.push("w".into());
        }
        match self.split {
            Some(1) => t.push("s".into()),
            Some(n) => t.push(format!("s:{n}")),
            None => {}
        }
        t.extend(self.role.map(|r| format!("r:{}", r.name())));
        t.extend(self.foil.map(|f| format!("f:{}", foil_id(f))));
        t.extend(self.default_foil.map(|f| format!("fd:{}", foil_id(f))));
        t.extend(self.default_fin.map(|f| format!("ff:{}", foil_id(f))));
        let mut sw = self.sw;
        t.extend(sw.tokens().into_iter().filter_map(|(k, v)| v.map(|b| format!("{k}:{}", if b { "on" } else { "off" }))));
        t.extend(self.blade_width.map(|w| format!("bw:{w:.2}")));
        t.extend(self.mast_tilt.map(|d| format!("mt:{}", (d * 10.0).round() / 10.0)));
        t.extend(self.hub.map(|h| format!("hub:{}", h.token())));
        t.extend(self.tail.map(|s| format!("tr:{}", s.token())));
        t.extend(self.blade_stiffness.map(|b| format!("bs:{b:.2}")));
        t.extend(self.lag_damping.map(|d| format!("ld:{d:.2}")));
        t.extend(self.flex_stiffness.filter(|k| (k - 1.0).abs() >= 0.005).map(|k| format!("fs:{k:.2}")));
        if let Some(p) = &self.prop {
            p.tokens(&mut t);
        }
        if let Some(j) = &self.jet {
            j.tokens(&mut t);
        }
        if self.player {
            t.push("pl".into());
        }
        t.extend(self.other.iter().cloned());
        t.join(" ")
    }

    /// Unknown tokens (a newer plugin's) are kept in `other`.
    pub fn decode(s: &str) -> Mark {
        let mut m = Mark::default();
        let mut prop = PropStyle::default();
        let mut jet = JetMark::default();
        for tok in s.split_whitespace() {
            let (k, v) = tok.split_once(':').map_or((tok, None), |(k, v)| (k, Some(v)));
            if prop.parse_token(k, v) || jet.parse_token(k, v) {
                continue;
            }
            match tok.split_once(':') {
                None if tok == "w" => m.wing = true,
                None if tok == "s" => m.split = Some(1),
                None if tok == "pl" => m.player = true,
                Some(("s", v)) => m.split = v.parse().ok().filter(|n| *n > 0),
                Some(("r", v)) => m.role = Role::parse(v).filter(|r| *r != Role::None),
                Some(("f", v)) => m.foil = aerofoil_index(v),
                Some(("fd", v)) => m.default_foil = aerofoil_index(v).filter(|&f| FoilKind::Wing.accepts(f)),
                Some(("ff", v)) => m.default_fin = aerofoil_index(v).filter(|&f| FoilKind::Fin.accepts(f)),
                // The blade shape choice (propeller/rotor), dropped 2026-12: the part's own is used.
                Some(("sh", "prop" | "rotor")) => {}
                // The widest range (a tail rotor's cant): the model clamps main rotors to theirs.
                Some(("mt", v)) => m.mast_tilt = v.parse::<f32>().ok().filter(|d| d.is_finite() && *d != 0.0).map(|d| d.clamp(TAIL_CANT_RANGE.0, TAIL_CANT_RANGE.1)),
                Some(("hub", v)) if Hub::parse(v).is_some() => m.hub = Hub::parse(v),
                Some(("tr", v)) if TailStyle::parse(v).is_some() => m.tail = TailStyle::parse(v),
                Some(("bs", v)) => m.blade_stiffness = v.parse::<f32>().ok().filter(|b| b.is_finite()).map(|b| b.clamp(BLADE_STIFFNESS_RANGE.0, BLADE_STIFFNESS_RANGE.1)),
                Some(("ld", v)) => m.lag_damping = v.parse::<f32>().ok().filter(|d| d.is_finite()).map(|d| d.clamp(LAG_DAMPING_RANGE.0, LAG_DAMPING_RANGE.1)),
                Some(("bw", v)) => m.blade_width = v.parse::<f32>().ok().filter(|w| w.is_finite()).map(|w| w.clamp(BLADE_WIDTH_RANGE.0, BLADE_WIDTH_RANGE.1)),
                Some(("fs", v)) => m.flex_stiffness = v.parse::<f32>().ok().filter(|k| k.is_finite()).map(|k| k.clamp(FLEX_STIFFNESS_RANGE.0, FLEX_STIFFNESS_RANGE.1)).filter(|k| (k - 1.0).abs() >= 0.005),
                Some((k, v)) if m.sw.tokens().iter().any(|(t, _)| *t == k) => {
                    if let Some((_, slot)) = m.sw.tokens().into_iter().find(|(t, _)| *t == k) {
                        *slot = on_off(v);
                    }
                }
                _ => m.other.push(tok.to_string()),
            }
        }
        m.prop = (prop != PropStyle::default()).then_some(prop);
        m.jet = (jet != JetMark::default()).then_some(jet);
        // A coaxial head stacks on the shaft: no mast tilt.
        if m.hub.is_some_and(Hub::coaxial) {
            m.mast_tilt = None;
        }
        m
    }
}

fn on_off(v: &str) -> Option<bool> {
    match v {
        "on" => Some(true),
        "off" => Some(false),
        _ => None,
    }
}

/// Each component's marks from position-keyed designations (each body's first component carries the defaults).
pub fn from_designations(des: &Designations, comps: &[Comp]) -> Vec<Mark> {
    // Each body's first component: a body held only by a hardpoint (a missile) spawns as its own
    // vehicle and must bring the settings with it.
    let mut seen = std::collections::HashSet::new();
    comps
        .iter()
        .map(|c| (seen.insert(c.body), c))
        .map(|(first, c)| Mark {
            wing: des.wings.contains(&c.pos),
            split: des.splits.get(&c.pos).copied(),
            role: des.roles.get(&c.pos).copied().filter(|r| *r != Role::None),
            foil: des.foils.get(&c.pos).copied(),
            default_foil: (first && des.default_foil != 0).then_some(des.default_foil),
            default_fin: if first { des.default_fin } else { None },
            sw: if first { des.sw } else { Switches::default() },
            blade_width: des.widths.get(&c.pos).map(|&w| w as f32),
            mast_tilt: des.tilts.get(&c.pos).map(|&d| d as f32),
            hub: des.hubs.get(&c.pos).copied(),
            tail: des.tail_styles.get(&c.pos).copied(),
            blade_stiffness: des.stiffness.get(&c.pos).map(|&b| b as f32),
            lag_damping: des.lag_damping.get(&c.pos).map(|&d| d as f32),
            flex_stiffness: des.flex_stiffness.filter(|_| first).map(|k| (k as f32).clamp(FLEX_STIFFNESS_RANGE.0, FLEX_STIFFNESS_RANGE.1)).filter(|k| (k - 1.0).abs() >= 0.005),
            prop: des.prop_styles.get(&c.pos).copied(),
            jet: des.jet_marks.get(&c.pos).copied(),
            player: false,
            other: Vec::new(),
        })
        .collect()
}

/// Designations from the components' marks; None if no component carries any (an unmarked vehicle).
/// Defaults: the first component in order that has one (pasted parts come after the vehicle's own).
pub fn to_designations(comps: &[Comp], marks: &[Mark]) -> Option<Designations> {
    if marks.iter().all(|m| Mark { player: false, ..m.clone() }.is_empty()) {
        return None;
    }
    let mut d = Designations::default();
    for (c, m) in comps.iter().zip(marks) {
        if m.wing {
            d.wings.insert(c.pos);
        }
        if let Some(n) = m.split {
            d.splits.insert(c.pos, n);
        }
        if let Some(r) = m.role {
            d.roles.insert(c.pos, r);
        }
        if let Some(f) = m.foil {
            d.foils.insert(c.pos, f);
        }
        if let Some(w) = m.blade_width {
            d.widths.insert(c.pos, w as f64);
        }
        if let Some(t) = m.mast_tilt {
            d.tilts.insert(c.pos, t as f64);
        }
        if let Some(h) = m.hub {
            d.hubs.insert(c.pos, h);
        }
        if let Some(s) = m.tail {
            d.tail_styles.insert(c.pos, s);
        }
        if let Some(b) = m.blade_stiffness {
            d.stiffness.insert(c.pos, b as f64);
        }
        if let Some(l) = m.lag_damping {
            d.lag_damping.insert(c.pos, l as f64);
        }
        if let Some(p) = m.prop {
            d.prop_styles.insert(c.pos, p);
        }
        if let Some(j) = m.jet {
            d.jet_marks.insert(c.pos, j);
        }
    }
    d.default_foil = marks.iter().find_map(|m| m.default_foil).unwrap_or(0);
    d.default_fin = marks.iter().find_map(|m| m.default_fin);
    d.sw = marks.iter().fold(Switches::default(), |a, m| a.or(m.sw));
    d.flex_stiffness = marks.iter().find_map(|m| m.flex_stiffness).map(f64::from);
    Some(d)
}

pub fn get(comp: usize) -> Option<Mark> {
    raw::get(comp).map(|s| Mark::decode(&s))
}

/// Set (or with an empty/None mark, clear) a component's marks. `game`: the game moved them.
pub fn set(comp: usize, mark: Option<Mark>, game: bool) {
    raw::set(comp, mark.map(|m| m.encode()), game);
}

pub fn read(ptrs: &[usize]) -> Vec<Mark> {
    raw::read(ptrs).iter().map(|s| Mark::decode(s)).collect()
}

/// Copy the vehicle settings (the first of each found, in part order) onto every body's first part.
/// `parts`: (component, body) in part order. A body held only by a hardpoint (a missile) spawns
/// as its own vehicle and has to bring them along.
pub fn spread_settings(parts: &[(usize, u32)]) {
    let mut t = raw::table();
    let mut d = Mark::default();
    for m in parts.iter().filter_map(|(p, _)| t.get(p)).map(|s| Mark::decode(s)) {
        d.default_foil = d.default_foil.or(m.default_foil);
        d.default_fin = d.default_fin.or(m.default_fin);
        d.sw = d.sw.or(m.sw);
        d.flex_stiffness = d.flex_stiffness.or(m.flex_stiffness);
    }
    if d.is_empty() {
        return;
    }
    let mut seen = std::collections::HashSet::new();
    for (p, _) in parts.iter().filter(|(_, b)| seen.insert(*b)) {
        let mut m = t.get(p).map_or_else(Mark::default, |s| Mark::decode(s));
        (m.default_foil, m.default_fin, m.sw, m.flex_stiffness) = (d.default_foil, d.default_fin, d.sw, d.flex_stiffness);
        t.insert(*p, m.encode());
    }
}

/// Designations of a live vehicle from its component pointers (None: no marks).
pub fn designations(comps: &[Comp], ptrs: &[usize]) -> Option<Designations> {
    to_designations(comps, &read(ptrs))
}

/// A player spawned this vehicle (any part has the tag).
pub fn spawned_by_player(ptrs: &[usize]) -> bool {
    read(ptrs).iter().any(|m| m.player)
}

/// A part's mark text with the player tag added (`markhooks::tag_player_spawns`).
pub fn with_player_tag(text: &str) -> String {
    Mark { player: true, ..Mark::decode(text) }.encode()
}

/// Store designations on a live vehicle's components.
pub fn store(des: &Designations, comps: &[Comp], ptrs: &[usize]) {
    let marks = from_designations(des, comps);
    let mut t = raw::table();
    for (p, mut m) in ptrs.iter().zip(marks) {
        // Tokens of a newer plugin version stay. The player tag does not: it only means something
        // on a spawned vehicle, and the next spawn by a player sets it again.
        m.other = t.get(p).map(|s| Mark::decode(s).other).unwrap_or_default();
        if m.is_empty() {
            t.remove(p);
        } else {
            t.insert(*p, m.encode());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn comp(pos: [i32; 3]) -> Comp {
        Comp { def: "x".into(), pos, rot: crate::vehicle::IDENTITY, body: 0, mirror: 0, prop: None, size: None, wheel_size: None, power: None }
    }

    #[test]
    fn only_the_vanilla_aircraft_propeller() {
        assert!(aircraft_propeller("aircraft_propeller"));
        for n in ["propeller", "large_propeller", "propeller_pitch", "propeller_pitch_small", "giga_prop_small", "azimuth_thruster", "tail_rotor", "rotor_coaxial_prop", "m_th_airplane_propeller_4m", "aircraft_propeller_2", ""] {
            assert!(!aircraft_propeller(n), "{n}");
        }
    }

    #[test]
    fn prop_style_round_trips_and_clamps() {
        let p = PropStyle { blade: BladeShape::Scimitar, spinner: SpinnerShape::PassThrough, spinner_size: 3, mount: SpinnerMount::Full, paint: SpinnerPaint::Spiral, side: 25, down: -10 };
        let m = Mark { prop: Some(p), ..Default::default() };
        assert_eq!(m.encode(), "pb:scimitar sp:pass sd:3 sm:full spt:spiral st:2.5 dt:-1");
        assert!(p.pass());
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("st:9 sd:999").prop, Some(PropStyle { side: 50, spinner_size: SPINNER_BLOCKS.1, ..Default::default() }));
        // Defaults and unknown values leave no style; unknown values are kept as they were.
        assert_eq!(Mark::decode("pb:tapered sd:0").prop, None);
        assert_eq!(Mark::decode("pb:propfan").other, vec!["pb:propfan".to_string()]);
        let comps = [comp([1, 2, 3])];
        let des = to_designations(&comps, &[m.clone()]).unwrap();
        assert_eq!(from_designations(&des, &comps)[0], m);
    }

    #[test]
    fn jet_sliders_upgrade_legacy_pressure_and_preserve_limits() {
        assert_eq!(Mark::decode("jpr:std").jet, None);
        assert_eq!(Mark::decode("jpr:hipr").encode(), "jsl:1.36");
        assert_eq!(Mark::decode("jcr:2.8").encode(), "jsl:1.36");
        let j = Mark::decode("jcs:20 jtb:9 jsl:2.5 jsr:0 jps:4 jpl:whiteblue").jet.unwrap();
        assert_eq!((j.comp_stages(), j.turb_stages(), j.stage_pr(), j.spool_rate(), j.plume_scale()), (12, 6, 1.45, 0.5, 1.75));
        assert_eq!(j.plume.index(), 3);
        let lp_legacy = Mark::decode("jsp:lp").jet.unwrap();
        assert_eq!((lp_legacy.spool, lp_legacy.comp_stages()), (JetSpool::Lp, 4));
        let lp_clamped = Mark::decode("jsp:lp jcs:12").jet.unwrap();
        assert_eq!(lp_clamped.comp_stages(), 6);
    }

    #[test]
    fn small_jet_styles_use_the_first_allowed_style_as_fallback() {
        let small = SizeClass::Small;
        assert_eq!(JetIntakeType::Dsi.clamp_for_size(small), JetIntakeType::Pitot);
        assert_eq!(JetNozzleStyle::Chevron.clamp_for_size(small), JetNozzleStyle::Plain);
        assert_eq!(JetNozzleStyle::Industrial.clamp_for_size(small), JetNozzleStyle::Industrial);
        let tvc = JetMark::default().tvc_style.clamp_for_size(small);
        assert_eq!(tvc, JetTvcStyle::Gimbal);
        assert!(tvc.allow_vtol());
        assert_eq!(tvc.default_vec_mode(), JetVectorMode::Vtol90);
    }

    #[test]
    fn compact_jets_offer_every_style_and_only_iris_nozzles_vary_area() {
        let compact = SizeClass::Compact;
        assert_eq!(JetIntakeType::for_size(compact), JetIntakeType::ALL);
        assert_eq!(JetNozzleStyle::for_size(compact), JetNozzleStyle::ALL);
        assert_eq!(JetTvcStyle::for_size(compact), JetTvcStyle::ALL);
        let fixed: Vec<_> = JetNozzleStyle::ALL.iter().copied().filter(|s| !s.has_variable_area()).collect();
        assert_eq!(fixed, [JetNozzleStyle::Plain, JetNozzleStyle::Plug, JetNozzleStyle::Chevron, JetNozzleStyle::Industrial]);
        let fixed: Vec<_> = JetTvcStyle::ALL.iter().copied().filter(|s| !s.has_variable_area()).collect();
        assert_eq!(fixed, [JetTvcStyle::Gimbal]);
    }

    #[test]
    fn huge_intake_defaults_to_airliner_and_keeps_explicit_pitot() {
        use JetIntakeType::*;
        let huge = SizeClass::Huge;
        assert_eq!(JetIntakeType::for_size(huge), &[Airliner, Industrial, Pitot]);
        assert_eq!(JetMark::default().intake_for_size(huge), Airliner);
        assert_eq!(JetMark::default().intake_for_size(SizeClass::Large), Pitot);
        for style in [ShockCone, VariableRamp, Dsi] {
            assert_eq!(style.clamp_for_size(huge), Airliner);
        }
        let pitot = Mark::decode("ji:pitot");
        assert_eq!(pitot.jet.unwrap().intake_for_size(huge), Pitot);
        assert_eq!(pitot.encode(), "ji:pitot");
    }

    #[test]
    fn jet_mark_round_trips_and_clamps() {
        let mut j = JetMark {
            intake: Some(JetIntakeType::VariableRamp),
            spool: JetSpool::Lp,
            comp_stages: 5,
            turb_stages: 4,
            stage_pr_x100: 134,
            spool_rate_x100: 140,
            plume: JetPlumeStyle::WhiteBlue,
            plume_scale_x100: 125,
            nozzle_style: JetNozzleStyle::Ej200,
            tvc_style: JetTvcStyle::F135,
            vec_mode: Some(JetVectorMode::Vtol90),
            ..Default::default()
        };
        j.set_bpr(2.5);
        j.set_fuel_trim(1.15);
        j.set_gear_ratio(2.5);
        j.set_gov_rps(45.0);
        j.set_reheat_boost(1.85);
        j.set_max_angle(25.0);
        let m = Mark { jet: Some(j), ..Default::default() };
        let enc = m.encode();
        assert_eq!(Mark::decode(&enc), m);
        assert_eq!(Mark::decode("jns:ej200 jnm:conv jnm:future").encode(), "jns:ej200");
        // Clamp out-of-range values, ignore retired tokens and preserve unknown tokens.
        let clamped = Mark::decode("ji:ramp jns:plug jts:f119 jb:99 jft:0.1 jg:12 jgr:999 jrb:5 jma:90 jc:fadec jac:auto jzz:future");
        let cj = clamped.jet.unwrap();
        assert_eq!(cj.intake, Some(JetIntakeType::VariableRamp));
        assert_eq!(cj.nozzle_style, JetNozzleStyle::Plug);
        assert_eq!(cj.tvc_style, JetTvcStyle::F119);
        assert_eq!(cj.bpr(), JET_BPR_RANGE.1);
        assert_eq!(cj.fuel_trim(), JET_FUEL_TRIM_RANGE.0);
        assert_eq!(cj.gear_ratio(), JET_GEAR_RANGE.1);
        assert_eq!(cj.gov_rps, 60);
        assert_eq!(cj.reheat_boost(), JET_REHEAT_RANGE.1);
        assert_eq!(cj.max_angle, 25);
        assert_eq!(clamped.other, vec!["jzz:future".to_string()]);
        // Survives to_designations / from_designations round-trip.
        let comps = [comp([4, 5, 6])];
        let des = to_designations(&comps, &[m.clone()]).unwrap();
        assert_eq!(from_designations(&des, &comps)[0], m);
    }

    #[test]
    fn blade_width_round_trips_and_clamps() {
        let m = Mark { blade_width: Some(1.5), ..Default::default() };
        assert_eq!(Mark::decode("bw:1.5 sh:rotor"), m);
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("bw:9").blade_width, Some(BLADE_WIDTH_RANGE.1));
        assert_eq!(Mark::decode("bw:nan").blade_width, None);
        let comps = [comp([1, 2, 3])];
        let des = to_designations(&comps, &[m.clone()]).unwrap();
        assert_eq!(des.widths.get(&[1, 2, 3]), Some(&1.5));
        assert_eq!(from_designations(&des, &comps)[0], m);
    }

    #[test]
    fn hub_and_stiffness_round_trip() {
        let m = Mark { hub: Some(Hub::Hingeless), blade_stiffness: Some(1.5), ..Default::default() };
        assert_eq!(m.encode(), "hub:hingeless bs:1.50");
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("bs:9").blade_stiffness, Some(BLADE_STIFFNESS_RANGE.1));
        let l = Mark { lag_damping: Some(0.0), ..Default::default() };
        assert_eq!(Mark::decode(&l.encode()), l);
        assert_eq!(Mark::decode("ld:7").lag_damping, Some(LAG_DAMPING_RANGE.1));
        // An unknown hub (a newer plugin's) is kept as it was.
        assert_eq!(Mark::decode("hub:coaxial").other, vec!["hub:coaxial".to_string()]);
    }

    #[test]
    fn tail_style_round_trips() {
        for &s in TailStyle::ALL {
            let m = Mark { tail: Some(s), ..Default::default() };
            assert_eq!(m.encode(), format!("tr:{}", s.token()));
            assert_eq!(Mark::decode(&m.encode()), m);
            let comps = [comp([1, 2, 3])];
            let des = to_designations(&comps, &[m.clone()]).unwrap();
            assert_eq!(des.tail_styles.get(&[1, 2, 3]), Some(&s));
            assert_eq!(from_designations(&des, &comps)[0], m);
        }
        assert_eq!(Mark::decode("tr:scissor").tail, Some(TailStyle::Scissor));
        assert_eq!(Mark::decode("tr:fenestron").other, vec!["tr:fenestron".to_string()]);
        assert_eq!(TailStyle::of(None, 2), TailStyle::Teetering);
        assert_eq!(TailStyle::of(None, 4), TailStyle::Crossbeam);
        assert_eq!(TailStyle::of(None, 3), TailStyle::Articulated);
        assert_eq!(TailStyle::of(Some(TailStyle::Scissor), 2), TailStyle::Scissor);
        assert_eq!(TailStyle::Scissor.locked_blades(), Some(4));
        assert_eq!(TailStyle::Crossbeam.locked_blades(), None);
    }

    #[test]
    fn wing_stiffness_round_trips_and_clamps() {
        let m = Mark { flex_stiffness: Some(2.5), ..Default::default() };
        assert_eq!(m.encode(), "fs:2.50");
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("fs:50").flex_stiffness, Some(FLEX_STIFFNESS_RANGE.1));
        assert_eq!(Mark::decode("fs:0.01").flex_stiffness, Some(FLEX_STIFFNESS_RANGE.0));
        assert_eq!(Mark::decode("fs:1.002").flex_stiffness, None);
        assert_eq!(Mark { flex_stiffness: Some(1.0), ..Default::default() }.encode(), "");
        // The dropped pre-bend setting is kept as an unknown token.
        assert_eq!(Mark::decode("fp:0.050").other, vec!["fp:0.050".to_string()]);
        let comps = [comp([1, 2, 3]), comp([2, 2, 3])];
        let des = to_designations(&comps, &[m.clone(), Mark::default()]).unwrap();
        assert_eq!(des.flex_stiffness, Some(2.5));
        assert_eq!(from_designations(&des, &comps), vec![m, Mark::default()]);
    }

    #[test]
    fn mast_tilt_round_trips_and_clamps() {
        let m = Mark { mast_tilt: Some(-7.5), ..Default::default() };
        assert_eq!(m.encode(), "mt:-7.5");
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("mt:45").mast_tilt, Some(TAIL_CANT_RANGE.1));
        // A tail rotor's cant reaches past the main rotors' range.
        let cant = Mark { mast_tilt: Some(25.0), ..Default::default() };
        assert_eq!(cant.encode(), "mt:25");
        assert_eq!(Mark::decode("mt:25"), cant);
        assert_eq!(Mark::decode("mt:0").mast_tilt, None);
        assert_eq!(Mark::decode("mt:inf").mast_tilt, None);
        let comps = [comp([1, 2, 3])];
        let des = to_designations(&comps, &[m.clone()]).unwrap();
        assert_eq!(des.tilts.get(&[1, 2, 3]), Some(&-7.5));
        assert_eq!(from_designations(&des, &comps)[0], m);
    }

    #[test]
    fn spread_settings_reaches_every_body() {
        // Distinct fake pointers; body 1 (the missile) has a wing mark but no switch.
        let base = 0x7000_0000_1000usize;
        set(base, Some(Mark { sw: Switches { fly: Some(true), ..Default::default() }, ..Default::default() }), false);
        set(base + 16, Some(Mark { wing: true, ..Default::default() }), false);
        spread_settings(&[(base, 0), (base + 8, 0), (base + 16, 1)]);
        assert_eq!(get(base + 16), Some(Mark { wing: true, sw: Switches { fly: Some(true), ..Default::default() }, ..Default::default() }));
        assert_eq!(get(base + 8), None);
        [base, base + 16].into_iter().for_each(|p| set(p, None, false));
    }

    #[test]
    fn every_body_carries_the_vehicle_settings() {
        // A missile on a hardpoint is its own body and spawns as its own vehicle.
        let mut comps: Vec<Comp> = (0..4).map(|i| comp([i, 0, 0])).collect();
        comps[2].body = 1;
        comps[3].body = 1;
        let d = Designations { sw: Switches { fly: Some(true), ..Default::default() }, ..Default::default() };
        let marks = from_designations(&d, &comps);
        assert_eq!(marks.iter().map(|m| m.sw.fly).collect::<Vec<_>>(), [Some(true), None, Some(true), None]);
        assert_eq!(to_designations(&comps[2..], &marks[2..]).unwrap().sw.fly, Some(true));
    }

    #[test]
    fn foil_ids_round_trip_independently_of_their_shelf_index() {
        let ids = [
            "far", "naca4415", "naca2412", "naca23015", "naca0012", "naca64a010", "supercritical", "slotted0012", "biconvex4",
            "naca65a005", "naca64a006", "supercritical10", "fin_hex4", "fin_diamond3", "fin_dogfight", "fin_round10", "fin_flat",
        ];
        assert_eq!(AEROFOILS.len(), ids.len());
        for id in ids {
            let i = aerofoil_index(id).unwrap();
            let key = if FoilKind::Wing.accepts(i) { "fd" } else { "ff" };
            let encoded = format!("f:{id} {key}:{id}");
            assert_eq!(Mark::decode(&encoded).encode(), encoded);
            assert!((0.0..=1.0).contains(&AEROFOILS[i].le_suction));
        }
        assert_eq!(AEROFOILS[crate::physics::wing::FIN_DEFAULT].id, "fin_hex4");
        assert_eq!(AEROFOILS[crate::physics::prop::PROPELLER_FOIL].id, "naca2412");
        assert_eq!(AEROFOILS[crate::physics::prop::ROTOR_FOIL].id, "naca0012");
    }

    #[test]
    fn round_trips() {
        let comps: Vec<Comp> = (0..4).map(|i| comp([i, 0, 0])).collect();
        let mut d = Designations::default();
        d.wings.extend([[1, 0, 0], [2, 0, 0]]);
        d.splits.insert([2, 0, 0], 1);
        d.splits.insert([1, 0, 0], 3);
        d.roles.insert([3, 0, 0], Role::Roll);
        d.foils.insert([1, 0, 0], 2);
        d.default_foil = 4;
        d.default_fin = Some(crate::physics::wing::FIN_DEFAULT);
        d.sw = Switches { fly: Some(false), vrs: Some(true), props: Some(false), ground: Some(false), jet: Some(true) };
        let marks = from_designations(&d, &comps);
        let text: Vec<String> = marks.iter().map(Mark::encode).collect();
        assert_eq!(text[0], "fd:naca0012 ff:fin_hex4 fm:off vrs:on pm:off ge:off js:on");
        assert_eq!(text[2], "w s");
        let back: Vec<Mark> = text.iter().map(|s| Mark::decode(s)).collect();
        assert_eq!(back, marks);
        assert_eq!(to_designations(&comps, &back), Some(d));
        assert_eq!(to_designations(&comps, &[Mark::default(), Mark::default()]), None);
        // A newer plugin's tokens (or the mechanisms plugin's, in older files) survive a re-save.
        let m = Mark::decode("w zz:1 r:none q");
        assert_eq!(m, Mark { wing: true, other: vec!["zz:1".into(), "q".into()], ..Default::default() });
        assert_eq!(m.encode(), "w zz:1 q");
    }

    #[test]
    fn player_tag_is_not_a_designation() {
        assert_eq!(with_player_tag(""), "pl");
        assert_eq!(with_player_tag("w fm:on"), "w fm:on pl");
        assert_eq!(with_player_tag("w pl"), "w pl");
        let comps = [comp([0, 0, 0]), comp([1, 0, 0])];
        let tagged = [Mark::decode("pl"), Mark::default()];
        // Only the tag: no designations, so the wings are still found automatically.
        assert_eq!(to_designations(&comps, &tagged), None);
        let marked = [Mark::decode("w pl"), Mark::default()];
        assert!(to_designations(&comps, &marked).unwrap().wings.contains(&[0, 0, 0]));
    }

    #[test]
    fn workbench_designations_drop_the_player_tag() {
        let base = 0x7000_0000_2000usize;
        let comps = [comp([0, 0, 0])];
        set(base, Some(Mark::decode("pl")), false);
        assert!(spawned_by_player(&[base]));
        let d = Designations { wings: [[0, 0, 0]].into(), ..Default::default() };
        store(&d, &comps, &[base]);
        assert_eq!(get(base), Some(Mark::decode("w")));
        assert!(!spawned_by_player(&[base]));
        set(base, None, false);
    }
}
