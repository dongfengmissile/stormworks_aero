//! Registry of all 38 Aero Modular Jet (`aj_*`) parts, their cross-section size classes,
//! realistic voxel lengths, and local voxel-grid connection ports.

/// Cross-section size class of a modular jet part.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SizeClass {
    Small = 1,
    Medium = 3,
    Large = 5,
}

impl SizeClass {
    /// Width across X and Z in voxels (1, 3, or 5).
    pub const fn width_voxels(self) -> i32 {
        match self {
            SizeClass::Small => 1,
            SizeClass::Medium => 3,
            SizeClass::Large => 5,
        }
    }

    /// Inner bore radius for exhaust plume visuals, metres.
    pub const fn nozzle_radius_m(self) -> f32 {
        match self {
            SizeClass::Small => 0.11,
            SizeClass::Medium => 0.34,
            SizeClass::Large => 0.56,
        }
    }

    /// Maximum upward block-width steps supported by nozzle size scaling (`1->2`, `3->4`, `5->6/7`).
    pub const fn max_nozzle_extra(self) -> u8 {
        match self {
            SizeClass::Small => 1,
            SizeClass::Medium => 1,
            SizeClass::Large => 2,
        }
    }

    /// Effective nozzle width in voxels after applying optional upward scaling.
    pub const fn nozzle_width_voxels(self, extra: u8) -> u8 {
        let max = self.max_nozzle_extra();
        let e = if extra > max { max } else { extra };
        self.width_voxels() as u8 + e
    }

    /// Inner bore radius for exhaust plume visuals at an effective nozzle width in voxels.
    pub fn nozzle_radius_for_width(self, width_voxels: u8) -> f32 {
        self.nozzle_radius_m() * (width_voxels as f32 / self.width_voxels() as f32)
    }

    /// Exhaust exit plane local `+Y` offset (metres) for an effective nozzle width in voxels.
    pub fn nozzle_exit_y_for_width(width_voxels: u8) -> f64 {
        let sy = (1.0 + width_voxels as f64 / 3.0) * 0.5;
        -0.125 + 0.75 * sy
    }

    /// Core shaft speed at rated N2, in revolutions per second.
    pub const fn max_core_rps(self) -> f64 {
        match self {
            SizeClass::Small => 220.0,
            SizeClass::Medium => 150.0,
            SizeClass::Large => 100.0,
        }
    }

    /// Thrust and airflow scale relative to the reference 3x3 class.
    pub const fn thrust_scale(self) -> f64 {
        match self {
            SizeClass::Small => 0.135,
            SizeClass::Medium => 1.00,
            SizeClass::Large => 2.25,
        }
    }

    /// Audio pitch/size scale (`Small` higher pitched, `Large` deeper).
    pub const fn audio_scale(self) -> f32 {
        match self {
            SizeClass::Small => 0.55,
            SizeClass::Medium => 1.00,
            SizeClass::Large => 1.55,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            SizeClass::Small => "1x1",
            SizeClass::Medium => "3x3",
            SizeClass::Large => "5x5",
        }
    }
}

/// Functional category of a modular jet component.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PartKind {
    Intake,
    Fan,
    Compressor,
    Combustor,
    Turbine,
    Pto,
    Afterburner,
    NozzleVar,
    NozzleTvc,
    Duct,
    Bend,
    Splitter,
    Adapter,
    FlexDuct,
}

impl PartKind {
    pub const fn display_name(self) -> &'static str {
        match self {
            PartKind::Intake => "Intake",
            PartKind::Fan => "Turbofan",
            PartKind::Compressor => "Compressor",
            PartKind::Combustor => "Combustor",
            PartKind::Turbine => "Turbine",
            PartKind::Pto => "Power Turbine (PTO)",
            PartKind::Afterburner => "Afterburner",
            PartKind::NozzleVar => "Exhaust Nozzle",
            PartKind::NozzleTvc => "Vectoring Nozzle",
            PartKind::Duct => "Air Duct",
            PartKind::Bend => "90-Deg Duct Bend",
            PartKind::Splitter => "Duct Splitter",
            PartKind::Adapter => "Size Adapter",
            PartKind::FlexDuct => "Flex Duct",
        }
    }

    pub const fn is_nozzle(self) -> bool {
        matches!(self, PartKind::NozzleVar | PartKind::NozzleTvc)
    }

    pub const fn is_ducting(self) -> bool {
        matches!(
            self,
            PartKind::Duct | PartKind::Bend | PartKind::Splitter | PartKind::Adapter | PartKind::FlexDuct
        )
    }
}

/// Airflow direction role of a part port.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PortRole {
    /// Upstream face receiving flow (normally `-Y`).
    Inlet,
    /// Downstream face delivering flow (normally `+Y`).
    Outlet,
    /// Bidirectional duct/adapter port (connects to inlet, outlet, or another bidir port).
    BiDir,
}

impl PortRole {
    pub const fn compatible(self, other: PortRole) -> bool {
        !matches!((self, other), (PortRole::Inlet, PortRole::Inlet) | (PortRole::Outlet, PortRole::Outlet))
    }
}

/// One gas-path port on a modular jet part in local voxel coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortDesc {
    /// Center voxel on the port face in definition-local coordinates.
    pub offset: [i32; 3],
    /// Outward unit normal in definition-local coordinates.
    pub normal: [i32; 3],
    /// Cross-section size class of this port face.
    pub size: SizeClass,
    pub role: PortRole,
}

/// Static catalog entry describing one `aj_*` part definition.
#[derive(Clone, Copy, Debug)]
pub struct PartSpec {
    pub name: &'static str,
    pub kind: PartKind,
    pub size: SizeClass,
    pub ports: &'static [PortDesc],
    /// Exhaust exit offset in part-local metres (used by nozzles for plume/thrust origin).
    pub exit_offset: [f64; 3],
}

const fn p(offset: [i32; 3], normal: [i32; 3], size: SizeClass, role: PortRole) -> PortDesc {
    PortDesc { offset, normal, size, role }
}

const fn part(
    name: &'static str,
    kind: PartKind,
    size: SizeClass,
    ports: &'static [PortDesc],
    exit_offset: [f64; 3],
) -> PartSpec {
    PartSpec { name, kind, size, ports, exit_offset }
}

// Intakes: 1x1 y=0..0, 3x3 y=0..1, 5x5 y=0..2.
const PORTS_INTAKE_S: &[PortDesc] = &[p([0, 0, 0], [0, 1, 0], SizeClass::Small, PortRole::Outlet)];
const PORTS_INTAKE_M: &[PortDesc] = &[p([0, 1, 0], [0, 1, 0], SizeClass::Medium, PortRole::Outlet)];
const PORTS_INTAKE_L: &[PortDesc] = &[p([0, 2, 0], [0, 1, 0], SizeClass::Large, PortRole::Outlet)];

// Inline 1-voxel / 2-voxel / 3-voxel flow-through parts.
const PORTS_INLINE_1_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::Inlet),
    p([0, 0, 0], [0, 1, 0], SizeClass::Small, PortRole::Outlet),
];
const PORTS_INLINE_2_M: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::Inlet),
    p([0, 1, 0], [0, 1, 0], SizeClass::Medium, PortRole::Outlet),
];
const PORTS_INLINE_2_L: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::Inlet),
    p([0, 1, 0], [0, 1, 0], SizeClass::Large, PortRole::Outlet),
];
const PORTS_INLINE_3_L: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::Inlet),
    p([0, 2, 0], [0, 1, 0], SizeClass::Large, PortRole::Outlet),
];

// Afterburners: 1x1 y=0..1 (2 vox), 3x3 y=0..3 (4 vox), 5x5 y=0..4 (5 vox).
const PORTS_AB_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::Inlet),
    p([0, 1, 0], [0, 1, 0], SizeClass::Small, PortRole::Outlet),
];
const PORTS_AB_M: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::Inlet),
    p([0, 3, 0], [0, 1, 0], SizeClass::Medium, PortRole::Outlet),
];
const PORTS_AB_L: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::Inlet),
    p([0, 4, 0], [0, 1, 0], SizeClass::Large, PortRole::Outlet),
];

// Nozzles: inlet at y=0 (-Y); 1x1 y=0..1 (exit 0.375), 3x3 y=0..2 (exit 0.625), 5x5 y=0..3 (exit 0.875).
const PORTS_NOZZLE_S: &[PortDesc] = &[p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::Inlet)];
const PORTS_NOZZLE_M: &[PortDesc] = &[p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::Inlet)];
const PORTS_NOZZLE_L: &[PortDesc] = &[p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::Inlet)];

// Straight ducts: y=0..0.
const PORTS_DUCT_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Small, PortRole::BiDir),
];
const PORTS_DUCT_M: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Medium, PortRole::BiDir),
];
const PORTS_DUCT_L: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Large, PortRole::BiDir),
];

// 90-degree bends: [-r..r]^3.
const PORTS_BEND_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::BiDir),
    p([0, 0, 0], [0, 0, 1], SizeClass::Small, PortRole::BiDir),
];
const PORTS_BEND_M: &[PortDesc] = &[
    p([0, -1, 0], [0, -1, 0], SizeClass::Medium, PortRole::BiDir),
    p([0, 0, 1], [0, 0, 1], SizeClass::Medium, PortRole::BiDir),
];
const PORTS_BEND_L: &[PortDesc] = &[
    p([0, -2, 0], [0, -1, 0], SizeClass::Large, PortRole::BiDir),
    p([0, 0, 2], [0, 0, 1], SizeClass::Large, PortRole::BiDir),
];

// T-splitters: [-r..r]^3.
const PORTS_SPLIT_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::BiDir),
    p([0, 0, 0], [1, 0, 0], SizeClass::Small, PortRole::BiDir),
    p([0, 0, 0], [-1, 0, 0], SizeClass::Small, PortRole::BiDir),
];
const PORTS_SPLIT_M: &[PortDesc] = &[
    p([0, -1, 0], [0, -1, 0], SizeClass::Medium, PortRole::BiDir),
    p([1, 0, 0], [1, 0, 0], SizeClass::Medium, PortRole::BiDir),
    p([-1, 0, 0], [-1, 0, 0], SizeClass::Medium, PortRole::BiDir),
];
const PORTS_SPLIT_L: &[PortDesc] = &[
    p([0, -2, 0], [0, -1, 0], SizeClass::Large, PortRole::BiDir),
    p([2, 0, 0], [1, 0, 0], SizeClass::Large, PortRole::BiDir),
    p([-2, 0, 0], [-1, 0, 0], SizeClass::Large, PortRole::BiDir),
];

// Size adapters: y=0..1.
const PORTS_ADAPTER_3TO1: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::BiDir),
    p([0, 1, 0], [0, 1, 0], SizeClass::Small, PortRole::BiDir),
];
const PORTS_ADAPTER_5TO3: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::BiDir),
    p([0, 1, 0], [0, 1, 0], SizeClass::Medium, PortRole::BiDir),
];

// Flexible duct collars: 1 voxel thick (y=0), bidirectional on both -Y and +Y so either face can
// bolt to an engine part while the open face bridges to another Flex Duct via a Rope wire.
const PORTS_FLEX_S: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Small, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Small, PortRole::BiDir),
];
const PORTS_FLEX_M: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Medium, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Medium, PortRole::BiDir),
];
const PORTS_FLEX_L: &[PortDesc] = &[
    p([0, 0, 0], [0, -1, 0], SizeClass::Large, PortRole::BiDir),
    p([0, 0, 0], [0, 1, 0], SizeClass::Large, PortRole::BiDir),
];

/// Complete catalog of all 41 modular jet part definitions (`13` per size + `2` adapters).
pub const PARTS: &[PartSpec] = &[
    // Intakes (style selectable via Select menu: Pitot, Shock Cone, Variable Ramp, DSI)
    part("aj_intake_1x1", PartKind::Intake, SizeClass::Small, PORTS_INTAKE_S, [0.0, 0.0, 0.0]),
    part("aj_intake_3x3", PartKind::Intake, SizeClass::Medium, PORTS_INTAKE_M, [0.0, 0.0, 0.0]),
    part("aj_intake_5x5", PartKind::Intake, SizeClass::Large, PORTS_INTAKE_L, [0.0, 0.0, 0.0]),
    // Turbofans
    part("aj_fan_1x1", PartKind::Fan, SizeClass::Small, PORTS_INLINE_1_S, [0.0, 0.0, 0.0]),
    part("aj_fan_3x3", PartKind::Fan, SizeClass::Medium, PORTS_INLINE_2_M, [0.0, 0.0, 0.0]),
    part("aj_fan_5x5", PartKind::Fan, SizeClass::Large, PORTS_INLINE_3_L, [0.0, 0.0, 0.0]),
    // Compressors
    part("aj_compressor_1x1", PartKind::Compressor, SizeClass::Small, PORTS_INLINE_1_S, [0.0, 0.0, 0.0]),
    part("aj_compressor_3x3", PartKind::Compressor, SizeClass::Medium, PORTS_INLINE_2_M, [0.0, 0.0, 0.0]),
    part("aj_compressor_5x5", PartKind::Compressor, SizeClass::Large, PORTS_INLINE_2_L, [0.0, 0.0, 0.0]),
    // Combustors
    part("aj_combustor_1x1", PartKind::Combustor, SizeClass::Small, PORTS_INLINE_1_S, [0.0, 0.0, 0.0]),
    part("aj_combustor_3x3", PartKind::Combustor, SizeClass::Medium, PORTS_INLINE_2_M, [0.0, 0.0, 0.0]),
    part("aj_combustor_5x5", PartKind::Combustor, SizeClass::Large, PORTS_INLINE_3_L, [0.0, 0.0, 0.0]),
    // Turbines
    part("aj_turbine_1x1", PartKind::Turbine, SizeClass::Small, PORTS_INLINE_1_S, [0.0, 0.0, 0.0]),
    part("aj_turbine_3x3", PartKind::Turbine, SizeClass::Medium, PORTS_INLINE_2_M, [0.0, 0.0, 0.0]),
    part("aj_turbine_5x5", PartKind::Turbine, SizeClass::Large, PORTS_INLINE_2_L, [0.0, 0.0, 0.0]),
    // Power Turbines (PTO)
    part("aj_pto_1x1", PartKind::Pto, SizeClass::Small, PORTS_INLINE_1_S, [0.0, 0.0, 0.0]),
    part("aj_pto_3x3", PartKind::Pto, SizeClass::Medium, PORTS_INLINE_2_M, [0.0, 0.0, 0.0]),
    part("aj_pto_5x5", PartKind::Pto, SizeClass::Large, PORTS_INLINE_2_L, [0.0, 0.0, 0.0]),
    // Afterburners (2 / 4 / 5 voxels)
    part("aj_afterburner_1x1", PartKind::Afterburner, SizeClass::Small, PORTS_AB_S, [0.0, 0.375, 0.0]),
    part("aj_afterburner_3x3", PartKind::Afterburner, SizeClass::Medium, PORTS_AB_M, [0.0, 0.875, 0.0]),
    part("aj_afterburner_5x5", PartKind::Afterburner, SizeClass::Large, PORTS_AB_L, [0.0, 1.125, 0.0]),
    // Variable Exhaust Nozzles (style selectable via Select menu: F100/F110/F404/TF30/EJ200/J79/Reverser)
    part("aj_nozzle_var_1x1", PartKind::NozzleVar, SizeClass::Small, PORTS_NOZZLE_S, [0.0, 0.375, 0.0]),
    part("aj_nozzle_var_3x3", PartKind::NozzleVar, SizeClass::Medium, PORTS_NOZZLE_M, [0.0, 0.625, 0.0]),
    part("aj_nozzle_var_5x5", PartKind::NozzleVar, SizeClass::Large, PORTS_NOZZLE_L, [0.0, 0.875, 0.0]),
    // Thrust-Vectoring Nozzles (style selectable via Select menu: AL-31/F119/F135)
    part("aj_nozzle_tvc_1x1", PartKind::NozzleTvc, SizeClass::Small, PORTS_NOZZLE_S, [0.0, 0.375, 0.0]),
    part("aj_nozzle_tvc_3x3", PartKind::NozzleTvc, SizeClass::Medium, PORTS_NOZZLE_M, [0.0, 0.625, 0.0]),
    part("aj_nozzle_tvc_5x5", PartKind::NozzleTvc, SizeClass::Large, PORTS_NOZZLE_L, [0.0, 0.875, 0.0]),
    // Straight ducts
    part("aj_duct_1x1", PartKind::Duct, SizeClass::Small, PORTS_DUCT_S, [0.0, 0.0, 0.0]),
    part("aj_duct_3x3", PartKind::Duct, SizeClass::Medium, PORTS_DUCT_M, [0.0, 0.0, 0.0]),
    part("aj_duct_5x5", PartKind::Duct, SizeClass::Large, PORTS_DUCT_L, [0.0, 0.0, 0.0]),
    // 90-degree bends
    part("aj_bend_1x1", PartKind::Bend, SizeClass::Small, PORTS_BEND_S, [0.0, 0.0, 0.0]),
    part("aj_bend_3x3", PartKind::Bend, SizeClass::Medium, PORTS_BEND_M, [0.0, 0.0, 0.0]),
    part("aj_bend_5x5", PartKind::Bend, SizeClass::Large, PORTS_BEND_L, [0.0, 0.0, 0.0]),
    // T-splitters
    part("aj_splitter_1x1", PartKind::Splitter, SizeClass::Small, PORTS_SPLIT_S, [0.0, 0.0, 0.0]),
    part("aj_splitter_3x3", PartKind::Splitter, SizeClass::Medium, PORTS_SPLIT_M, [0.0, 0.0, 0.0]),
    part("aj_splitter_5x5", PartKind::Splitter, SizeClass::Large, PORTS_SPLIT_L, [0.0, 0.0, 0.0]),
    // Size adapters
    part("aj_adapter_3to1", PartKind::Adapter, SizeClass::Medium, PORTS_ADAPTER_3TO1, [0.0, 0.0, 0.0]),
    part("aj_adapter_5to3", PartKind::Adapter, SizeClass::Large, PORTS_ADAPTER_5TO3, [0.0, 0.0, 0.0]),
    // Flexible duct couplings (cross-subgrid Rope links)
    part("aj_flex_duct_1x1", PartKind::FlexDuct, SizeClass::Small, PORTS_FLEX_S, [0.0, 0.0, 0.0]),
    part("aj_flex_duct_3x3", PartKind::FlexDuct, SizeClass::Medium, PORTS_FLEX_M, [0.0, 0.0, 0.0]),
    part("aj_flex_duct_5x5", PartKind::FlexDuct, SizeClass::Large, PORTS_FLEX_L, [0.0, 0.0, 0.0]),
];

/// Look up a modular jet part by component definition name.
/// Tolerates optional path/mod prefixes (separated by `/`, `\`, `:`, `.`, `_`, `-`) and `.bin`/`.xml` extensions.
pub fn lookup(def: &str) -> Option<&'static PartSpec> {
    let base = def.rsplit(['/', '\\']).next().unwrap_or(def);
    let stem = base.strip_suffix(".bin").or_else(|| base.strip_suffix(".xml")).unwrap_or(base);
    if !stem.contains("aj_") {
        return None;
    }
    if let Some(exact) = PARTS.iter().find(|p| stem == p.name) {
        return Some(exact);
    }
    PARTS.iter().find(|p| {
        stem.strip_suffix(p.name)
            .is_some_and(|prefix| prefix.ends_with(|c: char| !c.is_ascii_alphanumeric()))
    })
}

/// True if `def` names any modular jet component.
pub fn is_modjet(def: &str) -> bool {
    lookup(def).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lookup_exact_and_prefixed() {
        assert_eq!(PARTS.len(), 41);
        assert_eq!(lookup("aj_flex_duct_3x3").unwrap().kind, PartKind::FlexDuct);
        assert_eq!(lookup("aj_intake_3x3").unwrap().kind, PartKind::Intake);
        assert_eq!(lookup("aj_intake_3x3").unwrap().ports[0].offset, [0, 1, 0]);
        assert_eq!(lookup("aj_intake_5x5").unwrap().ports[0].offset, [0, 2, 0]);
        assert_eq!(lookup("aj_afterburner_3x3").unwrap().ports[1].offset, [0, 3, 0]);
        assert_eq!(lookup("aj_afterburner_5x5").unwrap().ports[1].offset, [0, 4, 0]);
        assert_eq!(lookup("aj_nozzle_var_1x1").unwrap().exit_offset[1], 0.375);
        assert_eq!(lookup("aj_nozzle_var_3x3").unwrap().exit_offset[1], 0.625);
        assert_eq!(lookup("aj_nozzle_var_5x5").unwrap().exit_offset[1], 0.875);
        assert_eq!(lookup("aero_jets/aj_nozzle_tvc_5x5.bin").unwrap().kind, PartKind::NozzleTvc);
        assert_eq!(lookup("aero_jets.aj_intake_1x1").unwrap().kind, PartKind::Intake);
        assert_eq!(lookup("1234567890:aj_combustor_3x3").unwrap().kind, PartKind::Combustor);
        assert_eq!(lookup("1234567890_aj_adapter_5to3").unwrap().kind, PartKind::Adapter);
        assert!(lookup("jet_engine_combustor").is_none());
        assert!(lookup("aircraft_propeller").is_none());
    }
}
