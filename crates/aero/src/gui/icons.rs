//! Toolbar atlas entries and workbench colours in aerofoil order.

use crate::physics::wing::AEROFOILS;

// Standalone embeds DXT5 mips; SWML loads the same names from its asset pack.
macro_rules! atlas {
    ($($name:literal),+ $(,)?) => {
        #[cfg(any(not(feature = "standalone"), test))]
        pub(super) const ICON_NAMES: &[&str] = &[$($name),+];
        #[cfg(any(feature = "standalone", test))]
        pub(super) const ICONS: &[(&str, &[u8])] = &[$(($name, include_bytes!(concat!("../../assets/icons/", $name, ".bc3")))),+];
    };
}

atlas!(
    "aero_foil", "aero_x1", "aero_twinotter", "aero_cessna", "aero_spitfire", "aero_extra",
    "aero_f86", "aero_a320", "aero_f4", "aero_f104", "aero_role_none", "aero_pitch",
    "aero_roll", "aero_yaw", "aero_flap", "aero_wingblocks", "aero_detect", "aero_missile",
    "aero_m_sparrow", "aero_m_amraam", "aero_m_sidewinder", "aero_m_hellfire", "aero_m_rocket",
    "aero_f16", "aero_f5", "aero_b787", "aero_subsonic", "aero_transonic", "aero_supersonic",
);

pub(super) const FOIL_ICONS: [&str; AEROFOILS.len()] = [
    "aero_x1", "aero_twinotter", "aero_cessna", "aero_spitfire", "aero_extra", "aero_f86",
    "aero_a320", "aero_f4", "aero_f104", "aero_f16", "aero_f5", "aero_b787",
    "aero_m_sparrow", "aero_m_amraam", "aero_m_sidewinder", "aero_m_hellfire", "aero_m_rocket",
];

pub(super) const FOIL_COLORS: [[u8; 3]; AEROFOILS.len()] = [
    [90, 150, 230], [230, 120, 40], [80, 200, 90], [200, 80, 200], [230, 220, 60], [60, 210, 210],
    [150, 90, 40], [240, 90, 110], [120, 120, 255], [75, 235, 165], [175, 140, 230], [250, 170, 95],
    [160, 185, 210], [85, 100, 185], [200, 60, 65], [145, 180, 55], [125, 95, 155],
];

#[test]
fn four_shelves_cover_each_section_once() {
    use crate::physics::wing::{FoilKind, FOIL_CATEGORIES};
    let expected: [&[&str]; 4] = [
        &["far", "naca4415", "naca2412", "naca23015", "naca0012", "slotted0012"],
        &["naca64a010", "supercritical", "supercritical10"],
        &["naca65a005", "naca64a006", "biconvex4"],
        &["fin_hex4", "fin_diamond3", "fin_dogfight", "fin_round10", "fin_flat"],
    ];
    let mut seen = [false; AEROFOILS.len()];
    for (cat, list) in FOIL_CATEGORIES.iter().enumerate() {
        assert_eq!(list.len(), expected[cat].len());
        for (&idx, &id) in list.iter().zip(expected[cat]) {
            assert_eq!(AEROFOILS[idx].id, id);
            assert!(!std::mem::replace(&mut seen[idx], true));
            assert_eq!(FoilKind::Wing.accepts(idx), cat != 3);
            assert_eq!(FoilKind::Fin.accepts(idx), cat == 3);
        }
    }
    assert!(seen.into_iter().all(|hit| hit));
}

#[test]
fn foil_assets_match_sections_and_fit_the_atlas() {
    use crate::physics::wing::{FoilKind, FIN_DEFAULT};
    assert!(ICONS.len() <= 32);
    for (i, &icon) in FOIL_ICONS.iter().enumerate() {
        let slot = ICON_NAMES.iter().position(|&n| n == icon).unwrap();
        assert_eq!(ICONS[slot].1.len(), 64 * 64 + 32 * 32 + 16 * 16 + 8 * 8 + 4 * 4);
        assert!(!FOIL_ICONS[..i].contains(&icon));
        assert!(!FOIL_COLORS[..i].contains(&FOIL_COLORS[i]));
        assert_eq!(icon.starts_with("aero_m_"), i >= FIN_DEFAULT);
        assert_eq!(AEROFOILS[i].kind == FoilKind::Fin, i >= FIN_DEFAULT);
    }
}
