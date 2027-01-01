//! Dedicated workbench inventory categories for Aero Modular Jet (`aj_*`) parts:
//! - 16: "Aero Jet Engines 1x1"
//! - 17: "Aero Jet Engines 2x2"
//! - 18: "Aero Jet Engines 3x3"
//! - 19..=23: "Aero Jet Engines 5x5" through "13x13"
//!
//! Component XMLs stay on vanilla category 11 so vehicles and mods remain safe without the
//! plugin. At runtime, definitions are only retagged temporarily during the workbench chooser's
//! sort/layout pass and restored unconditionally via a `Drop` guard before returning, avoiding
//! out-of-bounds indexing in the game's fixed 16-entry definition registry rebuilds.

use crate::modjet::catalog::{lookup, SizeClass};

pub const CAT_JET_1X1: u32 = 16;
pub const CAT_JET_2X2: u32 = 17;
pub const CAT_JET_3X3: u32 = 18;
pub const CAT_JET_5X5: u32 = 19;
pub const CAT_JET_7X7: u32 = 20;
pub const CAT_JET_9X9: u32 = 21;
pub const CAT_JET_11X11: u32 = 22;
pub const CAT_JET_13X13: u32 = 23;

/// Category display heading for custom Aero Jet category IDs.
pub fn category_label(cat: u32) -> Option<&'static str> {
    match cat {
        CAT_JET_1X1 => Some("Aero Jet Engines 1x1"),
        CAT_JET_2X2 => Some("Aero Jet Engines 2x2"),
        CAT_JET_3X3 => Some("Aero Jet Engines 3x3"),
        CAT_JET_5X5 => Some("Aero Jet Engines 5x5"),
        CAT_JET_7X7 => Some("Aero Jet Engines 7x7"),
        CAT_JET_9X9 => Some("Aero Jet Engines 9x9"),
        CAT_JET_11X11 => Some("Aero Jet Engines 11x11"),
        CAT_JET_13X13 => Some("Aero Jet Engines 13x13"),
        _ => None,
    }
}

/// Custom inventory category ID for a modular jet part definition name or XML display name.
pub fn category_for_part(name: &str) -> Option<u32> {
    if let Some(spec) = lookup(name) {
        return Some(match spec.name {
            "aj_adapter_3to1" => CAT_JET_1X1,
            "aj_adapter_2to1" => CAT_JET_2X2,
            "aj_adapter_3to2" => CAT_JET_3X3,
            "aj_adapter_5to3" => CAT_JET_5X5,
            _ => match spec.size {
                SizeClass::Small => CAT_JET_1X1,
                SizeClass::Compact => CAT_JET_2X2,
                SizeClass::Medium => CAT_JET_3X3,
                SizeClass::Large => CAT_JET_5X5,
                SizeClass::Huge => CAT_JET_7X7,
                SizeClass::Wide => CAT_JET_9X9,
                SizeClass::Jumbo => CAT_JET_11X11,
                SizeClass::Mega => CAT_JET_13X13,
            },
        });
    }
    // Fallback for XML display names. Match adapters before the core size suffix.
    if name.starts_with("Aero Jet ") {
        let base = name.strip_suffix(" (Block)").unwrap_or(name);
        if base.contains("3x3 to 2x2") {
            return Some(CAT_JET_3X3);
        }
        if base.contains("2x2 to 1x1") || base.ends_with(" 2x2") {
            return Some(CAT_JET_2X2);
        }
        if base.contains("3x3 to 1x1") || base.ends_with(" 1x1") {
            return Some(CAT_JET_1X1);
        }
        if base.contains("13x13 to ") || base.ends_with(" 13x13") {
            return Some(CAT_JET_13X13);
        }
        if base.contains("11x11 to ") || base.ends_with(" 11x11") {
            return Some(CAT_JET_11X11);
        }
        if base.contains("9x9 to ") || base.ends_with(" 9x9") {
            return Some(CAT_JET_9X9);
        }
        if base.contains("7x7 to ") || base.ends_with(" 7x7") {
            return Some(CAT_JET_7X7);
        }
        if base.contains("5x5 to 3x3") || base.ends_with(" 5x5") {
            return Some(CAT_JET_5X5);
        }
        if base.ends_with(" 3x3") {
            return Some(CAT_JET_3X3);
        }
    }
    None
}

#[cfg(windows)]
pub(crate) use hooks::install;

#[cfg(windows)]
mod hooks {
    use std::cell::Cell;
    #[cfg(feature = "standalone")]
    use std::ffi::c_void;
    #[cfg(feature = "logging")]
    use std::sync::atomic::AtomicBool;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use stormworks_core::editor::def_string;
    use stormworks_core::hook::{get_orig, Original};
    use stormworks_core::memory::{readable, PTR_MAX, PTR_MIN};
    use stormworks_core::toolbar::GStr;

    use super::{category_for_part, category_label};
    use crate::logging::log_line;
    use crate::memory::{read_u32_at, read_usize_at};
    use crate::offsets::{OFF_DEF_CATEGORY, OFF_DEF_NAME};

    type CategoryNameFn = unsafe extern "system" fn(*mut GStr, u32) -> *mut GStr;
    type ChooserSortLayoutFn = unsafe extern "system" fn(usize, usize, u8, u8) -> usize;
    type ChooserCatLayoutFn = unsafe extern "system" fn(usize, usize, u8) -> usize;
    type GStrReserveFn = unsafe extern "system" fn(*mut GStr, u32);

    static ORIGINAL_CAT_NAME: Original<CategoryNameFn> = Original::new();
    static ORIGINAL_CHOOSER_LAYOUT: Original<ChooserSortLayoutFn> = Original::new();
    static ORIGINAL_CAT_LAYOUT: Original<ChooserCatLayoutFn> = Original::new();
    static GSTR_RESERVE: AtomicUsize = AtomicUsize::new(0);
    #[cfg(feature = "logging")]
    static LOGGED_ONCE: AtomicBool = AtomicBool::new(false);

    thread_local! {
        static RETAG_DEPTH: Cell<u32> = const { Cell::new(0) };
    }

    // `c_ui_component_chooser::chooser_panel` component list ring and item offsets.
    #[cfg(feature = "logging")]
    const OFF_PANEL_MODE: usize = 0x58;
    const OFF_PANEL_RING_ITEMS: usize = 0x60;
    const OFF_PANEL_RING_CAP: usize = 0x68;
    const OFF_PANEL_RING_HEAD: usize = 0x6C;
    const OFF_PANEL_RING_COUNT: usize = 0x70;
    const OFF_BTN_DESC: usize = 0x58;
    const OFF_DESC_TYPE: usize = 0x00;
    const OFF_DESC_DEF: usize = 0x08;
    const OFF_DEF_DISPLAY_NAME: usize = 0x298;

    fn mem_ok(p: usize, len: usize) -> bool {
        (PTR_MIN..PTR_MAX).contains(&p) && readable(p, len)
    }

    struct RestoreGuard {
        saved: Vec<(usize, u32)>,
        entered: bool,
    }

    impl Drop for RestoreGuard {
        fn drop(&mut self) {
            for &(def, orig) in &self.saved {
                unsafe {
                    *((def + OFF_DEF_CATEGORY) as *mut u32) = orig;
                }
            }
            if self.entered {
                RETAG_DEPTH.with(|d| d.set(d.get().saturating_sub(1)));
            }
        }
    }

    unsafe extern "system" fn category_name_detour(out: *mut GStr, cat: u32) -> *mut GStr {
        if let Some(label) = category_label(cat) {
            let reserve_addr = GSTR_RESERVE.load(Ordering::Relaxed);
            if !out.is_null() && reserve_addr != 0 {
                let reserve: GStrReserveFn = std::mem::transmute(reserve_addr);
                let mut g = GStr { data: std::ptr::null_mut(), len: 0, cap: 0 };
                reserve(&mut g, label.len() as u32 + 1);
                if !g.data.is_null() {
                    std::ptr::copy_nonoverlapping(label.as_ptr(), g.data, label.len());
                    *g.data.add(label.len()) = 0;
                    g.len = label.len() as u32;
                }
                out.write(g);
                return out;
            }
        }
        match get_orig(&ORIGINAL_CAT_NAME) {
            Some(orig) => orig(out, cat),
            None => out,
        }
    }

    unsafe fn retag_panel_defs(panel: usize, _from: &str) -> RestoreGuard {
        let already = RETAG_DEPTH.with(|d| {
            let cur = d.get();
            d.set(cur + 1);
            cur > 0
        });
        if already {
            return RestoreGuard { saved: Vec::new(), entered: true };
        }
        let mut saved: Vec<(usize, u32)> = Vec::new();
        if !mem_ok(panel, OFF_PANEL_RING_COUNT + 4) {
            return RestoreGuard { saved, entered: true };
        }
        #[cfg(feature = "logging")]
        let mode = read_u32_at(panel + OFF_PANEL_MODE);
        let items = read_usize_at(panel + OFF_PANEL_RING_ITEMS);
        let cap = read_u32_at(panel + OFF_PANEL_RING_CAP) as usize;
        let head = read_u32_at(panel + OFF_PANEL_RING_HEAD) as usize;
        let count = read_u32_at(panel + OFF_PANEL_RING_COUNT) as usize;
        if cap == 0 || count == 0 || count > cap || cap > 65_536 || !mem_ok(items, cap * 8) {
            return RestoreGuard { saved, entered: true };
        }
        for i in 0..count {
            let btn = read_usize_at(items + ((head + i) % cap) * 8);
            if !mem_ok(btn, OFF_BTN_DESC + 8) {
                continue;
            }
            let desc = read_usize_at(btn + OFF_BTN_DESC);
            if !mem_ok(desc, OFF_DESC_DEF + 8) || read_u32_at(desc + OFF_DESC_TYPE) != 0 {
                continue;
            }
            let def = read_usize_at(desc + OFF_DESC_DEF);
            if !mem_ok(def, OFF_DEF_CATEGORY + 4) {
                continue;
            }
            let id_name = def_string(def, OFF_DEF_NAME);
            let disp_name = def_string(def, OFF_DEF_DISPLAY_NAME);
            let orig = read_u32_at(def + OFF_DEF_CATEGORY);
            let custom = id_name
                .as_deref()
                .and_then(category_for_part)
                .or_else(|| disp_name.as_deref().and_then(category_for_part));
            let Some(custom) = custom else { continue };
            if saved.iter().any(|&(d, _)| d == def) {
                continue;
            }
            if orig != custom {
                *((def + OFF_DEF_CATEGORY) as *mut u32) = custom;
                saved.push((def, orig));
            }
        }
        #[cfg(feature = "logging")]
        if !LOGGED_ONCE.swap(true, Ordering::Relaxed) {
            log_line(&format!(
                "modjet inventory ({_from}): mode={mode} count={count} retagged={}",
                saved.len()
            ));
        }
        RestoreGuard { saved, entered: true }
    }

    unsafe extern "system" fn chooser_sort_layout_detour(panel: usize, a2: usize, a3: u8, sort_flag: u8) -> usize {
        let _guard = retag_panel_defs(panel, "sort_layout");
        match get_orig(&ORIGINAL_CHOOSER_LAYOUT) {
            Some(orig) => orig(panel, a2, a3, sort_flag),
            None => 0,
        }
    }

    unsafe extern "system" fn chooser_cat_layout_detour(panel: usize, a2: usize, a3: u8) -> usize {
        let _guard = retag_panel_defs(panel, "cat_layout");
        match get_orig(&ORIGINAL_CAT_LAYOUT) {
            Some(orig) => orig(panel, a2, a3),
            None => 0,
        }
    }

    pub(crate) unsafe fn install(base: usize) {
        let a = stormworks_core::addrs::get();
        let (Some(rva_name), Some(rva_layout), Some(rva_cat_layout), Some(rva_reserve)) =
            (a.category_name, a.chooser_sort_layout, a.chooser_cat_layout, a.gstr_reserve)
        else {
            log_line("modjet inventory categories: required addresses not resolved; keeping default category");
            return;
        };
        GSTR_RESERVE.store(base + rva_reserve, Ordering::Relaxed);
        #[cfg(feature = "standalone")]
        {
            if let Err(e) = crate::hook::install_rva(
                "category_name",
                base,
                Some(rva_name),
                category_name_detour as *mut c_void,
                &ORIGINAL_CAT_NAME,
            ) {
                log_line(&format!("modjet inventory categories: {e}"));
                return;
            }
            if let Err(e) = crate::hook::install_rva(
                "chooser_sort_layout",
                base,
                Some(rva_layout),
                chooser_sort_layout_detour as *mut c_void,
                &ORIGINAL_CHOOSER_LAYOUT,
            ) {
                log_line(&format!("modjet inventory categories: {e}"));
                return;
            }
            if let Err(e) = crate::hook::install_rva(
                "chooser_cat_layout",
                base,
                Some(rva_cat_layout),
                chooser_cat_layout_detour as *mut c_void,
                &ORIGINAL_CAT_LAYOUT,
            ) {
                log_line(&format!("modjet inventory categories: {e}"));
                return;
            }
            log_line("modjet inventory categories installed (1x1 / 2x2 / 3x3 / 5x5 / 7x7 / 9x9 / 11x11 / 13x13)");
        }
        #[cfg(not(feature = "standalone"))]
        {
            let at_name = base + rva_name;
            let at_layout = base + rva_layout;
            let at_cat_layout = base + rva_cat_layout;
            let ok = crate::hook::verify(at_name, &[])
                && swml::hook_address!(at_name, category_name_detour, ORIGINAL_CAT_NAME)
                && crate::hook::verify(at_layout, &[])
                && swml::hook_address!(at_layout, chooser_sort_layout_detour, ORIGINAL_CHOOSER_LAYOUT)
                && crate::hook::verify(at_cat_layout, &[])
                && swml::hook_address!(at_cat_layout, chooser_cat_layout_detour, ORIGINAL_CAT_LAYOUT);
            if ok {
                log_line("modjet inventory categories installed (1x1 / 2x2 / 3x3 / 5x5 / 7x7 / 9x9 / 11x11 / 13x13)");
            } else {
                log_line("modjet inventory categories: SWML hook failed; keeping default category");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modjet::catalog::PARTS;

    #[test]
    fn every_modjet_part_maps_to_expected_size_category() {
        let mut counts = [0usize; 8];
        for p in PARTS {
            let cat = category_for_part(p.name).expect("every catalog part maps to a category");
            match cat {
                CAT_JET_1X1 => counts[0] += 1,
                CAT_JET_2X2 => counts[1] += 1,
                CAT_JET_3X3 => counts[2] += 1,
                CAT_JET_5X5 => counts[3] += 1,
                CAT_JET_7X7 => counts[4] += 1,
                CAT_JET_9X9 => counts[5] += 1,
                CAT_JET_11X11 => counts[6] += 1,
                CAT_JET_13X13 => counts[7] += 1,
                _ => panic!("unexpected category {cat} for {}", p.name),
            }
        }
        assert_eq!(counts, [16, 16, 16, 16, 4, 4, 4, 4]);
        assert_eq!(category_for_part("aj_nozzle_tvc_2x2"), Some(CAT_JET_2X2));
        assert_eq!(category_for_part("aj_adapter_2to1"), Some(CAT_JET_2X2));
        assert_eq!(category_for_part("aj_adapter_3to2"), Some(CAT_JET_3X3));
        assert_eq!(category_for_part("Aero Jet Adapter 2x2 to 1x1"), Some(CAT_JET_2X2));
        assert_eq!(category_for_part("Aero Jet Adapter 3x3 to 2x2"), Some(CAT_JET_3X3));
        assert_eq!(category_for_part("Aero Jet Adapter 3x3 to 1x1"), Some(CAT_JET_1X1));
        assert_eq!(category_for_part("Aero Jet Intake 2x2 (Block)"), Some(CAT_JET_2X2));
        assert_eq!(category_label(CAT_JET_2X2), Some("Aero Jet Engines 2x2"));
        assert_eq!(category_for_part("Aero Jet Intake 13x13 (Block)"), Some(CAT_JET_13X13));
        assert_eq!(category_for_part("Aero Jet Turbofan 11x11 (Block)"), Some(CAT_JET_11X11));
        assert_eq!(category_for_part("Aero Jet Turbofan 9x9"), Some(CAT_JET_9X9));
        assert_eq!(category_for_part("Aero Jet Intake 11x11"), Some(CAT_JET_11X11));
        assert_eq!(category_for_part("Aero Jet Turbofan 13x13"), Some(CAT_JET_13X13));
        assert_eq!(category_label(CAT_JET_13X13), Some("Aero Jet Engines 13x13"));
        assert_eq!(category_for_part("Aero Jet Intake 7x7 (Block)"), Some(CAT_JET_7X7));
        assert_eq!(category_for_part("Aero Jet Turbofan 5x5 (Block)"), Some(CAT_JET_5X5));
        assert_eq!(category_for_part("Aero Jet Turbofan 7x7"), Some(CAT_JET_7X7));
        assert_eq!(category_label(CAT_JET_7X7), Some("Aero Jet Engines 7x7"));
        assert_eq!(category_for_part("aj_flex_duct_1x1"), Some(CAT_JET_1X1));
        assert_eq!(category_for_part("aj_flex_duct_3x3"), Some(CAT_JET_3X3));
        assert_eq!(category_for_part("aj_flex_duct_5x5"), Some(CAT_JET_5X5));
        assert_eq!(category_for_part("aero_jets/aj_intake_1x1.bin"), Some(CAT_JET_1X1));
        assert_eq!(category_for_part("aj_intake_3x3"), Some(CAT_JET_3X3));
        assert_eq!(category_for_part("aj_nozzle_var_5x5"), Some(CAT_JET_5X5));
        assert_eq!(category_for_part("aj_adapter_3to1"), Some(CAT_JET_1X1));
        assert_eq!(category_for_part("aj_nozzle_tvc_3x3"), Some(CAT_JET_3X3));
        assert_eq!(category_for_part("aj_adapter_5to3"), Some(CAT_JET_5X5));
        assert_eq!(category_for_part("jet_engine_combustion_chamber"), None);
        assert_eq!(category_label(CAT_JET_1X1), Some("Aero Jet Engines 1x1"));
        assert_eq!(category_label(CAT_JET_3X3), Some("Aero Jet Engines 3x3"));
        assert_eq!(category_label(CAT_JET_5X5), Some("Aero Jet Engines 5x5"));
        assert_eq!(category_label(11), None);
    }
}
