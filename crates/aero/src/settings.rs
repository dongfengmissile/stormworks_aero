//! The "All vehicles" settings, kept between game starts in `aero.xml` next to the game's
//! `save.xml` (%APPDATA%\Stormworks). It is the plugin's own file: the game never reads or
//! writes it, so the game's settings cannot be damaged, and without the plugin it just stays.

/// The file's text for these (name, value) settings.
pub fn encode(flags: &[(&str, bool)]) -> String {
    encode_all(flags, &[])
}

/// The file's text for boolean flags plus float settings.
pub fn encode_all(flags: &[(&str, bool)], floats: &[(&str, f32)]) -> String {
    let mut attrs: String = flags.iter().map(|(n, v)| format!(" {n}=\"{v}\"")).collect();
    for (n, v) in floats {
        if v.is_finite() {
            attrs.push_str(&format!(" {n}=\"{v:.3}\""));
        }
    }
    format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<aero{attrs}/>\n")
}

/// One setting from the file's text. None when it is missing or not `true` / `false` (a hand edit,
/// an older or newer plugin's file): the setting keeps its default.
pub fn decode(text: &str, name: &str) -> Option<bool> {
    crate::xml::tags(text).find(|t| t.name == "aero" && !t.close)?.get(name)?.trim().parse().ok()
}

/// One float setting from the file's text.
pub fn decode_f32(text: &str, name: &str) -> Option<f32> {
    crate::xml::tags(text).find(|t| t.name == "aero" && !t.close)?.get(name)?.trim().parse::<f32>().ok().filter(|v| v.is_finite())
}

#[cfg(windows)]
mod file {
    use std::sync::atomic::{AtomicBool, Ordering};

    use stormworks_core::bind::Bind;

    use crate::logging::log_line;

    pub(crate) static ANALYSIS_KEY: Bind = Bind::new("F7");
    pub(crate) static VEHICLES_KEY: Bind = Bind::new("F8");
    pub(crate) static FLIGHT_DATA_KEY: Bind = Bind::new("F9");
    pub(crate) static UNDO_KEY: Bind = Bind::new("Ctrl+Z");
    pub(crate) static WING_PICK_KEY: Bind = Bind::new("Ctrl");
    pub(crate) static WING_SELECT_KEY: Bind = Bind::new("Shift");

    /// SWPML manager exports (omitted from `swml` builds).
    #[cfg(feature = "standalone")]
    mod swpml_abi {
        use std::ffi::{c_char, CString};
        use std::sync::atomic::Ordering;
        use std::sync::OnceLock;

        use stormworks_core::host::standalone::swpml::{self, Setting, Value, MANAGED};

        use super::{flags, floats, ANALYSIS_KEY, FLIGHT_DATA_KEY, UNDO_KEY, VEHICLES_KEY, WING_PICK_KEY, WING_SELECT_KEY};

        /// What the mod manager shows: the "All vehicles" settings and every key.
        fn list() -> [Setting; 21] {
            let labels = [
                ("Plugin flight model", "Use custom aerodynamics instead of stock air physics. Water physics are unchanged."),
                ("Propeller and rotor model", "Simulate propellers and rotors with blade-element theory and propwash."),
                ("Vortex ring state", "Rotors lose lift when descending into their own downwash."),
                ("Ground effect", "Reduce induced drag near the ground or water."),
                ("Rotor blur", "Render motion blur on fast-spinning blades."),
                ("Jet exhaust smoke", "Enable exhaust smoke on jet engines."),
                ("Jet engine tweaks", "Increase jet thrust with airspeed (ram-air effect)."),
                ("Aerodynamic effects", "Enable wingtip vortices, wing condensation, and Mach clouds in humid air."),
                ("Condensation in any weather", "Show condensation effects regardless of humidity."),
                ("Addon and mission vehicles", "Apply custom aerodynamics to addon and mission vehicles."),
                ("G-force effects", "Seated players grey out, black out and pass out under high g, with red-out under negative g, and take damage at extreme g."),
                ("Wing flexibility & flutter", "Bend and twist wings under lift, G-loads, touchdown bounce, and flutter."),
                ("Wing flex affects flight", "Wing bending, twisting, and flutter affect lift, roll control, and handling."),
                ("Mach clouds", "Show transonic vapor cones around aircraft near the speed of sound."),
                ("Rotor wash dust", "Show dust, snow and spray kicked up by rotor downwash near the ground."),
            ];
            const FLIGHT: Option<&str> = Some("Flight");
            const DISPLAY: Option<&str> = Some("Display");
            let f = flags();
            let flag = |i: usize, section: Option<&'static str>, depth: u8, parents: &'static [&'static str]| Setting {
                id: f[i].0,
                label: labels[i].0,
                tip: labels[i].1,
                value: Value::Flag(f[i].1),
                section,
                depth,
                parents,
            };
            [
                flag(0, FLIGHT, 0, &[]),
                flag(9, FLIGHT, 1, &["flight_model"]),
                flag(1, FLIGHT, 1, &["flight_model"]),
                flag(2, FLIGHT, 2, &["propeller_model"]),
                flag(3, FLIGHT, 1, &["flight_model"]),
                flag(6, FLIGHT, 1, &["flight_model"]),
                flag(11, FLIGHT, 1, &[]),
                flag(12, FLIGHT, 2, &["wing_flex", "flight_model"]),
                flag(10, FLIGHT, 1, &["flight_model"]),
                flag(4, DISPLAY, 0, &[]),
                flag(5, DISPLAY, 0, &[]),
                flag(7, DISPLAY, 0, &[]),
                flag(8, DISPLAY, 1, &["aero_effects"]),
                flag(13, DISPLAY, 1, &["aero_effects"]),
                flag(14, DISPLAY, 1, &["aero_effects"]),
                Setting {
                    id: "analysis_window",
                    label: "Analysis window",
                    tip: "Open the workbench analysis window (sweeps, stability, voxel view).",
                    value: Value::Key(&ANALYSIS_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
                Setting {
                    id: "vehicle_list",
                    label: "Vehicle list (in flight)",
                    tip: "Show simulated vehicles sorted by distance, with camera tracking.",
                    value: Value::Key(&VEHICLES_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
                Setting {
                    id: "flight_data",
                    label: "Flight data (in flight)",
                    tip: "Show live airspeed, AoA, forces, CG/CoL markers, and stall indicators.",
                    value: Value::Key(&FLIGHT_DATA_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
                Setting {
                    id: "undo_designation",
                    label: "Undo (analysis window)",
                    tip: "Undo the last designation change.",
                    value: Value::Key(&UNDO_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
                Setting {
                    id: "wing_pick",
                    label: "New wing (Mark Blocks / Fill Body)",
                    tip: "Hold while clicking or dragging over blocks to start a new wing with them.",
                    value: Value::Hold(&WING_PICK_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
                Setting {
                    id: "wing_select",
                    label: "Select wing (Mark Blocks / Fill Body)",
                    tip: "Hold and click a wing to mark into it. A plain click or drag marks over any wing.",
                    value: Value::Hold(&WING_SELECT_KEY),
                    section: None,
                    depth: 0,
                    parents: &[],
                },
            ]
        }

        #[no_mangle]
        pub extern "C" fn swpml_describe() -> *const c_char {
            static TEXT: OnceLock<CString> = OnceLock::new();
            TEXT.get_or_init(|| {
                // Defaults: aero.xml as it was before the manager had the settings.
                let file = stormworks_core::plugin::appdata().join("aero.xml");
                if let Ok(text) = std::fs::read_to_string(file) {
                    for (name, flag) in flags() {
                        if let Some(v) = crate::settings::decode(&text, name) {
                            flag.store(v, Ordering::Relaxed);
                        }
                    }
                    for (name, slot, lo, hi) in floats() {
                        if let Some(v) = crate::settings::decode_f32(&text, name) {
                            slot.store(v.clamp(lo, hi).to_bits(), Ordering::Relaxed);
                        }
                    }
                }
                MANAGED.store(true, Ordering::Relaxed);
                CString::new(swpml::describe(&list())).unwrap_or_default()
            })
            .as_ptr()
        }

        /// # Safety
        /// NUL-terminated strings, from the mod loader.
        #[no_mangle]
        pub unsafe extern "C" fn swpml_set(id: *const c_char, value: *const c_char) {
            swpml::set(&list(), id, value)
        }

        /// # Safety
        /// A NUL-terminated string, from the mod loader.
        #[no_mangle]
        pub unsafe extern "C" fn swpml_get(id: *const c_char) -> *const c_char {
            swpml::get(&list(), id)
        }
    }

    fn flags() -> [(&'static str, &'static AtomicBool); 15] {
        [
            ("flight_model", &crate::game::flight::ENABLED),
            ("propeller_model", &crate::game::flight::PROPS),
            ("vortex_ring_state", &crate::game::flight::VRS),
            ("ground_effect", &crate::game::flight::GROUND),
            ("rotor_blur", &crate::rotor::blur::ENABLED),
            ("jet_smoke", &crate::game::hooks::JET_SMOKE),
            ("jet_speed_thrust", &crate::game::flight::JET_RAM),
            ("aero_effects", &crate::fx::ENABLED),
            ("aero_effects_any_weather", &crate::fx::ANY_WEATHER),
            ("addon_vehicles", &crate::game::flight::ADDON_VEHICLES),
            ("g_force", &crate::game::flight::G_FORCE),
            ("wing_flex", &crate::game::flight::WING_FLEX),
            ("wing_flex_aero", &crate::game::flight::WING_FLEX_AERO),
            ("aero_effects_mach_clouds", &crate::fx::MACH_CLOUDS),
            ("aero_effects_rotor_dust", &crate::fx::DUST),
        ]
    }

    fn floats() -> [(&'static str, &'static std::sync::atomic::AtomicU32, f32, f32); 1] {
        [("g_force_intensity", &crate::game::flight::G_FORCE_INTENSITY, 0.25, 3.0)]
    }

    /// At start-up. No file (first run) or an unreadable one: the defaults stay.
    pub(crate) fn load() {
        let Some(text) = stormworks_core::host::read_settings("aero.xml") else { return };
        for (name, flag) in flags() {
            if let Some(v) = super::decode(&text, name) {
                flag.store(v, Ordering::Relaxed);
            }
        }
        for (name, slot, lo, hi) in floats() {
            if let Some(v) = super::decode_f32(&text, name) {
                slot.store(v.clamp(lo, hi).to_bits(), Ordering::Relaxed);
            }
        }
        log_line(&format!("settings read from aero.xml: {}", text.lines().last().unwrap_or_default()));
    }

    /// After a change. Persisted atomically through the active host backend.
    pub(crate) fn save() {
        let fl: Vec<(&str, f32)> = floats().iter().map(|(n, s, lo, hi)| (*n, f32::from_bits(s.load(Ordering::Relaxed)).clamp(*lo, *hi))).collect();
        let text = super::encode_all(&flags().map(|(n, f)| (n, f.load(Ordering::Relaxed))), &fl);
        if let Err(e) = stormworks_core::host::write_settings("aero.xml", &text) {
            log_line(&e);
        }
    }
}
#[cfg(windows)]
pub(crate) use file::{load, save, ANALYSIS_KEY, FLIGHT_DATA_KEY, UNDO_KEY, VEHICLES_KEY, WING_PICK_KEY, WING_SELECT_KEY};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_file_reads_back_and_bad_values_keep_the_default() {
        let text = encode(&[("flight_model", false), ("rotor_blur", true)]);
        assert_eq!(decode(&text, "flight_model"), Some(false));
        assert_eq!(decode(&text, "rotor_blur"), Some(true));
        assert_eq!(decode(&text, "ground_effect"), None);
        assert_eq!(decode("<aero flight_model=\"maybe\"/>", "flight_model"), None);
        assert_eq!(decode("", "flight_model"), None);
        assert_eq!(decode("<aero flight_model=\"fal", "flight_model"), None);
        let with_f = encode_all(&[("flight_model", true)], &[("g_force_intensity", 1.5)]);
        assert_eq!(decode_f32(&with_f, "g_force_intensity"), Some(1.5));
        assert_eq!(decode_f32(&with_f, "missing"), None);
    }
}
