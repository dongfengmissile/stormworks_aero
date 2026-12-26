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

/// Converts an SWML `swml_input::format` chord (e.g. `"F7"`, `"Ctrl+num0"`, `"mouse4"`, `"None"`)
/// into the `stormworks_core::bind` key syntax. Returns `None` for keys not in `imgui::Key`
/// (e.g. `F13`..`F24` or `Super+` chords).
pub fn swml_binding_to_bind(chord: &str) -> Option<String> {
    let chord = chord.trim();
    if chord.is_empty() || chord.eq_ignore_ascii_case("none") {
        return Some(String::from("None"));
    }
    let mut out = String::new();
    let mut parts = chord.split('+').map(str::trim).peekable();
    while let Some(part) = parts.next() {
        if parts.peek().is_some() {
            match part.to_ascii_lowercase().as_str() {
                "ctrl" => out.push_str("Ctrl+"),
                "shift" => out.push_str("Shift+"),
                "alt" => out.push_str("Alt+"),
                _ => return None,
            }
            continue;
        }
        let lower = part.to_ascii_lowercase();
        let mapped: &str = match lower.as_str() {
            "a" => "A", "b" => "B", "c" => "C", "d" => "D", "e" => "E", "f" => "F", "g" => "G",
            "h" => "H", "i" => "I", "j" => "J", "k" => "K", "l" => "L", "m" => "M", "n" => "N",
            "o" => "O", "p" => "P", "q" => "Q", "r" => "R", "s" => "S", "t" => "T", "u" => "U",
            "v" => "V", "w" => "W", "x" => "X", "y" => "Y", "z" => "Z",
            "0" => "Alpha0", "1" => "Alpha1", "2" => "Alpha2", "3" => "Alpha3", "4" => "Alpha4",
            "5" => "Alpha5", "6" => "Alpha6", "7" => "Alpha7", "8" => "Alpha8", "9" => "Alpha9",
            "f1" => "F1", "f2" => "F2", "f3" => "F3", "f4" => "F4", "f5" => "F5", "f6" => "F6",
            "f7" => "F7", "f8" => "F8", "f9" => "F9", "f10" => "F10", "f11" => "F11", "f12" => "F12",
            "mouse1" => "MouseLeft", "mouse2" => "MouseRight", "mouse3" => "MouseMiddle",
            "mouse4" => "MouseX1", "mouse5" => "MouseX2",
            "backspace" => "Backspace", "tab" => "Tab", "enter" => "Enter", "escape" => "Escape",
            "space" => "Space", "pageup" => "PageUp", "pagedown" => "PageDown", "end" => "End",
            "home" => "Home", "left" => "LeftArrow", "up" => "UpArrow", "right" => "RightArrow",
            "down" => "DownArrow", "insert" => "Insert", "delete" => "Delete", "plus" => "Equal",
            "minus" => "Minus", "comma" => "Comma", "period" => "Period", "pause" => "Pause",
            "capslock" => "CapsLock", "printscreen" => "PrintScreen",
            "lsuper" => "LeftSuper", "rsuper" => "RightSuper", "menu" => "Menu",
            "num0" => "Keypad0", "num1" => "Keypad1", "num2" => "Keypad2", "num3" => "Keypad3",
            "num4" => "Keypad4", "num5" => "Keypad5", "num6" => "Keypad6", "num7" => "Keypad7",
            "num8" => "Keypad8", "num9" => "Keypad9",
            "nummultiply" => "KeypadMultiply", "numplus" => "KeypadAdd", "numminus" => "KeypadSubtract",
            "numdecimal" => "KeypadDecimal", "numdivide" => "KeypadDivide",
            "numlock" => "NumLock", "scrolllock" => "ScrollLock",
            "lshift" => "LeftShift", "rshift" => "RightShift",
            "lctrl" => "LeftCtrl", "rctrl" => "RightCtrl",
            "lalt" => "LeftAlt", "ralt" => "RightAlt",
            "semicolon" => "Semicolon", "slash" => "Slash", "grave" => "GraveAccent",
            "lbracket" => "LeftBracket", "backslash" => "Backslash", "rbracket" => "RightBracket",
            "apostrophe" => "Apostrophe",
            _ => return None,
        };
        out.push_str(mapped);
    }
    Some(out)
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
        fn list() -> [Setting; 22] {
            let labels = [
                ("Plugin flight model", "Use custom aerodynamics instead of stock air physics. Water physics are unchanged."),
                ("Propeller and rotor model", "Simulate propellers and rotors with blade-element theory and propwash."),
                ("Vortex ring state", "Rotors lose lift when descending into their own downwash."),
                ("Ground effect", "Reduce induced drag near the ground or water."),
                ("Rotor blur", "Render motion blur on fast-spinning blades."),
                ("Jet exhaust smoke", "Enable exhaust smoke on jet engines."),
                ("Jet engine tweaks", "Increase jet thrust with airspeed (ram-air effect)."),
                ("Effects", "Show wingtip vortices, condensation, Mach clouds, rotor wash dust, and jet heat haze."),
                ("Condensation in any weather", "Show condensation effects regardless of humidity."),
                ("Addon and mission vehicles", "Apply custom aerodynamics to addon and mission vehicles."),
                ("G-force effects", "Seated players grey out, black out and pass out under high g, with red-out under negative g, and take damage at extreme g."),
                ("Wing flexibility & flutter", "Bend and twist wings under lift, G-loads, touchdown bounce, and flutter."),
                ("Wing flex affects flight", "Wing bending, twisting, and flutter affect lift, roll control, and handling."),
                ("Mach clouds", "Show transonic vapor cones around aircraft near the speed of sound."),
                ("Rotor wash dust", "Show dust, snow and spray kicked up by rotor downwash near the ground."),
                ("Heat haze", "Refract the view behind hot jet exhausts, with or without afterburner."),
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
                flag(15, DISPLAY, 1, &["aero_effects"]),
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

    fn flags() -> [(&'static str, &'static AtomicBool); 16] {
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
            ("aero_effects_heat_haze", &crate::fx::HEAT_HAZE),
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

    #[cfg(not(feature = "standalone"))]
    mod swml_keys {
        use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

        use super::{ANALYSIS_KEY, FLIGHT_DATA_KEY, VEHICLES_KEY};
        use crate::logging::log_line;

        const VK_F7: u32 = 0x76;
        const VK_F8: u32 = 0x77;
        const VK_F9: u32 = 0x78;

        static USE_FALLBACK_ANALYSIS: AtomicBool = AtomicBool::new(false);
        static USE_FALLBACK_VEHICLES: AtomicBool = AtomicBool::new(false);
        static USE_FALLBACK_FLIGHT: AtomicBool = AtomicBool::new(false);
        static FALLBACK_ANALYSIS: AtomicBool = AtomicBool::new(false);
        static FALLBACK_VEHICLES: AtomicBool = AtomicBool::new(false);
        static FALLBACK_FLIGHT: AtomicBool = AtomicBool::new(false);

        static WAS_PAUSED: AtomicBool = AtomicBool::new(false);
        static SYNC_TICKS: AtomicU32 = AtomicU32::new(0);

        extern "C" {
            fn aero_shim_action_list(out: *mut u8, cap: u32) -> u32;
        }

        fn on_analysis(down: bool) {
            if down && USE_FALLBACK_ANALYSIS.load(Ordering::Relaxed) {
                FALLBACK_ANALYSIS.store(true, Ordering::Relaxed);
            }
        }

        fn on_vehicles(down: bool) {
            if down && USE_FALLBACK_VEHICLES.load(Ordering::Relaxed) {
                FALLBACK_VEHICLES.store(true, Ordering::Relaxed);
            }
        }

        fn on_flight(down: bool) {
            if down && USE_FALLBACK_FLIGHT.load(Ordering::Relaxed) {
                FALLBACK_FLIGHT.store(true, Ordering::Relaxed);
            }
        }

        pub(crate) fn install_keys() {
            let after = c"action_photo_mode";
            let k_analysis = swml::input::Key { name: "analysis_window", key: VK_F7, label: c"Aero: Analysis window", after };
            let k_vehicles = swml::input::Key { name: "vehicle_list", key: VK_F8, label: c"Aero: Vehicle list", after };
            let k_flight = swml::input::Key { name: "flight_data", key: VK_F9, label: c"Aero: Flight data", after };
            let ok_a = swml::input::on_key(&k_analysis, on_analysis);
            let ok_v = swml::input::on_key(&k_vehicles, on_vehicles);
            let ok_f = swml::input::on_key(&k_flight, on_flight);
            if ok_a && ok_v && ok_f {
                log_line("swml keybinds registered (F7/F8/F9 in Settings > Controls)");
                sync_keys();
            } else {
                log_line(&format!("swml keybinds registration partial/unavailable (analysis={ok_a} vehicles={ok_v} flight={ok_f})"));
            }
        }

        fn apply_binding(chord: &str, bind: &stormworks_core::bind::Bind, fallback: &AtomicBool) {
            if let Some(mapped) = crate::settings::swml_binding_to_bind(chord) {
                if bind.set(&mapped) {
                    fallback.store(false, Ordering::Relaxed);
                    return;
                }
            }
            // Key outside imgui::Key (e.g. F13-F24 or Super+ chord): let SWML's action callback drive it.
            let _ = bind.set("None");
            fallback.store(true, Ordering::Relaxed);
        }

        fn sync_keys() {
            let need = unsafe { aero_shim_action_list(std::ptr::null_mut(), 0) };
            if need == 0 || need > 1 << 20 {
                return;
            }
            let mut buf = vec![0u8; need as usize];
            let got = unsafe { aero_shim_action_list(buf.as_mut_ptr(), buf.len() as u32) };
            if got == 0 {
                return;
            }
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let Ok(text) = std::str::from_utf8(&buf[..end]) else { return };
            let Ok(val) = swml::json::parse(text) else { return };
            let Some(items) = val.as_array() else { return };
            for item in items {
                let (Some(name), Some(binding)) = (item.get("name").and_then(|v| v.as_str()), item.get("binding").and_then(|v| v.as_str())) else {
                    continue;
                };
                match name {
                    "aero.analysis_window" => apply_binding(binding, &ANALYSIS_KEY, &USE_FALLBACK_ANALYSIS),
                    "aero.vehicle_list" => apply_binding(binding, &VEHICLES_KEY, &USE_FALLBACK_VEHICLES),
                    "aero.flight_data" => apply_binding(binding, &FLIGHT_DATA_KEY, &USE_FALLBACK_FLIGHT),
                    _ => {}
                }
            }
        }

        pub(crate) fn poll_keys() {
            let paused = stormworks_core::ui_pass::pause_open();
            let left_pause = WAS_PAUSED.swap(paused, Ordering::Relaxed) && !paused;
            let tick = SYNC_TICKS.fetch_add(1, Ordering::Relaxed);
            if left_pause || tick % 60 == 0 {
                sync_keys();
            }
        }

        pub(crate) fn take_fallback_analysis() -> bool {
            FALLBACK_ANALYSIS.swap(false, Ordering::Relaxed)
        }
        pub(crate) fn take_fallback_vehicles() -> bool {
            FALLBACK_VEHICLES.swap(false, Ordering::Relaxed)
        }
        pub(crate) fn take_fallback_flight_data() -> bool {
            FALLBACK_FLIGHT.swap(false, Ordering::Relaxed)
        }
    }

    #[cfg(feature = "standalone")]
    mod swml_keys {
        pub(crate) fn install_keys() {}
        pub(crate) fn poll_keys() {}
        pub(crate) fn take_fallback_analysis() -> bool { false }
        pub(crate) fn take_fallback_vehicles() -> bool { false }
        pub(crate) fn take_fallback_flight_data() -> bool { false }
    }

    pub(crate) use swml_keys::{install_keys, poll_keys, take_fallback_analysis, take_fallback_flight_data, take_fallback_vehicles};
}
#[cfg(windows)]
pub(crate) use file::{
    install_keys, load, poll_keys, save, take_fallback_analysis, take_fallback_flight_data, take_fallback_vehicles, ANALYSIS_KEY, FLIGHT_DATA_KEY, UNDO_KEY, VEHICLES_KEY, WING_PICK_KEY,
    WING_SELECT_KEY,
};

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

    #[test]
    fn heat_haze_and_parent_save_independently() {
        let old = encode(&[("aero_effects", false)]);
        assert_eq!(decode(&old, "aero_effects_heat_haze"), None);
        let text = encode(&[("aero_effects_heat_haze", false), ("aero_effects", true)]);
        assert_eq!(decode(&text, "aero_effects"), Some(true));
        assert_eq!(decode(&text, "aero_effects_heat_haze"), Some(false));
    }

    #[test]
    fn swml_bindings_map_to_valid_imgui_binds() {
        for (swml_chord, expected) in [
            ("F7", "F7"),
            ("None", "None"),
            ("Ctrl+F6", "Ctrl+F6"),
            ("Shift+0", "Shift+Alpha0"),
            ("Alt+left", "Alt+LeftArrow"),
            ("num0", "Keypad0"),
            ("plus", "Equal"),
            ("mouse4", "MouseX1"),
            ("K", "K"),
        ] {
            let mapped = swml_binding_to_bind(swml_chord).expect(swml_chord);
            assert_eq!(mapped, expected);
            #[cfg(windows)]
            assert!(stormworks_core::bind::parse(&mapped).is_some(), "unparseable bind: {mapped}");
        }
        assert_eq!(swml_binding_to_bind("F13"), None);
        assert_eq!(swml_binding_to_bind("Super+K"), None);
    }
}
