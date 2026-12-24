//! The Aircraft Propeller's pass-through power connection (`marks` `pt`, the part panel's
//! Pass-through row): a front power connection that drives a propeller stacked in front at the
//! same shaft speed, as the coaxial rotor parts pass theirs (knowledge/vehicle-model.md, "Link
//! formation").
//!
//! The game passes power through a force emitter that has two power logic nodes, and links two
//! parts where a power surface and its node meet another part's. The Aircraft Propeller has one,
//! so its definition text gets a front surface and a second power node (appended last, so the
//! existing nodes keep their indices) as the game reads the file (`file_read_text`), and
//! every Aircraft Propeller is set up for pass-through. Per part, just before the game builds a
//! body's power networks (`vehicle_build_fluid_shaft_networks`), a part with Pass-through off has
//! its second slot emptied and unbridged as if it had one node, so nothing links to its front; its
//! front face is hidden by the chunk builder hooks (`coaxport`). Both hooks or neither.

/// The front connection's top: voxel (0, 1, 0)'s +y face, part metres.
pub const PORT_Y: f64 = 0.375;

/// The definition text, recognised by fields only the vanilla Aircraft Propeller has together.
const KEYS: [&[u8]; 3] = [b"name=\"Aircraft Propeller\"", b"mesh_data_name=\"meshes/component_aircraft_propeller_static.mesh\"", b"flags=\"5\""];
const NODE_LABEL: &str = "RPS";
const SURFACE: &str = "<surface orientation=\"2\" rotation=\"0\" shape=\"3\" trans_type=\"1\"><position x=\"0\" y=\"1\" z=\"0\"/></surface>";

fn node() -> String {
    format!("<logic_node orientation=\"2\" label=\"{NODE_LABEL}\" type=\"2\" description=\"\"><position x=\"0\" y=\"1\" z=\"0\"/></logic_node>")
}

/// The definition text with the front surface and node added, or None if it is not the vanilla
/// Aircraft Propeller's or already has them.
pub fn patched(text: &[u8]) -> Option<Vec<u8>> {
    let has = |k: &[u8]| text.windows(k.len()).any(|w| w == k);
    if !KEYS.iter().all(|k| has(k)) || has(format!("label=\"{NODE_LABEL}\"").as_bytes()) {
        return None;
    }
    let at = |k: &[u8]| {
        let mut hits = text.windows(k.len()).enumerate().filter(|(_, w)| *w == k).map(|(i, _)| i);
        let first = hits.next()?;
        hits.next().is_none().then_some(first)
    };
    let (s, n) = (at(b"</surfaces>")?, at(b"</logic_nodes>")?);
    let mut ins = [(s, SURFACE.to_string()), (n, node())];
    ins.sort_by_key(|x| x.0);
    let mut out = Vec::with_capacity(text.len() + 512);
    let mut from = 0;
    for (i, add) in ins {
        out.extend_from_slice(&text[from..i]);
        out.extend_from_slice(add.as_bytes());
        from = i;
    }
    out.extend_from_slice(&text[from..]);
    Some(out)
}

#[cfg(windows)]
pub(crate) mod hooks {
    use super::*;
    use std::ffi::c_void;
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    use crate::logging::log_line;
    use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};

    const FILE_NAME: &[u8] = b"aircraft_propeller.xml";
    const OFF_NET_COMPONENTS: usize = 0x3B0;

    /// Force emitter power slots A (the back connection) and B, their node records, the bridge each
    /// holds to the other, and A's value the init sets to 1e6 when there is a B (1.0 from the
    /// constructor) (`force_emitter_init_ports_slots`).
    const OFF_SLOT_A: usize = 0x1B8;
    const OFF_SLOT_B: usize = 0x208;
    const OFF_A_RECORD: usize = 0x1D0;
    const OFF_B_RECORD: usize = 0x220;
    const OFF_A_BRIDGE: usize = 0x1F0;
    const OFF_B_BRIDGE: usize = 0x240;
    const OFF_A_PASS: usize = 0x200;

    type ReadText = unsafe extern "system" fn(usize, usize, usize, usize) -> u8;
    type Networks = unsafe extern "system" fn(usize, usize) -> usize;
    type Reserve = unsafe extern "system" fn(usize, u32);
    type FindPort = unsafe extern "system" fn(usize, u32, u32, u32, u8, u32) -> usize;

    static ORIGINAL_READ_TEXT: stormworks_core::hook::Original<ReadText> = stormworks_core::hook::Original::new();
    static ORIGINAL_NETWORKS: stormworks_core::hook::Original<Networks> = stormworks_core::hook::Original::new();
    static LIVE: AtomicBool = AtomicBool::new(false);
    static PATCH_LOGS: AtomicU32 = AtomicU32::new(0);
    static GATE_LOGS: AtomicU32 = AtomicU32::new(0);

    /// The definitions get the front connection (both hooks in).
    pub(crate) fn live() -> bool {
        LIVE.load(Ordering::Relaxed)
    }

    unsafe extern "system" fn read_text_detour(fs: usize, mode: usize, path: usize, out: usize) -> u8 {
        let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_READ_TEXT) else { return 1 };
        // The path is freed inside: look at it first.
        let ours = std::panic::catch_unwind(|| is_ours(path)).unwrap_or(false);
        let failed = orig(fs, mode, path, out);
        if failed == 0 && ours {
            let _ = std::panic::catch_unwind(|| patch_text(out));
        }
        failed
    }

    /// The path gstring names the Aircraft Propeller's definition file.
    unsafe fn is_ours(g: usize) -> bool {
        if g < PTR_MIN || !readable(g, 16) {
            return false;
        }
        let (data, len) = (read_usize_at(g), read_u32_at(g + 8) as usize);
        data >= PTR_MIN && (FILE_NAME.len()..4096).contains(&len) && readable(data, len) && std::slice::from_raw_parts(data as *const u8, len).ends_with(FILE_NAME)
    }

    /// Splice the front connection into the game's gstring `{char*, u32 len, u32 cap}`.
    unsafe fn patch_text(g: usize) {
        if g < PTR_MIN || !readable(g, 16) {
            return;
        }
        let (data, len) = (read_usize_at(g), read_u32_at(g + 8) as usize);
        if data < PTR_MIN || len == 0 || len > 1 << 20 || !readable(data, len) {
            return;
        }
        let text = std::slice::from_raw_parts(data as *const u8, len);
        let Some(new) = patched(text) else {
            if text.windows(KEYS[0].len()).any(|w| w == KEYS[0]) {
                log_line(&format!("propeller pass-through: an Aircraft Propeller definition ({len} bytes) not recognised; left as it is"));
            }
            return;
        };
        let Some(r_res) = stormworks_core::addrs::get().gstr_reserve else { return };
        let base = stormworks_core::state::MODULE_BASE.load(Ordering::Relaxed);
        let reserve: Reserve = std::mem::transmute(base + r_res);
        reserve(g, new.len() as u32 + 1);
        let data = read_usize_at(g);
        if data < PTR_MIN || (read_u32_at(g + 12) as usize) < new.len() + 1 {
            log_line("propeller pass-through: definition text not grown; Aircraft Propeller left as it is");
            return;
        }
        std::ptr::copy_nonoverlapping(new.as_ptr(), data as *mut u8, new.len());
        *((data + new.len()) as *mut u8) = 0;
        *((g + 8) as *mut u32) = new.len() as u32;
        if PATCH_LOGS.fetch_add(1, Ordering::Relaxed) < 2 {
            log_line("propeller pass-through: Aircraft Propeller definition given its front power connection");
        }
    }

    unsafe extern "system" fn networks_detour(x: usize, a2: usize) -> usize {
        let _ = std::panic::catch_unwind(|| gate(x));
        stormworks_core::hook::get_orig(&ORIGINAL_NETWORKS).map_or(0, |orig| orig(x, a2))
    }

    /// Set each Aircraft Propeller's second slot by its Pass-through setting, as the init would with
    /// one power node (off) or two (on).
    unsafe fn gate(x: usize) {
        let Some(comps) = stormworks_core::editor::ring(x + OFF_NET_COMPONENTS, 1 << 20) else { return };
        let Some(r_find) = stormworks_core::addrs::get().find_port else { return };
        let base = stormworks_core::state::MODULE_BASE.load(Ordering::Relaxed);
        let find: FindPort = std::mem::transmute(base + r_find);
        let (mut on, mut off) = (0, 0);
        for c in comps {
            if c < PTR_MIN || !readable(c + OFF_B_BRIDGE, 8) || !readable(c + 0x58, 8) {
                continue;
            }
            let def = read_usize_at(c + 0x58);
            if def < PTR_MIN || !crate::game::editor::def_name(def).is_some_and(|n| crate::marks::aircraft_propeller(&n)) {
                continue;
            }
            let b = find(def, 1, 0, 2, 0, 0);
            if b < PTR_MIN {
                continue; // the definition was loaded before the plugin: no front connection
            }
            let pass = crate::marks::get(c).and_then(|m| m.prop).is_some_and(|p| p.pass());
            let w = |o: usize, v: usize| *((c + o) as *mut usize) = v;
            if pass {
                w(OFF_B_RECORD, b);
                *((c + OFF_A_PASS) as *mut f32) = 1.0e6;
                if read_usize_at(c + OFF_A_RECORD) >= PTR_MIN {
                    w(OFF_A_BRIDGE, c + OFF_SLOT_B);
                    w(OFF_B_BRIDGE, c + OFF_SLOT_A);
                }
                on += 1;
            } else {
                w(OFF_B_RECORD, 0);
                w(OFF_A_BRIDGE, 0);
                w(OFF_B_BRIDGE, 0);
                *((c + OFF_A_PASS) as *mut f32) = 1.0;
                off += 1;
            }
        }
        if on + off > 0 && GATE_LOGS.fetch_add(1, Ordering::Relaxed) < 40 {
            log_line(&format!("propeller pass-through: power networks built with {on} propellers passing power through, {off} not"));
        }
    }

    /// Install both hooks or neither (under `hook::Exclusive`, at startup, before a world loads its
    /// definitions).
    pub(crate) unsafe fn install(base: usize) {
        let addrs = stormworks_core::addrs::get();
        let (Some(r_read), Some(r_net), Some(_), Some(_)) = (addrs.read_text, addrs.networks, addrs.gstr_reserve, addrs.find_port) else {
            log_line("propeller pass-through: game functions not resolved; no Pass-through");
            return;
        };
        // The gate first: a definition patched while the gate is not in would link every propeller.
        #[cfg(feature = "standalone")]
        {
            let targets: [stormworks_core::hook::Target<'_>; 2] = [
                ("propeller pass-through network", Some(r_net), networks_detour as *mut c_void, ORIGINAL_NETWORKS.slot()),
                ("propeller pass-through definition", Some(r_read), read_text_detour as *mut c_void, ORIGINAL_READ_TEXT.slot()),
            ];
            if let Err(e) = stormworks_core::hook::install_group(base, &targets) {
                log_line(&format!("propeller pass-through: {e}"));
                return;
            }
        }
        #[cfg(not(feature = "standalone"))]
        {
            let _ = std::ptr::null::<c_void>();
            let (a_net, a_read) = (base + r_net, base + r_read);
            if !(crate::hook::verify(a_net, &[]) && crate::hook::verify(a_read, &[])) {
                log_line("propeller pass-through: invalid address");
                return;
            }
            if !swml::hook_address!(a_net, networks_detour, ORIGINAL_NETWORKS) {
                log_line("propeller pass-through: network hook failed");
                return;
            }
            if !swml::hook_address!(a_read, read_text_detour, ORIGINAL_READ_TEXT) {
                let _ = swml::hooks::unhook(a_net);
                log_line("propeller pass-through: definition hook failed");
                return;
            }
        }
        LIVE.store(true, Ordering::Relaxed);
        log_line("propeller pass-through: hooks installed");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patches_only_the_vanilla_aircraft_propeller_once() {
        let path = std::path::PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".local/share/Steam/steamapps/common/Stormworks/rom/data/definitions");
        let Ok(text) = std::fs::read(path.join("aircraft_propeller.xml")) else { return };
        let out = patched(&text).expect("patched");
        let s = String::from_utf8(out.clone()).unwrap();
        // The new node comes after the existing ones, the surface inside <surfaces>.
        assert!(s.find(NODE_LABEL).unwrap() > s.find("label=\"Collective\"").unwrap());
        assert!(s.find(SURFACE).unwrap() < s.find("</surfaces>").unwrap());
        assert_eq!(patched(&out), None, "applied twice");
        for other in ["propeller.xml", "propeller_pitch.xml", "tail_rotor.xml", "rotor_coaxial_prop.xml", "large_propeller.xml"] {
            if let Ok(t) = std::fs::read(path.join(other)) {
                assert_eq!(patched(&t), None, "{other}");
            }
        }
    }
}
