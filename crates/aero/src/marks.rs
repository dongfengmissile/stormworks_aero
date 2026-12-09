//! Designations stored on the components themselves: the `aero` attribute on each `<c>` of the
//! vehicle XML, and in memory a table keyed by component pointer. Marks follow their part through
//! save/load, copy/paste and undo, wherever it ends up.

pub use stormworks_core::marks::GEN;
use stormworks_core::marks as raw;

use crate::physics::model::{Designations, Switches};
use crate::physics::prop::Hub;
use crate::vehicle::Comp;
use crate::physics::wing::{aerofoil_index, Role, AEROFOILS};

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
    /// Rotor mast tilt, degrees (`MAST_TILT_RANGE`): + leans the shaft toward the part's +z, the
    /// way forward cyclic tilts the disc.
    pub mast_tilt: Option<f32>,
    /// Rotor hub type (None: auto).
    pub hub: Option<Hub>,
    /// Rotor blade stiffness, x a typical blade's (`BLADE_STIFFNESS_RANGE`).
    pub blade_stiffness: Option<f32>,
    /// Rotor lag damping, x the hub's own (`LAG_DAMPING_RANGE`).
    pub lag_damping: Option<f32>,
    /// Static wing pre-bend ratio at 0G (`FLEX_PREBEND_RANGE`, fraction of wing span; negative = droop).
    pub flex_prebend: Option<f32>,
    /// A player spawned the vehicle (set by the host on each body's first part as it spawns).
    /// Not a designation: a vehicle with only this still has its wings found automatically.
    pub player: bool,
    /// Tokens this version does not know (a newer plugin's, or the mechanisms plugin's joint
    /// settings in older files), written back unchanged.
    pub other: Vec<String>,
}

/// Blade width multiplier range.
pub const BLADE_WIDTH_RANGE: (f32, f32) = (0.25, 2.0);
/// Rotor mast tilt range, degrees.
pub const MAST_TILT_RANGE: (f32, f32) = (-20.0, 20.0);
/// Rotor blade stiffness multiplier range.
pub const BLADE_STIFFNESS_RANGE: (f32, f32) = (0.5, 2.0);
/// Rotor lag damping multiplier range.
pub const LAG_DAMPING_RANGE: (f32, f32) = (0.0, 2.0);
/// Static wing pre-bend range (fraction of wing span at 0G; negative = droop, positive = upward arch).
pub const FLEX_PREBEND_RANGE: (f32, f32) = (-0.20, 0.20);

fn foil_id(i: usize) -> &'static str {
    AEROFOILS[i.min(AEROFOILS.len() - 1)].id
}

impl Mark {
    pub fn is_empty(&self) -> bool {
        *self == Mark::default()
    }

    /// Attribute value: space-separated `w`, `s` / `s:<n>`, `r:<role>`, `f:<foil>`, `fd:<foil>`, `ff:<foil>`,
    /// `fm:on|off`, `vrs:on|off`, `pm:on|off`, `ge:on|off`, `js:on|off`, `bw:<width>`, `sh:prop|rotor`, `mt:<deg>`,
    /// `hub:teeter|hinged|hingeless|coax_lower|coax_upper`, `bs:<stiffness>`, `ld:<lag damping>`, `pl`.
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
        t.extend(self.blade_stiffness.map(|b| format!("bs:{b:.2}")));
        t.extend(self.lag_damping.map(|d| format!("ld:{d:.2}")));
        t.extend(self.flex_prebend.filter(|p| p.abs() >= 0.0005).map(|p| format!("fp:{p:.3}")));
        if self.player {
            t.push("pl".into());
        }
        t.extend(self.other.iter().cloned());
        t.join(" ")
    }

    /// Unknown tokens (a newer plugin's) are kept in `other`.
    pub fn decode(s: &str) -> Mark {
        let mut m = Mark::default();
        for tok in s.split_whitespace() {
            match tok.split_once(':') {
                None if tok == "w" => m.wing = true,
                None if tok == "s" => m.split = Some(1),
                None if tok == "pl" => m.player = true,
                Some(("s", v)) => m.split = v.parse().ok().filter(|n| *n > 0),
                Some(("r", v)) => m.role = Role::parse(v).filter(|r| *r != Role::None),
                Some(("f", v)) => m.foil = aerofoil_index(v),
                Some(("fd", v)) => m.default_foil = aerofoil_index(v),
                Some(("ff", v)) => m.default_fin = aerofoil_index(v),
                // The blade shape choice (propeller/rotor), dropped 2026-12: the part's own is used.
                Some(("sh", "prop" | "rotor")) => {}
                Some(("mt", v)) => m.mast_tilt = v.parse::<f32>().ok().filter(|d| d.is_finite() && *d != 0.0).map(|d| d.clamp(MAST_TILT_RANGE.0, MAST_TILT_RANGE.1)),
                Some(("hub", v)) if Hub::parse(v).is_some() => m.hub = Hub::parse(v),
                Some(("bs", v)) => m.blade_stiffness = v.parse::<f32>().ok().filter(|b| b.is_finite()).map(|b| b.clamp(BLADE_STIFFNESS_RANGE.0, BLADE_STIFFNESS_RANGE.1)),
                Some(("ld", v)) => m.lag_damping = v.parse::<f32>().ok().filter(|d| d.is_finite()).map(|d| d.clamp(LAG_DAMPING_RANGE.0, LAG_DAMPING_RANGE.1)),
                Some(("bw", v)) => m.blade_width = v.parse::<f32>().ok().filter(|w| w.is_finite()).map(|w| w.clamp(BLADE_WIDTH_RANGE.0, BLADE_WIDTH_RANGE.1)),
                Some(("fp", v)) => m.flex_prebend = v.parse::<f32>().ok().filter(|p| p.is_finite() && p.abs() >= 0.0005).map(|p| p.clamp(FLEX_PREBEND_RANGE.0, FLEX_PREBEND_RANGE.1)),
                Some((k, v)) if m.sw.tokens().iter().any(|(t, _)| *t == k) => {
                    if let Some((_, slot)) = m.sw.tokens().into_iter().find(|(t, _)| *t == k) {
                        *slot = on_off(v);
                    }
                }
                _ => m.other.push(tok.to_string()),
            }
        }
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
            blade_stiffness: des.stiffness.get(&c.pos).map(|&b| b as f32),
            lag_damping: des.lag_damping.get(&c.pos).map(|&d| d as f32),
            flex_prebend: (first && des.flex_prebend.abs() >= 0.0005).then_some((des.flex_prebend as f32).clamp(FLEX_PREBEND_RANGE.0, FLEX_PREBEND_RANGE.1)),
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
        if let Some(b) = m.blade_stiffness {
            d.stiffness.insert(c.pos, b as f64);
        }
        if let Some(l) = m.lag_damping {
            d.lag_damping.insert(c.pos, l as f64);
        }
    }
    d.default_foil = marks.iter().find_map(|m| m.default_foil).unwrap_or(0);
    d.default_fin = marks.iter().find_map(|m| m.default_fin);
    d.sw = marks.iter().fold(Switches::default(), |a, m| a.or(m.sw));
    d.flex_prebend = marks.iter().find_map(|m| m.flex_prebend).unwrap_or(0.0) as f64;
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
        d.flex_prebend = d.flex_prebend.or(m.flex_prebend);
    }
    if d.is_empty() {
        return;
    }
    let mut seen = std::collections::HashSet::new();
    for (p, _) in parts.iter().filter(|(_, b)| seen.insert(*b)) {
        let mut m = t.get(p).map_or_else(Mark::default, |s| Mark::decode(s));
        (m.default_foil, m.default_fin, m.sw, m.flex_prebend) = (d.default_foil, d.default_fin, d.sw, d.flex_prebend);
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
    fn mast_tilt_round_trips_and_clamps() {
        let m = Mark { mast_tilt: Some(-7.5), ..Default::default() };
        assert_eq!(m.encode(), "mt:-7.5");
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("mt:45").mast_tilt, Some(MAST_TILT_RANGE.1));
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
    fn round_trips() {
        let comps: Vec<Comp> = (0..4).map(|i| comp([i, 0, 0])).collect();
        let mut d = Designations::default();
        d.wings.extend([[1, 0, 0], [2, 0, 0]]);
        d.splits.insert([2, 0, 0], 1);
        d.splits.insert([1, 0, 0], 3);
        d.roles.insert([3, 0, 0], Role::Roll);
        d.foils.insert([1, 0, 0], 2);
        d.default_foil = 4;
        d.default_fin = Some(9);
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
    fn flex_prebend_round_trips_and_clamps() {
        let m = Mark { flex_prebend: Some(-0.065), ..Default::default() };
        assert_eq!(m.encode(), "fp:-0.065");
        assert_eq!(Mark::decode(&m.encode()), m);
        assert_eq!(Mark::decode("fp:0.5").flex_prebend, Some(FLEX_PREBEND_RANGE.1));
        assert_eq!(Mark::decode("fp:-0.5").flex_prebend, Some(FLEX_PREBEND_RANGE.0));
        assert_eq!(Mark::decode("fp:0").flex_prebend, None);
        assert_eq!(Mark::decode("fp:nan").flex_prebend, None);
        let mut comps = [comp([0, 0, 0]), comp([1, 0, 0])];
        comps[1].body = 1;
        let des = Designations { flex_prebend: -0.065, ..Default::default() };
        let marks = from_designations(&des, &comps);
        assert_eq!(marks[0].flex_prebend, Some(-0.065));
        assert_eq!(marks[1].flex_prebend, Some(-0.065));
        let back = to_designations(&comps, &marks).unwrap();
        assert!((back.flex_prebend - (-0.065)).abs() < 1e-6);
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
