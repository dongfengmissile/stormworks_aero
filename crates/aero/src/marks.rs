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
        for tok in s.split_whitespace() {
            let (k, v) = tok.split_once(':').map_or((tok, None), |(k, v)| (k, Some(v)));
            if prop.parse_token(k, v) {
                continue;
            }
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
