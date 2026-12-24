//! A rotor part's room for a head, from its definition's meshes: shared by the plugin (meshes
//! read from the loaded definition) and `tools/hubview` (meshes read from the game's files), so
//! both build the same kit.

use super::{base_fit, strip_base, Fit, Mounts};
use crate::rotor::bladebend::Mesh;

/// Highest point of `m` above any spot within `r` of the shaft (vertical rays).
pub fn top_within(m: &Mesh, r: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    let n = 9;
    for a in 0..n {
        for b in 0..n {
            let (x, z) = (r * (2.0 * a as f64 / (n - 1) as f64 - 1.0), r * (2.0 * b as f64 / (n - 1) as f64 - 1.0));
            if x.hypot(z) > r {
                continue;
            }
            for t in m.indices.chunks_exact(3) {
                let p: [[f64; 3]; 3] = std::array::from_fn(|k| m.verts[t[k] as usize].pos.map(|c| c as f64));
                let d = (p[1][0] - p[0][0]) * (p[2][2] - p[0][2]) - (p[2][0] - p[0][0]) * (p[1][2] - p[0][2]);
                if d.abs() < 1e-12 {
                    continue;
                }
                let w1 = ((x - p[0][0]) * (p[2][2] - p[0][2]) - (p[2][0] - p[0][0]) * (z - p[0][2])) / d;
                let w2 = ((p[1][0] - p[0][0]) * (z - p[0][2]) - (x - p[0][0]) * (p[1][2] - p[0][2])) / d;
                if w1 >= 0.0 && w2 >= 0.0 && w1 + w2 <= 1.0 {
                    let y = p[0][1] + w1 * (p[1][1] - p[0][1]) + w2 * (p[2][1] - p[0][1]);
                    best = Some(best.map_or(y, |b: f64| b.max(y)));
                }
            }
        }
    }
    best
}

/// A top power connection, from the hub mesh: the game's coaxial hubs end at a voxel's top face
/// (y = 0.125 + 0.25 k) in an open shaft ring of radius 0.068 around the connection's octagon.
/// Hubs with a top connection (`rotor_coaxial_{small,large,light,prop,prop_small}`) end so; the
/// `_end` parts, the large, huge and tail rotors do not (rom definitions, 2026-12).
pub fn port_of(hub: &Mesh) -> Option<f64> {
    let top = hub.verts.iter().map(|v| v.pos[1] as f64).fold(f64::MIN, f64::max);
    let k = ((top - 0.125) / 0.25).round();
    if (top - (0.125 + 0.25 * k)).abs() > 0.003 {
        return None;
    }
    let r_min = hub.verts.iter().filter(|v| (v.pos[1] as f64 - top).abs() < 0.002).map(|v| (v.pos[0] as f64).hypot(v.pos[2] as f64)).fold(f64::MAX, f64::min);
    (0.06..0.075).contains(&r_min).then_some(top)
}

/// A rotor part: its blade mesh (scale 1), blade height and mast base, and the room its base
/// (`mesh_data`) and hub (`mesh_0`) leave a head.
#[derive(Clone, Debug)]
pub struct Part {
    pub blade: Mesh,
    pub height: f64,
    pub mast_base: f64,
    /// The base's top under the mast (an open base: its bottom) and the hub's top.
    pub floor: f64,
    pub ceiling: f64,
    /// The top power connection's height (`Fit::port`).
    pub port: Option<f64>,
    /// A coaxial base with its dummy swashplate stripped (`base_fit`): the base, its floor and
    /// the actuators' mounts.
    pub stripped: Option<(Mesh, f64, Mounts)>,
}

impl Part {
    pub fn new(blade: Mesh, base: Option<&Mesh>, base_name: Option<&str>, hub: Option<&Mesh>, height: f64, mast_base: f64) -> Part {
        let lo = |m: &Mesh| m.verts.iter().map(|v| v.pos[1] as f64).fold(f64::MAX, f64::min);
        let floor = base.and_then(|b| top_within(b, 0.12)).or(base.map(lo)).or(hub.map(lo)).unwrap_or(mast_base);
        let ceiling = hub.map(|h| h.verts.iter().map(|v| v.pos[1] as f64).fold(f64::MIN, f64::max)).unwrap_or(height + 0.25);
        let stripped = base.zip(base_name.and_then(base_fit)).and_then(|(b, f)| {
            let s = strip_base(b, f.strip)?;
            let fl = top_within(&s, 0.12).unwrap_or(floor);
            Some((s, fl, f.mounts))
        });
        let port = hub.and_then(port_of);
        Part { blade, height, mast_base, floor, ceiling, port, stripped }
    }

    /// An Aircraft Propeller's fit: the hub and spinner from the hub mesh's base (`mast_base`), the
    /// blades from the shaft (`cut`, inside the hub) to the tip at the game's blade `length`
    /// setting, `width` × as wide, the chord measured at 0.75 R.
    pub fn prop_fit(&self, blades: usize, length: f64, width: f64) -> Option<Fit> {
        let s = crate::defs::PropDef::scale(length);
        let span = crate::rotor::bladebend::span_of(&self.blade)?;
        let tip = span.root + span.len;
        let (chord, thick) = super::section(&self.blade, 0.75 * tip)?;
        let root = self.blade.verts.iter().map(|v| (v.pos[0] as f64).hypot(v.pos[2] as f64)).fold(f64::MAX, f64::min);
        let fit = Fit { height: self.height, floor: self.mast_base, ceiling: self.ceiling, cut: root * s, chord: chord * s, thick: thick * s, radius: tip * s, root: root * s, blades, scale: s, mounts: None, width: 1.0, pivot: self.mast_base, mast: 0.0, port: None };
        (fit.radius > fit.cut && fit.height > fit.floor).then(|| fit.widened(width))
    }

    /// The fit for `blades` blades at the game's blade `length` setting, blade `width` (× the
    /// part's) and mast tilt `mast` (rad); `strip`: on the stripped coaxial base (else the head
    /// stands over the base as the game draws it).
    /// `port`: the head drives a rotor through the part's top connection (`Fit::port`).
    pub fn fit(&self, blades: usize, length: f64, width: f64, mast: f64, strip: bool, port: bool) -> Option<Fit> {
        let s = crate::defs::PropDef::scale(length);
        let (floor, mounts) = match (&self.stripped, strip) {
            (Some((_, f, m)), true) => (*f, Some(*m)),
            _ => (self.floor, None),
        };
        Fit::of_blade(&self.blade, self.height, floor, self.ceiling, blades, s).map(|f| Fit { mounts, pivot: self.mast_base, mast, port: self.port.filter(|_| port), ..f }.widened(width))
    }
}
