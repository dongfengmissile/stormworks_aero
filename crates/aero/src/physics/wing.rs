//! Lifting panels: FAR's legacy wing model (`FARWingAerodynamicModel`,
//! `FARWingInteraction`, `FARControllableSurface`; GPLv3) on panels built from
//! voxels instead of KSP wing parts.
//!
//! A panel is a connected run of wing cells of one body: user-selected blocks,
//! vanilla wing parts, or one vanilla control surface / control-role sub-grid.

use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

use crate::physics::body::aero_pos;
use crate::math::{v3, V3};
use crate::voxel::{Grid, DIRS, EMPTY, INTERIOR, VOXEL_M};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum Role {
    #[default]
    None,
    Pitch,
    Roll,
    Yaw,
    Flap,
}

impl Role {
    pub const ALL: [Role; 5] = [Role::None, Role::Pitch, Role::Roll, Role::Yaw, Role::Flap];
    pub fn name(self) -> &'static str {
        match self {
            Role::None => "none",
            Role::Pitch => "pitch",
            Role::Roll => "roll",
            Role::Yaw => "yaw",
            Role::Flap => "flap",
        }
    }
    pub fn parse(s: &str) -> Option<Role> {
        Role::ALL.into_iter().find(|r| r.name() == s)
    }
}

/// Max control deflection (FAR `maxdeflect` / `maxdeflectFlap` defaults), radians.
pub const MAX_DEFLECT: f64 = 15.0 * PI / 180.0;

/// Section properties of a lifting surface. FAR has one built-in section (thin, symmetric);
/// these let a panel trade lift for drag like real aerofoils do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aerofoil {
    /// Stable id in the vehicle file's `aero` attribute.
    pub id: &'static str,
    pub name: &'static str,
    pub note: &'static str,
    /// Thickness / chord: profile drag form factor, drag-divergence Mach, wave drag.
    pub t_c: f64,
    /// Section Cl at zero angle of attack (camber); fades out by Mach 1.2.
    pub cl0: f64,
    /// Max section lift coefficient: sets the stall angle. FAR uses 1.6 for everything; a thin
    /// section reaches about 0.9 (NACA 64A006: 0.89 at Reynolds 5.8 million, NACA TN 1923).
    pub cl_max: f64,
    /// Korn technology factor: drag-divergence Mach = κ − t/c at zero lift (0.87 conventional, 0.95 supercritical).
    pub kappa: f64,
    /// Supersonic wave drag = k · (t/c)² / β: 16/3 biconvex, 4 double wedge, more for blunt noses.
    pub k_wave: f64,
    /// Fraction of ideal leading-edge suction retained by the nose, before shocks.
    pub le_suction: f64,
    pub kind: FoilKind,
}

/// Which list a section is offered in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FoilKind {
    Wing,
    Fin,
}

impl FoilKind {
    pub fn accepts(self, index: usize) -> bool {
        AEROFOILS.get(index).is_some_and(|f| f.kind == self)
    }
}

impl Aerofoil {
    /// Raymer's form factor on skin friction (≈ FAR's ×1.1 for the default section).
    pub fn form_factor(&self) -> f64 {
        1.0 + 2.4 * self.t_c + 100.0 * self.t_c.powi(4)
    }
    /// Zero-lift angle offset (rad), thin-airfoil theory: Cl = 2π(α − α₀).
    pub fn camber_aoa(&self) -> f64 {
        self.cl0 / (2.0 * PI)
    }
}

/// Selectable sections. The first is FAR's: its drag rise at Mach 0.8 and supersonic wave drag
/// 0.009216/β are those of a ~4 % symmetric section.
pub const AEROFOILS: [Aerofoil; 17] = [
    Aerofoil { id: "far", name: "Default (thin symmetric)", note: "Thin symmetric section with zero camber. Low drag, stalls at a moderate angle of attack.", t_c: 0.0416, cl0: 0.0, cl_max: 0.9, kappa: 0.8416, k_wave: 16.0 / 3.0, le_suction: 0.85, kind: FoilKind::Wing },
    Aerofoil { id: "naca4415", name: "NACA 4415 (high lift)", note: "Thick, heavily cambered section. High lift at low speed, higher drag at high speed.", t_c: 0.15, cl0: 0.45, cl_max: 1.75, kappa: 0.87, k_wave: 8.0, le_suction: 0.95, kind: FoilKind::Wing },
    Aerofoil { id: "naca2412", name: "NACA 2412 (general aviation)", note: "Moderate thickness and camber. Good all-round subsonic wing.", t_c: 0.12, cl0: 0.24, cl_max: 1.6, kappa: 0.87, k_wave: 8.0, le_suction: 0.93, kind: FoilKind::Wing },
    Aerofoil { id: "naca23015", name: "NACA 23015 (warbird)", note: "Thick section with mild camber. High maximum lift with little zero-AoA lift.", t_c: 0.15, cl0: 0.12, cl_max: 1.65, kappa: 0.87, k_wave: 8.0, le_suction: 0.95, kind: FoilKind::Wing },
    Aerofoil { id: "naca0012", name: "NACA 0012 (symmetric)", note: "Symmetric section with no camber. For tails, stabilizers, and aerobatic wings.", t_c: 0.12, cl0: 0.0, cl_max: 1.5, kappa: 0.87, k_wave: 8.0, le_suction: 0.95, kind: FoilKind::Wing },
    Aerofoil { id: "naca64a010", name: "NACA 64A010 (transonic)", note: "Thin symmetric section. Delays transonic drag rise at the cost of lower maximum lift.", t_c: 0.10, cl0: 0.0, cl_max: 1.3, kappa: 0.9, k_wave: 6.0, le_suction: 0.75, kind: FoilKind::Wing },
    Aerofoil { id: "supercritical", name: "Supercritical SC(2)-0712 (airliner)", note: "High-camber supercritical section. Efficient near Mach 1, high drag above Mach 1.", t_c: 0.12, cl0: 0.5, cl_max: 1.7, kappa: 0.95, k_wave: 8.0, le_suction: 0.93, kind: FoilKind::Wing },
    Aerofoil { id: "slotted0012", name: "Slotted symmetric (high AoA)", note: "Leading-edge slotted symmetric section. Delays stall to very high angles of attack, with higher drag. Good for all-moving tails and high-deflection flaps.", t_c: 0.14, cl0: 0.0, cl_max: 2.6, kappa: 0.86, k_wave: 9.0, le_suction: 0.90, kind: FoilKind::Wing },
    Aerofoil { id: "biconvex4", name: "Biconvex 4% (supersonic)", note: "Thin sharp-edged supersonic section. Lowest wave drag above Mach 1, low lift and early stall at low speed.", t_c: 0.04, cl0: 0.0, cl_max: 0.9, kappa: 0.87, k_wave: 16.0 / 3.0, le_suction: 0.15, kind: FoilKind::Wing },
    Aerofoil { id: "naca65a005", name: "NACA 65A004.8 (Fighter)", note: "Thin rounded nose for supersonic fighters. Better low-speed lift than a sharp biconvex wing.", t_c: 0.048, cl0: 0.08, cl_max: 1.15, kappa: 0.93, k_wave: 6.0, le_suction: 0.55, kind: FoilKind::Wing },
    Aerofoil { id: "naca64a006", name: "NACA 64A006 (Thin Sym)", note: "Thin symmetric section for fast jets and supersonic tails. Low wave drag and no camber trim moment.", t_c: 0.060, cl0: 0.00, cl_max: 0.98, kappa: 0.92, k_wave: 6.0, le_suction: 0.55, kind: FoilKind::Wing },
    Aerofoil { id: "supercritical10", name: "Supercritical 10%", note: "Lightly cambered supercritical section for fast transonic transports.", t_c: 0.100, cl0: 0.36, cl_max: 1.50, kappa: 0.95, k_wave: 7.5, le_suction: 0.90, kind: FoilKind::Wing },
    // Missile fins: thin sharp-edged sections (modified double wedge or biconvex, t/c ≈ 3–5 %,
    // NSWC TR 81-156). Wave drag k: 4 diamond, 8 hexagonal with a flat middle half, more blunt.
    // High-angle: sharp edges on low aspect ratio fins keep lifting through a leading-edge vortex.
    Aerofoil { id: "fin_hex4", name: "Hexagonal 4% (standard fin)", note: "Thin double-wedge fin with a flat center. Balanced drag and lift from subsonic to supersonic speeds.", t_c: 0.04, cl0: 0.0, cl_max: 1.2, kappa: 0.87, k_wave: 8.0, le_suction: 0.25, kind: FoilKind::Fin },
    Aerofoil { id: "fin_diamond3", name: "Diamond 3% (low drag)", note: "Very thin double-wedge fin. Lowest supersonic wave drag for long-range missiles, less lift at low speed.", t_c: 0.03, cl0: 0.0, cl_max: 1.0, kappa: 0.88, k_wave: 4.0, le_suction: 0.10, kind: FoilKind::Fin },
    Aerofoil { id: "fin_dogfight", name: "Sharp high-AoA (maneuvering)", note: "High-AoA fin section for tight turns on short-range missiles, with slightly more drag.", t_c: 0.035, cl0: 0.0, cl_max: 1.8, kappa: 0.86, k_wave: 6.0, le_suction: 0.20, kind: FoilKind::Fin },
    Aerofoil { id: "fin_round10", name: "Rounded 10% (subsonic)", note: "Thicker rounded-nose fin. Good subsonic lift and gentle stall, high supersonic drag. For ATGMs, glide bombs, and drones.", t_c: 0.10, cl0: 0.0, cl_max: 1.4, kappa: 0.87, k_wave: 8.0, le_suction: 0.85, kind: FoilKind::Fin },
    Aerofoil { id: "fin_flat", name: "Flat plate (rockets)", note: "Square-edged flat plate. Higher drag at all speeds and early stall. For unguided rockets.", t_c: 0.05, cl0: 0.0, cl_max: 0.9, kappa: 0.80, k_wave: 12.0, le_suction: 0.10, kind: FoilKind::Fin },
];

/// Default section of missile fin panels.
pub const FIN_DEFAULT: usize = 12;

/// Shelf order is independent of the stored section indices and IDs.
pub const FOIL_CATEGORIES: [&[usize]; 4] = [
    &[0, 1, 2, 3, 4, 7],
    &[5, 6, 11],
    &[9, 10, 8],
    &[FIN_DEFAULT, 13, 14, 15, 16],
];

pub fn aerofoil_index(id: &str) -> Option<usize> {
    AEROFOILS.iter().position(|a| a.id == id)
}

#[derive(Clone, Debug)]
pub struct Panel {
    /// Grid cells of this panel.
    pub cells: Vec<usize>,
    pub role: Role,
    /// Unit normal, chord (towards the leading edge) and span (root to tip) axes, body frame.
    pub n: V3,
    /// Camber is fixed in the as-built body frame, not relative to world up.
    pub camber_sign: f64,
    pub u: V3,
    pub s: V3,
    /// Semispan (root to tip), aerodynamic mean chord, taper, tan of mid-chord sweep (+ = tip aft).
    pub b: f64,
    pub mac: f64,
    pub area: f64,
    pub taper: f64,
    pub tan_sweep: f64,
    /// Area centroid, body frame.
    pub centroid: V3,
    /// One physical half-wing, independent of control cuts and section marks.
    pub planform: usize,
    pub section_mac: f64,
    /// Span reflected across a covered root. Ground attenuates induced flow, not geometry.
    pub system_span: f64,
    pub ground: f64,
    /// Upstream panel and incremental wake angle per unit lift coefficient.
    pub wake: Vec<(usize, f64)>,
    pub min_t_c: f64,
    /// FAR wing-group aspect ratio, from root/tip coverage.
    pub ar: f64,
    pub root_covered: f64,
    pub tip_covered: f64,
    /// Panel continuing this one past its tip (same wing, e.g. the outer panel of a cranked
    /// wing), with the number of tip-strip cells that run into it.
    pub tip_next: Option<(usize, f64)>,
    /// Neighbours ahead (+u) and behind (−u): (panel index, influence).
    pub fwd: Vec<(usize, f64)>,
    pub aft: Vec<(usize, f64)>,
    /// Biplane-style interference factor on Cl.
    pub interference: f64,
    /// +1/−1: deflection sign that makes a positive command give a positive moment/lift.
    pub ctrl_sign: f64,
    /// Section (index into `AEROFOILS`).
    pub foil: usize,
}

impl Panel {
    /// Signed leading- and trailing-edge tangents. For a fitted trapezoid the half-chord
    /// gradient is k / geometric AR; the aerodynamic mean chord is not S/b.
    pub fn edge_sweeps(&self) -> (f64, f64) {
        let k = (1.0 - self.taper) / (1.0 + self.taper);
        let half_gradient = k * self.area / (self.b * self.b);
        (self.tan_sweep + half_gradient, self.tan_sweep - half_gradient)
    }

    pub fn aerofoil(&self) -> Aerofoil {
        let mut af = AEROFOILS[self.foil.min(AEROFOILS.len() - 1)];
        af.t_c = af.t_c.max(self.min_t_c);
        af
    }

    /// Distance from a body-frame point to the panel's nearest cell (a voxel cube; `cell_pos`: a
    /// cell's centre, body frame), exact for swept, tapered and cranked panels. A panel without
    /// cells is a flat rectangle: MAC along `u`, `b` along `s`, about its centroid.
    pub fn distance(&self, p: V3, cell_pos: impl Fn(usize) -> V3) -> f64 {
        let out = |x: f64, len: f64| (x.abs() - 0.5 * len).max(0.0);
        if !self.cells.is_empty() {
            let to_cell = |c: usize| {
                let d = p - cell_pos(c);
                v3(out(d.x, VOXEL_M), out(d.y, VOXEL_M), out(d.z, VOXEL_M)).len()
            };
            return self.cells.iter().map(|&c| to_cell(c)).fold(f64::INFINITY, f64::min);
        }
        let d = p - self.centroid;
        let (c, s, n) = (out(d.dot(self.u), self.mac), out(d.dot(self.s), self.b), d.dot(self.n));
        (c * c + s * s + n * n).sqrt()
    }
}

/// What makes a cell a wing cell, and the panel it groups into.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub enum Key {
    Wing(u32),
    /// A vanilla control surface component.
    Comp(u32),
    /// A sub-grid body with a control role.
    Body(u32),
    /// Wing blocks of this body marked as separate wing number .1 (their own panels and wing).
    Split(u32, u32),
}

/// Build panels. `key_of(component index)` says whether a component's cells are wing cells.
/// `hinge_of(component index)`: a control surface's hinge (aero frame), which lies in its plane.
pub fn build_panels(grid: &Grid, key_of: &dyn Fn(u32) -> Option<(Key, Role)>, hinge_of: &dyn Fn(u32) -> Option<V3>, com: V3) -> Vec<Panel> {
    let n = grid.fill.len();
    let mut key: Vec<Option<(Key, Role)>> = vec![None; n];
    for i in 0..n {
        let o = grid.owner[i];
        if o != EMPTY && o != INTERIOR {
            key[i] = key_of(o);
        }
    }
    // Symmetry plane for splitting wings that run across the fuselage: the CoM's y.
    let mid_y = com.y;
    let mut panel_of = vec![usize::MAX; n];
    let mut panels = Vec::new();
    for start in 0..n {
        let Some((k, role)) = key[start] else {
            continue;
        };
        if panel_of[start] != usize::MAX {
            continue;
        }
        let mut cells = Vec::new();
        let mut queue = VecDeque::from([start]);
        panel_of[start] = panels.len();
        while let Some(i) = queue.pop_front() {
            cells.push(i);
            let c = grid.cell(i);
            for d in DIRS {
                let Some(j) = grid.index([c[0] + d[0], c[1] + d[1], c[2] + d[2]]) else {
                    continue;
                };
                if panel_of[j] == usize::MAX && key[j].map(|x| x.0) == Some(k) {
                    panel_of[j] = panels.len();
                    queue.push_back(j);
                }
            }
        }
        panels.push((k, role, cells));
    }
    // Split horizontal-ish wing panels that straddle the symmetry plane into left and right.
    let mut split = Vec::new();
    let mut centered = Vec::new();
    for (k, role, cells) in panels {
        let ys: Vec<f64> = cells.iter().map(|&i| aero_pos(grid.cell(i)).y - mid_y).collect();
        let left = ys.iter().filter(|y| **y < -0.01).count();
        let right = ys.iter().filter(|y| **y > 0.01).count();
        if matches!(k, Key::Wing(_) | Key::Split(..)) && left > 4 && right > 4 {
            let (l, r) = cells.iter().zip(&ys).fold((vec![], vec![]), |(mut l, mut r), (&c, &y)| {
                if y < 0.0 {
                    l.push(c)
                } else {
                    r.push(c)
                }
                (l, r)
            });
            // Keep each voxel's ownership unique, but share a symmetry-plane strip
            // aerodynamically when the two sides are exact mirror images.
            if left == right && left + right < cells.len() && cells.iter().all(|&i| {
                let [x, y, z] = grid.cell(i);
                let opposite = (2.0 * mid_y / VOXEL_M).round() as i32 - x;
                grid.index([opposite, y, z]).is_some_and(|j| panel_of[j] == panel_of[i])
            }) {
                centered.push((l[0], r[0]));
            }
            split.push((k, role, l));
            split.push((k, role, r));
        } else {
            split.push((k, role, cells));
        }
    }
    let mut out: Vec<Panel> = Vec::new();
    let mut drops: Vec<(&'static str, usize)> = Vec::new();
    for (k, role, cells) in split {
        let hinge = if let Key::Comp(o) = k { hinge_of(o) } else { None };
        match panel_geometry(grid, cells, role, com, hinge) {
            Ok(p) => out.push(p),
            Err(why) => match drops.iter_mut().find(|d| d.0 == why) {
                Some(d) => d.1 += 1,
                None => drops.push((why, 1)),
            },
        }
    }
    #[cfg(windows)]
    if !drops.is_empty() {
        crate::logging::log_line(&format!(
            "panels: {} built, dropped {}",
            out.len(),
            drops.iter().map(|(w, n)| format!("{n} x {w}")).collect::<Vec<_>>().join(", ")
        ));
    }
    let mut owner = vec![usize::MAX; n];
    for (pi, p) in out.iter().enumerate() {
        for &c in &p.cells {
            owner[c] = pi;
        }
    }
    planforms(grid, &mut out, &owner);
    for (l, r) in centered {
        let (i, j) = (owner[l], owner[r]);
        if i >= j || j >= out.len() {
            continue;
        }
        let (left, right) = out.split_at_mut(j);
        let (a, b) = (&mut left[i], &mut right[0]);
        let mid = (a.centroid + b.centroid) * 0.5;
        let y = (b.centroid.y - a.centroid.y) * 0.5;
        a.centroid = v3(mid.x, mid_y - y, mid.z);
        b.centroid = v3(mid.x, mid_y + y, mid.z);
        for (x, y) in [
            (&mut a.area, &mut b.area), (&mut a.b, &mut b.b), (&mut a.mac, &mut b.mac),
            (&mut a.ar, &mut b.ar), (&mut a.taper, &mut b.taper), (&mut a.tan_sweep, &mut b.tan_sweep),
            (&mut a.section_mac, &mut b.section_mac), (&mut a.system_span, &mut b.system_span), (&mut a.min_t_c, &mut b.min_t_c),
        ] {
            *x = (*x + *y) * 0.5;
            *y = *x;
        }
    }
    interactions(grid, &mut out, &owner);
    for i in 0..out.len() {
        let p = &out[i];
        let leading = p.role == Role::Flap && p.aft.iter().any(|&(j, _)| out[j].mac > p.mac);
        let sign = control_sign(p, com);
        out[i].ctrl_sign = if leading { -sign } else { sign };
    }
    wake_links(&mut out);
    out
}

/// Quasi-steady horseshoe wake. The induced angle grows from one to two times
/// the lifting-line angle downstream; height and lateral overlap limit its reach.
fn wake_links(panels: &mut [Panel]) {
    for i in 0..panels.len() {
        let tail = &panels[i];
        if tail.camber_sign == 0.0 {
            continue;
        }
        let half = 0.5 * tail.b * tail.s.y.abs();
        let mut wake = Vec::new();
        for (j, wing) in panels.iter().enumerate() {
            if wing.camber_sign == 0.0 || wing.planform == tail.planform || wing.n.dot(tail.n).abs() < 0.8 {
                continue;
            }
            let d = wing.centroid - tail.centroid;
            let gap = d.x - 0.5 * (wing.mac + tail.mac);
            if gap < VOXEL_M * 0.5 || half < 1e-6 {
                continue;
            }
            let span = wing.system_span;
            let width = 0.5 * wing.b * wing.s.y.abs();
            let overlap = (half.min(d.y + width) - (-half).max(d.y - width)).max(0.0) / (2.0 * half);
            let height = 1.0 / (1.0 + (d.z / (0.2 * span)).powi(2));
            let growth = 1.0 + d.x / d.x.hypot(0.5 * span);
            let chord_share = (wing.area / (wing.b * wing.section_mac)).min(1.0);
            // Elliptic loading: far-wake ε → 2 CL / (π AR). Oswald's drag loss
            // also includes profile losses and is not an extra circulation factor.
            let weight = overlap * height * growth * chord_share / (PI * wing.ar);
            if weight > 1e-6 {
                wake.push((j, weight));
            }
        }
        panels[i].wake = wake;
    }
}

/// Join face-connected, roughly coplanar panels on the same side of the root. Control
/// surfaces join across a chord cut but don't extend a fixed wing at its tip.
fn planforms(grid: &Grid, panels: &mut [Panel], owner: &[usize]) {
    for start in 0..panels.len() {
        if panels[start].planform != usize::MAX {
            continue;
        }
        panels[start].planform = start;
        let mut group = vec![start];
        let mut next = 0;
        while next < group.len() {
            let i = group[next];
            next += 1;
            let sd = grid_dir(panels[i].s);
            for &cell in &panels[i].cells {
                let c = grid.cell(cell);
                for d in DIRS {
                    let Some(k) = grid.index([c[0] + d[0], c[1] + d[1], c[2] + d[2]]) else { continue };
                    let j = owner[k];
                    if j == usize::MAX || panels[j].planform != usize::MAX {
                        continue;
                    }
                    let (p, q) = (&panels[i], &panels[j]);
                    if p.n.dot(q.n).abs() <= 0.85 || p.s.dot(q.s) <= 0.85 {
                        continue;
                    }
                    if (d == sd || d == sd.map(|v| -v)) && (p.role == Role::None) != (q.role == Role::None) {
                        continue;
                    }
                    panels[j].planform = start;
                    group.push(j);
                }
            }
        }
        let reference = group.iter().map(|&i| &panels[i]).max_by(|a, b| a.area.total_cmp(&b.area)).unwrap();
        let (s, u, n) = (reference.s, reference.u, reference.n);
        let cells: Vec<_> = group.iter().flat_map(|&i| panels[i].cells.iter().copied()).collect();
        let sum: f64 = group.iter().map(|&i| panels[i].area).sum();
        let (b, area, mac) = if group.len() == 1 {
            (reference.b, reference.area, reference.mac)
        } else {
            let strips = occupied_strips(cells.iter().map(|&c| aero_pos(grid.cell(c))), s, u);
            let b = (strips.last().unwrap().0 - strips[0].0 + 1) as f64 * VOXEL_M;
            (b, strips.iter().map(|t| t.1).sum::<f64>() * VOXEL_M, mean_chord(strips.iter().map(|t| t.1)))
        };
        let (root, tip) = end_coverage(grid, &cells, s, |c| owner[c] != usize::MAX && panels[owner[c]].planform == start);
        let ar = (b * b / area * (1.0 + root + 0.5 * tip)).clamp(0.25, 30.0);
        // Measure depth locally, not the height difference between root and tip of a dihedral wing.
        let axis = grid_dir(n).iter().position(|&d| d != 0).unwrap();
        let mut columns = HashMap::new();
        let mut depth = 1;
        for &c in &cells {
            let mut column = grid.cell(c);
            let h = std::mem::take(&mut column[axis]);
            let (lo, hi) = columns.entry(column).or_insert((h, h));
            *lo = (*lo).min(h);
            *hi = (*hi).max(h);
            depth = depth.max(*hi - *lo + 1);
        }
        for &i in &group {
            let p = &mut panels[i];
            p.ar = ar;
            p.section_mac = mac;
            p.system_span = b * (1.0 + root);
            // A single voxel cannot resolve the thickness of a thin section.
            p.min_t_c = if depth > 1 { depth as f64 * VOXEL_M / mac } else { 0.0 };
            // Coincident layers painted as separate panels share the projected area.
            p.area *= (area / sum).min(1.0);
        }
    }
}

pub use crate::math::{eigen3, extents, fit_line, principal, weighted_axes};

/// The plane between a thick fin's two sides: the area-weighted normal of the triangles facing
/// about `n0`, each turned to agree with it. A wedge fin (thick root, blunt trailing edge) tilts a
/// vertex fit by a fraction of a degree, a cant that rolls a missile with four of them.
pub fn side_normal(tris: &[[V3; 3]], n0: V3) -> Option<V3> {
    let sum = tris.iter().fold(V3::ZERO, |acc, t| {
        let c = (t[1] - t[0]).cross(t[2] - t[0]);
        let len = c.len();
        if len < 1e-12 || (c.dot(n0) / len).abs() < 0.95 {
            return acc;
        }
        acc + if c.dot(n0) < 0.0 { -c } else { c }
    });
    (sum.len() > 1e-12).then(|| sum.norm())
}

/// Lifting panel straight from a flat mesh piece (a missile fin, aero frame metres): plane fit
/// to its vertices (or to its sides, `tris`, when it has them), planform from their outline.
/// For fins far smaller than a voxel.
pub fn plate_panel(pts: &[V3], tris: &[[V3; 3]], cells: Vec<usize>, role: Role, com: V3) -> Option<Panel> {
    let (axes, mean) = principal(pts)?;
    let n = side_normal(tris, axes[0]).filter(|s| s.dot(axes[0]) > 0.98).unwrap_or(axes[0]);
    let fwd = v3(1.0, 0.0, 0.0);
    if n.x.abs() > 0.9 {
        return None; // faces the flow: no chord
    }
    let u = fwd.reject(n).norm();
    let mut s = n.cross(u).norm();
    let range = |s: V3| pts.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.dot(s)), b.max(p.dot(s))));
    let (lo, hi) = range(s);
    let b = hi - lo;
    if b < 1e-3 {
        return None;
    }
    // Span runs root to tip: the root is the end nearer the CoM line (the missile body).
    let off = |end: f64| {
        let sel: Vec<f64> = pts.iter().filter(|p| (p.dot(s) - end).abs() < 0.1 * b).map(|p| (*p - com).reject(fwd).len()).collect();
        sel.iter().sum::<f64>() / sel.len().max(1) as f64
    };
    if off(hi) < off(lo) {
        s = -s;
    }
    let (lo, _) = range(s);
    let outline = hull_2d(pts.iter().map(|p| [p.dot(s) - lo, p.dot(u)]).collect());
    // Spanwise strips across the outline: chord and mid-chord, least squares against span.
    const N: usize = 16;
    let ds = b / N as f64;
    let nmean = mean.dot(n);
    let (mut area, mut centroid) = (0.0, V3::ZERO);
    let mut strips = Vec::new(); // (span position, chord, mid-chord)
    for k in 0..N {
        let x = (k as f64 + 0.5) * ds;
        let Some((cl, ch)) = slice_2d(&outline, x) else {
            continue;
        };
        let (chord, mid) = (ch - cl, 0.5 * (cl + ch));
        area += chord * ds;
        centroid += (u * mid + s * (x + lo) + n * nmean) * (chord * ds);
        strips.push((x, chord, mid));
    }
    if area < 1e-6 || strips.len() < 2 {
        return None;
    }
    let (chord_slope, mean_x, mean_c) = fit_line(strips.iter().map(|t| (t.0, t.1)), 1e-12);
    let mid_slope = fit_line(strips.iter().map(|t| (t.0, t.2)), 1e-12).0;
    let root_c = (mean_c - chord_slope * mean_x).max(1e-3);
    let tip_c = (mean_c + chord_slope * (b - mean_x)).max(0.0);
    let mac = mean_chord(strips.iter().map(|t| t.1));
    let mut p = Panel {
        cells,
        role,
        n,
        camber_sign: camber_sign(n),
        u,
        s,
        b,
        mac,
        area,
        taper: (tip_c / root_c).clamp(0.0, 2.0),
        tan_sweep: -mid_slope,
        centroid: centroid * (1.0 / area),
        planform: usize::MAX,
        section_mac: mac,
        system_span: 2.0 * b,
        ground: 1.0,
        wake: Vec::new(),
        min_t_c: 0.0,
        // Root on the body, which mirrors the fin (FAR: a root against a fuselage doubles AR).
        ar: (2.0 * b * b / area).clamp(0.25, 30.0),
        root_covered: 1.0,
        tip_covered: 0.0,
        tip_next: None,
        fwd: Vec::new(),
        aft: Vec::new(),
        interference: 1.0,
        ctrl_sign: 1.0,
        foil: 0,
    };
    p.ctrl_sign = control_sign(&p, com);
    Some(p)
}

/// Convex hull (counter-clockwise, monotone chain).
fn hull_2d(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut h: Vec<[f64; 2]> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 { Box::new(p.iter()) } else { Box::new(p.iter().rev()) };
        for &q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Extent in y of a convex polygon along the line x = `x`.
fn slice_2d(poly: &[[f64; 2]], x: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a[0] - x) * (b[0] - x) <= 0.0 && a[0] != b[0] {
            let y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
            lo = lo.min(y);
            hi = hi.max(y);
        }
    }
    (hi > lo).then_some((lo, hi))
}

/// Area-weighted mean chord for equally spaced span stations: ∫c²dy / ∫c dy.
fn mean_chord(chords: impl Iterator<Item = f64>) -> f64 {
    let (area, moment) = chords.fold((0.0, 0.0), |(s, m), c| (s + c, m + c * c));
    moment / area
}

/// Occupied chord and its centroid in each span strip. Merge the projected cell intervals,
/// so a thickness layer contributes once and an open bay contributes nothing.
fn occupied_strips(pts: impl Iterator<Item = V3>, s: V3, u: V3) -> Vec<(i64, f64, f64)> {
    let mut rows: HashMap<i64, Vec<f64>> = HashMap::new();
    for p in pts {
        rows.entry((p.dot(s) / VOXEL_M).round() as i64).or_default().push(p.dot(u));
    }
    let mut strips = Vec::with_capacity(rows.len());
    for (k, mut row) in rows {
        row.sort_unstable_by(f64::total_cmp);
        let (mut chord, mut moment, mut end) = (0.0, 0.0, f64::MIN);
        for x in row {
            let lo = end.max(x - VOXEL_M * 0.5);
            end = x + VOXEL_M * 0.5;
            chord += end - lo;
            moment += (end - lo) * (end + lo) * 0.5;
        }
        strips.push((k, chord, moment / chord));
    }
    strips.sort_unstable_by_key(|t| t.0);
    strips
}

fn panel_geometry(grid: &Grid, cells: Vec<usize>, role: Role, com: V3, hinge: Option<V3>) -> Result<Panel, &'static str> {
    if cells.len() < 2 {
        return Err("single-cell group");
    }
    let pts: Vec<V3> = cells.iter().map(|&i| aero_pos(grid.cell(i))).collect();
    let w: Vec<f64> = cells.iter().map(|&i| grid.fill[i] as f64).collect();
    let (mean, vals, vecs) = weighted_axes(&pts, &w, VOXEL_M * VOXEL_M / 12.0);
    let (mut n, mut short) = (vecs[0], vecs[1]); // normal, shorter in-plane axis
    // A strip one voxel thick and one voxel wide is ambiguous: a control surface lies along its
    // hinge (a stretched fin on a missile's top), anything else is taken as horizontal.
    if vals[1] < vals[0] * 1.1 {
        let swap = match hinge {
            Some(h) => vecs[1].dot(h).abs() < n.dot(h).abs(),
            None => vecs[1].z.abs() > n.z.abs(),
        };
        if swap {
            (n, short) = (vecs[1], vecs[0]);
        }
    }
    let fwd = v3(1.0, 0.0, 0.0);
    // A plate facing the flow (Starship-style drag flaps) has no chord from the airflow: the chord
    // runs along its shorter side, the span along its longer one.
    let u = if n.x.abs() > 0.9 { short.reject(n).norm() } else { fwd.reject(n).norm() };
    let mut s = n.cross(u).norm();
    // Span points away from the root: the end nearer the CoM line is the root.
    let off = |p: V3| (p - com).reject(fwd).len();
    let (smin, smax) = pts.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.dot(s)), b.max(p.dot(s))));
    let near_end = |end: f64| {
        let sel: Vec<&V3> = pts.iter().filter(|p| (p.dot(s) - end).abs() < 0.13).collect();
        sel.iter().map(|p| off(**p)).sum::<f64>() / sel.len().max(1) as f64
    };
    let (out, inn) = (near_end(smax), near_end(smin));
    // One strip wide, both ends are the same cells: the span points away from the CoM line.
    if out < inn || (out == inn && (mean - com).dot(s) < 0.0) {
        s = -s;
    }
    let strips = occupied_strips(pts.into_iter(), s, u);
    let s0 = strips[0].0;
    let b = (strips.last().unwrap().0 - s0 + 1) as f64 * VOXEL_M;
    let mut area = 0.0;
    let mut centroid = V3::ZERO;
    let mut fit = Vec::new(); // (span position, chord, mid-chord)
    let nmean = mean.dot(n);
    for (k, chord, mid) in strips {
        let x = (k - s0) as f64 * VOXEL_M;
        area += chord * VOXEL_M;
        centroid += (u * mid + s * (k as f64 * VOXEL_M) + n * nmean) * (chord * VOXEL_M);
        fit.push((x, chord, mid));
    }
    centroid = centroid * (1.0 / area);
    let (chord_slope, mean_x, mean_c) = fit_line(fit.iter().map(|t| (t.0, t.1)), 1e-9);
    let mid_slope = fit_line(fit.iter().map(|t| (t.0, t.2)), 1e-9).0;
    // Voxel stations are cell centres, half a spacing inside the physical ends.
    let root_c = (mean_c - chord_slope * (mean_x + 0.5 * VOXEL_M)).max(VOXEL_M * 0.5);
    let tip_c = (mean_c + chord_slope * (b - 0.5 * VOXEL_M - mean_x)).max(0.0);
    let mac = mean_chord(fit.iter().map(|t| t.1));
    Ok(Panel {
        cells,
        role,
        n,
        camber_sign: camber_sign(n),
        planform: usize::MAX,
        section_mac: mac,
        system_span: b,
        ground: 1.0,
        wake: Vec::new(),
        min_t_c: 0.0,
        u,
        s,
        b,
        mac,
        area,
        taper: (tip_c / root_c).clamp(0.0, 2.0),
        tan_sweep: -mid_slope,
        centroid,
        ar: 1.0,
        root_covered: 0.0,
        tip_covered: 0.0,
        tip_next: None,
        fwd: Vec::new(),
        aft: Vec::new(),
        interference: 1.0,
        ctrl_sign: 1.0,
        foil: 0,
    })
}

/// Grid direction closest to a body-frame unit vector.
fn grid_dir(v: V3) -> [i32; 3] {
    // body (x fwd, y right, z down) -> grid (X right, Y up, Z fwd)
    let g = [v.y, -v.z, v.x];
    let a = (0..3).max_by(|&i, &j| g[i].abs().total_cmp(&g[j].abs())).unwrap();
    let mut d = [0; 3];
    d[a] = if g[a] > 0.0 { 1 } else { -1 };
    d
}

fn end_coverage(grid: &Grid, cells: &[usize], s: V3, inside: impl Fn(usize) -> bool) -> (f64, f64) {
    let sd = grid_dir(s);
    let pos = |i| aero_pos(grid.cell(i)).dot(s);
    let (lo, hi) = cells.iter().fold((f64::MAX, f64::MIN), |(a, b), &i| (a.min(pos(i)), b.max(pos(i))));
    let cover = |end: f64, dir: [i32; 3]| {
        let mut total = 0;
        let mut hit = 0;
        for &i in cells.iter().filter(|&&i| (pos(i) - end).abs() < 0.13) {
            total += 1;
            let c = grid.cell(i);
            if grid.index([c[0] + dir[0], c[1] + dir[1], c[2] + dir[2]]).is_some_and(|j| grid.owner[j] != EMPTY && !inside(j)) {
                hit += 1;
            }
        }
        hit as f64 / total.max(1) as f64
    };
    (cover(lo, sd.map(|v| -v)), cover(hi, sd))
}

/// Root/tip coverage, fore/aft neighbours and stacked-wing interference.
fn interactions(grid: &Grid, panels: &mut [Panel], owner: &[usize]) {
    for pi in 0..panels.len() {
        let p = panels[pi].clone();
        let in_p = |i: usize| owner[i] == pi;
        let solid_other = |i: usize| grid.owner[i] != EMPTY && !in_p(i);
        // Root / tip: share of the end strip's cells with something solid just beyond the end.
        let sd = grid_dir(p.s);
        let span_pos = |i: usize| aero_pos(grid.cell(i)).dot(p.s);
        let (lo, hi) = p.cells.iter().fold((f64::MAX, f64::MIN), |(a, b), &i| (a.min(span_pos(i)), b.max(span_pos(i))));
        (panels[pi].root_covered, panels[pi].tip_covered) = end_coverage(grid, &p.cells, p.s, in_p);
        // The panel most of the tip strip runs into, if it is roughly coplanar (dihedral and
        // cranks up to ~30°; a winglet or fin is an end plate, not more span).
        let mut next: HashMap<usize, usize> = HashMap::new();
        let tips: Vec<usize> = p.cells.iter().copied().filter(|&i| (span_pos(i) - hi).abs() < 0.13).collect();
        for &i in &tips {
            let c = grid.cell(i);
            if let Some(j) = grid.index([c[0] + sd[0], c[1] + sd[1], c[2] + sd[2]]) {
                if owner[j] != usize::MAX && owner[j] != pi {
                    *next.entry(owner[j]).or_default() += 1;
                }
            }
        }
        // Fixed wings only chain into fixed wings and control surfaces into control surfaces, and
        // only a genuine outboard continuation counts (not a chordwise neighbour overlapping in span).
        let outboard = |j: usize| {
            let (lo_j, hi_j) = panels[j].cells.iter().fold((f64::MAX, f64::MIN), |(a, b), &i| (a.min(span_pos(i)), b.max(span_pos(i))));
            let overlap = (hi.min(hi_j) - lo.max(lo_j)).max(0.0);
            let min_span = (hi - lo).min(hi_j - lo_j).max(VOXEL_M);
            hi_j > hi + 0.5 * VOXEL_M && overlap < 0.35 * min_span
        };
        panels[pi].tip_next = next
            .into_iter()
            .filter(|&(j, n)| {
                4 * n >= tips.len().max(1)
                    && panels[j].n.dot(p.n).abs() > 0.85
                    && (p.role == Role::None) == (panels[j].role == Role::None)
                    && outboard(j)
            })
            .max_by_key(|&(_, n)| n)
            .map(|(j, n)| (j, n as f64));

        // Chord rays from 5 span stations, one MAC long, ahead and behind.
        let ud = grid_dir(p.u);
        let steps = (p.mac / VOXEL_M).ceil().max(1.0) as i32;
        for (dir, aft) in [(ud, false), (ud.map(|x| -x), true)] {
            let mut infl: HashMap<usize, f64> = HashMap::new();
            for k in 0..5 {
                let target = lo + (0.2 * k as f64 + 0.1) * (hi - lo + VOXEL_M) - VOXEL_M * 0.5;
                // Start from the panel cell of this strip furthest along the ray direction.
                let Some(&start) = p.cells.iter().filter(|&&i| (span_pos(i) - target).abs() < 0.13).max_by_key(|&&i| {
                    let c = grid.cell(i);
                    c[0] * dir[0] + c[1] * dir[1] + c[2] * dir[2]
                }) else {
                    continue;
                };
                let c = grid.cell(start);
                for t in 1..=steps {
                    let Some(j) = grid.index([c[0] + dir[0] * t, c[1] + dir[1] * t, c[2] + dir[2] * t]) else {
                        break;
                    };
                    if !solid_other(j) {
                        continue;
                    }
                    if owner[j] != usize::MAX {
                        *infl.entry(owner[j]).or_default() += 0.2 * p.n.dot(panels[owner[j]].n).abs();
                    }
                    break;
                }
            }
            let list: Vec<(usize, f64)> = infl.into_iter().collect();
            if aft {
                panels[pi].aft = list;
            } else {
                panels[pi].fwd = list;
            }
        }

        // Interference: nearest other panel along ±normal within one semispan.
        let nd = grid_dir(p.n);
        let mut loss = 0.0;
        for k in 0..5 {
            let at = p.centroid + (p.s - p.u * p.tan_sweep) * ((k as f64 - 2.0) * p.b / 5.0);
            let distance = |i| {
                let d = aero_pos(grid.cell(i)) - at;
                d.dot(d)
            };
            let &cell = p.cells.iter().min_by(|&&i, &&j| distance(i).total_cmp(&distance(j))).unwrap();
            let c = grid.cell(cell);
            for sign in [1, -1] {
                for t in 1..=(p.b / VOXEL_M).ceil() as i32 {
                    let Some(j) = grid.index([c[0] + nd[0] * t * sign, c[1] + nd[1] * t * sign, c[2] + nd[2] * t * sign]) else { break };
                    if owner[j] != usize::MAX && panels[owner[j]].planform != p.planform {
                        loss += (1.0 - t as f64 * VOXEL_M / p.b).max(0.0) * p.n.dot(panels[owner[j]].n).abs();
                        break;
                    }
                }
            }
        }
        panels[pi].interference = 1.0 - loss / 10.0;
    }
}

/// Sign of deflection that makes a +1 command produce the role's positive response.
/// A +θ deflection tilts the normal toward the leading edge, i.e. moves the trailing
/// edge to +n, so the extra force points along −n.
fn control_sign(p: &Panel, com: V3) -> f64 {
    let df = -p.n;
    let m = (p.centroid - com).cross(df);
    let v = match p.role {
        Role::None => return 1.0,
        Role::Pitch => m.y,  // nose up
        Role::Roll => m.x,   // right wing down
        Role::Yaw => m.z,    // nose right
        Role::Flap => -df.z, // more lift (up = −z)
    };
    if v < 0.0 {
        -1.0
    } else {
        1.0
    }
}

/// Per-evaluation inputs.
pub struct WingFlow {
    pub mach: f64,
    pub rho: f64,
    /// Skin friction per panel is from its own MAC Reynolds number: Re = re_per_m · MAC.
    pub re_per_m: f64,
}

/// Per-panel results of the first (raw) pass, read by neighbours.
#[derive(Clone, Copy, Default)]
struct Raw {
    n: V3,
    u: V3,
    pl: V3,
    velocity: V3,
    center: V3,
    aoa: f64,
    lift_slope: f64,
    aoa_max: f64,
    cos_sweep: f64,
    stall: f64,
}

#[derive(Clone, Copy, Default)]
struct Device {
    incidence: f64,
    lift: f64,
    drag: f64,
    moment: f64,
    stall_gain: f64,
}

pub struct PanelForce {
    pub force: V3,
    pub torque: V3,
    pub at: V3,
    pub cl: f64,
    pub cd: f64,
}

/// Forces on every panel. `vel(panel, at)`: velocity of a point of that panel through the air.
/// `deflect[i]`: control deflection of panel i in radians. `stall`: persistent stall state.
pub fn panel_forces(panels: &[Panel], flow: &WingFlow, vel: &dyn Fn(usize, V3) -> V3, deflect: &[f64], stall: &mut [f64]) -> Vec<PanelForce> {
    // Two-point Gauss–Legendre integrates the quadratic roll moment exactly. Uniform
    // flow needs only the centroid; both stations start from the same stall history.
    let varying = panels.iter().enumerate().any(|(i, p)| {
        let dv = vel(i, p.centroid + span_step(p)) - vel(i, p.centroid);
        dv.dot(dv) > 1e-16
    });
    if !varying {
        return station_forces(panels, flow, vel, deflect, stall, 0.0);
    }
    let mut inner_stall = stall.to_vec();
    let mut out = station_forces(panels, flow, vel, deflect, &mut inner_stall, -1.0);
    let outer = station_forces(panels, flow, vel, deflect, stall, 1.0);
    for (i, (a, b)) in out.iter_mut().zip(outer).enumerate() {
        let at = (a.at + b.at) * 0.5;
        a.torque = (a.torque + b.torque + (a.at - at).cross(a.force) + (b.at - at).cross(b.force)) * 0.5;
        a.at = at;
        a.force = (a.force + b.force) * 0.5;
        a.cl = (a.cl + b.cl) * 0.5;
        a.cd = (a.cd + b.cd) * 0.5;
        stall[i] = 0.5 * (stall[i] + inner_stall[i]);
    }
    out
}

fn span_step(p: &Panel) -> V3 {
    (p.s - p.u * p.tan_sweep) * (p.b / 12.0_f64.sqrt())
}

/// Relative incidence comes from the actual hinge geometry, whether the game moves
/// the sub-grid or the analysis supplies a virtual deflection.
fn devices(panels: &[Panel], raw: &[Raw], mach: f64) -> Vec<Device> {
    let mut effects = vec![Device::default(); panels.len()];
    let effectiveness = 1.0 - 0.6 * smoothstep((mach - 0.65) / 0.95);
    let slat_effect = 1.0 - smoothstep((mach - 0.8) / 0.15);
    for (i, p) in panels.iter().enumerate() {
        let r = raw[i];
        let forward = r.pl.dot(r.u);
        if forward <= 0.0 {
            continue;
        }
        let leading = p.aft.iter().any(|&(j, _)| panels[j].mac > p.mac) && p.fwd.is_empty();
        if leading {
            for &(j, overlap) in &p.aft {
                let main = &panels[j];
                if main.mac <= p.mac {
                    continue;
                }
                let angle = r.n.dot(raw[j].u).clamp(-1.0, 1.0).asin();
                let deploy = smoothstep(angle * p.camber_sign / 20_f64.to_radians()) * slat_effect;
                let coverage = (p.b * overlap / main.b).min(1.0);
                effects[j].stall_gain += 9_f64.to_radians() * deploy * coverage;
                effects[i].incidence += angle * deploy * overlap;
                effects[i].drag += 0.045 * deploy * overlap;
            }
            continue;
        }
        // Average properties over the covered part, not over the entire flap. Only
        // the final load transfer scales with overlap; the hinge angle never does.
        let upstream = |j: usize| panels[j].mac >= p.mac || p.role != Role::None;
        let (mut chord, mut slope, mut angle, mut weight) = (0.0, 0.0, 0.0, 0.0);
        for &(j, share) in &p.fwd {
            if !upstream(j) {
                continue;
            }
            chord += panels[j].mac * share;
            slope += flex_lift_slope(&panels[j], mach) * share;
            angle += r.n.dot(raw[j].u).clamp(-1.0, 1.0).asin() * share;
            weight += share;
        }
        if weight <= 1e-8 || angle.abs() < 1e-9 {
            continue;
        }
        let delta = angle / weight;
        let ratio = p.mac / (p.mac + chord / weight);
        let hinge = (2.0 * ratio - 1.0).clamp(-1.0, 1.0).acos();
        let factor = 1.0 - (hinge - hinge.sin()) / PI;
        let lift = slope / weight * delta.clamp(-PI / 4.0, PI / 4.0) * effectiveness;
        let along = forward * forward;
        let coverage = weight.min(1.0) * along;
        effects[i].incidence = delta;
        effects[i].lift += lift * (1.0 - (1.0 - factor) * coverage);
        effects[i].drag += 0.35 * delta.sin().powi(2) * along;
        effects[i].moment += 0.55 * delta.sin() * effectiveness * along;
        for &(j, share) in &p.fwd {
            if upstream(j) {
                let overlap = (p.b * share / panels[j].b).min(1.0) * along;
                effects[j].lift += lift * factor * overlap * raw[j].n.dot(r.n).signum();
            }
        }
    }
    effects
}

fn station_forces(panels: &[Panel], flow: &WingFlow, vel: &dyn Fn(usize, V3) -> V3, deflect: &[f64], stall: &mut [f64], station: f64) -> Vec<PanelForce> {
    let mach = flow.mach;
    let mut raw = Vec::with_capacity(panels.len());
    for (i, p) in panels.iter().enumerate() {
        let (sd, cd) = deflect[i].sin_cos();
        // Rotate both in-plane axes normal to the hinge. Span is the hinge axis.
        let (n, u) = (p.n * cd + p.u * sd, p.u * cd - p.n * sd);
        let center = p.centroid + span_step(p) * station;
        let velocity = vel(i, center);
        let pl = match velocity.reject(n).norm() {
            V3::ZERO => u,
            d => d,
        };
        let (ls, cos_sweep) = subsonic_lift_slope(p, mach, pl, u);
        let af = p.aerofoil();
        let sin_a = n.dot(velocity.norm()).clamp(-1.0, 1.0);
        raw.push(Raw {
            n, u, pl, velocity, center,
            aoa: sin_a.asin() - p.camber_sign * af.camber_aoa() * camber_fade(mach) * (1.0 - sin_a * sin_a),
            lift_slope: ls,
            aoa_max: aoa_max(mach, ls, af.cl_max),
            cos_sweep,
            stall: stall[i],
        });
    }
    let controls = devices(panels, &raw, mach);
    let solve = |i: usize, downwash: f64| {
        let p = &panels[i];
        let r = raw[i];
        let effect = controls[i];
        let v = r.velocity;
        let speed = v.len();
        if speed < 1e-6 {
            return (PanelForce { force: V3::ZERO, torque: V3::ZERO, at: r.center, cl: 0.0, cd: 0.0 }, 0.0);
        }
        let vn = v * (1.0 / speed);
        let pl = r.pl;
        let lift_dir = r.n.cross(pl).cross(v).norm();
        let (lift_slope, cos_sweep) = (r.lift_slope, r.cos_sweep);
        let aoa_max = r.aoa_max + effect.stall_gain;
        let alpha = r.aoa - effect.incidence - downwash;
        let last = r.stall;
        let a = alpha.abs();
        let mut st = if a > aoa_max {
            ((a - aoa_max) * 10.0).clamp(0.0, 1.0).max(last)
        } else if a < aoa_max {
            (1.0 - ((aoa_max - a) * 25.0).clamp(0.0, 1.0)).min(last)
        } else {
            last
        };
        if st < 1e-5 {
            st = 0.0;
        }
        // At high Mach the oblique-shock solution gives way to separated pressure flow.
        // Transition over 12–36° rather than extending the attached polar out to 60°.
        let sup = transonic_blend(mach);
        let separation = smoothstep((alpha.abs() - 12_f64.to_radians()) / 24_f64.to_radians());
        st += (separation - st) * sup;
        let af = p.aerofoil();
        let cf = skin_friction(flow.re_per_m * p.section_mac, mach) * af.form_factor();
        let beta = wave_beta(mach);
        let tan_sweep = (1.0 - cos_sweep * cos_sweep).max(0.0).sqrt() / cos_sweep.max(1e-6);
        let cd90 = cd_max_flat_plate(mach, beta);
        let finite_cd90 = flat_plate_cd(mach, p.ar);
        let cd_max = finite_cd90 + sup * (cd90 - finite_cd90);
        let (sin_a, cos_a) = (alpha.sin().abs(), alpha.cos());
        let sgn = alpha.signum();
        let sub_cl = lift_slope * rounded(a, aoa_max) * cos_a * sgn * sin_a;
        let attached = if sup == 0.0 {
            sub_cl
        } else {
            // Interpolate inverse normal force between the small-angle Ackeret slope and
            // broadside pressure. Bounded by Cd90 even when the linear slope is very high.
            let slope = supersonic_slope(p, beta, tan_sweep);
            let cn_att = cd90 * slope * sin_a / (cd90 * (1.0 - sin_a) + slope * sin_a).max(1e-12);
            sub_cl + sup * (sgn * cn_att * cos_a - sub_cl)
        };
        let attached = (attached + effect.lift) * p.interference;
        let cn_plate = cd_max * sin_a / (0.56 + 0.44 * sin_a);

        // Vortex lift of slender wings (Polhamus' leading-edge suction analogy, NASA TN D-3767 eq. 15):
        // the lost edge suction turns into a normal force Kv·sin²α, Kv ≈ π, so lift Kv·cos α·sin²α and
        // drag Kv·sin³α (his CD ≈ CL·tan α). Subsonic, like camber.
        // Lamar (NASA TR R-428): with the side edges' share the total stays near π, and predicts the
        // lift of round-edged rectangular wings of aspect ratio 0.5 to 2 well. The vortices burst
        // near 30° (Wentz & Kohlman: 29° on a 70° delta).
        // shortcut: the fades from aspect ratio 2 to 3 and from 25° to 35° are guesses.
        let vortex_share = (3.0 - p.ar).clamp(0.0, 1.0) * ((0.61 - alpha.abs()) / 0.175).clamp(0.0, 1.0) * camber_fade(mach);
        let vortex = PI * sin_a * sin_a * vortex_share * p.interference;
        let cl = (attached + vortex * cos_a * sgn) * (1.0 - st) + cn_plate * cos_a * sgn * st * p.interference;
        let cd0 = cd_compressibility(mach, cos_sweep, cl * (1.0 - st), &af) + 2.0 * cf + effect.drag;
        let e = oswald(p.ar, cos_sweep, cd0, p.taper);
        // Suction pulls the resultant forward. Once the leading edge is supersonic
        // there is no upstream communication: pure pressure drag CL tan α.
        let edge_m = beta / tan_sweep.max(1e-9);
        // Vortex lift consumes the leading-edge suction that otherwise offsets pressure drag.
        let retained = 1.0 - vortex_share * smoothstep(sin_a / 0.3);
        let suction = af.le_suction * retained * (1.0 - sup * smoothstep((edge_m - 0.8) / 0.4));
        let induced = p.ground * attached * attached / (PI * p.ar * e);
        let pressure = attached.abs() * sin_a / cos_a.abs().max(1e-9);
        let lift_drag = suction * induced + (1.0 - suction) * pressure;
        let cd = cd0 + (lift_drag + vortex * sin_a) * (1.0 - st) + cn_plate * sin_a * st;
        // Separated pressure settles near 0.42c, then reaches mid-chord at broadside.
        let offset = ac_from_mid_chord(mach, p.mac) * (1.0 - st) + 0.09 * p.mac * cos_a.abs() * st;
        let at = r.center + pl * offset;
        let qs = 0.5 * flow.rho * speed * speed * p.area;
        let force = (lift_dir * cl - vn * cd) * qs;
        // Cross products transform as axial vectors in the left-handed live frame.
        let cm0 = -0.22 * af.cl0 * p.camber_sign * camber_fade(mach);
        let torque = r.u.cross(r.n) * ((cm0 + effect.moment) * qs * p.section_mac);
        (PanelForce { force, torque, at, cl, cd }, st)
    };
    let mut out: Vec<_> = (0..panels.len()).map(|i| {
        let (load, state) = solve(i, 0.0);
        stall[i] = state;
        load
    }).collect();
    // Use the upstream loads before any tail corrections, so results don't depend on panel order.
    let mut wakes = Vec::new();
    for (i, p) in panels.iter().enumerate().filter(|(_, p)| !p.wake.is_empty()) {
        let along = raw[i].pl.dot(raw[i].u).max(0.0);
        let epsilon: f64 = p.wake.iter().map(|&(j, weight)| {
            out[j].cl * weight * panels[j].ground * raw[i].n.dot(raw[j].n) * along
        }).sum();
        if epsilon.abs() > 1e-10 {
            wakes.push((i, epsilon.clamp(-0.35, 0.35)));
        }
    }
    for (i, epsilon) in wakes {
        (out[i], stall[i]) = solve(i, epsilon);
    }
    out
}

/// The supersonic side of the transonic blend uses the Mach 1.2 solution down to Mach 0.8.
fn wave_beta(mach: f64) -> f64 {
    (mach * mach - 1.0).max(0.44).sqrt()
}

/// Supersonic normal-force slope per radian (swept-edge Ackeret).
fn supersonic_slope(p: &Panel, bt: f64, tan_sweep: f64) -> f64 {
    // Tip Mach cones of a finite wing (linear theory, rectangular: 1 − 1/(2βA) for βA ≥ 1),
    // by how much tip there is. shortcut: below βA 1 a straight run to the slender wing's πA/2.
    let ba = bt * p.ar;
    let tips = if ba >= 1.0 { 1.0 - 0.5 / ba } else { ba * (PI / 2.0 + (2.0 - PI / 2.0) * ba) / 4.0 };
    4.0 / bt * le_factor(bt, tan_sweep) * (1.0 - (1.0 - tips) * p.taper.clamp(0.0, 1.0))
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Transition into the range where the supersonic slope no longer needs a Mach floor.
fn transonic_blend(mach: f64) -> f64 {
    smoothstep((mach - 0.8) / 0.4)
}

/// Small-angle lift slope per radian, using the same edge geometry and Mach blend as rigid loads.
pub fn flex_lift_slope(p: &Panel, mach: f64) -> f64 {
    let ls = subsonic_lift_slope(p, mach, p.u, p.u).0;
    if mach <= 0.8 {
        return ls;
    }
    ls + transonic_blend(mach) * (supersonic_slope(p, wave_beta(mach), p.edge_sweeps().0.abs()) - ls)
}

/// Distance forward of mid-chord: quarter chord subsonic, mid-chord supersonic.
pub fn ac_from_mid_chord(mach: f64, mac: f64) -> f64 {
    0.25 * mac * (1.0 - transonic_blend(mach))
}

/// Helmbold lift slope uses mid-chord sweep; the leading edge controls shocks and drag.
fn subsonic_lift_slope(p: &Panel, mach: f64, pl: V3, chord: V3) -> (f64, f64) {
    let (px, py) = (pl.dot(p.s), pl.dot(chord));
    let normal_flow = |tan: f64| ((py + px * tan) / (1.0 + tan * tan).sqrt()).abs().clamp(0.0, 1.0);
    let (le, te) = p.edge_sweeps();
    // In reverse flow the trailing edge meets the air first; in crossflow it is the tip.
    let across = px.abs().min(1.0);
    let mid = normal_flow(p.tan_sweep).max(across);
    let cos_sweep = normal_flow(if py >= 0.0 { le } else { te }).max(across);
    let tan2 = (1.0 - mid * mid).max(0.0) / (mid * mid).max(1e-12);
    let beta2 = (1.0 - mach * mach).max(0.19);
    let ar = p.ar;
    let ls = 2.0 * PI * ar / (2.0 + (4.0 + ar * ar * (beta2 + tan2)).sqrt());
    (ls, cos_sweep)
}

/// Camber lifts toward body-up (−z): +1 when the panel normal points up, −1 down, 0 on fins.
fn camber_sign(n: V3) -> f64 {
    if n.z.abs() < 0.5 {
        0.0
    } else {
        -n.z.signum()
    }
}

/// Camber lift is a subsonic effect (linear supersonic theory: camber gives no lift).
pub(super) fn camber_fade(mach: f64) -> f64 {
    ((1.2 - mach) / 0.4).clamp(0.0, 1.0)
}

/// Share of the stall angle from which the lift curve bends over. Measured: 0.55 on a 6 % section
/// (NACA 64A006: bends at 5°, peak 0.89 at 9°, NACA TN 1923), 0.71 at 18 % (63-018: 10° and 14°,
/// NACA TN 2502). shortcut: one figure for every section; a 12 % one stays straight and breaks sharply.
const ROUND_FROM: f64 = 0.65;

/// What is left of the straight-line lift at angle `a`: a parabola from `ROUND_FROM` of the stall
/// angle, level at the stall angle.
fn rounded(a: f64, aoa_max: f64) -> f64 {
    let from = ROUND_FROM * aoa_max;
    let over = a.min(aoa_max) - from;
    if over <= 0.0 || a <= 0.0 {
        return 1.0;
    }
    (a.min(aoa_max) - over * over / (2.0 * (aoa_max - from))) / a
}

fn aoa_max(mach: f64, lift_slope: f64, cl_max: f64) -> f64 {
    // Progressive buffet from Mach 0.35 to the transonic regime. Slender-wing
    // vortices still break down around 30° even with very low lift slopes.
    let buffet = 1.0 - 0.15 * smoothstep((mach - 0.35) / 0.55);
    (cl_max * buffet / lift_slope * 2.0 / (1.0 + ROUND_FROM)).min(0.52 * (cl_max / 1.6).max(1.0))
}

/// Linearized swept-edge factor mπ/(2E(√(1−m²))). Evaluate the complete elliptic
/// integral of the second kind by the arithmetic-geometric mean, with complementary modulus m.
fn le_factor(beta: f64, tan_sweep: f64) -> f64 {
    let m = beta / tan_sweep.abs().max(1e-12);
    if m >= 1.0 {
        return 1.0;
    }
    if m < 1e-8 {
        return m * PI * 0.5;
    }
    let (mut a, mut b) = (1.0, m);
    let (mut sum, mut weight) = (0.5 * (1.0 + m * m), 1.0);
    for _ in 0..10 {
        let c = (a - b) * 0.5;
        if c < 1e-13 {
            break;
        }
        sum -= weight * c * c;
        (a, b) = ((a + b) * 0.5, (a * b).sqrt());
        weight *= 2.0;
    }
    m * a / sum
}

/// Compressibility drag: lift-dependent Korn drag divergence, transonic peak with
/// (t/c)^1.5 and supersonic wave drag k·(t/c)²/β (FAR: 0.009216/β, a 4 % biconvex).
fn cd_compressibility(mach: f64, cos_sweep: f64, cl: f64, af: &Aerofoil) -> f64 {
    let cos_sweep = cos_sweep.max(1e-6);
    let beta = wave_beta(mach);
    let tan_sweep = (1.0 - cos_sweep * cos_sweep).max(0.0).sqrt() / cos_sweep;
    let bt = beta / tan_sweep.max(1e-9);
    let wave = af.k_wave * af.t_c * af.t_c;
    let sup = if bt < 1.0 { wave / tan_sweep } else { wave / beta };
    if mach >= 1.2 {
        return sup;
    }
    // Korn lift correction; the approximation breaks down in near-spanwise flow.
    let shift = (cl.abs() / (10.0 * cos_sweep.powi(3))).min(0.35);
    let dd = ((af.kappa - af.t_c) / cos_sweep.sqrt() - shift).max(0.3);
    let pk = dd + 0.3 / cos_sweep.sqrt();
    let pk_inc = 0.025 * cos_sweep.powf(2.5) * (af.t_c / 0.0416).powf(1.5);
    let inc = if mach < dd {
        0.0
    } else if mach > pk {
        pk_inc
    } else {
        pk_inc * (((2.0 * mach - 3.0 * (dd + pk)) * mach + 6.0 * dd * pk) * mach + dd * dd * (dd - 3.0 * pk)) / (dd - pk).powi(3)
    };
    // Korn shifts drag onset, not the Mach at which attached supersonic waves take over.
    inc + (sup - inc) * smoothstep((mach - 1.0) / 0.2)
}

/// Drag of a flat plate square to the flow: FAR's Mach curve (2.0 when slow, an endless plate),
/// scaled to the plate's aspect ratio by Spera's fit to Hoerner's and Binder's plates,
/// Cd90 = 1.98·(0.60 + 0.40·e^(−20/AR)) (NASA/CR-2008-215434 eq. 4a): 1.19 square, 1.98 endless.
pub fn flat_plate_cd(mach: f64, ar: f64) -> f64 {
    let beta = wave_beta(mach);
    let ar = ar.max(1e-3);
    let ar = ar.max(1.0 / ar);
    cd_max_flat_plate(mach, beta) * (0.60 + 0.40 * (-20.0 / ar).exp())
}

fn cd_max_flat_plate(mach: f64, beta: f64) -> f64 {
    if mach > 1.2 {
        return 0.4 / (beta * beta) + 1.75;
    }
    let sub = 2.0 + 2.0 * (mach - 0.5).max(0.0).powi(2);
    let sup = 0.4 / 0.44 + 1.75 + 0.609091 * (1.2 - mach);
    sub + smoothstep((mach - 0.9) / 0.2) * (sup - sub)
}

/// Nita–Scholz Oswald efficiency (FAR `CalculateOswaldsEfficiencyNitaScholz`, exact exp/pow).
fn oswald(ar: f64, cos_sweep: f64, cd0: f64, taper: f64) -> f64 {
    let sweep_deg = cos_sweep.clamp(-1.0, 1.0).acos().to_degrees();
    let d_taper = 0.45 * (-0.0375 * sweep_deg).exp() - 0.357;
    let l = taper - d_taper;
    let e_str = (((0.0524 * l - 0.15) * l + 0.1659) * l - 0.0706) * l + 0.0119;
    let e_theo = 1.0 / (e_str * ar + 1.0);
    let e_wi = 0.974008 * e_theo;
    e_wi / (1.0 + 0.38 * cd0 * ar * PI * e_wi)
}

/// FAR `SkinFrictionDrag(Re, M)` (with its 8 % roughness factor).
pub fn skin_friction(re: f64, mach: f64) -> f64 {
    const TR: f64 = 5e5;
    if !(re > 0.0) {
        return 0.005;
    }
    if re < TR {
        let lam = 1.328 / re.sqrt();
        let rare = mach / re;
        if rare > 0.01 {
            return (lam + (0.075 - lam) * (rare - 0.01) / (0.99 + rare)) * 1.08;
        }
        return lam * 1.08;
    }
    let frac = TR / re;
    let lam = 1.328 / TR.sqrt();
    let turb_lam = 0.074 / TR.powf(0.2);
    (0.074 / re.powf(0.2) - frac * (turb_lam - lam)) * 1.08
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_wing() -> (Grid, V3) {
        // Rectangular wing 1 voxel thick: chord 8 (z), span x in -24..=24, plus a fuselage box.
        let mut cells = Vec::new();
        for x in -24i32..=24 {
            for z in 0..8 {
                cells.push(([x, 0, z], 1.0, if x.abs() <= 2 { 1 } else { 0 }));
            }
        }
        for x in -2..=2 {
            for y in -2..=2 {
                for z in -16..16 {
                    if !(y == 0 && (0..8).contains(&z)) {
                        cells.push(([x, y, z], 1.0, 1));
                    }
                }
            }
        }
        (Grid::from_cells(&cells), v3(0.75, 0.0, 0.0))
    }

    fn device_wing(leading: bool) -> (Vec<Panel>, usize, usize) {
        let cells: Vec<_> = (1..=48).flat_map(|x| (0..8).map(move |z| {
            let device = if leading { z >= 6 } else { z < 2 };
            ([x, 0, z], 1.0, u32::from(device))
        })).collect();
        let g = Grid::from_cells(&cells);
        let key = |o| Some(if o == 1 { (Key::Body(1), Role::Flap) } else { (Key::Wing(0), Role::None) });
        let p = build_panels(&g, &key, &|_| None, V3::ZERO);
        let i = p.iter().position(|p| p.role == Role::Flap).unwrap();
        (p, i, 1 - i)
    }

    fn device_loads(panels: &[Panel], device: usize, mach: f64, alpha: f64, deploy: f64) -> (Vec<PanelForce>, Vec<f64>) {
        let flow = WingFlow { mach, rho: 1.225, re_per_m: 4.6e6 };
        let (s, c) = alpha.to_radians().sin_cos();
        let mut deflect = vec![0.0; panels.len()];
        deflect[device] = panels[device].ctrl_sign * deploy.to_radians();
        let mut state = vec![0.0; panels.len()];
        let loads = panel_forces(panels, &flow, &|_, _| v3(c, 0.0, s) * (340.0 * mach), &deflect, &mut state);
        (loads, state)
    }

    #[test]
    fn flap_basis_matches_physical_hinge_and_overlap_is_linear() {
        let (mut panels, flap, main) = device_wing(false);
        let mut physical = panels.clone();
        let p = &mut physical[flap];
        let (s, c) = (p.ctrl_sign * 30_f64.to_radians()).sin_cos();
        (p.n, p.u) = (p.n * c + p.u * s, p.u * c - p.n * s);
        for mach in [0.2, 0.99, 1.0, 1.01, 1.6] {
            let (virtual_loads, _) = device_loads(&panels, flap, mach, 4.0, 30.0);
            let (mechanical, _) = device_loads(&physical, flap, mach, 4.0, 0.0);
            let (clean, _) = device_loads(&panels, flap, mach, 4.0, 0.0);
            for (v, m) in virtual_loads.iter().zip(mechanical) {
                assert!((v.force - m.force).len() < 1e-7 && (v.torque - m.torque).len() < 1e-7);
                assert!((v.at - m.at).len() < 1e-9);
            }
            assert!(virtual_loads[main].cl.abs() > clean[main].cl.abs() + 0.05, "control at M{mach}");
            assert!(virtual_loads[flap].cd > clean[flap].cd && virtual_loads[flap].torque.y < 0.0);
        }
        let base = device_loads(&panels, flap, 0.2, 5.0, 0.0).0[main].cl;
        let full = device_loads(&panels, flap, 0.2, 5.0, 30.0).0[main].cl - base;
        for coverage in [0.25, 0.5, 0.6, 0.75] {
            panels[flap].fwd[0].1 = coverage;
            let (loads, state) = device_loads(&panels, flap, 0.2, 5.0, 30.0);
            assert!(((loads[main].cl - base) / full - coverage).abs() < 1e-8);
            assert_eq!(state[flap], 0.0, "flap must see the incoming wing flow");
        }
    }

    #[test]
    fn leading_edge_device_delays_separation_and_fades_transonically() {
        let (p, slat, main) = device_wing(true);
        let (clean, sc) = device_loads(&p, slat, 0.25, 17.0, 0.0);
        let (deployed, sd) = device_loads(&p, slat, 0.25, 17.0, 20.0);
        assert!(sc[main] > 0.5 && sd[main] == 0.0);
        assert!(deployed[main].cl.abs() > clean[main].cl.abs() * 1.3);
        let low = |def| device_loads(&p, slat, 0.25, 0.0, def).0[slat].cd;
        assert!(low(20.0) > low(0.0) + 0.02);
        let high = |def| device_loads(&p, slat, 0.95, 17.0, def).0[main].cl;
        assert!((high(20.0) - high(0.0)).abs() < 1e-10);
    }

    #[test]
    fn odd_span_is_balanced_and_roll_damping_integrates_the_full_span() {
        let cells: Vec<_> = (-12..=12).flat_map(|x| (0..8).map(move |z| ([x, 0, z], 1.0, 0))).collect();
        let g = Grid::from_cells(&cells);
        let panels = build_panels(&g, &|_| Some((Key::Wing(0), Role::None)), &|_| None, V3::ZERO);
        assert_eq!(panels.len(), 2);
        let flow = WingFlow { mach: 0.2, rho: 1.225, re_per_m: 4.6e6 };
        let speed = 68.0;
        let roll = |alpha: f64, rate: f64| {
            let vel = |_: usize, r: V3| v3(speed, 0.0, speed * alpha + r.y * rate);
            let loads = panel_forces(&panels, &flow, &vel, &[0.0; 2], &mut [0.0; 2]);
            loads.iter().map(|f| (f.at.cross(f.force) + f.torque).x).sum::<f64>()
        };
        assert!(roll(0.1, 0.0).abs() < 1e-8);
        let (span, rate) = (25.0 * VOXEL_M, 0.01);
        let slope = flex_lift_slope(&panels[0], flow.mach) + sample(&panels[0], flow.mach, 0.0).cd;
        let exact = -0.5 * flow.rho * speed * slope * rate * panels[0].mac * span.powi(3) / 12.0;
        let ratio = roll(0.0, rate) / exact;
        assert!((ratio - 1.0).abs() < 0.02, "damping ratio {ratio}");
    }

    #[test]
    fn ground_and_stacking_change_induced_drag_not_the_stall_geometry() {
        let mut p = test_panel("far");
        let (clear, broadside) = (sample(&p, 0.3, 5.0), sample(&p, 0.3, 90.0));
        p.ground = 0.25;
        let near = sample(&p, 0.3, 5.0);
        assert_eq!(clear.cl, near.cl);
        assert!(near.cd < clear.cd);
        assert!((sample(&p, 0.3, 90.0).cd - broadside.cd).abs() < 1e-10);
        p.ground = 1.0;
        p.interference = 0.6;
        let stacked = sample(&p, 0.3, 5.0);
        assert!((stacked.cl - 0.6 * clear.cl).abs() < 1e-10 && stacked.cd < clear.cd);
        let mut cells: Vec<_> = (1..=20).flat_map(|x| (0..8).map(move |z| ([x, 0, z], 1.0, 0))).collect();
        cells.extend((13..=20).flat_map(|x| (0..8).map(move |z| ([x, 3, z], 1.0, 1))));
        let g = Grid::from_cells(&cells);
        let panels = build_panels(&g, &|o| Some((Key::Wing(o), Role::None)), &|_| None, V3::ZERO);
        let lower = panels.iter().find(|p| p.b == 5.0).unwrap();
        assert!((0.7..0.95).contains(&lower.interference), "tip overlap {}", lower.interference);
    }

    #[test]
    fn wake_requires_span_overlap_and_fades_near_ground() {
        let wing = test_panel("far");
        let mut tail = wing.clone();
        tail.planform += 10;
        tail.centroid.x -= 5.0;
        tail.centroid.y += wing.b + 0.5;
        let mut p = [wing, tail];
        wake_links(&mut p);
        assert!(p[1].wake.is_empty());
        let lift = |p: &[Panel]| device_loads(p, 0, 0.25, 4.0, 0.0).0[1].cl.abs();
        let free = lift(&p);
        p[1].centroid.y = p[0].centroid.y;
        wake_links(&mut p);
        let wake = lift(&p);
        assert!(wake < free);
        p[0].ground = 0.0;
        assert!((lift(&p) - free).abs() < 1e-10);
        p[0].ground = 1.0;
        p[1].centroid.z += p[0].system_span;
        wake_links(&mut p);
        assert!(lift(&p) > wake && lift(&p) > 0.95 * free);
    }

    #[test]
    fn slender_wing_vortices_pay_the_lost_suction_drag() {
        let mut p = test_panel("naca0012");
        p.ar = 2.0;
        let (mach, deg) = (0.25, 20.0_f64);
        let f = sample(&p, mach, deg);
        let cd0 = sample(&p, mach, 0.0).cd;
        // Full vortex lift: all circulatory drag is pressure drag, including the
        // otherwise suction-supported fraction of attached lift.
        assert!((f.cd - cd0 - f.cl.abs() * deg.to_radians().tan()).abs() < 1e-9);
    }

    #[test]
    fn stalled_pressure_center_stays_inside_the_chord() {
        let p = test_panel("far");
        for mach in [0.3, 1.0, 1.6] {
            for a in 20..=90 {
                let f = sample(&p, mach, a as f64);
                let cp = 0.5 - (f.at - p.centroid).dot(p.u) / p.mac;
                assert!((0.24..0.51).contains(&cp));
                if a == 90 {
                    assert!((cp - 0.5).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn deflected_trailing_flap_adds_lift() {
        // flat_wing with its rear quarter chord (z 0..2) as a separate flap surface.
        let (g0, com) = flat_wing();
        let cells: Vec<([i32; 3], f32, u32)> = (0..g0.fill.len())
            .filter(|&i| g0.owner[i] != crate::voxel::EMPTY && g0.owner[i] != crate::voxel::INTERIOR)
            .map(|i| {
                let c = g0.cell(i);
                let o = g0.owner[i];
                (c, 1.0, if o == 0 && c[1] == 0 && c[2] < 2 { 2 } else { o })
            })
            .collect();
        let g = Grid::from_cells(&cells);
        let panels = build_panels(
            &g,
            &|o| match o {
                0 => Some((Key::Wing(0), Role::None)),
                2 => Some((Key::Comp(2), Role::Flap)),
                _ => None,
            },
            &|_| None,
            com,
        );
        assert!(panels.iter().any(|p| p.role == Role::Flap) && panels.iter().any(|p| !p.aft.is_empty() || !p.fwd.is_empty()));
        let flow = WingFlow { mach: 0.2, rho: 1.225, re_per_m: 4.6e6 };
        let lift = |flap_deg: f64| {
            let a = 8f64.to_radians();
            let v = v3(a.cos(), 0.0, a.sin()) * 68.0;
            let defl: Vec<f64> = panels.iter().map(|p| if p.role == Role::Flap { p.ctrl_sign * flap_deg.to_radians() } else { 0.0 }).collect();
            let mut stall = vec![0.0; panels.len()];
            let f = panel_forces(&panels, &flow, &|_, _| v, &defl, &mut stall);
            let t = f.iter().fold(V3::ZERO, |acc, p| acc + p.force);
            -(t.z * a.cos() - t.x * a.sin())
        };
        let (clean, flaps) = (lift(0.0), lift(35.0));
        assert!(flaps > clean * 1.15 && flaps >= lift(20.0) * 0.95, "35° flaps add lift at takeoff AoA: {flaps} vs {clean}");
        // The camber lift over the wing's chord acts on the wing ahead of the flap, not all on the flap.
        let wing_cl = |flap_deg: f64| {
            let a = 8f64.to_radians();
            let v = v3(a.cos(), 0.0, a.sin()) * 68.0;
            let defl: Vec<f64> = panels.iter().map(|p| if p.role == Role::Flap { p.ctrl_sign * flap_deg.to_radians() } else { 0.0 }).collect();
            let mut stall = vec![0.0; panels.len()];
            let f = panel_forces(&panels, &flow, &|_, _| v, &defl, &mut stall);
            panels.iter().zip(&f).filter(|(p, _)| p.role == Role::None).map(|(_, f)| f.cl).sum::<f64>()
        };
        assert!(wing_cl(35.0) > wing_cl(0.0) + 0.1, "wing gains lift from its flap: {} vs {}", wing_cl(35.0), wing_cl(0.0));
    }

    #[test]
    fn aileron_tip_does_not_chain_into_fixed_wingtip() {
        // Right wing: fixed inner wing (0) ahead of a full-span aileron (2), and a fixed wingtip (3)
        // touched only by the aileron's tip.
        let mut cells = Vec::new();
        for x in 1..=16 {
            for z in 0..8 {
                cells.push(([x, 0, z], 1.0, if z < 2 { 2 } else { 0 }));
            }
        }
        for x in 17..=20 {
            for z in 0..2 {
                cells.push(([x, 0, z], 1.0, 3));
            }
        }
        let g = Grid::from_cells(&cells);
        let panels = build_panels(
            &g,
            &|o| match o {
                0 => Some((Key::Wing(0), Role::None)),
                2 => Some((Key::Comp(2), Role::Roll)),
                3 => Some((Key::Wing(1), Role::None)),
                _ => None,
            },
            &|_| None,
            v3(0.0, 0.0, 0.0),
        );
        assert_eq!(panels.len(), 3);
        let ail = panels.iter().position(|p| p.role == Role::Roll).unwrap();
        let tip = panels.iter().position(|p| p.role == Role::None && p.b < 1.5).unwrap();
        assert_eq!(panels[ail].tip_next, None, "aileron must not chain into the fixed wingtip");
        let t = &panels[tip];
        let own_ar = (t.b * t.b / t.area * (1.0 + t.root_covered + 0.5 * t.tip_covered)).clamp(0.25, 30.0);
        assert!((t.ar - own_ar).abs() < 1e-9, "wingtip AR {} inflated past its own {}", t.ar, own_ar);
    }

    #[test]
    fn rectangular_wing_panels() {
        let (g, com) = flat_wing();
        let panels = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, com);
        assert_eq!(panels.len(), 2, "split at the fuselage into two halves");
        let p = &panels[0];
        assert!((p.b - 5.5).abs() < 1e-9, "semispan {}", p.b);
        assert!((p.mac - 2.0).abs() < 1e-9, "chord {}", p.mac);
        assert!(p.tan_sweep.abs() < 1e-9 && (p.taper - 1.0).abs() < 1e-9);
        assert!(p.n.z.abs() > 0.99, "normal {:?}", p.n);
        assert!(p.root_covered > 0.99 && p.tip_covered < 0.01);
        assert!((p.ar - 2.0 * 5.5 / 2.0).abs() < 1e-9, "AR {}", p.ar);
        // Tips point outward.
        for p in &panels {
            assert!(p.s.y * p.centroid.y > 0.0);
        }
    }

    #[test]
    fn lift_up_at_positive_aoa_and_stall_hysteresis() {
        let (g, com) = flat_wing();
        let panels = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, com);
        let flow = WingFlow { mach: 0.2, rho: 1.225, re_per_m: 4.6e6 };
        let mut stall = vec![0.0; panels.len()];
        let defl = vec![0.0; panels.len()];
        let at = |deg: f64, stall: &mut Vec<f64>| {
            let a = deg.to_radians();
            // Vehicle moves forward, nose up => velocity in body frame has +z (down) component.
            let v = v3(a.cos(), 0.0, a.sin()) * 68.0;
            let f = panel_forces(&panels, &flow, &|_, _| v, &defl, stall);
            let q = 0.5 * 1.225 * 68.0 * 68.0;
            let s: f64 = panels.iter().map(|p| p.area).sum();
            let lift = f.iter().fold(V3::ZERO, |a, p| a + p.force);
            // Lift up = −z (rotated by α, but at small α −z dominates).
            (-(lift.z * a.cos() - lift.x * a.sin()) / (q * s), f[0].cl)
        };
        let (cl5, _) = at(5.0, &mut stall);
        let cla = cl5 / 5f64.to_radians();
        // Finite wing AR 5.5: Helmbold gives ~3.9 /rad.
        assert!(cla > 3.0 && cla < 4.6, "CLα {cla}");
        let (cl30, _) = at(30.0, &mut stall);
        assert!(stall[0] > 0.0 && cl30 < cl5 * 6.0, "stalled at 30°");
        at(23.0, &mut stall);
        assert!(stall[0] > 0.0, "hysteresis keeps it stalled on the way down");
        assert!(skin_friction(1e7, 0.2) > 0.002 && skin_friction(1e7, 0.2) < 0.004);
    }

    fn test_panel(foil: &str) -> Panel {
        let (g, com) = flat_wing();
        let mut p = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, com).remove(0);
        p.foil = aerofoil_index(foil).unwrap();
        p
    }

    fn sample(p: &Panel, mach: f64, degrees: f64) -> PanelForce {
        let flow = WingFlow { mach, rho: 1.225, re_per_m: 4.6e6 };
        let (s, c) = degrees.to_radians().sin_cos();
        let v = v3(c, 0.0, s) * (340.0 * mach);
        panel_forces(std::slice::from_ref(p), &flow, &|_, _| v, &[0.0], &mut [0.0]).remove(0)
    }

    #[test]
    fn measured_edges_and_mac_match_trapezoids() {
        let flat = test_panel("far");
        assert_eq!(flat.edge_sweeps(), (0.0, 0.0));
        assert_eq!(flat.mac, 2.0);
        // Chord 4 → 2 m over 6 m, with a straight trailing edge.
        let pts = [v3(0.0, 1.0, 0.0), v3(4.0, 1.0, 0.0), v3(2.0, 7.0, 0.0), v3(0.0, 7.0, 0.0)];
        let p = plate_panel(&pts, &[], vec![], Role::None, V3::ZERO).unwrap();
        let (le, te) = p.edge_sweeps();
        assert!((le - 1.0 / 3.0).abs() < 1e-9 && te.abs() < 1e-9);
        let mac = (2.0 / 3.0) * 4.0 * (1.0 + 0.5 + 0.25) / 1.5;
        assert!((p.mac - mac).abs() < 0.001, "MAC {}", p.mac);
        // Forward swept, straight leading edge. Section chord at station centres: 23, 21, …, 9 cells.
        let cells: Vec<_> = (0..8).flat_map(|x| (2 * x..23).map(move |z| ([x + 1, 0, z], 1.0, 0))).collect();
        let g = Grid::from_cells(&cells);
        let p = build_panels(&g, &|_| Some((Key::Wing(0), Role::None)), &|_| None, V3::ZERO).remove(0);
        let (le, te) = p.edge_sweeps();
        assert!(le.abs() < 1e-9 && (te + 2.0).abs() < 1e-9, "{le} / {te}");
        assert!((subsonic_lift_slope(&p, 0.7, p.u, p.u).1 - 1.0).abs() < 1e-9);
        assert!((p.mac - 4.0 * (1.0 + 1.0 / 3.0 + 1.0 / 9.0) / (1.0 + 1.0 / 3.0)).abs() < 0.01);
        assert_eq!(p.section_mac, p.mac);
    }

    #[test]
    fn swept_edge_factor_and_ackeret_limit() {
        // Independent quadrature of the elliptic integral.
        for (m, factor) in [(0.1, 0.15460691994415), (0.5, 0.64852339241014), (0.8, 0.88615173575489), (1.0, 1.0), (2.0, 1.0)] {
            assert!((le_factor(m, 1.0) - factor).abs() < 1e-11);
            assert_eq!(le_factor(m, -1.0), le_factor(m, 1.0));
        }
        let mut p = test_panel("biconvex4");
        p.ar = 1e5;
        for mach in [1.2_f64, 1.6, 2.0] {
            let beta = (mach * mach - 1.0).sqrt();
            let alpha = 1e-4_f64;
            let load = sample(&p, mach, alpha.to_degrees());
            let slope = load.cl.abs() / alpha;
            assert!((slope * beta / 4.0 - 1.0).abs() < 0.001, "M{mach}: {slope}");
            let pressure = load.cd - sample(&p, mach, 0.0).cd;
            assert!((pressure / (beta * load.cl.powi(2) / 4.0) - 1.0).abs() < 0.001, "M{mach}: {pressure}");
        }
    }

    #[test]
    fn mach_sweep_has_continuous_coefficients_and_shared_ac() {
        let mut p = test_panel("naca64a006");
        p.tan_sweep = 0.85;
        let mut last_ac = 0.25;
        for mach in [0.7, 0.8, 0.9, 1.0, 1.2, 1.4, 1.6, 2.0] {
            let (lo, hi) = (mach - 1e-7, mach + 1e-7);
            assert!((flat_plate_cd(lo, p.ar) - flat_plate_cd(hi, p.ar)).abs() < 1e-5, "Cd90 at M{mach}");
            let (l, h) = (sample(&p, lo, 5.0), sample(&p, hi, 5.0));
            assert!((l.cl - h.cl).abs() < 1e-5 && (l.cd - h.cd).abs() < 1e-5, "coefficients at M{mach}");
            let f = sample(&p, mach, 0.0001);
            let slope = f.cl.abs() / 0.0001_f64.to_radians();
            assert!((slope - flex_lift_slope(&p, mach)).abs() < 0.0001);
            let ac = 0.5 - (f.at - p.centroid).dot(p.u) / p.mac;
            assert!((ac - (0.5 - ac_from_mid_chord(mach, p.mac) / p.mac)).abs() < 1e-10);
            assert!(ac >= last_ac - 1e-10 && ac <= 0.500001);
            last_ac = ac;
            if mach == 1.2 {
                assert!((3.0..5.8).contains(&slope), "lift slope {slope}");
                eprintln!("M1.2 swept lift slope: {slope:.4}/rad");
            }
        }
        assert!((last_ac - 0.5).abs() < 1e-9);
    }

    #[test]
    fn supersonic_pressure_drag_rises_to_broadside() {
        let mut p = test_panel("naca65a005");
        for sweep in [0.0, 0.85, 1.7] {
            p.tan_sweep = sweep;
            for mach in [1.01, 1.1, 1.2, 1.4, 1.6, 2.0] {
                let mut last = 0.0;
                let mut peak = 0.0_f64;
                for step in 0..=360 {
                    let degrees = step as f64 / 4.0;
                    let f = sample(&p, mach, degrees);
                    assert!(f.cd >= last - 1e-9, "M{mach}, tan Λ {sweep}, α {degrees}°: {} after {last}", f.cd);
                    last = f.cd;
                    peak = peak.max(f.cl.abs());
                }
                let f = sample(&p, mach, 45.0);
                assert!(f.cl.abs() / f.cd < 1.01 && peak < 1.8);
                if sweep == 0.0 && mach == 1.6 {
                    eprintln!("M1.6 peak CL {peak:.4}, 45° CL {:.4} CD {:.4} L/D {:.4}, 60° CD {:.4}", f.cl.abs(), f.cd, f.cl.abs() / f.cd, sample(&p, mach, 60.0).cd);
                }
            }
        }
    }

    #[test]
    fn fighter_section_suction_buffet_and_camber_moment() {
        let mut p = test_panel("naca65a005");
        let f = sample(&p, 0.3, 5.0);
        let wave = cd_compressibility(1.6, 1.0, 0.0, &p.aerofoil());
        let cm = f.torque.y / (0.5 * 1.225 * (340.0_f64 * 0.3).powi(2) * p.area * p.mac);
        eprintln!("fighter M0.3, 5°: CL {:.4}, CD {:.4}, Cm0 {cm:.4}, M1.6 wave CD {wave:.5}", f.cl.abs(), f.cd);
        assert!((0.4..0.6).contains(&f.cl.abs()) && (0.010..0.012).contains(&wave));
        assert!((cm + 0.22 * 0.08).abs() < 1e-10);
        p.n = -p.n;
        p.camber_sign = -p.camber_sign;
        assert_eq!(sample(&p, 0.3, 5.0).torque, f.torque);
        assert_eq!(sample(&p, 1.6, 5.0).torque, V3::ZERO);
        let excess = |id| {
            let p = test_panel(id);
            sample(&p, 0.3, 5.0).cd - sample(&p, 0.3, 0.0).cd
        };
        assert_eq!(test_panel("biconvex4").aerofoil().cl_max, 0.9);
        assert!(excess("biconvex4") > excess("naca64a006"));
        assert!(aoa_max(0.8, 5.0, 1.15) < aoa_max(0.3, 5.0, 1.15));
        let af = p.aerofoil();
        let drag = |cl| cd_compressibility(0.85, 1.0, cl, &af);
        assert!(drag(0.7) > drag(0.0) && drag(-0.7) == drag(0.7));
    }

    #[test]
    fn aerofoils_trade_lift_for_drag() {
        let (g, com) = flat_wing();
        let base = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, com);
        // (CL, CD) of the whole wing with section `foil` at α (deg) and Mach.
        let coeffs = |foil: &str, deg: f64, mach: f64| {
            let mut panels = base.clone();
            panels.iter_mut().for_each(|p| p.foil = aerofoil_index(foil).unwrap());
            let speed = mach * 340.0;
            let flow = WingFlow { mach, rho: 1.225, re_per_m: 4.6e6 };
            let a = f64::to_radians(deg);
            let v = v3(a.cos(), 0.0, a.sin()) * speed;
            let mut stall = vec![0.0; panels.len()];
            let f = panel_forces(&panels, &flow, &|_, _| v, &vec![0.0; panels.len()], &mut stall);
            let q = 0.5 * 1.225 * speed * speed;
            let s: f64 = panels.iter().map(|p| p.area).sum();
            let t = f.iter().fold(V3::ZERO, |acc, p| acc + p.force) * (1.0 / (q * s));
            (-(t.z * a.cos() - t.x * a.sin()), -(t.x * a.cos() + t.z * a.sin()))
        };
        // Slotted section: still lifting where the plain symmetric one has stalled, and draggier when not.
        let (cl_plain, _) = coeffs("naca0012", 24.0, 0.2);
        let (cl_slot, _) = coeffs("slotted0012", 24.0, 0.2);
        assert!(cl_slot > cl_plain * 1.3, "slotted keeps lift at 24°: {cl_slot} vs {cl_plain}");
        assert!(coeffs("slotted0012", 2.0, 0.2).1 > coeffs("naca0012", 2.0, 0.2).1);
        // The default section is FAR's: same results as before the aerofoil table existed.
        assert_eq!(AEROFOILS[0].id, "far");
        let (cl0_far, _) = coeffs("far", 0.0, 0.2);
        let (cl0_gal, _) = coeffs("naca4415", 0.0, 0.2);
        assert!(cl0_far.abs() < 1e-9 && cl0_gal > 0.15, "camber lifts at zero AoA, upward: {cl0_gal}");
        // High-lift section: more lift at low speed, more drag everywhere, terrible supersonic.
        let (cl_gal, cd_gal) = coeffs("naca4415", 5.0, 0.2);
        let (cl_bic, cd_bic) = coeffs("biconvex4", 5.0, 0.2);
        assert!(cl_gal > cl_bic + 0.15 && cd_gal > cd_bic, "GA {cl_gal}/{cd_gal} vs biconvex {cl_bic}/{cd_bic}");
        let (_, cd_gal_s) = coeffs("naca4415", 2.0, 1.6);
        let (_, cd_bic_s) = coeffs("biconvex4", 2.0, 1.6);
        assert!(cd_gal_s > 3.0 * cd_bic_s, "supersonic wave drag {cd_gal_s} vs {cd_bic_s}");
        // Camber gives no lift supersonic.
        let (cls_gal, _) = coeffs("naca4415", 0.0, 1.6);
        assert!(cls_gal.abs() < 1e-6, "{cls_gal}");
        // Supercritical delays the drag rise (zero-lift compressibility drag, straight wing).
        let foil = |id| &AEROFOILS[aerofoil_index(id).unwrap()];
        let (sc, n0012) = (cd_compressibility(0.8, 1.0, 0.0, foil("supercritical")), cd_compressibility(0.8, 1.0, 0.0, foil("naca0012")));
        assert!(sc < 1e-9 && n0012 > 1e-3, "M 0.8: supercritical {sc} vs 0012 {n0012}");
    }

    #[test]
    fn thick_body_marked_whole_makes_a_panel() {
        // A flying wing: the body is the wing, 3 voxels thick (grid z = aero x), 8 chord, 8 span.
        let cells: Vec<([i32; 3], f32, u32)> = (0..8).flat_map(|y| (0..8).flat_map(move |x| (0..3).map(move |z| ([y + 3, z, x], 1.0, 0u32)))).collect();
        let g = Grid::from_cells(&cells);
        let panels = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, v3(0.0, 0.0, 0.0));
        assert_eq!(panels.len(), 1);
        let p = &panels[0];
        // Planform is chord x span of whole voxels, whatever the thickness.
        assert!((p.area / (VOXEL_M * VOXEL_M) - 64.0).abs() < 1e-6, "area {} voxels", p.area / (VOXEL_M * VOXEL_M));
    }

    #[test]
    fn flap_facing_the_flow_still_makes_a_panel() {
        // A plate across the flow (thin along x) like a Starship drag flap: 12 wide, 6 tall, one
        // side of the symmetry plane so it is not split into two.
        // Cells are [grid x, grid y, grid z] = [aero y, -aero z, aero x].
        let cells: Vec<([i32; 3], f32, u32)> = (3..15).flat_map(|y| (0..6).map(move |z| ([y, z, 0], 1.0, 0u32))).collect();
        let g = Grid::from_cells(&cells);
        let panels = build_panels(&g, &|o| (o == 0).then_some((Key::Wing(0), Role::None)), &|_| None, v3(0.0, 0.0, 0.0));
        assert_eq!(panels.len(), 1, "a plate facing the flow is still a wing");
        let p = &panels[0];
        let v = VOXEL_M * VOXEL_M;
        assert!((p.area / v - 72.0).abs() < 1e-6, "area {} voxels", p.area / v);
        assert!((p.b / VOXEL_M - 12.0).abs() < 1e-6, "span {}", p.b / VOXEL_M);
        assert!(p.n.x.abs() > 0.9, "normal {:?} should face the flow", p.n);
    }

    #[test]
    fn one_voxel_strip_control_surface_lies_along_its_hinge() {
        // A fin one voxel wide and thick, three long (a stretched missile fin), on top of a body:
        // its hinge is vertical, so it is a vertical fin, not the default horizontal strip.
        let cells: Vec<([i32; 3], f32, u32)> = (0..3).map(|z| ([0, 2, z], 1.0, 0)).collect();
        let g = Grid::from_cells(&cells);
        let key = |o: u32| (o == 0).then_some((Key::Comp(0), Role::None));
        let up = build_panels(&g, &key, &|_| Some(v3(0.0, 0.0, 1.0)), V3::ZERO);
        assert!(up.len() == 1 && up[0].n.y.abs() > 0.99, "normal {:?}", up.first().map(|p| p.n));
        let flat = build_panels(&g, &key, &|_| None, V3::ZERO);
        assert!(flat[0].n.z.abs() > 0.99);
    }

    #[test]
    fn one_strip_panels_point_outward_on_both_sides() {
        // The flat wing's strips next to the fuselage (|x| = 3) as a separate part, one voxel wide.
        let (g, com) = flat_wing();
        let cells: Vec<([i32; 3], f32, u32)> = (0..g.fill.len())
            .filter(|&i| g.owner[i] != EMPTY)
            .map(|i| {
                let c = g.cell(i);
                (c, g.fill[i], if g.owner[i] == 0 && c[0].abs() == 3 { 2 } else { g.owner[i] })
            })
            .collect();
        let g = Grid::from_cells(&cells);
        let key = |o: u32| match o {
            0 => Some((Key::Wing(0), Role::None)),
            2 => Some((Key::Wing(1), Role::None)),
            _ => None,
        };
        let panels = build_panels(&g, &key, &|_| None, com);
        assert_eq!(panels.iter().filter(|p| (p.b - VOXEL_M).abs() < 1e-9).count(), 2);
        for p in &panels {
            assert!(p.s.y * p.centroid.y > 0.0, "span {:?} at {:?}", p.s, p.centroid);
        }
    }

    #[test]
    fn chord_cuts_and_neutral_flaps_preserve_the_section_polar() {
        let flow = WingFlow { mach: 0.25, rho: 1.225, re_per_m: 5.8e6 };
        let polar = |cuts: i32, flap: bool| {
            let cells: Vec<_> = (1..=24).flat_map(|x| (0..8).map(move |z| ([x, 0, z], 1.0, (z * cuts / 8) as u32))).collect();
            let g = Grid::from_cells(&cells);
            let key = |o| Some(if flap && o == 0 { (Key::Comp(o), Role::Flap) } else { (Key::Split(0, o), Role::None) });
            let panels = build_panels(&g, &key, &|_| None, V3::ZERO);
            assert_eq!(panels.len(), cuts as usize);
            assert!(panels.iter().all(|p| (p.ar - 3.0).abs() < 1e-10 && (p.section_mac - 2.0).abs() < 1e-10));
            [0.0_f64, 5.0, 13.0, 21.0].map(|deg| {
                let (s, c) = deg.to_radians().sin_cos();
                let v = v3(c, 0.0, s) * 85.0;
                let loads = panel_forces(&panels, &flow, &|_, _| v, &vec![0.0; panels.len()], &mut vec![0.0; panels.len()]);
                let f = loads.iter().fold(V3::ZERO, |f, p| f + p.force) * (1.0 / (0.5 * flow.rho * v.dot(v) * 12.0));
                [f.dot(v3(s, 0.0, -c)), -f.dot(v.norm())]
            })
        };
        let base = polar(1, false);
        for (cuts, flap) in [(2, false), (4, false), (4, true)] {
            let split = polar(cuts, flap);
            for (a, b) in base.iter().flatten().zip(split.iter().flatten()) {
                assert!((a - b).abs() < 0.01 * a.abs().max(1e-8), "{cuts} strips, flap {flap}: {a} versus {b}");
            }
        }
    }

    #[test]
    fn open_wing_frame_counts_only_occupied_chord() {
        let cells: Vec<_> = (1..=16).flat_map(|x| (0..8).filter(move |&z| x == 1 || x == 16 || z == 0 || z == 7).map(move |z| ([x, 0, z], 1.0, 0))).collect();
        let g = Grid::from_cells(&cells);
        let panels = build_panels(&g, &|_| Some((Key::Wing(0), Role::None)), &|_| None, V3::ZERO);
        assert_eq!(panels.len(), 1);
        assert_eq!(panels[0].area, cells.len() as f64 * VOXEL_M.powi(2));
    }

    #[test]
    fn painted_layers_share_area_and_cannot_hide_thickness() {
        let build = |depth: i32, split: bool| {
            let cells: Vec<_> = (0..depth).flat_map(|y| (1..=16).flat_map(move |x| (0..8).map(move |z| ([x, y, z], 1.0, y as u32)))).collect();
            let g = Grid::from_cells(&cells);
            build_panels(&g, &|o| Some((Key::Wing(if split { o } else { 0 }), Role::None)), &|_| None, V3::ZERO)
        };
        let thin = build(1, false);
        assert_eq!(thin[0].aerofoil().t_c, AEROFOILS[0].t_c);
        for split in [false, true] {
            let thick = build(2, split);
            assert_eq!(thick.len(), if split { 2 } else { 1 });
            assert_eq!(thick.iter().map(|p| p.area).sum::<f64>(), thin[0].area);
            assert!(thick.iter().all(|p| p.ar == thin[0].ar && p.aerofoil().t_c == 0.25));
            let drag = |panels: &[Panel]| {
                let flow = WingFlow { mach: 1.6, rho: 1.225, re_per_m: 1.0e7 };
                panel_forces(panels, &flow, &|_, _| v3(500.0, 0.0, 0.0), &vec![0.0; panels.len()], &mut vec![0.0; panels.len()]).iter().map(|f| -f.force.x).sum::<f64>()
            };
            assert!(drag(&thick) > 2.0 * drag(&thin));
        }
    }

    #[test]
    fn split_wing_shares_one_aspect_ratio() {
        // The flat wing with its outer half (|x| > 13) as a separate part: inner + outer panels
        // per side must get the aspect ratio of the whole wing.
        let (g, com) = flat_wing();
        let cells: Vec<([i32; 3], f32, u32)> = (0..g.fill.len())
            .filter(|&i| g.owner[i] != EMPTY)
            .map(|i| {
                let c = g.cell(i);
                (c, g.fill[i], if g.owner[i] == 0 && c[0].abs() > 13 { 2 } else { g.owner[i] })
            })
            .collect();
        let g = Grid::from_cells(&cells);
        let key = |o: u32| match o {
            0 => Some((Key::Wing(0), Role::None)),
            2 => Some((Key::Wing(1), Role::None)),
            _ => None,
        };
        let panels = build_panels(&g, &key, &|_| None, com);
        assert_eq!(panels.len(), 4);
        for p in &panels {
            assert!((p.ar - 5.5).abs() < 1e-9, "whole-wing AR 5.5, got {} (b {})", p.ar, p.b);
        }
    }
}

#[cfg(test)]
mod side_normal_tests {
    use super::*;

    #[test]
    fn wedge_fin_mid_plane_has_no_cant() {
        // A fin in the x-z plane (flow along x), 10 mm thick at the root (z = 0) and 2 mm at the
        // tip (z = 0.2): its two sides lean in opposite ways; their mid-plane is y = 0.
        let side = |y: f64, flip: bool| {
            let (a, b, c, d) = (v3(0.0, y * 1.0, 0.0), v3(0.3, y * 1.0, 0.0), v3(0.3, y * 0.2, 0.2), v3(0.0, y * 0.2, 0.2));
            if flip { [[a, c, b], [a, d, c]] } else { [[a, b, c], [a, c, d]] }
        };
        let tris: Vec<[V3; 3]> = side(0.005, false).into_iter().chain(side(-0.005, true)).collect();
        let n = side_normal(&tris, v3(0.0, 1.0, 0.0)).unwrap();
        assert!((n.y - 1.0).abs() < 1e-9 && n.x.abs() < 1e-9, "{n:?}");
    }
}
