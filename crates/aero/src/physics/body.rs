//! Voxel (fuselage / body) aerodynamics: port of FAR's `VehicleAerodynamics`
//! (cross-sections, smoothing, area-rule wave drag, sonic pressure) and
//! `FARAeroSection` (per-section potential + viscous crossflow force model).
//! FAR source: KSPModStewards/Ferram-Aerospace-Research, GPLv3.

use std::f64::consts::PI;

use crate::math::{v3, Curve, V3};
use crate::voxel::{Grid, EMPTY, VOXEL_M};

/// FAR "Full Drag, Moderate Area Ruling" preset (FAR's default difficulty).
const GAUSSIAN_LENGTH_FRACTION: f64 = 0.015;
const AREA_SMOOTHING_PASSES: i32 = 2;
const DERIV_SMOOTHING_PASSES: i32 = 1;

/// Grid cell centre in the aero body frame (x fwd, y right, z down), metres.
pub fn aero_pos(c: [i32; 3]) -> V3 {
    v3(c[2] as f64 * VOXEL_M, c[0] as f64 * VOXEL_M, -c[1] as f64 * VOXEL_M)
}

/// One slice across the main axis (FAR `VoxelCrossSection`).
#[derive(Clone, Default)]
pub struct Xsec {
    pub area: f64,
    /// Area before smoothing, for the area-ruling plot.
    pub raw_area: f64,
    pub centroid: V3,
    pub second_deriv: f64,
    pub flatness: f64,
    /// 1 where the slice fills its bounding box (a sharp-cornered box), 0 at a circle's π/4 or less.
    pub square: f64,
    pub flat_normal: V3,
    pub cp_sonic_fwd: f64,
    pub cp_sonic_back: f64,
    /// Exposed voxel face area in this slice.
    pub surface: f64,
    /// Aero-frame x of the slice centre.
    pub x: f64,
}

/// A run of merged slices with its force model (FAR `FARAeroSection`).
#[derive(Clone)]
pub struct Section {
    xforce_aoa0: Curve,
    xforce_aoa180: Curve,
    skin: Curve,
    potential_normal: f64,
    visc_crossflow: f64,
    flatness: f64,
    inv_flatness: f64,
    /// Sharp-cornered share of the section (`Xsec::square`) and the body's finite-length factor:
    /// across the flow that share drags as a square prism, the rest as FAR's round cylinder.
    square: f64,
    eta: f64,
    hyp_moment_fwd: f64,
    hyp_moment_back: f64,
    diameter: f64,
    slices: u32,
    volume: f64,
    pub centroid: V3,
    x_ref: V3,
    n_ref: V3,
}

pub struct BodyAero {
    /// Every slice of the padded grid, nose first.
    pub xs: Vec<Xsec>,
    pub front: usize,
    pub back: usize,
    pub thickness: f64,
    pub length: f64,
    pub max_area: f64,
    pub fineness: f64,
    pub critical_mach: f64,
    /// Mach 1 wave drag area, m² (FAR `SonicDragArea`).
    pub sonic_drag_area: f64,
    pub sections: Vec<Section>,
    /// Flat faces square to the axis (`blunt_faces`).
    pub blunt: Blunt,
    /// Wetted area times the form factor, m²: skin drag area per unit Cf.
    skin_area: f64,
}

/// Flat faces square to the main axis that the outline first shows from the front and from the
/// back: area m² and centre. FAR's area-rule curves treat such a step as a steep but smooth
/// change of area: far too little drag when slow, too much near Mach 1. They drag by Hoerner's
/// blunt-cylinder numbers instead (`blunt_face_cd`, `blunt_base_cd`).
#[derive(Clone, Copy, Default)]
pub struct Blunt {
    pub front: f64,
    pub back: f64,
    front_at: V3,
    back_at: V3,
}

/// Pressure drag on a flat face square to the flow, on its area. Hoerner, Fluid-Dynamic Drag:
/// 0.74·(1 + 0.25 M²) subsonic (ch. XV eq. 10), 0.90 of the stagnation pressure from Mach 1 on
/// (ch. XVI eq. 20). shortcut: a straight blend between Mach 0.7 and 1.
pub fn blunt_face_cd(mach: f64) -> f64 {
    let m2 = mach * mach;
    let sub = |m2: f64| 0.74 * (1.0 + 0.25 * m2);
    // Stagnation pressure coefficient behind a normal shock (Rayleigh pitot formula, γ = 1.4).
    let sup = |m2: f64| 0.90 * ((1.2 * m2).powf(3.5) * (6.0 / (7.0 * m2 - 1.0)).powf(2.5) - 1.0) / (0.7 * m2);
    if mach <= 0.7 {
        sub(m2)
    } else if mach >= 1.0 {
        sup(m2)
    } else {
        let k = (mach - 0.7) / 0.3;
        sub(0.49) * (1.0 - k) + sup(1.0) * k
    }
}

/// Base drag behind a flat rear face, on its area. `fore`: the drag ahead of it (faces and skin)
/// as a coefficient on the same area; `l_d`: body length over diameter. Hoerner: 0.029/√fore
/// subsonic (ch. III eq. 34); about 0.2 transonic, then 0.6 of a vacuum, 0.6·2/(γM²) (ch. XVI
/// 3a). A body shorter than its diameter has a plate's wake: disk 1.17 at no length, the long
/// cylinder's 0.8 from l/d 1 (ch. III fig. 21). shortcut: straight blends in l/d and Mach 0.7-1.
pub fn blunt_base_cd(mach: f64, fore: f64, l_d: f64) -> f64 {
    let sub = (0.029 / fore.max(0.01).sqrt()).max(0.43 * (1.0 - l_d)).min(0.43);
    let sup = (0.6 * 2.0 / (1.4 * mach * mach)).min(0.2f64.max(sub));
    if mach <= 0.7 {
        sub
    } else if mach >= 1.0 {
        sup
    } else {
        let k = (mach - 0.7) / 0.3;
        sub * (1.0 - k) + 0.2f64.max(sub) * k
    }
}

/// Share of a flat face's drag a step of `j` (0..1 of a cell, per slice) has: a full cell is a
/// flat face, a quarter cell per slice (a 1x4 wedge, 14°) a sharp nose with none.
/// shortcut: the curve between is a guess (a 45° wedge nose gets half); Hoerner ch. III fig. 34
/// has cones and wedges by angle, as a plot.
fn step_bluntness(j: f64) -> f64 {
    j * ((j - 0.25) / 0.5).clamp(0.0, 1.0)
}

/// Drag of a small flat step on a body, as a share of the same face on a bare nose.
/// shortcut: a guess. Hoerner ch. V figs. 9-10 give steps and joints in a boundary layer about
/// 0.4 on their height, but as plots; Stormworks builds are all steps, so this sets their drag.
const STEP_FACE: f64 = 0.3;

/// Per slice (in `cross_sections` order, nose first) the blunt area facing forward and aft, and
/// the totals. Each column of cells counts only where the outline first appears from that side:
/// a step behind something larger sits in its wake.
fn blunt_faces(g: &Grid, skip: &[bool], hollow: &[bool]) -> (Vec<(f64, f64)>, Blunt) {
    let nz = g.dims[2];
    let mut per = vec![(0.0, 0.0); nz];
    let mut b = Blunt::default();
    // Filled area of each slice, to tell a nose from a step on a body that is already there.
    let mut area = vec![0.0; nz];
    for i in 0..g.owner.len() {
        if hollow[i] || (g.owner[i] != EMPTY && !skip.get(i).copied().unwrap_or(false)) {
            let f = if hollow[i] || g.owner[i] == crate::voxel::INTERIOR { 1.0 } else { g.fill[i].min(1.0) as f64 };
            area[nz - 1 - (g.cell(i)[2] - g.min[2]) as usize] += f * VOXEL_M * VOXEL_M;
        }
    }
    // A step on a body (an intake lip, a pylon front) meets air the body ahead has already turned
    // aside: STEP_FACE of a nose's drag where the outline barely grows, all of it on a bare nose.
    let step = |here: f64, beyond: f64| STEP_FACE + (1.0 - STEP_FACE) * (1.0 - beyond / here.max(1e-9)).clamp(0.0, 1.0);
    for (i, a, front) in blunt_cells(g, skip) {
        let c = g.cell(i);
        let slice = nz - 1 - (c[2] - g.min[2]) as usize;
        let beyond = if front { slice.checked_sub(1).map_or(0.0, |j| area[j]) } else { area.get(slice + 1).copied().unwrap_or(0.0) };
        let a = a * step(area[slice], beyond);
        if front {
            per[slice].0 += a;
            b.front += a;
            b.front_at += aero_pos(c) * a;
        } else {
            per[slice].1 += a;
            b.back += a;
            b.back_at += aero_pos(c) * a;
        }
    }
    if b.front > 0.0 {
        b.front_at = b.front_at * (1.0 / b.front);
    }
    if b.back > 0.0 {
        b.back_at = b.back_at * (1.0 / b.back);
    }
    (per, b)
}

/// The cells behind `blunt_faces`: (cell, blunt area m², facing forward).
pub fn blunt_cells(g: &Grid, skip: &[bool]) -> Vec<(usize, f64, bool)> {
    let [nx, ny, nz] = g.dims;
    let cell_area = VOXEL_M * VOXEL_M;
    let mut out = Vec::new();
    for yi in 0..ny {
        for xi in 0..nx {
            let at = |zi: usize| xi + nx * (yi + ny * zi);
            let fill = |zi: usize| {
                let i = at(zi);
                if g.owner[i] == EMPTY || skip.get(i).copied().unwrap_or(false) {
                    0.0
                } else if g.owner[i] == crate::voxel::INTERIOR {
                    1.0
                } else {
                    g.fill[i].min(1.0) as f64
                }
            };
            for front in [true, false] {
                let mut seen = 0.0;
                for k in 0..nz {
                    let zi = if front { nz - 1 - k } else { k };
                    let f = fill(zi);
                    if f > seen {
                        let a = step_bluntness(f - seen) * cell_area;
                        if a > 0.0 {
                            out.push((at(zi), a, front));
                        }
                        seen = f;
                    }
                }
            }
        }
    }
    out
}

/// Flow state shared by every section of one evaluation.
pub struct Flow {
    pub mach: f64,
    pub reynolds_per_m: f64,
    pub pseudo_knudsen: f64,
    /// Skin friction coefficient for the vehicle length.
    pub cf: f64,
}

impl BodyAero {
    /// `no_skin`: cells of a wing panel, whose skin friction the wing model already counts (2·Cf
    /// in its Cd0), so their faces are left out of the wetted area. `skip`: cells left out
    /// altogether (they belong to a body with its own model). Both may be empty.
    pub fn build(grid: &Grid, no_skin: &[bool], skip: &[bool]) -> BodyAero {
        let hollow = hollow_cells(grid);
        let xs = cross_sections(grid, no_skin, skip, &hollow);
        let (blunt_per, blunt) = blunt_faces(grid, skip, &hollow);
        // Fewer than three filled slices: no body.
        let mut body =
            BodyAero { xs, front: 0, back: 0, thickness: VOXEL_M, length: 0.0, max_area: 0.0, fineness: 0.0, critical_mach: 1.0, sonic_drag_area: 0.0, sections: Vec::new(), blunt, skin_area: 0.0 };
        let filled: Vec<usize> = (0..body.xs.len()).filter(|&i| body.xs[i].area > 0.0).collect();
        let (front, back) = match (filled.first(), filled.last()) {
            (Some(&f), Some(&b)) if b > f + 1 => (f, b),
            _ => return body,
        };
        raw_second_derivs(&mut body.xs, front, back, body.thickness);
        (body.front, body.back) = (front, back);
        body.max_area = body.xs[front..=back].iter().map(|s| s.area).fold(0.0, f64::max);
        let inner = [0, 1, 2].map(|a| (grid.dims[a] - 2) as f64);
        let voxel_volume = inner[0] * inner[1] * inner[2] * VOXEL_M.powi(3);
        body.properties(voxel_volume, &blunt_per);
        body
    }

    /// FAR `CalculateVesselAeroProperties` (minus intake ducting).
    fn properties(&mut self, voxel_volume: f64, blunt_per: &[(f64, f64)]) {
        let (front, back, t, max_area) = (self.front, self.back, self.thickness, self.max_area);
        let num_sections = back - front;
        let length = t * num_sections as f64;
        self.length = length;

        let filled_volume: f64 = self.xs[front..=back].iter().map(|s| s.area).sum::<f64>() * t;
        let grid_filledness = filled_volume / voxel_volume * 25.0;
        let std_dev_cutoff = (3.0 * grid_filledness).clamp(0.5, 3.0);

        let fineness = length * 0.5 / (max_area / PI).sqrt();
        let extra_deriv = (((5.0 - fineness) * 0.5).round() as i32 * DERIV_SMOOTHING_PASSES).max(0);
        let extra_area = (((grid_filledness / 25.0 - 0.5) * 4.0).round() as i32).max(0);

        // Share of each slice's area step that is a flat face (those drag by `blunt_face_cd`, so the
        // area-rule pressure curves of the slices around it are scaled down by it).
        let raw: Vec<f64> = self.xs.iter().map(|s| s.raw_area).collect();
        let at = |i: isize| if i < 0 { 0.0 } else { raw.get(i as usize).copied().unwrap_or(0.0) };
        let blunt_share: Vec<f64> = (0..raw.len() as isize)
            .map(|i| {
                let step = (at(i) - at(i - 1)).abs().max((at(i) - at(i + 1)).abs());
                let (f, b) = blunt_per[i as usize];
                if step > 0.0 { ((f + b) / step).min(1.0) } else { 0.0 }
            })
            .collect();
        gaussian_smooth(
            &mut self.xs,
            std_dev_cutoff,
            GAUSSIAN_LENGTH_FRACTION,
            t,
            length,
            front,
            back,
            AREA_SMOOTHING_PASSES + extra_area,
            DERIV_SMOOTHING_PASSES + extra_deriv,
        );
        sonic_pressure(&mut self.xs, front, back, t);

        self.fineness = fineness;
        // DATCOM 4.2.3.1 body form factor on each slice's own wetted area. FAR also divides
        // by the section count, which makes subsonic skin drag N times smaller than at Mach 2;
        // we keep the documented intent (see docs/DESIGN.md).
        // Below a fineness of about 2 the formula runs away (60/f³: a cube's skin drag ×200).
        let ff = fineness.max(2.0);
        // Its 60/f³ is the pressure drag of a rounded shape: not for the share that is flat faces.
        let rounded = 1.0 - ((self.blunt.front + self.blunt.back) / (2.0 * max_area).max(1e-9)).min(1.0);
        let viscous_drag_factor = 60.0 / ff.powi(3) * rounded + 0.0025 * ff + 1.0;
        self.skin_area = self.xs[front..=back].iter().map(|s| s.surface).sum::<f64>() * viscous_drag_factor;
        let crit = critical_mach_number(fineness) * self.crit_factor_unsmooth(fineness);
        self.critical_mach = crit;
        let low_fineness = blunt_blend(fineness);

        // Flow round the ends relieves a short body's wake. shortcut: Spera's factor for flat plates by
        // aspect ratio (NASA/CR-2008-215434 eq. 4a) stands in for prisms; Jorgensen's η is a plot.
        let eta = 0.60 + 0.40 * (-20.0 / fineness.max(1e-3)).exp();
        let main_axis = v3(1.0, 0.0, 0.0);
        let mut sections: Vec<Section> = Vec::new();
        for i in 0..=num_sections {
            let index = i + front;
            let xs = &self.xs;
            let cur = xs[index].area;
            let prev = if i == 0 { 0.0 } else { xs[index - 1].area };
            let next = if i == num_sections { 0.0 } else { xs[index + 1].area };

            let mut potential = if i == 0 {
                next - cur
            } else if i == num_sections {
                cur - prev
            } else {
                (next - prev) * 0.5
            };
            let area_change_max = (next.min(prev) * 0.1).min(length * 0.01);
            let mut sonic_base_drag = 0.21 * potential;
            if potential > area_change_max {
                potential = area_change_max;
            } else if potential < -area_change_max {
                potential = -area_change_max;
            } else if area_change_max != 0.0 {
                sonic_base_drag *= (potential / area_change_max).abs();
            }

            let flatness = xs[index].flatness;
            let flat2 = flatness * flatness;
            if flatness >= 1.0 {
                sonic_base_drag /= flat2;
            } else {
                sonic_base_drag *= flat2;
            }

            let hyp_fwd = hypersonic_drag(prev, cur, t);
            let hyp_back = hypersonic_drag(next, cur, t);
            let mut fwd_frac = if cur != prev { (hyp_fwd * 0.5 / (cur - prev)).abs() } else { 0.0 };
            let mut back_frac = if cur != next { (hyp_back * 0.5 / (cur - next)).abs() } else { 0.0 };
            fwd_frac = fwd_frac.powi(4);
            back_frac = back_frac.powi(4);
            if flatness >= 1.0 {
                fwd_frac /= flat2;
                back_frac /= flat2;
            } else {
                fwd_frac *= flat2;
                back_frac *= flat2;
            }
            let hyp_moment_fwd = hypersonic_moment(prev, cur, t);
            let hyp_moment_back = hypersonic_moment(next, cur, t);

            let cp_fwd = xs[index].cp_sonic_fwd;
            let cp_back = xs[index].cp_sonic_back;
            let area_for_forces = (prev - next) * 0.5;

            // Key 0 (critical Mach) of both pressure curves, then the sonic drag at Mach 1.
            let (k0_fwd, k0_back);
            let mut sonic0;
            let mut sonic180;
            let base_fwd = if sonic_base_drag < 0.0 { sonic_base_drag * 0.2 } else { 0.0 };
            let base_back = if sonic_base_drag > 0.0 { sonic_base_drag * 0.2 } else { 0.0 };
            k0_fwd = (base_fwd + 0.325 * hyp_fwd * fwd_frac) * low_fineness;
            k0_back = (base_back - 0.325 * hyp_back * back_frac) * low_fineness;
            let fwd_frac = (fwd_frac + 1.0) * 0.5;
            let back_frac = (back_frac + 1.0) * 0.5;
            let base_s0 = if sonic_base_drag < 0.0 { sonic_base_drag } else { 0.0 };
            let base_s180 = if sonic_base_drag > 0.0 { sonic_base_drag } else { 0.0 };
            let pressure = 1.0 - low_fineness;
            let impact = 0.3 * pressure + 1.4 * low_fineness;
            sonic0 = base_s0 - pressure * cp_fwd * area_for_forces + impact * hyp_fwd * fwd_frac;
            sonic180 = base_s180 - pressure * cp_back * area_for_forces - impact * hyp_back * back_frac;

            // The smoothing spreads a step over its neighbours: the bluntest of the slices within two.
            let keep = 1.0 - (index.saturating_sub(2)..=(index + 2).min(blunt_share.len() - 1)).map(|k| blunt_share[k]).fold(0.0, f64::max);
            let (k0_fwd, k0_back, hyp_fwd, hyp_back) = (k0_fwd * keep, k0_back * keep, hyp_fwd * keep, hyp_back * keep);
            sonic0 *= keep;
            sonic180 *= keep;
            let d0 = sonic0.abs() - hyp_fwd.abs();
            let d180 = sonic180.abs() - hyp_back.abs();
            let aoa0 = Curve(vec![
                [crit, k0_fwd, 0.0],
                [1.0, sonic0, 0.0],
                [2.0, sonic0 * 0.5773503 + (1.0 - 0.5773503) * hyp_fwd, -0.2735292 * d0],
                [5.0, sonic0 * 0.2041242 + (1.0 - 0.2041242) * hyp_fwd, -0.04252587 * d0],
                [10.0, sonic0 * 0.1005038 + (1.0 - 0.1005038) * hyp_fwd, -0.0101519 * d0],
                [35.0, hyp_fwd, 0.0],
            ]);
            let aoa180 = Curve(vec![
                [crit, k0_back, 0.0],
                [1.0, sonic180, 0.0],
                [2.0, sonic180 * 0.5773503 - (1.0 - 0.5773503) * hyp_back, -0.2735292 * d180],
                [5.0, sonic180 * 0.2041242 - (1.0 - 0.2041242) * hyp_back, -0.04252587 * d180],
                [10.0, sonic180 * 0.1005038 - (1.0 - 0.1005038) * hyp_back, -0.0101519 * d180],
                [35.0, -hyp_back, 0.0],
            ]);

            // Local body axis: follows the centroid line, at most 10° off the main axis.
            let x_ref = if index == front || index == back {
                main_axis
            } else {
                let d = xs[index - 1].centroid - xs[index + 1].centroid;
                let off = d.reject(main_axis);
                let tan = off.len() / (2.0 * t);
                if tan > 0.176_326_980_708_464_97 {
                    (main_axis + off.norm() * 0.176_326_980_708_464_97).norm()
                } else {
                    d.norm()
                }
            };
            let n_ref = rotate_from_to(main_axis, x_ref, xs[index].flat_normal);

            let surface = xs[index].surface;
            let skin = Curve(vec![
                [0.0, surface * viscous_drag_factor, 0.0],
                [1.0, surface * viscous_drag_factor, 0.0],
                [2.0, surface, 0.0],
            ]);
            let visc_crossflow = (cur / PI).sqrt() * t * 2.0;
            let section = Section {
                xforce_aoa0: aoa0,
                xforce_aoa180: aoa180,
                skin,
                potential_normal: potential,
                visc_crossflow,
                flatness,
                inv_flatness: 1.0 / flatness,
                square: xs[index].square,
                eta,
                hyp_moment_fwd,
                hyp_moment_back,
                diameter: visc_crossflow / t,
                slices: 1,
                volume: cur * t,
                centroid: xs[index].centroid,
                x_ref,
                n_ref,
            };
            match sections.last_mut() {
                Some(p) if p.can_merge(&section) => p.merge(&section),
                _ => sections.push(section),
            }
        }
        self.sections = sections;

        // Mach 1 wave drag area: FAR `UpdateSonicDragArea` (M 1, q 1, flow along the axis).
        let flow = Flow { mach: 1.0, reynolds_per_m: 50000.0, pseudo_knudsen: 0.0, cf: 0.0 };
        let (f, _) = self.forces(&flow, -main_axis, V3::ZERO, V3::ZERO, 2.0);
        self.sonic_drag_area = -f.x;
    }

    fn crit_factor_unsmooth(&self, fineness: f64) -> f64 {
        let inv_t = 1.0 / self.thickness;
        let mut max_rate = 0.0f64;
        let mut max_d2 = 0.0f64;
        let mut prev = 0.0;
        for s in &self.xs {
            max_rate = max_rate.max((s.area - prev).abs() * inv_t);
            prev = s.area;
            max_d2 = max_d2.max(s.second_deriv.abs());
        }
        let a = self.max_area;
        let k = 0.5 * max_rate + 0.3 * max_d2;
        let max_adj = 0.5 + (a - 0.5 * k) / (2.0 * a + 5.0 * k);
        (3.5 * (1.0 - max_adj) / (4.0 + fineness) + max_adj).min(1.0)
    }

    /// Sum of all section forces and torques (about `com`), body frame, newtons.
    /// `air_vel`: air velocity relative to the vehicle CoM (= −vehicle velocity), m/s.
    /// `omega`: body rotation rate, rad/s. `rho`: air density, kg/m³.
    pub fn forces(&self, flow: &Flow, air_vel: V3, omega: V3, com: V3, rho: f64) -> (V3, V3) {
        let mut force = V3::ZERO;
        let mut torque = V3::ZERO;
        for s in &self.sections {
            let r = s.centroid - com;
            // Velocity of this section through the air.
            let vel = -air_vel + omega.cross(r);
            let (f, t) = s.force(flow, vel, omega, rho);
            force += f;
            torque += t + r.cross(f);
        }
        // Flat faces square to the axis: the ones facing the flow, and the base behind.
        let b = &self.blunt;
        let x = v3(1.0, 0.0, 0.0);
        let (face, face_at, base, base_at) = if air_vel.x < 0.0 { (b.front, b.front_at, b.back, b.back_at) } else { (b.back, b.back_at, b.front, b.front_at) };
        for (area, at_p, is_face) in [(face, face_at, true), (base, base_at, false)] {
            if area <= 0.0 {
                continue;
            }
            let r = at_p - com;
            let vel = -air_vel + omega.cross(r);
            let speed2 = vel.dot(vel);
            if speed2 < 1e-12 {
                continue;
            }
            let cos = vel.x / speed2.sqrt();
            let cd = if is_face {
                blunt_face_cd(flow.mach)
            } else {
                let fore = (face * blunt_face_cd(flow.mach) + flow.cf * self.skin_area) / area;
                blunt_base_cd(flow.mach, fore, self.length.max(self.thickness) / (4.0 * self.max_area.max(area) / PI).sqrt())
            };
            let f = x * (-cos.signum() * cos * cos * cd * area * 0.5 * rho * speed2);
            force += f;
            torque += r.cross(f);
        }
        (force, torque)
    }
}

impl Section {
    fn can_merge(&self, o: &Section) -> bool {
        let similar = |a: f64, b: f64| (a - b).abs() < 0.05 * a.max(b);
        self.slices + o.slices <= 11
            && similar(self.diameter, o.diameter)
            && similar(self.flatness, o.flatness)
            && (self.flatness.max(o.flatness) < 1.05 || self.n_ref.dot(o.n_ref).abs() > 0.999)
    }

    fn merge(&mut self, o: &Section) {
        // Equal-length slices: weight dimensions and the centre by occupied volume.
        let volume = self.volume + o.volume;
        let (a, b) = (self.volume / volume, o.volume / volume);
        self.volume = volume;
        self.slices += o.slices;
        self.potential_normal += o.potential_normal;
        self.visc_crossflow += o.visc_crossflow;
        self.hyp_moment_fwd += o.hyp_moment_fwd;
        self.hyp_moment_back += o.hyp_moment_back;
        self.flatness = a * self.flatness + b * o.flatness;
        self.inv_flatness = self.flatness.recip();
        self.square = a * self.square + b * o.square;
        self.diameter = a * self.diameter + b * o.diameter;
        self.xforce_aoa0.add(&o.xforce_aoa0);
        self.xforce_aoa180.add(&o.xforce_aoa180);
        self.skin.add(&o.skin);
        self.centroid = self.centroid * a + o.centroid * b;
        self.x_ref = (self.x_ref * a + o.x_ref * b).norm();
        // A flatness axis and its negative describe the same section.
        self.n_ref = (self.n_ref * a + o.n_ref * (b * self.n_ref.dot(o.n_ref).signum())).norm();
    }

    /// FAR `CalculateAeroForces` + `SimulatedForceContext.ApplyForce`, in newtons.
    /// `vel`: this section's velocity through the air.
    fn force(&self, flow: &Flow, vel: V3, omega: V3, rho: f64) -> (V3, V3) {
        let speed2 = vel.dot(vel);
        if speed2 < 1e-12 {
            return (V3::ZERO, V3::ZERO);
        }
        let mach = flow.mach;
        let skin_force = flow.cf * self.skin.eval(mach);
        let x0 = self.xforce_aoa0.eval(mach);
        let x180 = self.xforce_aoa180.eval(mach);
        let x_ref = self.x_ref;
        let vn = vel.norm();
        let normal_dir = (-vn).reject(x_ref).norm();

        let cos = x_ref.dot(vn);
        let cos2 = cos * cos;
        let sin2 = (1.0 - cos2).max(0.0);
        let sin = sin2.sqrt();
        let sin_2a = 2.0 * sin * cos.abs();
        let cos_half = (0.5 + 0.5 * cos.abs()).sqrt();

        let mut n_force = (self.potential_normal * cos.signum() * cos_half * sin_2a).max(0.0);
        let mut nff = normal_dir.dot(self.n_ref).abs();
        nff *= nff;
        let nff = self.inv_flatness * (1.0 - nff) + self.flatness * nff;
        let cf_mach = mach * sin;
        let cf_re = flow.reynolds_per_m * self.diameter * sin / nff;
        // Sharp corners fix the separation: 2.05 against the round cylinder's 1.2, and no drop at
        // high Reynolds numbers (Jorgensen, NASA TR R-474 table 1). Same rise with Mach.
        // (√π/2: `visc_crossflow` takes the width of a circle of the slice's area, a square is narrower.)
        let sharp = 2.05 / 1.2 * crossflow_mach(cf_mach) * self.eta * 0.886;
        n_force += self.visc_crossflow * sin2 * (crossflow_drag(cf_mach, cf_re) * (1.0 - self.square) + sharp * self.square);
        n_force *= nff;

        let mut x_force = -skin_force * cos.signum() * cos2;
        let mut local_vel_force = x_force * flow.pseudo_knudsen;
        x_force -= local_vel_force;
        local_vel_force = local_vel_force.abs();

        let mut moment = cos * sin;
        let mut damping = 4.0 * moment;
        let blend = |a: f64, b: f64| {
            if mach > 6.0 {
                a
            } else if mach < 0.6 {
                0.6 * b
            } else {
                let k = -0.185185185 * mach + 1.11111111111;
                k * b * 0.6 + (1.0 - k) * a
            }
        };
        let moment_factor = if cos > 0.0 {
            x_force += cos2 * x0;
            blend(self.hyp_moment_fwd, self.hyp_moment_back)
        } else {
            x_force += cos2 * x180;
            blend(self.hyp_moment_back, self.hyp_moment_fwd)
        };
        moment *= moment_factor;
        damping *= moment_factor;
        moment /= nff;
        let damping = damping.abs() * 0.1;
        let roll_damping = skin_force * 0.5 * self.diameter * (0.75 + self.flatness * 0.25);

        let mut f = x_ref * x_force + normal_dir * n_force - vn * local_vel_force;
        let mut t = x_ref.cross(normal_dir) * moment;
        let axial = x_ref * x_ref.dot(omega);
        let off_axis = omega - axial;
        t -= off_axis * damping + axial * (roll_damping * axial.len() / speed2.max(0.001));

        let q = 0.5 * rho * speed2;
        f = f * q;
        t = t * q;
        (f, t)
    }
}

/// Crossflow drag of a round cylinder against the crossflow Mach number, below the drag crisis.
fn crossflow_mach(mach: f64) -> f64 {
    static MACH: std::sync::LazyLock<Curve> = std::sync::LazyLock::new(|| {
        Curve(vec![
            [0.0, 1.2, 0.0],
            [0.3, 1.2, 0.0],
            [0.7, 1.5, 0.0],
            [0.85, 1.41, 0.0],
            [0.95, 2.1, 0.0],
            [1.0, 2.0, -2.0],
            [1.3, 1.6, -0.5],
            [2.0, 1.4, -0.1],
            [5.0, 1.25, -0.02],
            [10.0, 1.2, 0.0],
        ])
    });
    MACH.eval(mach)
}

pub(crate) fn crossflow_drag(mach: f64, re: f64) -> f64 {
    // The low drag of high Reynolds numbers is gone by Mach 0.75 (Hoerner, Fluid-Dynamic Drag
    // ch. XV, circular cylinder). FAR ended it between Mach 0.4 and 0.5: a step in gear drag.
    if mach > 0.75 {
        return crossflow_mach(mach);
    }
    // shortcut: the 250000 key's slope is a central difference (KSP's auto tangent is not in the repo).
    static RE_CURVE: std::sync::LazyLock<Curve> = std::sync::LazyLock::new(|| {
        Curve(vec![
            [10000.0, 1.0, 0.0],
            [100000.0, 1.008_333_333_333_333_3, 0.0],
            [180000.0, 1.008_333_333_333_333_3, 0.0],
            [250000.0, 0.666_666_666_666_666_7, -6.32e-6],
            [300000.0, 0.25, -5e-7],
            [500000.0, 0.208_333_333_333_333_33, 0.0],
            [1000000.0, 0.333_333_333_333_333_3, 7e-8],
            [10000000.0, 0.583_333_333_333_333_4, 0.0],
        ])
    });
    let influence = if mach > 0.5 { 1.0 - (mach - 0.5) * 4.0 } else { 1.0 };
    ((RE_CURVE.eval(re) - 1.0) * influence + 1.0) * crossflow_mach(mach)
}

/// Rotate `v` by the shortest rotation taking unit `from` to unit `to`.
fn rotate_from_to(from: V3, to: V3, v: V3) -> V3 {
    let axis = from.cross(to);
    let s = axis.len();
    let c = from.dot(to);
    if s < 1e-12 {
        return v;
    }
    let k = axis * (1.0 / s);
    // Rodrigues
    v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c))
}

/// Air that counts as body for the area curve, as in FAR: empty cells their own slice's outline
/// closes in. A hollow fuselage open at an intake or exhaust is still a solid shape to the air
/// round it (`Grid::solidify` only fills what is sealed on every side). Not where one can see
/// straight through the vehicle from nose to tail: air does pass a duct or a ring.
pub fn hollow_cells(g: &Grid) -> Vec<bool> {
    let [nx, ny, nz] = g.dims;
    let through: Vec<bool> = (0..nx * ny).map(|k| (0..nz).all(|zi| g.owner[k + nx * ny * zi] == EMPTY)).collect();
    let mut out = vec![false; g.owner.len()];
    // The outside air is flooded twice: cell by cell, and with a 2 x 2 probe that a slot one cell
    // wide (a gear leg's cut in the belly, the seam between two wedges) does not let in. What only
    // the fine flood reaches is body if it has room inside (a cavity behind a slot), and stays air
    // if it has none (the notch between two fins). Two cells of margin round the slice keep the
    // probe free to pass the widest point.
    let (wx, wy) = (nx + 4, ny + 4);
    let flood = |fits: &dyn Fn(usize, usize) -> bool| {
        let mut reached = vec![false; wx * wy];
        let mut stack = vec![0usize];
        reached[0] = true;
        while let Some(k) = stack.pop() {
            let (x, y) = (k % wx, k / wx);
            for (dx, dy) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = (x as i32 + dx, y as i32 + dy);
                if x < 0 || y < 0 || x as usize >= wx || y as usize >= wy {
                    continue;
                }
                let (x, y) = (x as usize, y as usize);
                if fits(x, y) && !reached[x + wx * y] {
                    reached[x + wx * y] = true;
                    stack.push(x + wx * y);
                }
            }
        }
        reached
    };
    for zi in 0..nz {
        let empty = |x: usize, y: usize| x < 2 || y < 2 || x >= nx + 2 || y >= ny + 2 || g.owner[(x - 2) + nx * ((y - 2) + ny * zi)] == EMPTY;
        let block = |x: usize, y: usize| x + 1 < wx && y + 1 < wy && empty(x, y) && empty(x + 1, y) && empty(x, y + 1) && empty(x + 1, y + 1);
        let fine = flood(&empty);
        let probe = flood(&block);
        // Under any reached probe position.
        let coarse = |x: usize, y: usize| probe[x + wx * y] || (x > 0 && probe[x - 1 + wx * y]) || (y > 0 && probe[x + wx * (y - 1)]) || (x > 0 && y > 0 && probe[x - 1 + wx * (y - 1)]);
        // Groups of empty cells the probe did not reach; `roomy`: one holds a 2 x 2 block.
        let mut group = vec![usize::MAX; wx * wy];
        let mut roomy: Vec<bool> = Vec::new();
        for start in 0..wx * wy {
            let (sx, sy) = (start % wx, start / wx);
            if group[start] != usize::MAX || !empty(sx, sy) || coarse(sx, sy) {
                continue;
            }
            let id = roomy.len();
            roomy.push(false);
            group[start] = id;
            let mut stack = vec![start];
            while let Some(k) = stack.pop() {
                let (x, y) = (k % wx, k / wx);
                roomy[id] |= block(x, y);
                for (dx, dy) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                    let (x, y) = ((x as i32 + dx) as usize, (y as i32 + dy) as usize);
                    if x < wx && y < wy && group[x + wx * y] == usize::MAX && empty(x, y) && !coarse(x, y) {
                        group[x + wx * y] = id;
                        stack.push(x + wx * y);
                    }
                }
            }
        }
        for yi in 0..ny {
            for xi in 0..nx {
                let w = xi + 2 + wx * (yi + 2);
                let k = xi + nx * yi;
                out[k + nx * ny * zi] = group[w] != usize::MAX && !through[k] && (!fine[w] || roomy[group[w]]);
            }
        }
    }
    out
}

/// Slices along the main axis (grid Z, nose first) with area, centroid, flatness, exposure.
fn cross_sections(g: &Grid, no_skin: &[bool], skip: &[bool], hollow: &[bool]) -> Vec<Xsec> {
    let [nx, ny, nz] = g.dims;
    let cell_area = VOXEL_M * VOXEL_M;
    let mut out = Vec::with_capacity(nz);
    for zi in (0..nz).rev() {
        let z = g.min[2] + zi as i32;
        let mut s = Xsec { x: z as f64 * VOXEL_M, ..Default::default() };
        let (mut cnt, mut sy, mut sz) = (0.0, 0.0, 0.0);
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        let mut pts: Vec<(f64, f64, f64)> = Vec::new();
        let mut exposed = 0.0;
        for yi in 0..ny {
            for xi in 0..nx {
                let i = xi + nx * (yi + ny * zi);
                let hollow = hollow[i];
                if (g.owner[i] == EMPTY && !hollow) || skip.get(i).copied().unwrap_or(false) {
                    continue;
                }
                let c = [g.min[0] + xi as i32, g.min[1] + yi as i32, z];
                let f = if hollow { 1.0 } else { g.fill[i].min(1.0) as f64 };
                let p = aero_pos(c);
                cnt += f;
                sy += p.y * f;
                sz += p.z * f;
                pts.push((p.y, p.z, f));
                (lo, hi) = ([lo[0].min(p.y), lo[1].min(p.z)], [hi[0].max(p.y), hi[1].max(p.z)]);
                if hollow || no_skin.get(i).copied().unwrap_or(false) {
                    continue;
                }
                exposed += g.exposed_area(i);
            }
        }
        s.surface = exposed * cell_area;
        s.flatness = 1.0;
        s.flat_normal = v3(0.0, 0.0, 1.0);
        if cnt > 0.0 {
            let (cy, cz) = (sy / cnt, sz / cnt);
            s.centroid = v3(s.x, cy, cz);
            // Second moments about the centroid, each voxel counted with its own extent.
            let own = cell_area / 12.0;
            let (mut iyy, mut izz, mut iyz) = (0.0, 0.0, 0.0);
            for (y, z, f) in pts {
                iyy += f * ((y - cy).powi(2) + own);
                izz += f * ((z - cz).powi(2) + own);
                iyz += f * (y - cy) * (z - cz);
            }
            // Eigen-decomposition of [[iyy, iyz], [iyz, izz]].
            let mean = 0.5 * (iyy + izz);
            let d = (0.25 * (iyy - izz).powi(2) + iyz * iyz).sqrt();
            let (l1, l2) = (mean + d, (mean - d).max(1e-12));
            // Eigenvector of the small eigenvalue = face normal of the flat shape.
            let (ey, ez) = if iyz.abs() > 1e-12 {
                (iyz, l2 - iyy)
            } else if iyy <= izz {
                (1.0, 0.0)
            } else {
                (0.0, 1.0)
            };
            s.flat_normal = v3(0.0, ey, ez).norm();
            s.flatness = (l1 / l2).sqrt().sqrt().min(10.0);
            let bbox = (hi[0] - lo[0] + VOXEL_M) * (hi[1] - lo[1] + VOXEL_M);
            s.square = ((cnt * cell_area / bbox - PI / 4.0) / (1.0 - PI / 4.0)).clamp(0.0, 1.0);
        } else {
            s.centroid = v3(s.x, 0.0, 0.0);
        }
        s.area = cnt * cell_area;
        s.raw_area = s.area;
        out.push(s);
    }
    out
}

fn raw_second_derivs(xs: &mut [Xsec], front: usize, back: usize, t: f64) {
    let denom = 1.0 / (t * t);
    for i in front..=back {
        let (m1, a0, p1) = if i == front {
            (xs[i].area, xs[i + 1].area, xs[i + 2].area)
        } else if i == back {
            (xs[i - 2].area, xs[i - 1].area, xs[i].area)
        } else {
            (xs[i - 1].area, xs[i].area, xs[i + 1].area)
        };
        xs[i].second_deriv = (m1 + p1 - 2.0 * a0) * denom;
    }
}

#[allow(clippy::too_many_arguments)]
fn gaussian_smooth(
    xs: &mut [Xsec],
    std_dev_cutoff: f64,
    length_fraction: f64,
    t: f64,
    length: f64,
    front: usize,
    back: usize,
    area_passes: i32,
    deriv_passes: i32,
) {
    let std_dev = length * length_fraction;
    let num_vals = (std_dev_cutoff * std_dev / t).ceil() as usize;
    if num_vals <= 1 {
        return;
    }
    let inv_var = 1.0 / (std_dev * std_dev);
    let mut g: Vec<f64> = (0..num_vals).map(|i| (-0.5 * (i as f64 * t).powi(2) * inv_var).exp()).collect();
    let sum: f64 = g[0] + 2.0 * g[1..].iter().sum::<f64>();
    g.iter_mut().for_each(|v| *v /= sum);

    let smooth = |xs: &mut [Xsec], get: fn(&Xsec) -> f64, set: fn(&mut Xsec, f64)| {
        // Extend boundary samples; zero is a valid derivative, not a missing neighbour.
        let source: Vec<_> = xs[front..=back].iter().map(get).collect();
        for (i, section) in xs[front..=back].iter_mut().enumerate() {
            let mut value = g[0] * source[i];
            for (k, weight) in g.iter().enumerate().skip(1) {
                value += weight * (source[i.saturating_sub(k)] + source[(i + k).min(source.len() - 1)]);
            }
            set(section, value);
        }
    };
    for _ in 0..area_passes {
        smooth(xs, |s| s.area, |s, v| s.area = v);
    }
    second_derivs(xs, num_vals, front, back, t);
    for _ in 0..deriv_passes {
        smooth(xs, |s| s.second_deriv, |s, v| s.second_deriv = v);
    }
}

/// Holoborodko noise-robust second derivative (FAR `CalculateCrossSectionSecondDerivs`).
fn second_derivs(xs: &mut [Xsec], one_sided: usize, front: usize, back: usize, t: f64) {
    let m = one_sided.clamp(2, 40);
    let n = 2 * m + 1;
    fn sk(k: i64, m: i64, n: i64) -> i64 {
        if k > m {
            return 0;
        }
        if k == m {
            return 1;
        }
        ((2 * n - 10) * sk(k + 1, m, n) - (n + 2 * k + 3) * sk(k + 2, m, n)) / (n - 2 * k - 1)
    }
    let s: Vec<f64> = (0..=m).map(|k| sk(k as i64, m as i64, n as i64) as f64).collect();
    let denom = 1.0 / (2f64.powi(n as i32 - 3) * t * t);
    let low = front.saturating_sub(1);
    let high = (back + 1).min(xs.len() - 1);
    let mut i = low + m;
    while i + m <= high {
        let mut d = if i >= front && i <= back { s[0] * xs[i].area } else { 0.0 };
        for k in 1..=m {
            let b = if i + k <= back { xs[i + k].area } else { 0.0 };
            let f = if i >= k && i - k >= front { xs[i - k].area } else { 0.0 };
            d += s[k] * (f + b);
        }
        xs[i].second_deriv = d * denom;
        i += 1;
    }
    for i in front..(low + m).min(back + 1) {
        let mut d = xs[i].area;
        if i + 2 <= back {
            d += xs[i + 2].area;
        }
        if i < back {
            d -= 2.0 * xs[i + 1].area;
        }
        xs[i].second_deriv = d / (t * t);
    }
    for i in (high + 1).saturating_sub(m).max(front)..=back {
        let mut d = xs[i].area;
        if i >= front + 2 {
            d += xs[i - 2].area;
        }
        if i > front {
            d -= 2.0 * xs[i - 1].area;
        }
        xs[i].second_deriv = d / (t * t);
    }
}

/// Linearised supersonic pressure at Mach 1.2 marching forward and backward (NASA TR R-213 App. A).
fn sonic_pressure(xs: &mut [Xsec], front: usize, back: usize, t: f64) {
    let mach = 1.2;
    let beta = (mach * mach - 1.0f64).sqrt();
    let cp90 = max_cp(mach);
    let sq = |n: i64| (n as f64).sqrt();
    let finish = |xs: &[Xsec], i: usize, cp: f64, sign: f64| -> f64 {
        let mut cp = -2.0 * adjust_vel_finite_pressure(cp * -0.5);
        if cp < 0.0 {
            let d = if i == front {
                xs[i].area - xs[i + 1].area
            } else if i == back {
                xs[i - 1].area - xs[i].area
            } else {
                (xs[i - 1].area - xs[i + 1].area) * 0.5
            } / (sign * t);
            cp = adjust_cp_nonlinear(cp, xs[i].area, d, beta, mach);
        }
        cp.min(cp90)
    };
    let scale = |area: f64, cp: f64| {
        let cp = cp * (0.5 * t / (beta * (PI * area).sqrt())).sqrt();
        if cp > 2.0 || !cp.is_finite() {
            2.0
        } else {
            cp
        }
    };
    for i in front..=back {
        let mut cp = 0.0;
        let mut t1 = sq(i as i64 - front as i64 + 2);
        for j in (front as i64 - 1)..=(i as i64) {
            let t2 = sq(i as i64 - j);
            let w = t1 - t2;
            t1 = t2;
            if j >= 0 {
                cp += w * xs[j as usize].second_deriv;
            }
        }
        let cp = scale(xs[i].area, cp);
        xs[i].cp_sonic_fwd = finish(xs, i, cp, 1.0);
    }
    for i in (front..=back).rev() {
        let mut cp = 0.0;
        let mut t1 = sq(back as i64 + 2 - i as i64);
        for j in (i..=back + 1).rev() {
            let t2 = sq(j as i64 - i as i64);
            let w = t1 - t2;
            t1 = t2;
            if j < xs.len() {
                cp += w * xs[j].second_deriv;
            }
        }
        let cp = scale(xs[i].area, cp);
        xs[i].cp_sonic_back = finish(xs, i, cp, -1.0);
    }
}

fn adjust_vel_finite_pressure(vel: f64) -> f64 {
    if vel > 0.0 {
        return vel;
    }
    let n = (1.0 - vel).powi(2);
    1.0 - 2.0 * n / (1.0 + n)
}

fn max_cp(mach: f64) -> f64 {
    let m2 = mach * mach;
    ((6.0 / (7.0 * m2 - 1.0)).powf(2.5) * (1.2 * m2).powf(3.5) - 1.0) / (0.7 * m2)
}

fn adjust_cp_nonlinear(cp: f64, area: f64, d_area: f64, beta: f64, mach: f64) -> f64 {
    let nu_free = pm_angle(mach, mach);
    let turn = (d_area / (2.0 * (area * PI).sqrt())).atan();
    let u_i = cp * -0.5;
    let u_o = adjust_vel_finite_pressure(-turn / beta);
    let nu_i = pm_angle(mach * (1.0 + u_i), mach);
    let nu_o = pm_angle(mach * (1.0 + u_o), mach);
    cp_pm_expansion(mach, nu_free, turn + nu_o - nu_i)
}

fn expansion_angle(nu: f64) -> f64 {
    // Stay below the infinite-Mach asymptote of the inverse Prandtl–Meyer fit.
    nu.min(130.45_f64.to_radians() - 1e-4)
}

fn cp_pm_expansion(mach: f64, nu_free: f64, deflection: f64) -> f64 {
    let nu = expansion_angle(nu_free - deflection);
    let eff = (nu / 130.45_f64.to_radians()).max(0.0);
    let exp = -0.42 * eff.sqrt() + 0.313 * eff + 0.56;
    let eff_mach = 1.0 / (1.0 - eff.powf(exp));
    (stag_pres_ratio(eff_mach, nu) / stag_pres_ratio(mach, nu_free) - 1.0) / (0.7 * mach * mach)
}

fn stag_pres_ratio(mach: f64, nu: f64) -> f64 {
    let r = (nu + (1.0 / mach).acos()) * 2.0 / 6f64.sqrt();
    ((1.0 + r.cos()) / 2.4).powf(3.5)
}

fn pm_angle(local: f64, free: f64) -> f64 {
    if local < 1.0 {
        let free_nu = pm_angle(free, free);
        (1.0 - local).powi(2) * (free_nu - PI * 0.5)
    } else {
        ((local * local - 1.0) / 6.0).sqrt().atan() * 6f64.sqrt() - (1.0 / local).acos()
    }
}

fn blunt_blend(fineness: f64) -> f64 {
    (1.0 / (1.0 + 0.5 * fineness)).clamp(0.0, 1.0)
}

fn hypersonic_drag(low: f64, high: f64, t: f64) -> f64 {
    if low >= high {
        return 0.0;
    }
    let r1 = (low / PI).sqrt();
    let r2 = (high / PI).sqrt();
    let d = r2 - r1;
    -(2.0 * PI / (t * t + d * d)) * d * d * d * (r1 + r2)
}

fn hypersonic_moment(low: f64, high: f64, t: f64) -> f64 {
    if low >= high {
        return 0.0;
    }
    let r1 = (low / PI).sqrt();
    let r2 = (high / PI).sqrt();
    let d2 = (r2 - r1).powi(2);
    let m = (r2 * r2 + r1 * r1 + t * t * 0.5) * 2.0 * PI * d2 / (t * t + d2);
    -m * t
}

fn critical_mach_number(f: f64) -> f64 {
    if f > 10.0 {
        0.925
    } else if f > 6.0 {
        0.00625 * f + 0.8625
    } else if f > 4.0 {
        0.025 * f + 0.75
    } else if f > 3.0 {
        0.07 * f + 0.57
    } else if f > 1.5 {
        0.33 * f - 0.21
    } else {
        0.285
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sears_haack_wave_area_is_positive_and_independent_of_skin() {
        let profile = |fineness: f64, surface: f64| {
            let mut b = BodyAero::build(&Grid::from_cells(&[([0, 0, 0], 1.0, 0)]), &[], &[]);
            b.blunt = Blunt::default();
            b.front = 1;
            b.back = 121;
            b.thickness = fineness / 120.0;
            b.max_area = PI / 4.0;
            b.xs = vec![Xsec::default(); 123];
            for i in b.front..=b.back {
                let x = (i - 1) as f64 / 120.0;
                let area = b.max_area * (4.0 * x * (1.0 - x)).powf(1.5);
                b.xs[i] = Xsec { x: -x * fineness, centroid: v3(-x * fineness, 0.0, 0.0), area, raw_area: area,
                    flatness: 1.0, flat_normal: v3(0.0, 0.0, 1.0), surface, ..Default::default() };
            }
            raw_second_derivs(&mut b.xs, b.front, b.back, b.thickness);
            b.properties(fineness, &[(0.0, 0.0); 123]);
            b.sonic_drag_area
        };
        for f in [10.0, 15.0] {
            assert!((0.0..=1.0).contains(&(1.0 - blunt_blend(f))));
            let area = profile(f, 0.0);
            assert!(area.is_finite() && area > 0.0, "fineness {f}: {area}");
            assert_eq!(profile(f, 1.0), area);
        }
        let (short, long) = (profile(10.0, 0.0), profile(15.0, 0.0));
        assert!(long < short, "wave area: {short} to {long}");
    }

    #[test]
    fn gaussian_filter_counts_zero_neighbours() {
        let mut xs = vec![Xsec::default(); 15];
        xs[7].area = 1.0;
        gaussian_smooth(&mut xs, 3.0, 0.1, 1.0, 10.0, 1, 13, 1, 0);
        assert!(xs[7].area > 0.39 && xs[7].area < 0.41);
        assert!((xs.iter().map(|s| s.area).sum::<f64>() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn expansion_uses_the_full_prandtl_meyer_range() {
        for deg in [26.0_f64, 45.0, 90.0, 120.0, 130.0] {
            let nu = deg.to_radians();
            assert_eq!(expansion_angle(nu), nu);
            assert!(cp_pm_expansion(2.0, pm_angle(2.0, 2.0), pm_angle(2.0, 2.0) - nu).is_finite());
        }
        assert!((130.0..130.45).contains(&expansion_angle(PI).to_degrees()));
        assert!(cp_pm_expansion(2.0, 0.0, -1.2) < cp_pm_expansion(2.0, 0.0, -0.6));
    }

    #[test]
    fn merging_sections_is_symmetric_and_volume_weighted() {
        let section = |diameter: f64, flatness: f64, x: f64| Section {
            diameter, flatness, inv_flatness: flatness.recip(), volume: diameter.powi(2) * PI / 4.0, slices: 1,
            centroid: v3(x, 0.0, 0.0), x_ref: v3(1.0, 0.0, 0.0), n_ref: v3(0.0, 0.0, 1.0),
            xforce_aoa0: Curve(vec![]), xforce_aoa180: Curve(vec![]), skin: Curve(vec![]),
            potential_normal: 0.0, visc_crossflow: 0.0, square: 0.0, eta: 1.0, hyp_moment_fwd: 0.0, hyp_moment_back: 0.0,
        };
        let a = section(1.0, 1.0, 0.0);
        for b in [section(3.0, 1.0, 1.0), section(1.0, 3.0, 1.0)] {
            assert!(!a.can_merge(&b) && !b.can_merge(&a));
        }
        let b = section(1.04, 1.02, 1.0);
        assert!(a.can_merge(&b) && b.can_merge(&a));
        let (mut ab, mut ba) = (a.clone(), b.clone());
        ab.merge(&b);
        ba.merge(&a);
        assert_eq!((ab.diameter, ab.flatness, ab.centroid), (ba.diameter, ba.flatness, ba.centroid));
        assert!((ab.centroid.x - b.volume / (a.volume + b.volume)).abs() < 1e-12);
    }

    #[test]
    fn hollow_fuselage_counts_as_solid_but_a_see_through_tube_does_not() {
        // 5 x 5 shell, 10 long, with a one-cell slot along the floor; `wall`: closed at the rear.
        let tube = |wall: bool| {
            let mut cells = Vec::new();
            for z in 0..10 {
                for x in 0..5 {
                    for y in 0..5 {
                        let shell = x == 0 || x == 4 || y == 0 || y == 4;
                        if (shell && !(y == 0 && x == 2)) || (wall && z == 0) {
                            cells.push(([x, y, z], 1.0, 0));
                        }
                    }
                }
            }
            let g = Grid::from_cells(&cells);
            (hollow_cells(&g).iter().filter(|&&h| h).count(), BodyAero::build(&g, &[], &[]).max_area)
        };
        // Closed at one end: 9 slices of 3 x 3 inside plus the slot cell, and the area of the full box.
        let (cells, area) = tube(true);
        assert_eq!(cells, 9 * 10);
        assert!((area - 25.0 * VOXEL_M * VOXEL_M).abs() < 1e-9, "{area}");
        // Open at both ends: air passes, nothing is filled.
        assert_eq!(tube(false).0, 0);
    }

    /// A long round-ish body flying straight has drag but no lift; at AoA it lifts up.
    #[test]
    fn slender_body_forces() {
        let mut cells = Vec::new();
        for z in 0..80 {
            // Ogive-ish radius in voxels.
            let r = (4.0 * (1.0 - ((z as f64 - 40.0) / 40.0).powi(2))).sqrt() * 2.0;
            for x in -6..=6 {
                for y in -6..=6 {
                    if ((x * x + y * y) as f64) <= r * r {
                        cells.push(([x, y, z], 1.0, 0));
                    }
                }
            }
        }
        let g = Grid::from_cells(&cells);
        let b = BodyAero::build(&g, &[], &[]);
        assert!(b.length > 19.0 && b.length < 21.0, "len {}", b.length);
        assert!(b.critical_mach > 0.5 && b.critical_mach < 1.0);
        assert!(b.sonic_drag_area > 0.0, "{}", b.sonic_drag_area);
        let flow = Flow { mach: 0.3, reynolds_per_m: 7e6, pseudo_knudsen: 0.0, cf: 0.003 };
        let com = v3(10.0, 0.0, 0.0);
        let (f0, _) = b.forces(&flow, v3(-100.0, 0.0, 0.0), V3::ZERO, com, 1.2);
        assert!(f0.x < 0.0 && f0.z.abs() < 1e-6 * f0.x.abs() + 1e-9, "{f0:?}");
        // 10° nose up: air comes from ahead and below (body frame z down => air vel has -z).
        let a = 10f64.to_radians();
        let (f, _) = b.forces(&flow, v3(-a.cos(), 0.0, -a.sin()) * 100.0, V3::ZERO, com, 1.2);
        assert!(f.z < 0.0, "lift should point up (-z): {f:?}");
        // Pitching rotation is damped.
        let (_, t) = b.forces(&flow, v3(-100.0, 0.0, 0.0), v3(0.0, 0.5, 0.0), com, 1.2);
        assert!(t.y < 0.0, "pitch damping {t:?}");
    }
}
