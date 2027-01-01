//! Aeroelastic wing flexibility and flutter: 2-DOF modal bending–torsion solver per wing panel
//! with 4-station strip unsteady aerodynamics (3/4-chord downwash, apparent mass, Jones 2-state
//! Wagner circulation lag) and unconditionally stable Implicit Newmark-β time integration.
//!
//! Sign convention in each panel's local orthonormal basis `(e_n, e_u, e_s)` (aero body frame):
//! - `e_u`: chordwise toward the leading edge (same as `Panel::u`).
//! - `e_s`: spanwise from root to tip (same as `Panel::s`).
//! - `e_n`: wing normal oriented upward (`e_n.z <= 0` for horizontal wings).
//! - `q_h > 0`: tip bending displacement along `+e_n` (upward under positive lift).
//! - `q_a > 0`: tip torsional twist nose-up (leading edge `+e_u` moves toward `+e_n`).

use std::f64::consts::PI;

use crate::math::V3;
use crate::physics::body::aero_pos;
use crate::physics::wing::{Panel, Role};
use crate::voxel::{Grid, VOXEL_M};

/// Number of spanwise aerodynamic integration stations per wing panel.
pub const N_STATIONS: usize = 4;
/// Midpoint quadrature coordinates η ∈ (0, 1) along the span.
const ETA: [f64; N_STATIONS] = [0.125, 0.375, 0.625, 0.875];
const D_ETA: f64 = 1.0 / N_STATIONS as f64;

/// Jones' 2-state exponential approximation to Wagner's indicial lift function φ(t).
const JONES_C1: f64 = 0.165;
const JONES_E1: f64 = 0.0455;
const JONES_C2: f64 = 0.335;
const JONES_E2: f64 = 0.300;
const JONES_PHI0: f64 = 1.0 - JONES_C1 - JONES_C2; // 0.5

/// Aircraft aluminum 7075-T6 / 2024-T3 working stress-to-modulus ratio (σ_allow / E ≈ 280 MPa / 72 GPa).
/// Used with Raymer/Niu beam sizing: δ_lim / L ≈ 0.5 * (σ_allow / E) * (L / t).
const SIGMA_OVER_E: f64 = 0.0039;
/// Fallback wing structural mass density (kg/m³) when voxel mass is unavailable.
const RHO_WING_DEFAULT: f64 = 110.0;
/// Structural modal damping ratios (typical riveted/composite airframe: 3.5–4.5%).
const ZETA_H: f64 = 0.035;
const ZETA_A: f64 = 0.045;

/// Implicit Newmark-β parameters (γ >= 0.5, β >= 0.25(0.5+γ)² => unconditionally stable).
const NEWMARK_GAMMA: f64 = 0.52;
const NEWMARK_BETA: f64 = 0.2601;

/// True Euler–Bernoulli distributed-load cantilever beam mode shape φ_h(η) = (6η² − 4η³ + η⁴)/3
/// (zero deflection and slope at root η=0; zero curvature and smooth straight tangent at tip η=1).
#[inline]
pub fn cantilever_phi(eta: f64) -> f64 {
    let e2 = eta * eta;
    (e2 * (6.0 - 4.0 * eta + e2)) / 3.0
}

/// Derivative dφ_h/dη = 4(3η − 3η² + η³)/3 (divide by `span` for physical slope dh/ds).
#[inline]
pub fn cantilever_dphi(eta: f64) -> f64 {
    (4.0 / 3.0) * eta * (3.0 - 3.0 * eta + eta * eta)
}

/// Structural & geometric parameters of one flexible wing panel (constant for a vehicle model).
#[derive(Clone, Debug)]
pub struct WingFlexSpec {
    /// Whether this panel participates in wing flexibility.
    pub active: bool,
    /// Orthonormal local axes in aero body frame: normal (+up), chord (+LE), span (+tip).
    pub e_n: V3,
    pub e_u: V3,
    pub e_s: V3,
    /// Sign of `e_n` relative to `Panel::n` (+1 or -1).
    pub n_sign: f64,
    /// Root coordinate along `e_s` (aero body frame, metres).
    pub s_root: f64,
    /// Span from root to tip of this panel (metres).
    pub span: f64,
    /// Full continuous cantilever span (metres) including any chained outboard wingtip segments,
    /// so inner + outer panels share ONE smooth Euler-Bernoulli arch without a double-arch kink.
    pub visual_span: f64,
    /// Elastic axis coordinate along `e_u` at `s_root` (aero body frame, metres).
    pub ea_u: f64,
    /// Sweep slope of the elastic axis (`ea_u(s) = ea_u - (s - s_root) * ea_sweep`; positive = swept back).
    pub ea_sweep: f64,
    /// Wing midplane coordinate along `e_n` (aero body frame, metres).
    pub n_mid: f64,
    /// Mean aerodynamic chord (metres) and semi-chord `b = mac / 2`.
    pub mac: f64,
    pub semi_chord: f64,
    /// Elastic axis position `a` in semi-chords aft of mid-chord (-1 = LE, 0 = mid, +1 = TE).
    pub a_ea: f64,
    /// Distance from aerodynamic center (quarter-chord) to elastic axis: `e = (a + 0.5) * b`.
    pub e_ac: f64,
    /// Tangent of mid-chord sweep (+ = swept back, - = swept forward).
    pub tan_sweep: f64,
    /// Generalized 2-DOF structural matrices for `[q_h, q_a]` (tip bending [m], tip twist [rad]):
    /// `M = [[m_hh, m_ha], [m_ha, m_aa]]` where `m_ha = -S_modal` for CG aft of EA.
    pub m_hh: f64,
    pub m_ha: f64,
    pub m_aa: f64,
    pub k_hh: f64,
    pub k_aa: f64,
    pub c_hh: f64,
    pub c_aa: f64,
    /// Generalized inertial forcing coefficient: `∫ m(y) φ_h(η) dy` [kg] for rigid-body g-loads.
    pub m_g_h: f64,
    /// Generalized inertial torsion forcing: `-∫ S_α(y) φ_α(η) dy` [kg·m] for g-load pitch coupling.
    pub m_g_a: f64,
    /// Linear tip deflection / twist limits where geometric stiffening ramps up.
    pub h_soft_limit: f64,
    pub a_soft_limit: f64,
    /// Slenderness-scaled LCO reference bending amplitude fraction (`delta_h / span`),
    /// ~0.015 for stiff fighters up to ~0.045 for high-AR gliders/airliners.
    pub lco_h_frac: f64,
    /// Airfoil drag-divergence Mach (`kappa - t_c`) for transonic flutter dip centering.
    pub m_dd: f64,
    /// Thin-airfoil camber zero-lift pitching moment coefficient (`C_m0 ≈ -0.22 * cl0`).
    pub cm0: f64,
    /// Panel's 1G aerodynamic lift share (N) for static load previews in the editor.
    pub lift_share: f64,
}

impl Default for WingFlexSpec {
    fn default() -> Self {
        Self {
            active: false,
            e_n: V3::ZERO,
            e_u: V3::ZERO,
            e_s: V3::ZERO,
            n_sign: 1.0,
            s_root: 0.0,
            span: 0.0,
            visual_span: 0.0,
            ea_u: 0.0,
            ea_sweep: 0.0,
            n_mid: 0.0,
            mac: 0.0,
            semi_chord: 0.0,
            a_ea: -0.2,
            e_ac: 0.0,
            tan_sweep: 0.0,
            m_hh: 1.0,
            m_ha: 0.0,
            m_aa: 1.0,
            k_hh: 1.0,
            k_aa: 1.0,
            c_hh: 0.1,
            c_aa: 0.1,
            m_g_h: 0.0,
            m_g_a: 0.0,
            h_soft_limit: 1.0,
            a_soft_limit: 0.35,
            lco_h_frac: 0.025,
            m_dd: 0.80,
            cm0: 0.0,
            lift_share: 0.0,
        }
    }
}

impl WingFlexSpec {
    /// Extract structural properties automatically from a `Panel`, its voxel `Grid`, chosen
    /// `Aerofoil`, and the aircraft's global weight/area (`veh_mass`, `s_ref`, `chained_span`).
    ///
    /// Spar stiffness follows Raymer/Niu cantilever stress-limited sizing:
    /// `δ_1g / L = 0.5 / n_lim * (σ_allow / E) * (L / t_eff)`, so diverse aircraft (micro-planes,
    /// heavy supersonic fighters, and long-span airliners/gliders) all flex realistically.
    #[allow(clippy::too_many_arguments)]
    pub fn from_panel(
        panel: &Panel,
        grid: &Grid,
        cell_mass: &dyn Fn(usize) -> f64,
        veh_mass: f64,
        s_ref: f64,
        chained_span: f64,
        root_frac: f64,
        carried_area: f64,
    ) -> Self {
        // Only flex fixed lifting surfaces (wings, tails, fins: Role::None) with span >= 1.0 m (4 voxels).
        let eligible = panel.role == Role::None && panel.b >= 1.0 && !panel.cells.is_empty();
        if !eligible {
            return Self::default();
        }
        let af = panel.aerofoil();
        let e_u = panel.u.norm();
        let e_s = panel.s.norm();
        // Orient e_n upward (aero -z) for horizontal surfaces so positive q_h is always "up".
        let n_sign = if panel.n.z > 0.1 { -1.0 } else { 1.0 };
        let e_n = (panel.n * n_sign).norm();

        let (mut s_min, mut s_max) = (f64::MAX, f64::MIN);
        let (mut u_min, mut u_max) = (f64::MAX, f64::MIN);
        let mut n_sum = 0.0;
        let mut total_mass = 0.0;
        let mut u_mass_sum = 0.0;
        let mut u_geom_sum = 0.0;
        // Measure local thickness per (s, u) voxel column so dihedral or winglets don't inflate t.
        let mut cols: std::collections::HashMap<(i64, i64), (f64, f64)> = std::collections::HashMap::new();

        for &ci in &panel.cells {
            let p = aero_pos(grid.cell(ci));
            let s = p.dot(e_s);
            let u = p.dot(e_u);
            let n = p.dot(e_n);
            s_min = s_min.min(s);
            s_max = s_max.max(s);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            let col = cols.entry(((s / VOXEL_M).round() as i64, (u / VOXEL_M).round() as i64)).or_insert((n, n));
            col.0 = col.0.min(n);
            col.1 = col.1.max(n);
            n_sum += n;
            u_geom_sum += u;
            let dm = cell_mass(ci).max(0.0);
            total_mass += dm;
            u_mass_sum += dm * u;
        }
        let count = panel.cells.len() as f64;
        let s_root = s_min - 0.5 * VOXEL_M;
        let span = ((s_max - s_min) + VOXEL_M).max(panel.b).max(1.0);
        let eff_span = chained_span.max(span);
        let n_mid = n_sum / count;
        let mac = panel.mac.max(VOXEL_M);
        let semi_chord = 0.5 * mac;

        let vox_t = if cols.is_empty() {
            VOXEL_M
        } else {
            cols.values().map(|&(lo, hi)| (hi - lo) + VOXEL_M).sum::<f64>() / cols.len() as f64
        };

        // Elastic axis at ~40% chord from leading edge (a = -0.2 in semi-chords aft of mid-chord).
        let u_mid = u_geom_sum / count;
        let a_ea = -0.2;
        let ea_u = u_mid - a_ea * semi_chord;
        let e_ac = (a_ea + 0.5) * semi_chord;

        // Mass per unit span: use actual voxel component mass if sensible, else structural density.
        let fallback_mass = (panel.area * vox_t * RHO_WING_DEFAULT).max(15.0);
        let wing_mass = if total_mass > 5.0 { total_mass } else { fallback_mass };
        let m_per_span = wing_mass / span;

        // Static unbalance x_alpha (dimensionless semi-chords CG aft of EA).
        // Real aircraft wings sit in [-0.15, 0.16]; clamping prevents local landing-gear/pivot
        // blocks from creating extreme non-physical x_alpha = 0.45 flutter at low speeds.
        let x_alpha = if total_mass > 5.0 {
            let u_cg = u_mass_sum / total_mass;
            ((ea_u - u_cg) / semi_chord).clamp(-0.15, 0.16)
        } else {
            0.12
        };

        let i_per_span = m_per_span * semi_chord * semi_chord * (0.35 + x_alpha * x_alpha);
        let s_per_span = m_per_span * x_alpha * semi_chord;

        // Structural AR from the full chained span over the mean chord of everything the spar carries
        // (followers included), so chordwise splits and control surfaces cannot inflate it.
        let total_area = carried_area.max(panel.area).max(0.05);
        let eff_mac = (total_area / eff_span.max(0.25)).max(mac);
        let eff_ar = (2.0 * eff_span / eff_mac).clamp(1.5, 25.0);
        // Aircraft class blend from planform aspect ratio (AR), NOT span/airfoil_thickness:
        // low-AR fighters/deltas (AR <= 4) -> 0.0 (stiff 8G wing box, smooth ~5.5 Hz);
        // high-AR airliners/gliders (AR >= 12) -> 1.0 (flexible 3.5G wing, smooth ~3 Hz).
        let slender_t = ((eff_ar - 4.0) / 8.0).clamp(0.0, 1.0);
        let n_lim = 8.0 - 4.5 * slender_t;
        // Sweep-aware Korn drag-divergence Mach, the same figure the drag model uses.
        let cos_sweep = 1.0 / (1.0 + panel.tan_sweep * panel.tan_sweep).sqrt();
        let m_dd = ((af.kappa - af.t_c) / cos_sweep.sqrt()).clamp(0.55, 1.15);
        // Effective structural slenderness driven by planform AR with mild airfoil thickness sensitivity;
        // sweep shortens the structural span, so a thin swept supersonic wing keeps a fighter-stiff spar.
        let foil_sens = (0.10 / af.t_c.clamp(0.04, 0.20)).powf(0.12).clamp(0.90, 1.12) * cos_sweep.powf(0.25);
        let eff_slender = (eff_ar.clamp(2.0, 25.0) * 2.5 * foil_sens).clamp(7.0, 60.0);
        // 1G static tip deflection ratio from cantilever stress limit: δ_1g / L = 0.5/n_lim * (σ/E) * λ_eff.
        // Calibrated for clear, realistic visual arch on true full-wing panels:
        // ~2-3 cm at 1G / ~14-18 cm at 5-6G / ~23-25 cm at 8-9G on a 5 m supersonic fighter semispan,
        // scaling naturally up to ~6-10% span on slender airliners/gliders.
        let delta_1g_ratio = (2.85 * (0.5 / n_lim) * SIGMA_OVER_E * eff_slender).clamp(0.0050, 0.055);
        // Panel's share of total aircraft 1G lift (small floor only for degenerate zero-mass models).
        let lift_share = if veh_mass > 10.0 && s_ref > 0.5 {
            (veh_mass * 9.81 * (total_area / s_ref)).max(wing_mass * 9.81 * 0.5)
        } else {
            wing_mass * 9.81 * 4.0
        };
        // Only treat `tip_covered` as structural tip bracing (e.g. biplane strut / fuselage-joined
        // tip) when there is NO outboard wing panel (`tip_next.is_none()`); an inner wing touching
        // an outboard wingtip is a cantilever continuing outboard, not a tip-braced strut!
        let brace = if panel.tip_next.is_none() {
            1.0 + 3.0 * panel.tip_covered.clamp(0.0, 1.0)
        } else {
            1.0
        };
        // Gentle stiffness bonus for thicker multi-voxel spars (> 1 voxel), without freezing the inner wing.
        let spar_bonus = (vox_t / VOXEL_M).powf(0.5).clamp(1.0, 2.0);
        // Vertical-fin q_max stiffness factor: vertical stabilizers are sized for max dynamic
        // pressure rudder loads (not 1G weight support) and never flutter ahead of the main wings.
        let vert_boost = 1.0 + 2.5 * (1.0 - e_n.z.abs()).clamp(0.0, 1.0);
        // Continuous Euler-Bernoulli spanwise position scaling: for any wing split into 1, 2, or N
        // segments, an outboard segment starting at `root_frac` carries less root bending moment.
        let outboard_boost = 1.0 / (1.0 - root_frac.clamp(0.0, 0.75));
        // Modal K_hh for cantilever φ_h(η) over full continuous span `eff_span` under uniform load F_1g:
        // ∫₀¹ φ_h dη = 2/5 -> K_hh = 0.4 * F_1g / δ_1g.
        let delta_1g = (delta_1g_ratio * eff_span).max(0.005);
        let k_hh = ((0.4 * lift_share / delta_1g) * brace * spar_bonus * vert_boost * outboard_boost).max(500.0);

        // Modal mass integrals for cantilever φ_h(η) = (6η² − 4η³ + η⁴)/3:
        //   ∫₀¹ φ_h² dη = 104/405 ≈ 0.2568,  ∫₀¹ φ_h η dη = 13/45 ≈ 0.2889,  ∫₀¹ φ_h dη = 2/5 = 0.4
        let m_hh_raw = (m_per_span * span * (104.0 / 405.0)).max(1.0);
        let m_aa_raw = (i_per_span * span / 3.0).max(0.1);
        // Decouple torsional flutter margin (k_aa) from static bending stiffness (k_hh) using
        // MIL-A-8870 design divergence speed V_D evaluated with transonic lift slope (beta = 0.40),
        // so flutter onset speed stays consistent across low-AR deltas, fighters, and high-AR gliders:
        //   low-AR supersonic fighters -> clean turns up to ~320 m/s, overspeed LCO ~340-370 m/s;
        //   high-AR gliders/airliners  -> LCO ~180-220 m/s.
        let ar_cl = panel.ar.max(1.0);
        let cl_a_ref = (2.0 * PI * ar_cl) / (2.0 + (4.0 + ar_cl * ar_cl * 0.16 * (1.0 + panel.tan_sweep * panel.tan_sweep)).sqrt());
        // Faster sections (later drag divergence) are built for higher design dives.
        let m_dd_scale = (m_dd / 0.80).clamp(0.85, 1.35);
        let v_d_design = (1020.0 - 500.0 * slender_t) * m_dd_scale * vert_boost.sqrt();
        let k_aa_aero = 0.5 * 1.225 * v_d_design * v_d_design * mac * e_ac.max(0.05) * cl_a_ref * span / 3.0;
        let k_aa = k_aa_aero.max(500.0);

        // Slenderness-scaled modal frequency cap — keep flutter in the visually smooth 3-10 Hz band
        // (well below 60 Hz aliasing and avoiding jarring 15 Hz buzz), scaling m_hh and m_aa
        // independently so torsion frequency f_a NEVER drops below bending frequency f_h!
        let max_f_h = 5.5 - 2.5 * slender_t;
        let max_f_a = 10.0 - 4.5 * slender_t;
        let max_w_h = 2.0 * PI * max_f_h;
        let max_w_a = 2.0 * PI * max_f_a;

        let s_h = ((k_hh / m_hh_raw) / (max_w_h * max_w_h)).max(1.0);
        let s_a = ((k_aa / m_aa_raw) / (max_w_a * max_w_a)).max(1.0);
        let mut m_hh = m_hh_raw * s_h;
        let m_aa = m_aa_raw * s_a;
        let mut m_ha = -(s_per_span * span * (13.0 / 45.0)) * (s_h * s_a).sqrt();
        // Ensure torsional frequency stays cleanly above bending frequency (f_a >= 1.6 * f_h).
        let w_h_now = (k_hh / m_hh).sqrt();
        let w_a_now = (k_aa / m_aa).sqrt();
        if w_a_now < 1.60 * w_h_now {
            let target_w_h = w_a_now / 1.60;
            let extra_h = (w_h_now / target_w_h.max(1.0)).powi(2);
            m_hh *= extra_h;
            m_ha *= extra_h.sqrt();
        }
        // Guarantee strict positive-definite mass matrix (m_ha² < 0.64 * m_hh * m_aa).
        let max_ha = 0.8 * (m_hh * m_aa).sqrt();
        m_ha = m_ha.clamp(-max_ha, max_ha);

        let omega_h = (k_hh / m_hh).sqrt();
        let omega_a = (k_aa / m_aa).sqrt();
        let c_hh = 2.0 * ZETA_H * omega_h * m_hh;
        let c_aa = 2.0 * ZETA_A * omega_a * m_aa;

        let m_g_h = m_per_span * span * 0.4;
        let m_g_a = -(s_per_span * span / 2.0);

        // Slenderness-scaled LCO amplitude and soft structural ceiling (using full continuous `eff_span`):
        // stubby fighters: crisp 0.8% span LCO (±4-8 cm on 5 m wing) / 6.5% soft limit (~0.33 m);
        // slender gliders/airliners: 3.3% span LCO / 14% soft limit.
        let lco_h_frac = 0.008 + 0.025 * slender_t;
        let h_soft_limit = ((0.065 + 0.075 * slender_t) * eff_span).max(0.12);
        let a_soft_limit = 0.09 + 0.07 * slender_t; // ~5° (fighter) to ~9° (glider)

        let mut spec = Self {
            active: true,
            e_n,
            e_u,
            e_s,
            n_sign,
            s_root,
            span,
            visual_span: eff_span,
            ea_u,
            ea_sweep: panel.tan_sweep.clamp(-2.5, 2.5),
            n_mid,
            mac,
            semi_chord,
            a_ea,
            e_ac,
            tan_sweep: panel.tan_sweep,
            m_hh,
            m_ha,
            m_aa,
            k_hh,
            k_aa,
            c_hh,
            c_aa,
            m_g_h,
            m_g_a,
            h_soft_limit,
            a_soft_limit,
            lco_h_frac,
            m_dd,
            cm0: -0.22 * af.cl0 * panel.camber_sign * n_sign,
            lift_share,
        };
        spec.fit_swept_ea(grid, panel.cells.iter().copied());
        spec
    }

    /// Static equilibrium elastic state under a steady `load_g` (e.g. 0G parked, 1G cruise, 5G turn)
    /// for editor visual previews, solving the exact same nonlinear stiffening curve as `step`,
    /// with the panel's carried masses and local forces `load`.
    pub fn static_state(&self, load_g: f64, stiffness_scale: f64, load: FlexPanelLoad) -> WingFlexState {
        let mut st = WingFlexState::default();
        if !self.active || !load_g.is_finite() || load_g.abs() < 1e-6 {
            return st;
        }
        let horiz = self.e_n.z.abs();
        if horiz < 0.25 {
            return st;
        }
        let k_scale = stiffness_scale.clamp(0.1, 10.0);
        let solve_nl = |force: f64, k0: f64, lim: f64, hard_cap: f64| -> f64 {
            let k0 = k0.max(1.0);
            let lim = lim.max(1e-4);
            let mut q = (force / k0).clamp(-hard_cap, hard_cap);
            for _ in 0..10 {
                let r = q.abs() / lim;
                let ex = (r - 0.7).max(0.0);
                let f_int = k0 * q * (1.0 + 2.5 * ex * ex);
                let k_tan = if ex > 0.0 { k0 * (1.0 + 2.5 * ex * ex + 5.0 * ex * r) } else { k0 };
                let dq = (force - f_int) / k_tan.max(1.0);
                q = (q + dq).clamp(-hard_cap, hard_cap);
                if dq.abs() < 1e-9 {
                    break;
                }
            }
            q
        };
        // Generalized 1G lift (∫φ_h dη = 0.4) minus inertial relief of the wing and what it carries.
        let accel_n = -9.81 * load_g * horiz;
        let f_h = 0.4 * self.lift_share * load_g * horiz + (self.m_g_h + load.dm_g_h) * accel_n + load.f_ext_h;
        let q_h = solve_nl(f_h, self.k_hh * k_scale, self.h_soft_limit, 1.55 * self.h_soft_limit);
        // Torsion from quarter-chord lift acting ahead of elastic axis (∫η dη = 0.5).
        let f_a = 0.5 * self.lift_share * load_g * horiz * self.e_ac + (self.m_g_a + load.dm_g_a) * accel_n + load.f_ext_a;
        let q_a = solve_nl(f_a, self.k_aa * k_scale, self.a_soft_limit, 1.45 * self.a_soft_limit);
        st.q = [q_h, q_a];
        st.prev_q = [q_h, q_a];
        st.strain = (q_h.abs() / self.h_soft_limit.max(1e-4)).max(q_a.abs() / self.a_soft_limit.max(1e-4));
        st
    }

    /// Fit the swept 40%-chord elastic axis `ea_u(s) = ea_u - (s - s_root) * ea_sweep` across all
    /// voxel cells of the unified wing (primary panel + chordwise strips + chained outboard wingtips)
    /// so torsion twists every spanwise section around its own local spar with zero S-wave distortion.
    pub fn fit_swept_ea(&mut self, grid: &Grid, cells: impl IntoIterator<Item = usize>) {
        if !self.active {
            return;
        }
        let mut bins: std::collections::HashMap<i64, (f64, f64)> = std::collections::HashMap::new();
        for ci in cells {
            let p = aero_pos(grid.cell(ci));
            let s_rel = p.dot(self.e_s) - self.s_root;
            let u = p.dot(self.e_u);
            let k = (s_rel / VOXEL_M).round() as i64;
            let e = bins.entry(k).or_insert((u, u));
            e.0 = e.0.min(u);
            e.1 = e.1.max(u);
        }
        if bins.is_empty() {
            return;
        }
        let mut w_sum = 0.0;
        let mut s_mean = 0.0;
        let mut u_mean = 0.0;
        let samples: Vec<(f64, f64, f64)> = bins
            .into_iter()
            .map(|(k, (u_min, u_max))| {
                let s_rel = k as f64 * VOXEL_M;
                let chord = (u_max - u_min) + VOXEL_M;
                // 40% chord aft of leading edge (`u_max`, since +e_u points toward LE).
                let u_ea = (u_max + 0.5 * VOXEL_M) - 0.40 * chord;
                (s_rel, u_ea, chord)
            })
            .collect();
        for &(s_rel, u_ea, w) in &samples {
            w_sum += w;
            s_mean += w * s_rel;
            u_mean += w * u_ea;
        }
        if w_sum <= 1e-9 {
            return;
        }
        s_mean /= w_sum;
        u_mean /= w_sum;
        let mut var_s = 0.0;
        let mut cov_su = 0.0;
        for &(s_rel, u_ea, w) in &samples {
            let ds = s_rel - s_mean;
            var_s += w * ds * ds;
            cov_su += w * ds * (u_ea - u_mean);
        }
        let sweep = if var_s > 1e-4 { (-cov_su / var_s).clamp(-2.5, 2.5) } else { 0.0 };
        self.ea_sweep = sweep;
        self.ea_u = u_mean + sweep * s_mean;
    }

    /// Analytical 2D static torsional divergence speed V_D (m/s) at air density `rho` and lift slope `cl_alpha`.
    /// Returns `f64::INFINITY` if the elastic axis is at or ahead of the aerodynamic center.
    pub fn divergence_speed(&self, rho: f64, cl_alpha: f64) -> f64 {
        if !self.active || self.e_ac <= 1e-9 || rho <= 0.0 || cl_alpha <= 0.0 {
            return f64::INFINITY;
        }
        // Modal torsional aero stiffness: ∫₀^L q c e cl_a φ_α² dy = q * mac * e_ac * cl_a * span / 3
        let denom = 0.5 * rho * self.mac * self.e_ac * cl_alpha * self.span / 3.0;
        if denom <= 1e-12 {
            f64::INFINITY
        } else {
            (self.k_aa / denom).sqrt()
        }
    }
}

/// Non-aerodynamic loads on one wing panel this tick, in its generalized coordinates `[q_h, q_a]`:
/// point masses it carries (fuel, pods, stores, sub-grids) and local forces on it (engines, wheels).
#[derive(Clone, Copy, Debug, Default)]
pub struct FlexPanelLoad {
    /// Added generalized mass `[[dm_hh, dm_ha], [dm_ha, dm_aa]]`.
    pub dm_hh: f64,
    pub dm_ha: f64,
    pub dm_aa: f64,
    /// Added inertial forcing coefficients (times `accel_n`), as `m_g_h` / `m_g_a`.
    pub dm_g_h: f64,
    pub dm_g_a: f64,
    /// Generalized external forces (N on `q_h`, N·m on `q_a`).
    pub f_ext_h: f64,
    pub f_ext_a: f64,
}

impl WingFlexSpec {
    /// Mode shapes and offsets from the elastic axis of aero-frame point `p`: `(φ_h, φ_α, du, dn)`.
    fn modal_point(&self, p: V3) -> (f64, f64, f64, f64) {
        let s = p.dot(self.e_s);
        let vspan = self.visual_span.max(self.span).max(0.25);
        let eta = ((s - self.s_root) / vspan).clamp(0.0, 1.0);
        let ea_u_s = self.ea_u - (s - self.s_root) * self.ea_sweep;
        let du = (p.dot(self.e_u) - ea_u_s).clamp(-2.5 * self.semi_chord, 2.5 * self.semi_chord);
        let dn = (p.dot(self.e_n) - self.n_mid).clamp(-3.0, 3.0);
        (cantilever_phi(eta), eta, du, dn)
    }

    /// Add a point mass `mass` (kg) at `pos_aero` (this panel's body aero frame) with its own
    /// radius of gyration `radius_gyr` (m) about the elastic axis.
    pub fn add_point_mass(&self, load: &mut FlexPanelLoad, mass: f64, pos_aero: V3, radius_gyr: f64) {
        let finite = pos_aero.x.is_finite() && pos_aero.y.is_finite() && pos_aero.z.is_finite();
        if !(self.active && mass.is_finite() && mass > 0.0 && finite) {
            return;
        }
        let (phi_h, phi_a, du, dn) = self.modal_point(pos_aero);
        load.dm_hh += mass * phi_h * phi_h;
        load.dm_ha += mass * du * phi_h * phi_a;
        load.dm_aa += mass * (du * du + dn * dn + radius_gyr * radius_gyr) * phi_a * phi_a;
        load.dm_g_h += mass * phi_h;
        load.dm_g_a += mass * du * phi_a;
    }

    /// Add a local force `force_aero` (N, this panel's body aero axes) acting at `pos_aero`.
    pub fn add_local_force(&self, load: &mut FlexPanelLoad, force_aero: V3, pos_aero: V3) {
        let finite = |v: V3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        if !(self.active && finite(force_aero) && finite(pos_aero)) {
            return;
        }
        let (phi_h, phi_a, du, dn) = self.modal_point(pos_aero);
        let (f_n, f_u) = (force_aero.dot(self.e_n), force_aero.dot(self.e_u));
        load.f_ext_h += f_n * phi_h;
        // Torque about the elastic axis, nose-up (+e_u toward +e_n).
        load.f_ext_a += (f_n * du - f_u * dn) * phi_a;
    }
}

/// Live aeroelastic state of one wing panel.
#[derive(Clone, Debug, Default)]
pub struct WingFlexState {
    /// Previous tick's generalized displacements `[q_h, q_a]` (for smooth render interpolation).
    pub prev_q: [f64; 2],
    /// Generalized displacements `[q_h (m), q_a (rad)]` at wingtip.
    pub q: [f64; 2],
    /// Generalized velocities `[dq_h/dt, dq_a/dt]`.
    pub qd: [f64; 2],
    /// Generalized accelerations `[d2q_h/dt2, d2q_a/dt2]`.
    pub qdd: [f64; 2],
    /// Jones 2-state Wagner circulation lag states `[x1, x2]` per spanwise station.
    pub lag: [[f64; 2]; N_STATIONS],
    /// Smoothed flutter oscillation indicator (0 = calm, >= 1 = active flutter).
    pub flutter: f64,
    /// Normalized structural strain (0..1+ where 1.0 ≈ design yield).
    pub strain: f64,
}

/// Inputs for advancing one wing panel's aeroelastic state by `dt`.
#[derive(Clone, Copy, Debug)]
pub struct FlexInput {
    pub dt: f64,
    pub rho: f64,
    pub mach: f64,
    /// Airspeed magnitude along the wing chord plane (m/s).
    pub speed: f64,
    /// Rigid panel angle of attack (rad), positive = lift along `+e_n`.
    pub alpha_rigid: f64,
    /// Subsonic/transonic lift-curve slope (per rad).
    pub cl_alpha: f64,
    /// Stall fraction (0 = attached, 1 = stalled).
    pub stall: f64,
    /// Pitching moment coefficient from trailing-edge flaps/ailerons about EA (negative = nose-down for +lift).
    pub cm_control: f64,
    /// Rigid-body acceleration minus gravity projected onto `+e_n` (m/s²):
    /// at rest on the ground with `+e_n` up, `accel_n = -9.81` (droops wing downward);
    /// in a +4g pullup, `accel_n = -4 * 9.81` (inertial load pulls wing down against upward lift).
    pub accel_n: f64,
    /// User/tuning multiplier on structural stiffness (default 1.0).
    pub stiffness_scale: f64,
    /// Carried masses and local forces (fuel, stores, sub-grids, engines, wheels).
    pub load: FlexPanelLoad,
}

/// Aeroelastic feedback returned to the steady/quasi-steady panel force solver.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlexAeroFeedback {
    /// Span-weighted effective elastic AoA change (radians, positive increases lift along `+e_n`).
    pub delta_aoa: f64,
    /// Tip bending displacement (m) along `+e_n`.
    pub tip_h: f64,
    /// Tip twist (rad) nose-up.
    pub tip_alpha: f64,
}

/// Airfoil-specific transonic dip centered near `M_dd + 0.08` (shock-induced separation & phase lag),
/// gone by low supersonic Mach (~1.18) once the shocks attach.
fn transonic_dip(mach: f64, m_dd: f64) -> f64 {
    let peak = (m_dd + 0.08).max(0.90);
    let lo = m_dd - 0.06;
    let hi = (m_dd + 0.24).max(1.18);
    if mach <= lo || mach >= hi {
        return 0.0;
    }
    let width = if mach < peak { peak - lo } else { hi - peak };
    let t = ((mach - peak) / width.max(0.05)).clamp(-1.0, 1.0);
    0.5 * (1.0 + (PI * t).cos())
}

impl WingFlexState {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Advance the 2-DOF wing-flex & flutter model by one timestep `inp.dt` using Implicit Newmark-β.
    pub fn step(&mut self, spec: &WingFlexSpec, inp: &FlexInput) -> FlexAeroFeedback {
        if !spec.active || !(inp.dt > 1e-6 && inp.dt < 0.2) || !inp.speed.is_finite() {
            return FlexAeroFeedback::default();
        }
        let dt = inp.dt;
        let k_scale = inp.stiffness_scale.clamp(0.1, 10.0);
        let u = inp.speed.max(0.0);
        let b = spec.semi_chord;
        let a = spec.a_ea;
        let q_dyn = 0.5 * inp.rho * u * u;
        let dy = spec.span * D_ETA;
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let dip = transonic_dip(inp.mach, spec.m_dd);
        let cm0_fade = crate::physics::wing::camber_fade(inp.mach) * spec.cm0;
        let stall = inp.stall.clamp(0.0, 1.0);

        let x_ac_mid = crate::physics::wing::ac_from_mid_chord(inp.mach, spec.mac);
        let x_ea_mid = -a * b;
        let e_ac = x_ac_mid - x_ea_mid;
        // Subsonic Theodorsen/Wagner fades to supersonic piston theory by Mach 1.35: no apparent
        // mass, no wake lag (φ(0) = 1) and downwash taken at mid-chord instead of 3/4 chord.
        let sub_t = ((inp.mach - 0.90) / 0.45).clamp(0.0, 1.0);
        let sub_u = 1.0 - sub_t * sub_t * (3.0 - 2.0 * sub_t);
        let pitch_arm = b * (0.5 * sub_u - a);
        let phi0_eff = JONES_PHI0 + (1.0 - JONES_PHI0) * (1.0 - sub_u);
        // Past stall, differential lift slope dCl/dα collapses (separated flow), preventing false
        // torsional divergence / high-Hz buzz during high-AoA turns while keeping static normal-force bend.
        let el_frac = 1.0 - 0.80 * stall;
        // Stabilizing non-circulatory pitch damping reduces gently in transonic dip & stall,
        // while remaining strictly positive (>= 0.35) so stall yields mild buffet rather than buzz.
        let nc_damp_scale = (1.0 - 0.30 * dip) * (1.0 - 0.50 * stall);

        // 1. Assemble structural + apparent-mass matrices and strip-wise unsteady aerodynamic forces.
        let ld = &inp.load;
        let mut m00 = spec.m_hh + ld.dm_hh;
        let mut m11 = spec.m_aa + ld.dm_aa;
        // Keep the loaded structural mass matrix positive definite (m_ha² < 0.7225·m_hh·m_aa).
        let max_ha = 0.85 * (m00 * m11).sqrt();
        let mut m01 = (spec.m_ha + ld.dm_ha).clamp(-max_ha, max_ha);

        // Linearized aerodynamic damping contributions added to C_eff for unconditional stability.
        let mut c01 = 0.0;
        let mut c10 = 0.0;

        // Progressive Rayleigh / LCO nonlinear velocity damping (depends on oscillatory rate qd,
        // NOT static G-load bend q_static) so flutter grows smoothly with overspeed into a clean
        // Limit-Cycle Oscillation, plus C1-smooth IMPLICIT tangent-linearized geometric stiffening
        // past soft limits (zero explicit stiffness-jump bounce even at extreme overload!).
        let omega_h_ref = (spec.k_hh * k_scale / spec.m_hh).sqrt().max(1.0);
        let omega_a_ref = (spec.k_aa * k_scale / spec.m_aa).sqrt().max(1.0);
        let lco_h = self.qd[0].abs() / (spec.lco_h_frac * vspan * omega_h_ref);
        let lco_a = self.qd[1].abs() / (0.028 * omega_a_ref);

        let k_hh_base = spec.k_hh * k_scale;
        let k_aa_base = spec.k_aa * k_scale;
        let ex_h = (self.q[0].abs() / spec.h_soft_limit - 1.0).max(0.0);
        let ex_a = (self.q[1].abs() / spec.a_soft_limit - 1.0).max(0.0);
        // Nonlinear spring F_int(q) = k * (q + c_nl * sgn(q) * h0 * ex^2),
        // linearized implicitly as F_int(q_{n+1}) ≈ K_tan * q_{n+1} - rhs_nl:
        //   K_tan = k * (1 + 2 * c_nl * ex),  rhs_nl = k * c_nl * sgn(q_n) * h0 * ex * (2 + ex).
        const C_NL_H: f64 = 2.5;
        const C_NL_A: f64 = 3.5;
        let tan_scale_h = 1.0 + 2.0 * C_NL_H * ex_h;
        let tan_scale_a = 1.0 + 2.0 * C_NL_A * ex_a;
        let rhs_nl_h = k_hh_base * C_NL_H * self.q[0].signum() * spec.h_soft_limit * ex_h * (2.0 + ex_h);
        let rhs_nl_a = k_aa_base * C_NL_A * self.q[1].signum() * spec.a_soft_limit * ex_a * (2.0 + ex_a);

        let mut c00 = spec.c_hh * (tan_scale_h.sqrt() + 2.0 * lco_h * lco_h + 2.0 * ex_h);
        let mut c11 = spec.c_aa * (tan_scale_a.sqrt() + 2.2 * lco_a * lco_a + 2.5 * ex_a);

        let mut k00 = k_hh_base * tan_scale_h;
        let mut k01 = 0.0;
        let mut k10 = 0.0;
        let mut k11 = k_aa_base * tan_scale_a;

        // Inertial G-load forcing from body acceleration minus gravity + implicit nonlinear residual.
        let mut f0 = (spec.m_g_h + ld.dm_g_h) * inp.accel_n + ld.f_ext_h + rhs_nl_h;
        let mut f1 = (spec.m_g_a + ld.dm_g_a) * inp.accel_n + ld.f_ext_a + rhs_nl_a;

        // Apparent mass coefficients per unit span (Theodorsen non-circulatory terms):
        //   L_nc  = -π ρ b² (ḧ - a b α̈ + U α̇)     (for h positive UP, α positive nose-up)
        //   M_nc  = -π ρ b² (-a b ḧ + b²(1/8 + a²) α̈ + U b (0.5 - a) α̇)
        let am_coeff = PI * inp.rho * b * b * sub_u;

        let mut aoa_num = 0.0;
        let mut aoa_den = 0.0;

        for (k, &eta) in ETA.iter().enumerate() {
            let phi_h = cantilever_phi(eta);
            let dphi_h = cantilever_dphi(eta) / vspan;
            let phi_a = eta;

            // Apparent mass merged into LHS M_eff (eliminates explicit acceleration instability).
            m00 += am_coeff * phi_h * phi_h * dy;
            m01 += -am_coeff * a * b * phi_h * phi_a * dy;
            m11 += am_coeff * b * b * (0.125 + a * a) * phi_a * phi_a * dy;

            if u > 0.5 {
                // Non-circulatory pitch-rate damping terms (strictly stabilizing, on LHS C_eff).
                let c_nc_01 = am_coeff * u * phi_h * phi_a * dy;
                let c_nc_11 = am_coeff * u * pitch_arm * phi_a * phi_a * dy * nc_damp_scale;
                c01 += c_nc_01;
                c11 += c_nc_11;
                // Supersonic piston-theory pitch damping about the elastic axis: ∫ (x − x_ea)² over the chord.
                c11 += (1.0 - sub_u) * 0.5 * inp.rho * u * spec.mac * inp.cl_alpha * b * b * (1.0 / 3.0 + a * a) * phi_a * phi_a * dy;

                // Sweep-bending aeroelastic twist: swept-back (+) washes out when bent up.
                let alpha_sweep = -dphi_h * spec.tan_sweep * self.q[0];
                let alpha_el = phi_a * self.q[1] + alpha_sweep;
                let h_dot = phi_h * self.qd[0];
                let a_dot = phi_a * self.qd[1];

                // 3/4-chord effective downwash (positive = increases upward lift along +e_n):
                // Static rigid AoA drives mean bend; elastic perturbation scales with `el_frac` (attached slope).
                let w34 = u * (inp.alpha_rigid + el_frac * alpha_el) + el_frac * (-h_dot + pitch_arm * a_dot);

                // Advance Jones 2-state Wagner lag analytically (exact exponential step).
                let lam1 = JONES_E1 * u / b.max(0.05);
                let lam2 = JONES_E2 * u / b.max(0.05);
                let e1 = (-lam1 * dt).exp();
                let e2 = (-lam2 * dt).exp();
                let x1_new = e1 * self.lag[k][0] + if lam1 > 1e-9 { (1.0 - e1) / lam1 * w34 } else { dt * w34 };
                let x2_new = e2 * self.lag[k][1] + if lam2 > 1e-9 { (1.0 - e2) / lam2 * w34 } else { dt * w34 };
                self.lag[k] = [x1_new, x2_new];

                // Circulatory downwash = φ(0) * w_34(t) + wake memory from x1, x2.
                // Split instantaneous φ(0) elastic terms into LHS C_eff / K_eff for unconditional stability,
                // keeping wake memory and static rigid AoA on RHS.
                let w_wake = (JONES_C1 * lam1 * x1_new + JONES_C2 * lam2 * x2_new) * sub_u;
                let lift_coeff_per_w = 0.5 * inp.rho * u * spec.mac * inp.cl_alpha; // q * c * cl_a / U
                let inst_gain_el = lift_coeff_per_w * phi0_eff * el_frac;

                // Instantaneous circulatory damping:
                //   L_inst_vel = inst_gain_el * (-h_dot + pitch_arm*a_dot)
                // Moving to LHS: +inst_gain_el * h_dot - inst_gain_el * pitch_arm * a_dot
                c00 += inst_gain_el * phi_h * phi_h * dy;
                c01 += -inst_gain_el * pitch_arm * phi_h * phi_a * dy;
                // Moment M_inst_vel = e_ac * L_inst_vel
                c10 += e_ac * inst_gain_el * phi_a * phi_h * dy;
                c11 += -e_ac * inst_gain_el * pitch_arm * phi_a * phi_a * dy;

                // Instantaneous circulatory elastic stiffness moved to LHS K_eff so 60 Hz stepping
                // introduces ZERO artificial 1-tick phase-lag flutter:
                //   L_inst_el = inst_gain_el * u * (phi_a * q1 - dphi_h * tan_sweep * q0)
                // Moving to LHS (-L_inst_el):
                let k_inst = inst_gain_el * u;
                k00 += k_inst * dphi_h * spec.tan_sweep * phi_h * dy;
                k01 -= k_inst * phi_a * phi_h * dy;
                k10 += e_ac * k_inst * dphi_h * spec.tan_sweep * phi_a * dy;
                k11 -= e_ac * k_inst * phi_a * phi_a * dy;

                // Remaining circulatory lift (rigid AoA + lagged Wagner wake memory).
                let l_circ_rhs = lift_coeff_per_w * (phi0_eff * u * inp.alpha_rigid + w_wake);
                // Control-surface pitching moment + airfoil camber zero-lift moment about EA.
                let m_ctrl = q_dyn * spec.mac * spec.mac * (inp.cm_control + cm0_fade);

                f0 += l_circ_rhs * phi_h * dy;
                f1 += (e_ac * l_circ_rhs + m_ctrl) * phi_a * dy;

                // Accumulate span-weighted elastic AoA feedback (weighted by lift effectiveness).
                let w_eff_el = (phi0_eff * el_frac * (u * alpha_el - h_dot + pitch_arm * a_dot)
                    + (w_wake - (1.0 - phi0_eff) * u * inp.alpha_rigid))
                    / u;
                aoa_num += w_eff_el * dy;
                aoa_den += dy;
            } else {
                // Decay lag states smoothly when stationary.
                let decay = (-4.0 * dt).exp();
                self.lag[k][0] *= decay;
                self.lag[k][1] *= decay;
            }
        }

        // 2. Implicit Newmark-β step on the 2×2 coupled system:
        //    M q̈_{n+1} + C q̇_{n+1} + K q_{n+1} = F
        let a0 = 1.0 / (NEWMARK_BETA * dt * dt);
        let a1 = NEWMARK_GAMMA / (NEWMARK_BETA * dt);
        let a2 = 1.0 / (NEWMARK_BETA * dt);
        let a3 = 1.0 / (2.0 * NEWMARK_BETA) - 1.0;
        let a4 = NEWMARK_GAMMA / NEWMARK_BETA - 1.0;
        let a5 = dt * (NEWMARK_GAMMA / (2.0 * NEWMARK_BETA) - 1.0);

        // Effective stiffness matrix K_hat = K + a0*M + a1*C
        let kh00 = k00 + a0 * m00 + a1 * c00;
        let kh01 = k01 + a0 * m01 + a1 * c01;
        let kh10 = k10 + a0 * m01 + a1 * c10;
        let kh11 = k11 + a0 * m11 + a1 * c11;

        // Effective RHS: F_hat = F + M*(a0*q + a2*qd + a3*qdd) + C*(a1*q + a4*qd + a5*qdd)
        let pq0 = a0 * self.q[0] + a2 * self.qd[0] + a3 * self.qdd[0];
        let pq1 = a0 * self.q[1] + a2 * self.qd[1] + a3 * self.qdd[1];
        let pv0 = a1 * self.q[0] + a4 * self.qd[0] + a5 * self.qdd[0];
        let pv1 = a1 * self.q[1] + a4 * self.qd[1] + a5 * self.qdd[1];

        let rhs0 = f0 + (m00 * pq0 + m01 * pq1) + (c00 * pv0 + c01 * pv1);
        let rhs1 = f1 + (m01 * pq0 + m11 * pq1) + (c10 * pv0 + c11 * pv1);

        let det = kh00 * kh11 - kh01 * kh10;
        if det.abs() < 1e-12 || !det.is_finite() {
            return FlexAeroFeedback::default();
        }
        let q0_raw = (rhs0 * kh11 - rhs1 * kh01) / det;
        let q1_raw = (kh00 * rhs1 - kh10 * rhs0) / det;
        let h_cap = 0.18 * vspan;
        let a_cap = 0.22; // ±12.6 deg max twist
        let q0_new = q0_raw.clamp(-h_cap, h_cap);
        let q1_new = q1_raw.clamp(-a_cap, a_cap);

        // Inelastic hard-limit stop: if clamped, zero velocity/acceleration instead of letting
        // Newmark synthesize a violent pinball rebound off the clamp boundary.
        let (qd0, qdd0) = if (q0_new - q0_raw).abs() > 1e-12 {
            (0.0, 0.0)
        } else {
            let qdd = a0 * (q0_new - self.q[0]) - a2 * self.qd[0] - a3 * self.qdd[0];
            let qd = self.qd[0] + dt * ((1.0 - NEWMARK_GAMMA) * self.qdd[0] + NEWMARK_GAMMA * qdd);
            (qd, qdd)
        };
        let (qd1, qdd1) = if (q1_new - q1_raw).abs() > 1e-12 {
            (0.0, 0.0)
        } else {
            let qdd = a0 * (q1_new - self.q[1]) - a2 * self.qd[1] - a3 * self.qdd[1];
            let qd = self.qd[1] + dt * ((1.0 - NEWMARK_GAMMA) * self.qdd[1] + NEWMARK_GAMMA * qdd);
            (qd, qdd)
        };

        if q0_new.is_finite() && q1_new.is_finite() && qd0.is_finite() && qd1.is_finite() {
            self.prev_q = self.q;
            self.q = [q0_new, q1_new];
            self.qd = [qd0, qd1];
            self.qdd = [qdd0, qdd1];
        } else {
            self.reset();
        }

        // Update telemetry: strain and flutter oscillation energy.
        let s_h = (self.q[0].abs() / spec.h_soft_limit).min(2.0);
        let s_a = (self.q[1].abs() / spec.a_soft_limit).min(2.0);
        self.strain = (s_h * s_h + s_a * s_a).sqrt();

        // Flutter indicator tracks sustained high-rate bending/torsion oscillation.
        let osc = (self.qd[0].abs() / (0.15 * vspan)) + (self.qd[1].abs() / 0.8);
        let alpha_ema = (dt / 0.25).min(1.0);
        self.flutter += (osc - self.flutter) * alpha_ema;

        // Span-averaged elastic AoA feedback (moderated for LCO buffet realism so mild wingtip LCO
        // produces realistic ~5-14% lift/roll buffet rather than violent whole-plane lift swings).
        let delta_aoa = if aoa_den > 0.0 {
            (0.28 * (aoa_num / aoa_den)).clamp(-0.14, 0.14)
        } else {
            0.0
        };
        FlexAeroFeedback { delta_aoa, tip_h: self.q[0], tip_alpha: self.q[1] }
    }
}

/// Evaluate the cantilever bending + torsion deformation of a body-local point `p_aero` (aero frame)
/// belonging to a wing panel with `(spec, tip_h, tip_alpha)`.
/// Returns `(new_pos_aero, rot_normal_fn)` — specifically `(displaced_pos, rotated_normal)`.
#[inline]
pub fn deform_aero_point(spec: &WingFlexSpec, tip_h: f64, tip_alpha: f64, p: V3, nrm: V3) -> (V3, V3) {
    let vspan = spec.visual_span.max(spec.span).max(0.25);
    let s_rel = (p.dot(spec.e_s) - spec.s_root).max(0.0);
    let eta = (s_rel / vspan).clamp(0.0, 1.0);
    if eta <= 1e-4 {
        return (p, nrm);
    }
    let phi_h = cantilever_phi(eta);
    let slope_h = cantilever_dphi(eta) * tip_h / vspan; // dh/ds
    let theta = eta * tip_alpha; // local twist (rad, nose-up: +e_u -> +e_n)

    let du = p.dot(spec.e_u) - (spec.ea_u - s_rel * spec.ea_sweep);
    let dn = p.dot(spec.e_n) - spec.n_mid;
    let (st, ct) = theta.sin_cos();

    // Rotate (du, dn) by twist theta around elastic axis:
    let du_new = du * ct - dn * st;
    let dn_new = du * st + dn * ct;
    let disp = spec.e_u * (du_new - du) + spec.e_n * (dn_new - dn + phi_h * tip_h);

    // Rotate normal by twist theta (in e_u, e_n plane) and bending slope (in e_s, e_n plane).
    let nu = nrm.dot(spec.e_u);
    let nn = nrm.dot(spec.e_n);
    let ns = nrm.dot(spec.e_s);
    let nu1 = nu * ct - nn * st;
    let nn1 = nu * st + nn * ct;
    // Bending slope tilts e_n toward -e_s by atan(slope_h)
    let bend_ang = slope_h.atan();
    let (sb, cb) = bend_ang.sin_cos();
    let ns2 = ns * cb - nn1 * sb;
    let nn2 = ns * sb + nn1 * cb;
    let new_nrm = (spec.e_u * nu1 + spec.e_n * nn2 + spec.e_s * ns2).norm();

    (p + disp, new_nrm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::v3;

    /// Build a clean reference rectangular wing spec for analytical verification tests.
    fn test_wing(span: f64, mac: f64, k_hh: f64, k_aa: f64, m_per_span: f64, x_alpha: f64, a_ea: f64, tan_sweep: f64) -> WingFlexSpec {
        let b = 0.5 * mac;
        let i_per_span = m_per_span * b * b * (0.35 + x_alpha * x_alpha);
        let s_per_span = m_per_span * x_alpha * b;
        let m_hh = m_per_span * span / 5.0;
        let m_aa = i_per_span * span / 3.0;
        let m_ha = -(s_per_span * span / 4.0);
        let omega_h = (k_hh / m_hh).sqrt();
        let omega_a = (k_aa / m_aa).sqrt();
        WingFlexSpec {
            active: true,
            e_n: v3(0.0, 0.0, -1.0),
            e_u: v3(1.0, 0.0, 0.0),
            e_s: v3(0.0, 1.0, 0.0),
            n_sign: 1.0,
            s_root: 0.5,
            span,
            visual_span: span,
            ea_u: 0.0,
            ea_sweep: tan_sweep,
            n_mid: 0.0,
            mac,
            semi_chord: b,
            a_ea,
            e_ac: (a_ea + 0.5) * b,
            tan_sweep,
            m_hh,
            m_ha,
            m_aa,
            k_hh,
            k_aa,
            c_hh: 2.0 * 0.015 * omega_h * m_hh,
            c_aa: 2.0 * 0.015 * omega_a * m_aa,
            m_g_h: m_per_span * span / 3.0,
            m_g_a: -(s_per_span * span / 2.0),
            h_soft_limit: 50.0, // keep linear for analytical benchmarks
            a_soft_limit: 50.0,
            lco_h_frac: 0.04,
            m_dd: 0.80,
            cm0: 0.0,
            lift_share: 10000.0,
        }
    }

    #[test]
    fn static_divergence_matches_analytical_formula() {
        // Pure torsion wing (very high bending stiffness, zero static unbalance) so divergence is exact.
        let spec = test_wing(5.0, 1.5, 1e9, 2.0e4, 25.0, 0.0, -0.2, 0.0);
        let rho = 1.225;
        let cl_a = 2.0 * PI;
        let v_d = spec.divergence_speed(rho, cl_a);
        assert!(v_d.is_finite() && v_d > 50.0 && v_d < 300.0, "V_D={v_d}");

        // Below V_D (0.7 * V_D): static twist settles to finite analytical equilibrium.
        let mut st_low = WingFlexState::default();
        let inp_low = FlexInput {
            dt: 1.0 / 120.0,
            rho,
            mach: 0.2,
            speed: 0.7 * v_d,
            alpha_rigid: 0.02,
            cl_alpha: cl_a,
            stall: 0.0,
            cm_control: 0.0,
            accel_n: 0.0,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        for _ in 0..800 {
            st_low.step(&spec, &inp_low);
        }
        assert!(st_low.q[1] > 0.005 && st_low.q[1] < 0.15, "sub-divergence twist should converge, got {}", st_low.q[1]);

        // Above V_D (1.25 * V_D): static twist diverges rapidly.
        let mut st_high = WingFlexState::default();
        let inp_high = FlexInput { speed: 1.25 * v_d, ..inp_low };
        for _ in 0..400 {
            st_high.step(&spec, &inp_high);
        }
        assert!(st_high.q[1] > st_low.q[1] * 5.0, "above V_D twist should diverge: low={}, high={}", st_low.q[1], st_high.q[1]);
    }

    #[test]
    fn bending_torsion_flutter_grows_above_critical_speed_and_decays_below() {
        // Classic flexible wing with CG aft of EA (x_alpha = 0.25) and ω_a / ω_h ≈ 2.2.
        let spec = test_wing(6.0, 1.4, 8.0e3, 1.4e4, 22.0, 0.25, -0.2, 0.0);
        let rho = 1.225;
        let cl_a = 5.5;

        let peak_amp = |speed: f64| -> (f64, f64) {
            let mut st = WingFlexState::default();
            st.q = [0.05, 0.01]; // small initial perturbation
            let inp = FlexInput {
                dt: 1.0 / 120.0,
                rho,
                mach: (speed / 340.0).min(0.65),
                speed,
                alpha_rigid: 0.0,
                cl_alpha: cl_a,
                stall: 0.0,
                cm_control: 0.0,
                accel_n: 0.0,
                stiffness_scale: 1.0,
                load: FlexPanelLoad::default(),
            };
            let mut early_max = 0.0f64;
            let mut late_max = 0.0f64;
            for i in 0..720 {
                st.step(&spec, &inp);
                let amp = st.q[0].abs();
                if (10..60).contains(&i) {
                    early_max = early_max.max(amp);
                }
                if i >= 540 {
                    late_max = late_max.max(amp);
                }
            }
            (early_max, late_max)
        };

        let (e_low, l_low) = peak_amp(35.0);
        assert!(l_low < e_low * 0.5, "perturbation should decay at low speed: early={e_low}, late={l_low}");

        // Find high speed below divergence where bending-torsion flutter grows.
        let v_d = spec.divergence_speed(rho, cl_a);
        let v_test = 0.85 * v_d;
        let (e_hi, l_hi) = peak_amp(v_test);
        assert!(l_hi > e_hi * 1.5, "flutter should grow at high speed ({v_test:.1} m/s < V_D {v_d:.1}): early={e_hi}, late={l_hi}");
    }

    #[test]
    fn mass_balance_forward_suppresses_flutter() {
        let rho = 1.225;
        let cl_a = 5.5;
        let spec_aft = test_wing(6.0, 1.4, 8.0e3, 1.4e4, 22.0, 0.28, -0.2, 0.0);
        let spec_fwd = test_wing(6.0, 1.4, 8.0e3, 1.4e4, 22.0, -0.10, -0.2, 0.0);
        let v_test = 0.85 * spec_aft.divergence_speed(rho, cl_a);

        let run = |spec: &WingFlexSpec| -> f64 {
            let mut st = WingFlexState::default();
            st.q = [0.05, 0.01];
            let inp = FlexInput {
                dt: 1.0 / 120.0,
                rho,
                mach: 0.4,
                speed: v_test,
                alpha_rigid: 0.0,
                cl_alpha: cl_a,
                stall: 0.0,
                cm_control: 0.0,
                accel_n: 0.0,
                stiffness_scale: 1.0,
                load: FlexPanelLoad::default(),
            };
            let mut late = 0.0f64;
            for i in 0..600 {
                st.step(spec, &inp);
                if i >= 450 {
                    late = late.max(st.q[0].abs());
                }
            }
            late
        };
        let amp_aft = run(&spec_aft);
        let amp_fwd = run(&spec_fwd);
        assert!(amp_fwd < amp_aft * 0.25, "forward CG mass balance must stabilize flutter: aft={amp_aft}, fwd={amp_fwd}");
    }

    #[test]
    fn aileron_reversal_reduces_net_lift_at_high_q() {
        let spec = test_wing(6.0, 1.5, 1.0e5, 8.0e3, 25.0, 0.0, -0.2, 0.0);
        let mut st = WingFlexState::default();
        // Positive flap deflection adds direct lift (+ΔCL) but nose-down pitching moment (cm_control < 0).
        let inp = FlexInput {
            dt: 1.0 / 60.0,
            rho: 1.225,
            mach: 0.4,
            speed: 110.0,
            alpha_rigid: 0.0,
            cl_alpha: 5.5,
            stall: 0.0,
            cm_control: -0.12,
            accel_n: 0.0,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        let mut fb = FlexAeroFeedback::default();
        for _ in 0..300 {
            fb = st.step(&spec, &inp);
        }
        assert!(st.q[1] < -0.02, "nose-down flap moment should twist wing nose-down: tip_alpha={}", st.q[1]);
        assert!(fb.delta_aoa < -0.01, "nose-down twist should feed back negative delta_aoa: {}", fb.delta_aoa);
    }

    #[test]
    fn swept_back_washes_out_and_swept_forward_washes_in() {
        let spec_back = test_wing(6.0, 1.4, 1.2e4, 1.0e6, 20.0, 0.0, -0.5, 0.6); // 31° swept back
        let spec_fwd = test_wing(6.0, 1.4, 1.2e4, 1.0e6, 20.0, 0.0, -0.5, -0.6); // 31° swept forward
        let run = |spec: &WingFlexSpec| -> (f64, f64) {
            let mut st = WingFlexState::default();
            let inp = FlexInput {
                dt: 1.0 / 60.0,
                rho: 1.225,
                mach: 0.25,
                speed: 80.0,
                alpha_rigid: 0.08,
                cl_alpha: 5.0,
                stall: 0.0,
                cm_control: 0.0,
                accel_n: 0.0,
                stiffness_scale: 1.0,
                load: FlexPanelLoad::default(),
            };
            let mut fb = FlexAeroFeedback::default();
            for _ in 0..300 {
                fb = st.step(spec, &inp);
            }
            (st.q[0], fb.delta_aoa)
        };
        let (h_back, aoa_back) = run(&spec_back);
        let (h_fwd, aoa_fwd) = run(&spec_fwd);
        assert!(h_back > 0.05 && aoa_back < 0.0, "swept-back bending up must wash out AoA: h={h_back}, daoa={aoa_back}");
        assert!(h_fwd > h_back && aoa_fwd > 0.0, "swept-forward bending up must wash in AoA: h={h_fwd}, daoa={aoa_fwd}");
    }

    #[test]
    fn gravity_droop_and_pullup_bend_in_correct_direction() {
        let spec = test_wing(6.0, 1.4, 1.2e4, 2.5e4, 30.0, 0.1, -0.2, 0.0);
        // Stationary on runway: accel_n = -9.81 m/s² -> wing droops downward (q_h < 0).
        let mut st = WingFlexState::default();
        let ground = FlexInput {
            dt: 1.0 / 60.0,
            rho: 1.225,
            mach: 0.0,
            speed: 0.0,
            alpha_rigid: 0.0,
            cl_alpha: 5.5,
            stall: 0.0,
            cm_control: 0.0,
            accel_n: -9.81,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        for _ in 0..300 {
            st.step(&spec, &ground);
        }
        assert!(st.q[0] < -0.01, "wing should droop under 1g on ground: q_h={}", st.q[0]);

        // High-speed positive AoA flight: lift overcomes gravity -> wing bends upward (q_h > 0).
        let flight = FlexInput { speed: 90.0, mach: 0.26, alpha_rigid: 0.10, accel_n: -9.81, ..ground };
        for _ in 0..300 {
            st.step(&spec, &flight);
        }
        assert!(st.q[0] > 0.05, "wing should bend upward under positive lift: q_h={}", st.q[0]);
    }

    #[test]
    fn unconditional_stability_for_stiff_high_frequency_wing_at_60hz() {
        // 150 Hz bending & 300 Hz torsion modes (far above explicit Euler's 19.1 Hz limit at 60 Hz!).
        let spec = test_wing(2.0, 1.0, 2.0e7, 8.0e7, 20.0, 0.15, -0.2, 0.0);
        let mut st = WingFlexState::default();
        st.q = [0.02, 0.02];
        let inp = FlexInput {
            dt: 1.0 / 60.0,
            rho: 1.225,
            mach: 0.6,
            speed: 200.0,
            alpha_rigid: 0.05,
            cl_alpha: 5.5,
            stall: 0.0,
            cm_control: 0.0,
            accel_n: -30.0,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        for _ in 0..600 {
            st.step(&spec, &inp);
            assert!(st.q[0].is_finite() && st.q[1].is_finite());
            assert!(st.q[0].abs() < 1.0 && st.q[1].abs() < 1.0);
        }
    }

    #[test]
    fn flutter_aerodynamic_feedback_oscillates_lift_and_stays_bounded() {
        // Wing with realistic soft limits enters bounded limit-cycle oscillation above flutter speed
        // and produces alternating positive/negative delta_aoa feedback (oscillating lift & induced drag).
        let mut spec = test_wing(6.0, 1.4, 8.0e3, 1.4e4, 22.0, 0.25, -0.2, 0.0);
        spec.h_soft_limit = 0.24 * spec.span;
        spec.a_soft_limit = 0.35;
        let rho = 1.225;
        let cl_a = 5.5;
        let v_test = 0.85 * spec.divergence_speed(rho, cl_a);
        let mut st = WingFlexState::default();
        st.q = [0.05, 0.01];
        let inp = FlexInput {
            dt: 1.0 / 60.0,
            rho,
            mach: (v_test / 340.0).min(0.65),
            speed: v_test,
            alpha_rigid: 0.02,
            cl_alpha: cl_a,
            stall: 0.0,
            cm_control: 0.0,
            accel_n: -9.81,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        let (mut min_aoa, mut max_aoa) = (f64::MAX, f64::MIN);
        for i in 0..480 {
            let fb = st.step(&spec, &inp);
            assert!(fb.delta_aoa.is_finite() && fb.delta_aoa.abs() <= 0.35);
            if i >= 240 {
                min_aoa = min_aoa.min(fb.delta_aoa);
                max_aoa = max_aoa.max(fb.delta_aoa);
            }
        }
        assert!(max_aoa - min_aoa > 0.025, "flutter must produce oscillating aero AoA feedback: [{min_aoa:.4}, {max_aoa:.4}]");
        assert!(st.flutter >= 1.0, "flutter indicator should trigger during active LCO: {}", st.flutter);
    }

    #[test]
    fn swept_fighter_wing_closed_loop_stability() {
        use crate::physics::wing::{Panel, Role};
        use crate::voxel::Grid;

        // Build a minimal Grid with a 2-voxel-thick inner wing (3.5 m span, 2.5 m chord)
        // and a 1-voxel-thick outer wingtip (2.0 m span, 1.75 m chord) on a 12 t swept fighter.
        let make_panel = |span_vox: i32, chord_vox: i32, thick_vox: i32, ar: f64, foil: usize| -> (Grid, Panel) {
            let mut cells = Vec::new();
            let dims = [(span_vox + 2) as usize, (thick_vox + 2) as usize, (chord_vox + 2) as usize];
            let n = dims[0] * dims[1] * dims[2];
            let mut fill = vec![0.0f32; n];
            let mut owner = vec![crate::voxel::EMPTY; n];
            for x in 1..=span_vox {
                for y in 0..thick_vox {
                    for z in 0..chord_vox {
                        let idx = (z as usize * dims[1] + y as usize) * dims[0] + x as usize;
                        fill[idx] = 1.0;
                        owner[idx] = 0;
                        cells.push(idx);
                    }
                }
            }
            let grid = Grid { min: [0, 0, 0], dims, fill, owner, solids: Vec::new(), moving: Default::default(), blades: Default::default(), missing: Default::default() };
            let b = span_vox as f64 * VOXEL_M;
            let mac = chord_vox as f64 * VOXEL_M;
            let panel = Panel {
                cells,
                role: Role::None,
                n: v3(0.0, 0.0, -1.0),
                camber_sign: 1.0,
                u: v3(1.0, 0.0, 0.0),
                s: v3(0.0, 1.0, 0.0),
                b,
                mac,
                planform: 0,
                section_mac: mac,
                system_span: 2.0 * b,
                ground: 1.0,
                wake: Vec::new(),
                min_t_c: 0.0,
                area: b * mac,
                taper: 0.6,
                tan_sweep: 0.7, // ~35 deg sweep
                centroid: v3(0.5 * mac, 0.5 * b, 0.0),
                ar,
                root_covered: 1.0,
                tip_covered: 0.0,
                tip_next: None,
                fwd: Vec::new(),
                aft: Vec::new(),
                interference: 1.0,
                ctrl_sign: 1.0,
                foil,
            };
            (grid, panel)
        };

        let veh_mass = 12_000.0;
        let (g_in, p_in) = make_panel(14, 10, 2, 3.0, 0);   // 3.5m × 2.5m, 2 voxels thick
        let (g_out, p_out) = make_panel(8, 7, 1, 3.0, 0);   // 2.0m × 1.75m, 1 voxel thick
        let s_ref = 2.0 * (p_in.area + p_out.area);
        let sp_in = WingFlexSpec::from_panel(&p_in, &g_in, &|_| 12.0, veh_mass, s_ref, 5.5, 0.0, p_in.area);
        let sp_out = WingFlexSpec::from_panel(&p_out, &g_out, &|_| 8.0, veh_mass, s_ref, 2.0, 3.5 / 5.5, p_out.area);

        for &speed in &[150.0, 250.0, 330.0, 380.0] {
            let mut st_in = WingFlexState::default();
            let mut st_out = WingFlexState::default();
            let mut vz = 0.0;
            let mut prev_vz = 0.0;
            let dt = 1.0 / 60.0;
            let mut lift_min = f64::MAX;
            let mut lift_max = f64::MIN;
            let mut in_max = 0.0f64;
            let mut out_max = 0.0f64;
            for i in 0..300 {
                let acc_up = (vz - prev_vz) / dt;
                prev_vz = vz;
                let accel_n = -9.81 - acc_up;
                let alpha_rigid = 0.04; // ~2.3 deg cruise/turn
                let fb_in = st_in.step(&sp_in, &FlexInput {
                    dt, rho: 1.225, mach: speed / 340.0, speed, alpha_rigid, cl_alpha: 3.2,
                    stall: 0.0, cm_control: 0.0, accel_n, stiffness_scale: 1.0, load: FlexPanelLoad::default(),
                });
                let fb_out = st_out.step(&sp_out, &FlexInput {
                    dt, rho: 1.225, mach: speed / 340.0, speed, alpha_rigid, cl_alpha: 3.2,
                    stall: 0.0, cm_control: 0.0, accel_n, stiffness_scale: 1.0, load: FlexPanelLoad::default(),
                });
                let q = 0.5 * 1.225 * speed * speed;
                let lift = 2.0 * q * 3.2 * (p_in.area * (alpha_rigid + fb_in.delta_aoa) + p_out.area * (alpha_rigid + fb_out.delta_aoa));
                let net_acc = (lift - veh_mass * 9.81) / veh_mass;
                vz += net_acc * dt;
                if i >= 180 {
                    lift_min = lift_min.min(lift);
                    lift_max = lift_max.max(lift);
                    in_max = in_max.max(st_in.q[0].abs());
                    out_max = out_max.max(st_out.q[0].abs());
                }
            }
            let lift_mid = 0.5 * (lift_min + lift_max);
            let lift_ripple_pct = if lift_mid.abs() > 1.0 { (lift_max - lift_min) / lift_mid.abs() * 100.0 } else { 0.0 };
            if speed <= 250.0 {
                assert!(lift_ripple_pct < 2.0, "cruise lift must be steady at {speed} m/s: ripple={lift_ripple_pct:.1}%");
                assert!(out_max <= in_max * 1.8 + 0.01, "outer tip must not bend disproportionately: in={in_max:.3}, out={out_max:.3}");
            } else {
                assert!(lift_ripple_pct < 20.0, "LCO lift ripple must stay realistic at {speed} m/s: ripple={lift_ripple_pct:.1}%");
            }
        }
        assert!((sp_in.k_aa / sp_in.m_aa).sqrt() > 1.4 * (sp_in.k_hh / sp_in.m_hh).sqrt(), "inner f_a must exceed f_h");
        assert!((sp_out.k_aa / sp_out.m_aa).sqrt() > 1.4 * (sp_out.k_hh / sp_out.m_hh).sqrt(), "outer f_a must exceed f_h");
    }

    #[test]
    fn swept_elastic_axis_bends_monotonically_without_wave() {
        let mut spec = test_wing(5.0, 2.0, 2.0e5, 2.0e6, 25.0, 0.10, -0.2, 0.75);
        spec.s_root = 1.0;
        spec.ea_u = -1.6;
        spec.ea_sweep = 0.75;
        // Sample centerline points along a 37°-swept wing from root (s=1.5) to tip (s=6.0).
        let mut prev_dh = -1.0;
        for step in 1..=10 {
            let s = 1.0 + 0.5 * step as f64;
            let u_center = spec.ea_u - (s - spec.s_root) * spec.ea_sweep;
            let p = v3(u_center, s, 0.0);
            let (p_def, _) = deform_aero_point(&spec, 0.15, 5.0f64.to_radians(), p, spec.e_n);
            let dh = (p_def - p).dot(spec.e_n);
            assert!(dh > prev_dh, "swept wing arch must rise monotonically along span: s={s}, prev={prev_dh}, dh={dh}");
            prev_dh = dh;
        }
        assert!((prev_dh - 0.15).abs() < 1e-4, "tip centerline must reach tip_h=0.15m, got {prev_dh}");
    }

    #[test]
    fn heavy_overload_stalled_turn_settles_without_stiffness_bounce() {
        let mut spec = test_wing(3.0, 1.9, 1.9e5, 3.0e6, 55.0, 0.12, -0.2, 0.6);
        spec.visual_span = 5.0;
        spec.m_hh = 170.0;
        spec.m_aa = 500.0;
        spec.c_hh = 2.0 * ZETA_H * (spec.k_hh / spec.m_hh).sqrt() * spec.m_hh;
        spec.c_aa = 2.0 * ZETA_A * (spec.k_aa / spec.m_aa).sqrt() * spec.m_aa;
        spec.h_soft_limit = 0.30;
        spec.a_soft_limit = 0.10;
        let mut st = WingFlexState::default();
        let inp = FlexInput {
            dt: 1.0 / 60.0,
            rho: 1.16,
            mach: 1.02,
            speed: 347.0,
            alpha_rigid: 0.20,
            cl_alpha: 5.5,
            stall: 1.0,
            cm_control: 0.0,
            accel_n: -8.0 * 9.81,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        };
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for i in 0..360 {
            st.step(&spec, &inp);
            if i >= 240 {
                lo = lo.min(st.q[0]);
                hi = hi.max(st.q[0]);
            }
        }
        assert!(hi > spec.h_soft_limit, "overload should enter nonlinear regime: hi={hi}");
        assert!(hi - lo < 0.01, "implicit nonlinear spring must not bounce at high Hz: lo={lo}, hi={hi}");
    }

    #[test]
    fn static_state_scales_with_load_stiffness_and_orientation() {
        let mut spec = test_wing(5.0, 1.5, 4.0e4, 2.0e5, 30.0, 0.1, -0.2, 0.3);
        spec.lift_share = 50_000.0;
        spec.h_soft_limit = 0.40;
        let s0 = spec.static_state(0.0, 1.0, FlexPanelLoad::default());
        assert_eq!(s0.q, [0.0, 0.0]);
        let s1 = spec.static_state(1.0, 1.0, FlexPanelLoad::default());
        let s5 = spec.static_state(5.0, 1.0, FlexPanelLoad::default());
        let s5_stiff = spec.static_state(5.0, 2.0, FlexPanelLoad::default());
        let s_neg = spec.static_state(-2.0, 1.0, FlexPanelLoad::default());
        assert!(s1.q[0] > 0.05 && s5.q[0] > s1.q[0], "higher G must bend more: s1={}, s5={}", s1.q[0], s5.q[0]);
        assert!(s5_stiff.q[0] < s5.q[0], "higher stiffness must bend less: stiff={}, base={}", s5_stiff.q[0], s5.q[0]);
        assert!(s_neg.q[0] < 0.0, "negative G must bend downward: {}", s_neg.q[0]);
        // Vertical fin ignores symmetric G-load preview.
        spec.e_n = v3(0.0, 1.0, 0.0);
        assert_eq!(spec.static_state(5.0, 1.0, FlexPanelLoad::default()).q, [0.0, 0.0]);
    }

    /// Settle `spec` under `inp` with `load` and return the final `[q_h, q_a]`.
    fn settle(spec: &WingFlexSpec, inp: FlexInput, load: FlexPanelLoad) -> [f64; 2] {
        let mut st = WingFlexState::default();
        let inp = FlexInput { load, ..inp };
        for _ in 0..900 {
            st.step(spec, &inp);
        }
        st.q
    }

    fn rest_input() -> FlexInput {
        FlexInput {
            dt: 1.0 / 60.0,
            rho: 1.225,
            mach: 0.0,
            speed: 0.0,
            alpha_rigid: 0.0,
            cl_alpha: 5.5,
            stall: 0.0,
            cm_control: 0.0,
            accel_n: -9.81,
            stiffness_scale: 1.0,
            load: FlexPanelLoad::default(),
        }
    }

    #[test]
    fn carried_mass_droops_relieves_lift_lowers_frequency_and_twists_by_chord_position() {
        // Zero static unbalance so any twist comes from the carried mass alone.
        let spec = test_wing(6.0, 1.4, 1.2e4, 2.5e4, 30.0, 0.0, -0.2, 0.0);
        // test_wing axes: e_s = +y, e_u = +x, e_n = -z; root at s = 0.5, elastic axis at u = 0.
        let at = |s: f64, u: f64, n: f64| v3(u, s, -n);
        let load_at = |p: V3| {
            let mut l = FlexPanelLoad::default();
            spec.add_point_mass(&mut l, 300.0, p, 0.2);
            l
        };
        let outboard = load_at(at(5.0, 0.0, 0.0));
        assert!(outboard.dm_hh > 0.0 && outboard.dm_g_h > 0.0 && outboard.dm_ha.abs() < 1e-9);

        let ground = rest_input();
        let bare = settle(&spec, ground, FlexPanelLoad::default());
        let loaded = settle(&spec, ground, outboard);
        assert!(loaded[0] < bare[0] - 0.02, "outboard mass must droop the wing more: bare={}, loaded={}", bare[0], loaded[0]);

        // Upward lift in moderate cruise (well under the tip cap): the carried mass's weight relieves the bend.
        let flight = FlexInput { speed: 60.0, mach: 0.18, alpha_rigid: 0.05, ..ground };
        let lift_bare = settle(&spec, flight, FlexPanelLoad::default());
        let lift_loaded = settle(&spec, flight, outboard);
        assert!(lift_bare[0] > 0.05 && lift_loaded[0] < lift_bare[0] - 0.02, "inertial relief: bare={}, loaded={}", lift_bare[0], lift_loaded[0]);

        // Free bending vibration: zero crossings over 3 s fall with the added mass.
        let crossings = |load: FlexPanelLoad| {
            let mut st = WingFlexState { q: [0.05, 0.0], ..Default::default() };
            let inp = FlexInput { accel_n: 0.0, load, ..ground };
            let mut n = 0;
            for _ in 0..180 {
                let before = st.q[0];
                st.step(&spec, &inp);
                n += (before.signum() != st.q[0].signum()) as u32;
            }
            n
        };
        let (n_bare, n_loaded) = (crossings(FlexPanelLoad::default()), crossings(outboard));
        assert!(n_loaded + 2 < n_bare, "added mass must lower the bending frequency: bare={n_bare}, loaded={n_loaded}");

        // Weight ahead of the elastic axis pitches the wing nose-down, aft of it nose-up.
        let fwd = settle(&spec, ground, load_at(at(5.0, 0.5, 0.0)));
        let aft = settle(&spec, ground, load_at(at(5.0, -0.5, 0.0)));
        assert!(fwd[1] < -1e-3 && aft[1] > 1e-3, "twist follows chord position: fwd={}, aft={}", fwd[1], aft[1]);
    }

    #[test]
    fn local_forces_bend_and_twist_the_wing() {
        let spec = test_wing(6.0, 1.4, 1.2e4, 2.5e4, 30.0, 0.0, -0.2, 0.0);
        let at = |s: f64, u: f64, n: f64| v3(u, s, -n);
        let ground = rest_input();
        let bare = settle(&spec, ground, FlexPanelLoad::default());

        // Landing-gear wheel at mid-span pushed up by the ground (+e_n).
        let mut wheel = FlexPanelLoad::default();
        spec.add_local_force(&mut wheel, spec.e_n * 20_000.0, at(3.5, 0.0, -0.6));
        let q = settle(&spec, ground, wheel);
        assert!(q[0] > 0.0 && q[0] > bare[0] + 0.05, "upward wheel force must bend the wing up: bare={}, wheel={}", bare[0], q[0]);

        // Forward thrust on an underwing pod (dn < 0) pitches the wing nose-up.
        let mut pod = FlexPanelLoad::default();
        spec.add_local_force(&mut pod, spec.e_u * 5_000.0, at(4.0, 0.8, -0.8));
        let q = settle(&spec, FlexInput { accel_n: 0.0, ..ground }, pod);
        assert!(q[1] > 1e-3, "underwing thrust must twist nose-up: q_a={}", q[1]);

        // Nothing finite to add: no load.
        let mut none = FlexPanelLoad::default();
        spec.add_local_force(&mut none, v3(f64::NAN, 0.0, 0.0), at(3.0, 0.0, 0.0));
        spec.add_point_mass(&mut none, -5.0, at(3.0, 0.0, 0.0), 0.0);
        assert_eq!((none.f_ext_h, none.f_ext_a, none.dm_hh), (0.0, 0.0, 0.0));
    }
    #[test]
    fn supersonic_ac_shift_stabilizes_past_transonic_bucket() {
        use crate::physics::wing::{ac_from_mid_chord, flex_lift_slope, Panel, Role, AEROFOILS};
        use crate::voxel::Grid;

        let mac = 2.5;
        assert!((ac_from_mid_chord(0.5, mac) - 0.25 * mac).abs() < 1e-12);
        assert!(ac_from_mid_chord(1.8, mac).abs() < 1e-12, "AC at mid-chord once the leading edge is supersonic");
        // Continuous through Mach 1.
        assert!((ac_from_mid_chord(1.0 - 1e-9, mac) - ac_from_mid_chord(1.0, mac)).abs() < 1e-6);

        // 45 deg swept biconvex wing: 4 m semispan, 2.5 m chord, 1 voxel thick.
        let (span_vox, chord_vox) = (16usize, 10usize);
        let dims = [span_vox + 2, 3, chord_vox + 2];
        let n = dims[0] * dims[1] * dims[2];
        let mut fill = vec![0.0f32; n];
        let mut owner = vec![crate::voxel::EMPTY; n];
        let mut cells = Vec::new();
        for x in 1..=span_vox {
            for z in 0..chord_vox {
                let idx = z * dims[1] * dims[0] + x;
                fill[idx] = 1.0;
                owner[idx] = 0;
                cells.push(idx);
            }
        }
        let grid = Grid { min: [0, 0, 0], dims, fill, owner, solids: Vec::new(), moving: Default::default(), blades: Default::default(), missing: Default::default() };
        let b = span_vox as f64 * VOXEL_M;
        let foil = AEROFOILS.iter().position(|f| f.id == "biconvex4").unwrap();
        let panel = Panel {
            cells,
            role: Role::None,
            n: v3(0.0, 0.0, -1.0),
            camber_sign: 1.0,
            u: v3(1.0, 0.0, 0.0),
            s: v3(0.0, 1.0, 0.0),
            b,
            mac,
            planform: 0,
            section_mac: mac,
            system_span: 2.0 * b,
            ground: 1.0,
            wake: Vec::new(),
            min_t_c: 0.0,
            area: b * mac,
            taper: 0.3,
            tan_sweep: 1.0,
            centroid: v3(0.5 * mac, 0.5 * b, 0.0),
            ar: 2.8,
            root_covered: 1.0,
            tip_covered: 0.0,
            tip_next: None,
            fwd: Vec::new(),
            aft: Vec::new(),
            interference: 1.0,
            ctrl_sign: 1.0,
            foil,
        };
        let spec = WingFlexSpec::from_panel(&panel, &grid, &|_| 10.0, 15_000.0, 2.0 * panel.area, b, 0.0, panel.area);
        assert!(spec.active);

        // Sea-level and high-altitude supersonic dashes.
        for &(rho, a_snd) in &[(1.225, 340.0), (0.41, 299.5)] {
            for &mach in &[1.6, 1.8, 2.0] {
                let cl_alpha = flex_lift_slope(&panel, mach);
                assert!(cl_alpha > 1.0 && cl_alpha < 4.0, "supersonic slope at M{mach}: {cl_alpha}");
                let mut st = WingFlexState { q: [0.05, 0.01], ..Default::default() };
                let inp = FlexInput {
                    dt: 1.0 / 60.0,
                    rho,
                    mach,
                    speed: mach * a_snd,
                    alpha_rigid: 0.03,
                    cl_alpha,
                    stall: 0.0,
                    cm_control: 0.0,
                    accel_n: -9.81,
                    stiffness_scale: 1.0,
                    load: FlexPanelLoad::default(),
                };
                let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
                for i in 0..600 {
                    st.step(&spec, &inp);
                    assert!(st.q[0].is_finite() && st.q[1].is_finite());
                    if i >= 480 {
                        for d in 0..2 {
                            lo[d] = lo[d].min(st.q[d]);
                            hi[d] = hi[d].max(st.q[d]);
                        }
                    }
                }
                assert!(st.flutter < 1.0, "no flutter at M{mach} rho {rho}: {}", st.flutter);
                assert!(hi[0] - lo[0] < 1e-3 && hi[1] - lo[1] < 1e-4, "must settle at M{mach} rho {rho}: h [{:.5}, {:.5}], a [{:.6}, {:.6}]", lo[0], hi[0], lo[1], hi[1]);
                assert!(st.q[0].abs() < spec.h_soft_limit && st.q[1].abs() < spec.a_soft_limit, "static bend within limits at M{mach}: {:?}", st.q);
            }
        }
    }
}
