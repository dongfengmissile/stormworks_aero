//! F7 analysis tabs: Sweep, Stability, Simulation, Area rule, Rotors, and Settings.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use imgui::{self, TableColumnFlags, TableColumnSetup, TableFlags, TableRowFlags, Ui};

use super::{Overlay, Sweep};
use crate::game::editor;
use crate::gui::widgets::*;
use crate::logging::log_line;
use crate::physics::model::{Coeffs, Cond, Model};
use crate::physics::wing::AEROFOILS;

/// Airspeeds (m/s) of the F7 propeller thrust curve.
const CURVE_SPEEDS: [f64; 61] = {
    let mut v = [0.0; 61];
    let mut i = 0;
    while i < 61 {
        v[i] = i as f64 * 4.0;
        i += 1;
    }
    v
};
/// Mach numbers (0.00..=2.50 in 0.05 steps) of the F7 Modular Jets thrust curve.
const MODJET_MACHS: [f64; 51] = {
    let mut v = [0.0; 51];
    let mut i = 0;
    while i < 51 {
        v[i] = i as f64 * 0.05;
        i += 1;
    }
    v
};
const CURVE_COLORS: [[f32; 4]; 4] = [CL_COLOR, CM_COLOR, LD_COLOR, CD_COLOR];
const FLAPS: [&str; 4] = ["Up", "Climb", "Takeoff", "Landing"];


impl Overlay {
    pub(super) fn tab_static(&mut self, ui: &Ui, m: &Arc<Model>) {
        if let Some(_c) = left_pane(ui) {
            heading(ui, "Sweep");
            if ui.radio_button_bool("Angle of attack", !self.sweep_mach) {
                self.sweep_mach = false;
            }
            ui.same_line();
            if ui.radio_button_bool("Mach", self.sweep_mach) {
                self.sweep_mach = true;
            }
            if self.sweep_mach {
                input_f(ui, "From", &mut self.mach_lo, "%.2f");
                input_f(ui, "To", &mut self.mach_hi, "%.2f");
            } else {
                input_f(ui, "From", &mut self.aoa_lo, "%.1f°");
                input_f(ui, "To", &mut self.aoa_hi, "%.1f°");
            }
            field(ui, "Points");
            ui.input_int("##pts", &mut self.npts).build();
            heading(ui, "Condition");
            if self.sweep_mach {
                input_f(ui, "AoA", &mut self.other_aoa, "%.1f°");
            } else {
                input_f(ui, "Mach", &mut self.other_mach, "%.2f");
            }
            input_f(ui, "Altitude", &mut self.alt, "%.0f m");
            field(ui, "Flaps");
            ui.combo_simple_string("##flaps", &mut self.flap, &FLAPS);
            input_f(ui, "Pitch input", &mut self.pitch, "%.2f");
            self.pitch = self.pitch.clamp(-1.0, 1.0);
            self.npts = self.npts.clamp(2, 500);
            if primary(ui, "Run sweep") {
                let base = Cond {
                    alpha: (self.other_aoa as f64).to_radians(),
                    mach: self.other_mach as f64,
                    alt: self.alt as f64,
                    pitch: self.pitch as f64,
                    flap: self.flap as f64 / 3.0,
                    ..Default::default()
                };
                self.sweep = Some(if self.sweep_mach {
                    let lo = self.mach_lo.max(0.0) as f64;
                    let (x, up) = m.mach_sweep(base, lo, (self.mach_hi as f64).max(lo + 0.01), self.npts as usize);
                    Sweep { mach_sweep: true, x, up, down: Vec::new() }
                } else {
                    let lo = (self.aoa_lo as f64).clamp(-90.0, 90.0);
                    let (x, up, down) = m.aoa_sweep(base, lo, (self.aoa_hi as f64).clamp(lo + 0.1, 90.0), self.npts as usize);
                    Sweep { mach_sweep: false, x, up, down }
                });
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        let Some(s) = &self.sweep else {
            ui.text_colored(DIM, "Not run yet");
            return;
        };
        let mut series = vec![
            ("CL", CL_COLOR, s.up.iter().map(|c| c.cl).collect::<Vec<_>>()),
            ("CD", CD_COLOR, s.up.iter().map(|c| c.cd).collect()),
            ("Cm", CM_COLOR, s.up.iter().map(|c| c.cm).collect()),
            ("L/D / 10", LD_COLOR, s.up.iter().map(|c| c.cl * 0.1 / c.cd).collect()),
        ];
        // Return pass of the AoA sweep (stall hysteresis), dimmed.
        if !s.down.is_empty() {
            series.push(("CL return", CL_COLOR.map(|v| v * 0.5), s.down.iter().map(|c| c.cl).collect()));
        }
        let avail = ui.content_region_avail();
        let h = if s.mach_sweep { avail[1] - 6.0 } else { avail[1] - 70.0 };
        plot(ui, "static", [avail[0], h], &s.x, &series, 4, if s.mach_sweep { "Mach" } else { "Angle of attack (°)" });
        if !s.mach_sweep {
            sweep_readout(ui, &s.x, &s.up);
        }
    }

    pub(super) fn tab_stability(&mut self, ui: &Ui, m: &Arc<Model>) {
        if let Some(_c) = left_pane(ui) {
            heading(ui, "Condition");
            input_f(ui, "Mach", &mut self.st_mach, "%.2f");
            self.st_mach = self.st_mach.max(0.001);
            input_f(ui, "Altitude", &mut self.st_alt, "%.0f m");
            field(ui, "Flaps");
            ui.combo_simple_string("##flaps", &mut self.st_flap, &FLAPS);
            if primary(ui, "Calculate") {
                self.stab = Some(m.stability(self.st_mach as f64, self.st_alt as f64, self.st_flap as f64 / 3.0));
            }
            if let Some(s) = &self.stab {
                heading(ui, "Inertia (kg m²)");
                for (label, val, tip) in [
                    ("Ixx", s.inertia[0], "Roll moment of inertia, about the forward X axis (aero frame: X forward, Y right, Z down)."),
                    ("Iyy", s.inertia[1], "Pitch moment of inertia, about the right-wing Y axis (aero frame: X forward, Y right, Z down)."),
                    ("Izz", s.inertia[2], "Yaw moment of inertia, about the downward Z axis (aero frame: X forward, Y right, Z down)."),
                    ("Ixz", s.inertia[5], "Roll-yaw product of inertia (-sum m*x*z in the aero frame: X forward, Y right, Z down). Non-zero when mass is asymmetric vertically along the fuselage, coupling roll and yaw accelerations."),
                ] {
                    kv(ui, label, &sci(val));
                    if ui.is_item_hovered() {
                        hover_tip(ui, tip);
                    }
                }
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        let Some(s) = &self.stab else {
            ui.text_colored(DIM, "Not calculated");
            if ui.is_item_hovered() {
                hover_tip(ui, "Balances lift against weight and pitching moment against zero, then evaluates stability derivatives.");
            }
            return;
        };
        heading(ui, "Level flight");
        let cols = [("Speed", 0.0), ("AoA", 0.0), ("CL", 0.0), ("CL needed", 0.0), ("CD", 0.0), ("L/D", 0.0)];
        if let Some(_t) = table(ui, "##trim", &cols) {
            headers(ui, &cols, 0);
            ui.table_next_row();
            let vals = [
                format!("{:.1} m/s", s.u0),
                format!("{:.2}°", s.alpha.to_degrees()),
                format!("{:.4}", s.cl),
                format!("{:.4}", s.cl_req),
                format!("{:.4}", s.cd),
                format!("{:.1}", s.cl / s.cd),
            ];
            for (i, v) in vals.iter().enumerate() {
                ui.table_set_column_index(i);
                right(ui, v, if i == 1 && !s.trim_note.is_empty() { Some(WARN) } else { None });
            }
        }
        ui.text(format!("Elevator command: {:+.1}%    Cm: {:+.5}", 100.0 * s.pitch, s.cm));
        if !s.trim_note.is_empty() {
            ui.text_colored(WARN, s.trim_note);
        }
        heading(ui, "Longitudinal");
        deriv_table(
            ui,
            "##lon",
            &["", "Down speed w", "Fwd speed u", "Pitch rate q", "Elevator"],
            &[
                (
                    "Z  heave",
                    [
                        ("Zw", s.zw, -1, "1/s", "Change in Z-direction acceleration with respect to Z-direction velocity; should be negative"),
                        ("Zu", s.zu, -1, "1/s", "Change in Z-direction acceleration with respect to X-direction velocity; should be negative"),
                        ("Zq", s.zq, 0, "m/s", "Change in Z-direction acceleration with respect to pitch-up rate"),
                        ("Zde", s.zde, 0, "m/s²", "Change in Z-direction acceleration with respect to full pitch control input"),
                    ],
                ),
                (
                    "X  surge",
                    [
                        ("Xw", s.xw, 0, "1/s", "Change in X-direction acceleration with respect to Z-direction velocity"),
                        ("Xu", s.xu, -1, "1/s", "Change in X-direction acceleration with respect to X-direction velocity; should be negative"),
                        ("Xq", s.xq, 0, "m/s", "Change in X-direction acceleration with respect to pitch-up rate"),
                        ("Xde", s.xde, 0, "m/s²", "Change in X-direction acceleration with respect to full pitch control input"),
                    ],
                ),
                (
                    "M  pitch",
                    [
                        ("Mw", s.mw, -1, "1/(m s)", "Change in pitch-up angular acceleration with respect to Z-direction velocity; should be negative (statically stable)"),
                        ("Mu", s.mu, 0, "1/(m s)", "Change in pitch-up angular acceleration with respect to X-direction velocity"),
                        ("Mq", s.mq, -1, "1/s", "Change in pitch-up angular acceleration with respect to pitch-up rate; should be negative (pitch damping)"),
                        ("Mde", s.mde, 1, "1/s²", "Change in pitch-up angular acceleration with respect to full pitch control input; should be positive"),
                    ],
                ),
            ],
        );
        heading(ui, "Lateral");
        deriv_table(
            ui,
            "##lat",
            &["", "Sideslip b", "Roll rate p", "Yaw rate r"],
            &[
                (
                    "Y  side",
                    [
                        ("Yb", s.yb, -1, "m/s²", "Change in Y-direction acceleration with respect to sideslip angle (beta); should be negative"),
                        ("Yp", s.yp, 0, "m/s", "Change in Y-direction acceleration with respect to roll-right rate"),
                        ("Yr", s.yr, 1, "m/s", "Change in Y-direction acceleration with respect to yaw-right rate; should be positive"),
                    ],
                ),
                (
                    "L  roll",
                    [
                        ("Lb", s.lb, -1, "1/s²", "Change in roll-right angular acceleration with respect to sideslip (beta); should be negative (dihedral effect)"),
                        ("Lp", s.lp, -1, "1/s", "Change in roll-right angular acceleration with respect to roll-right rate; should be negative (roll damping)"),
                        ("Lr", s.lr, 1, "1/s", "Change in roll-right angular acceleration with respect to yaw-right rate; should be positive"),
                    ],
                ),
                (
                    "N  yaw",
                    [
                        ("Nb", s.nb, 1, "1/s²", "Change in yaw-right angular acceleration with respect to sideslip (beta); should be positive (weathervane stability)"),
                        ("Np", s.np, 0, "1/s", "Change in yaw-right angular acceleration with respect to roll-right rate"),
                        ("Nr", s.nr, -1, "1/s", "Change in yaw-right angular acceleration with respect to yaw-right rate; should be negative (yaw damping)"),
                    ],
                ),
            ],
        );
        ui.dummy([0.0, 4.0]);
        swatch(ui, GOOD, "Stabilising");
        ui.same_line_with_spacing(0.0, 18.0);
        swatch(ui, BAD, "Destabilising");
    }

    pub(super) fn tab_sim(&mut self, ui: &Ui) {
        let names: [(&str, &str); 4] = if self.sim_lateral {
            [("Sideslip", "%.1f°"), ("Roll rate", "%.1f °/s"), ("Yaw rate", "%.1f °/s"), ("Bank", "%.1f°")]
        } else {
            [("Down speed", "%.1f m/s"), ("Fwd speed", "%.1f m/s"), ("Pitch rate", "%.1f °/s"), ("Pitch", "%.1f°")]
        };
        if let Some(_c) = left_pane(ui) {
            heading(ui, "Mode");
            if ui.radio_button_bool("Longitudinal", !self.sim_lateral) {
                self.sim_lateral = false;
                self.sim = None;
            }
            ui.same_line();
            if ui.radio_button_bool("Lateral", self.sim_lateral) {
                self.sim_lateral = true;
                self.sim = None;
            }
            heading(ui, "Start from");
            for (i, (n, f)) in names.iter().enumerate() {
                input_f(ui, n, &mut self.sim_x0[i], f);
            }
            heading(ui, "Run");
            input_f(ui, "Duration", &mut self.sim_end, "%.0f s");
            input_f(ui, "Time step", &mut self.sim_dt, "%.3f s");
            let _d = ui.begin_disabled(self.stab.is_none());
            if primary(ui, "Simulate") {
                if let Some(s) = &self.stab {
                    let d = std::f64::consts::PI / 180.0;
                    let k = if self.sim_lateral { [d, d, d, d] } else { [1.0, 1.0, d, d] };
                    let x0 = [0, 1, 2, 3].map(|i| self.sim_x0[i] as f64 * k[i]);
                    let dt = (self.sim_dt as f64).clamp(0.001, 1.0);
                    let end = (self.sim_end as f64).clamp(dt, 600.0);
                    self.sim = Some(s.simulate(self.sim_lateral, x0, end, dt));
                }
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        if self.stab.is_none() {
            ui.text_colored(DIM, "Calculate on the Stability tab first");
            return;
        }
        let Some((t, xs)) = &self.sim else {
            ui.text_colored(DIM, "Not run yet");
            return;
        };
        let d = 180.0 / std::f64::consts::PI;
        let k = if self.sim_lateral { [d, d, d, d] } else { [1.0, 1.0, d, d] };
        let units = if self.sim_lateral { ["°", "°/s", "°/s", "°"] } else { ["m/s", "m/s", "°/s", "°"] };
        let labels: Vec<String> = (0..4).map(|i| format!("{} ({})", names[i].0, units[i])).collect();
        let cols = [LD_COLOR, CM_COLOR, CD_COLOR, CL_COLOR];
        let series: Vec<(&str, [f32; 4], Vec<f64>)> =
            (0..4).map(|i| (labels[i].as_str(), cols[i], xs.iter().map(|x| (x[i] * k[i]).clamp(-50.0, 50.0)).collect())).collect();
        let avail = ui.content_region_avail();
        plot(ui, "sim", [avail[0], avail[1] - 6.0], t, &series, 4, "Time (s)");
    }

    pub(super) fn tab_transonic(&mut self, ui: &Ui, m: &Arc<Model>) {
        let b = &m.body;
        if let Some(_c) = left_pane(ui) {
            heading(ui, "Fuselage");
            kv(ui, "Length", &format!("{:.2} m", b.length));
            kv(ui, "Fineness", &format!("{:.2}", b.fineness));
            kv(ui, "Max section", &format!("{:.3} m²", b.max_area));
            kv(ui, "Wave drag area", &format!("{:.3} m²", b.sonic_drag_area));
            if ui.is_item_hovered() {
                hover_tip(ui, "Transonic wave drag area at Mach 1. A smooth cross-sectional area distribution keeps this low.");
            }
            kv(ui, "Critical Mach", &format!("{:.3}", b.critical_mach));
            if 0.75 * b.sonic_drag_area >= b.max_area && b.max_area > 0.0 {
                ui.text_colored(WARN, "High wave drag");
                if ui.is_item_hovered() {
                    hover_tip(ui, "High wave drag for this cross-section. Smooth the area distribution to reduce it.");
                }
            }
            heading(ui, "Curves");
            for (i, (name, col, on)) in
                [("Cross-section", LD_COLOR, &mut self.show_area), ("Curvature", CM_COLOR, &mut self.show_curv), ("Pressure (Mach 1)", CL_COLOR, &mut self.show_cp)]
                    .into_iter()
                    .enumerate()
            {
                ui.checkbox(format!("##curve{i}"), on);
                ui.same_line();
                swatch(ui, col, name);
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        if b.back <= b.front {
            ui.text_colored(DIM, "No fuselage");
            return;
        }
        // Slices are stored nose first; plot tail to nose so x increases to the right.
        let slices: Vec<&crate::physics::body::Xsec> = b.xs[b.front.saturating_sub(1)..(b.back + 2).min(b.xs.len())].iter().rev().collect();
        let xs: Vec<f64> = slices.iter().map(|s| s.x).collect();
        // Curvature and pressure scaled to the area curve's range, like FAR's overlay.
        let amax = b.max_area.max(1e-6);
        let cmax = slices.iter().map(|s| s.second_deriv.abs()).fold(1e-9, f64::max);
        let mut series = Vec::new();
        if self.show_area {
            series.push(("Cross-section (m²)", LD_COLOR, slices.iter().map(|s| s.area).collect::<Vec<_>>()));
        }
        if self.show_curv {
            series.push(("Curvature", CM_COLOR, slices.iter().map(|s| s.second_deriv / cmax * amax).collect()));
        }
        if self.show_cp {
            series.push(("Pressure (Mach 1)", CL_COLOR, slices.iter().map(|s| s.cp_sonic_fwd * amax).collect()));
        }
        let n = series.len();
        if self.show_area {
            // Unsmoothed voxel area, dimmed.
            series.push(("Raw area (m²)", [0.25, 0.45, 0.25, 1.0], slices.iter().map(|s| s.raw_area).collect()));
        }
        let avail = ui.content_region_avail();
        plot(ui, "area", [avail[0], avail[1] - 6.0], &xs, &series, n, "Position, tail to nose (m)");
    }

    /// Propellers and rotors: what the player sets on the left (one group per part, keyed by its
    /// colour), what each gives at its best pitch on the right.
    pub(super) fn tab_props(&mut self, ui: &Ui, m: &Arc<Model>) {
        if !self.des.sw.props.unwrap_or_else(|| crate::game::flight::setting(crate::game::flight::S_PROPS).load(Ordering::Relaxed)) {
            ui.text_colored(WARN, "This vehicle uses stock propeller/rotor physics (see Settings), so these figures do not apply.");
        }
        let n = m.props.len();
        if self.prop_rps.len() != n {
            // Default: the shaft speed for a 200 m/s blade tip, a typical real one.
            self.prop_rps = (0..n).map(|k| ((200.0 / (std::f64::consts::TAU * m.prop_geom(k, 2, 0.5).radius * m.props[k].def.rotation_speed)) * 10.0).round() as f32 / 10.0).collect();
        }
        self.prop_peaks.resize(n, None);
        self.prop_curves.resize(n, None);
        let size = |k: usize| {
            let set = m.comps[m.props[k].comp].prop.as_ref();
            (set.and_then(|p| p.blades).unwrap_or(4).clamp(2, 8), set.and_then(|p| p.length).unwrap_or(0.5))
        };
        let color = |k: usize| CURVE_COLORS[k % CURVE_COLORS.len()];
        if let Some(_c) = left_pane(ui) {
            for (k, u) in m.props.iter().enumerate() {
                let c = &m.comps[u.comp];
                let (blades, length) = size(k);
                let geom = m.prop_geom(k, blades, length);
                ui.dummy([0.0, if k == 0 { 2.0 } else { 10.0 }]);
                swatch(ui, color(k), &c.def);
                rule(ui);
                field(ui, "Shaft speed");
                ui.input_float(format!("##rps{k}"), &mut self.prop_rps[k]).display_format("%.1f RPS").build();
                let rps = self.prop_rps[k] as f64;
                let ratio = u.def.rotation_speed;
                if ui.is_item_hovered() {
                    hover_tip(ui, format!("Shaft RPS as read by sensors. Blade speed is {ratio}x shaft speed ({:.1} RPS).", rps * ratio));
                }
                // Tip Mach from the spin alone (static, sea level), red where propellers start losing
                // thrust to compressibility (NACA TR 684: mild below tip Mach 0.8).
                let tip = rps * ratio * std::f64::consts::TAU * geom.radius / 340.0;
                let foil = &AEROFOILS[geom.foil];
                let rise = foil.kappa - foil.t_c + 0.05;
                kv_col(ui, "Tip Mach", &format!("{tip:.2}"), (tip > rise).then_some(BAD));
                if ui.is_item_hovered() {
                    hover_tip(ui, format!(
                        "Static sea-level blade tip Mach from rotation alone. Above Mach {rise:.2}, compressibility drag rises sharply and reduces efficiency, worsening with airspeed. Reduce shaft RPS or blade length."
                    ));
                }
                kv(ui, "Blades", &format!("{blades} x {:.2} m", geom.radius));
                kv(ui, "Chord", &format!("{:.2} m", geom.chord));
                if ui.is_item_hovered() {
                    hover_tip(ui, "Blade width, leading to trailing edge, the same along the blade. Set by blade length and the part's Blade Width setting.");
                }
                if u.def.rotor() {
                    let t = self.des.tilts.get(&c.pos).copied().unwrap_or(0.0);
                    kv(ui, "Mast tilt", &if t == 0.0 { "none".into() } else { format!("{:.0} deg {}", t.abs(), if t > 0.0 { "forward" } else { "back" }) });
                    if ui.is_item_hovered() {
                        hover_tip(ui, "Set in the part's own settings (Mast Tilt). Forward is the part's front, the way forward cyclic tilts the disc. The mast leans from where it leaves the base block, so the hub moves a little with it; mast and blades are drawn tilted, the base block stays. Saved on the part.");
                    }
                }
                if !u.airscrew {
                    let hub = crate::physics::prop::Hub::of(self.des.hubs.get(&c.pos).copied()).name();
                    kv(ui, "Hub", &hub);
                    if ui.is_item_hovered() {
                        hover_tip(ui, "Set in the part's own settings (Hub Type). How the blades are held at the hub, which sets how hard the rotor head turns the airframe when the disc tilts. Teetering (Robinson, Huey): none, the gentlest and slowest response. Articulated (Puma, Black Hawk): a little. Hingeless (Bo 105, Lynx), the default: about four times articulated, for quick, crisp response and strong damping, but more nose-up with speed and more twitch in gusts. Coaxial (lower/upper): articulated Kamov heads for stacked rotors; only the lower one keeps the top power connection. Saved on the part.");
                    }
                    let st = self.des.stiffness.get(&c.pos).copied().unwrap_or(1.0);
                    kv(ui, "Blade stiffness", &format!("{:.0}%", st * 100.0));
                    if ui.is_item_hovered() {
                        hover_tip(ui, "Set in the part's own settings (Blade Stiffness), against a typical blade. A hingeless hub's blades bend instead of hinging, so on that hub this scales how hard the rotor head turns the airframe. On every hub it sets how far the drawn blades droop when stopped, and on a hingeless one how much they cone. Saved on the part.");
                    }
                    if crate::physics::prop::Hub::of(self.des.hubs.get(&c.pos).copied()) != crate::physics::prop::Hub::Teetering {
                        let ld = self.des.lag_damping.get(&c.pos).copied().unwrap_or(1.0);
                        kv(ui, "Lag damping", &format!("{:.0}%", ld * 100.0));
                        if ui.is_item_hovered() {
                            hover_tip(ui, "Set in the part's own settings (Lag Damping), against the hub's own: the hydraulic lag dampers of an articulated or coaxial head, the blades' own damping on a hingeless one. The blades swing forward and back in the disc (lead-lag); with three or more blades that swing moves the rotor's centre of mass round the shaft. On the ground a soft undercarriage can rock in step with it and the two feed each other, worse each turn: ground resonance, which can shake the vehicle apart at some rotor speeds. Damping here and in the undercarriage holds it. Teetering heads are stiff in the disc plane and cannot do it. Saved on the part.");
                        }
                    }
                }
                kv(ui, "Position", &format!("{}, {}, {}", c.pos[0], c.pos[1], c.pos[2]));
            }
        }
        let Some(_r) = right_pane(ui) else { return };
        heading(ui, "Most static thrust");
        let cols = [("Part", 0.0), ("Best pitch", 82.0), ("Blade angle", 88.0), ("Thrust", 80.0), ("Power", 80.0)];
        if let Some(_t) = table(ui, "##rotors", &cols) {
            headers(ui, &cols, 1);
            for (k, u) in m.props.iter().enumerate() {
                let c = &m.comps[u.comp];
                let (blades, length) = size(k);
                let setting = c.prop.as_ref().and_then(|p| p.pitch).unwrap_or(u.def.default_pitch as f64);
                let input = if u.def.rotor() { "collective" } else { "pitch input" };
                let rps = self.prop_rps[k];
                let ratio = u.def.rotation_speed;
                ui.table_next_row();
                ui.table_set_column_index(0);
                swatch(ui, color(k), &c.def);
                if self.prop_peaks[k].is_none_or(|(r, _)| r != rps) {
                    self.prop_peaks[k] = Some((rps, m.prop_peak(k, blades, length, rps as f64 * ratio)));
                }
                let Some((p, thrust, power, _)) = self.prop_peaks[k].and_then(|p| p.1) else {
                    ui.table_set_column_index(1);
                    right(ui, "-", Some(DIM));
                    if ui.is_item_hovered() {
                        hover_tip(ui, "No thrust peak at this shaft speed.");
                    }
                    continue;
                };
                if u.airscrew && self.prop_curves[k].as_ref().is_none_or(|c| c.0 != rps || c.1 != p) {
                    let curve = CURVE_SPEEDS.map(|v| m.prop_settled(k, blades, length, rps as f64 * ratio, p, v).thrust / 1000.0);
                    self.prop_curves[k] = Some((rps, p, curve.to_vec()));
                }
                let need = p - setting;
                let out = !(-1.0..=1.0).contains(&need);
                let vals = [format!("{need:.2}"), format!("{:.1}°", crate::physics::model::blade_pitch(p, u.airscrew).to_degrees()), format!("{:.1} kN", thrust / 1000.0), format!("{:.0} kW", power / 1000.0)];
                for (i, v) in vals.iter().enumerate() {
                    ui.table_set_column_index(1 + i);
                    right(ui, v, if i > 0 { None } else if out { Some(WARN) } else { Some(CL_COLOR) });
                    if i == 0 && ui.is_item_hovered() {
                        let offset = if setting != 0.0 { format!(" with blade_pitch {setting:+.0}") } else { String::new() };
                        let range = if out { "\nOutside the input's -1 to 1 range with this blade_pitch setting." } else { "" };
                        hover_tip(ui, format!(
                            "The {input}{offset} for maximum static thrust at sea level. Higher pitch stalls the blades, increasing power draw without adding thrust.{range}"
                        ));
                    }
                }
            }
        }
        ui.dummy([0.0, 6.0]);
        heading(ui, "Thrust against airspeed");
        // Propellers (not rotors): thrust against airspeed at the best pitch above.
        let curves: Vec<(usize, &Vec<f64>)> =
            self.prop_curves.iter().enumerate().filter(|(k, _)| m.props[*k].airscrew).filter_map(|(k, c)| Some((k, &c.as_ref()?.2))).collect();
        if curves.is_empty() {
            ui.text_colored(DIM, "Only propeller-shaped parts have a thrust curve.\nRotor thrust depends on flight state, not airspeed alone.");
            return;
        }
        // Up to just past the speed where the last propeller stops pushing.
        let last = curves.iter().filter_map(|(_, c)| c.iter().rposition(|&t| t > 0.0)).max().unwrap_or(0);
        let len = (last + 2).clamp(2, CURVE_SPEEDS.len());
        let x: Vec<f64> = CURVE_SPEEDS[..len].iter().map(|v| v * 3.6).collect();
        let names: Vec<String> = curves.iter().map(|(k, _)| format!("{} kN", m.comps[m.props[*k].comp].def)).collect();
        let series: Vec<(&str, [f32; 4], Vec<f64>)> = curves.iter().zip(&names).map(|((k, c), name)| (name.as_str(), color(*k), c[..len].to_vec())).collect();
        let avail = ui.content_region_avail();
        plot(ui, "prop_curve", [avail[0], (avail[1] - 4.0).max(180.0)], &x, &series, series.len(), "Airspeed (km/h) at sea level, best static pitch, and set shaft RPS");
    }

    /// Refresh the cached workbench modular jet assemblies whenever the model or marks change.
    pub(super) fn refresh_modjets(&mut self, m: &Arc<Model>) {
        let marks_gen = crate::marks::GEN.load(Ordering::Relaxed);
        let key = (Arc::as_ptr(m) as usize, marks_gen);
        if self.modjet_cache.as_ref().is_none_or(|c| (c.0, c.1) != key) {
            let asms = if let Some(snap) = &self.snapshot {
                let marks = crate::marks::read(&snap.ptrs);
                crate::modjet::graph::analyze_vehicle_with_links(&snap.comps, &marks, &snap.rope_links)
            } else {
                crate::modjet::graph::analyze_vehicle_des(&m.comps, &self.des)
            };
            self.modjet_cache = Some((key.0, key.1, asms));
            self.modjet_curves = None;
        }
    }

    /// Modular Jets tab: per-engine configuration, manual nozzle targets, and diagnostics on the left;
    /// SL static summary table and Thrust-vs-Mach curves on the right.
    pub(super) fn tab_modjets(&mut self, ui: &Ui, m: &Arc<Model>) {
        self.refresh_modjets(m);
        let Some((m_ptr, marks_gen, asms)) = self.modjet_cache.clone() else {
            return;
        };
        if asms.is_empty() {
            return;
        }
        let color = |k: usize| CURVE_COLORS[k % CURVE_COLORS.len()];
        let cycle_label = |s: &crate::modjet::sim::EngineSpec| {
            if s.has_pto && s.nozzle_mode == crate::marks::JetNozzleMode::Turboshaft {
                "Turboshaft"
            } else if s.has_fan {
                "Turbofan"
            } else {
                "Turbojet"
            }
        };

        if let Some(_c) = left_pane(ui) {
            heading(ui, "Condition");
            input_f(ui, "Altitude", &mut self.modjet_alt, "%.0f m");
            self.modjet_alt = self.modjet_alt.clamp(0.0, 25_000.0);

            for (k, a) in asms.iter().enumerate() {
                let s = &a.spec;
                let st = &a.static_spec;
                ui.dummy([0.0, 8.0]);
                swatch(ui, color(k), &format!("Engine #{}  ({} {})", k + 1, s.core_size.label(), cycle_label(s)));
                rule(ui);
                kv(ui, "Intake", a.intake_label);
                let nozzle_summary = if a.nozzles.is_empty() {
                    "None".to_string()
                } else {
                    let mut names: Vec<&str> = a.nozzles.iter().map(|n| n.label).collect();
                    names.dedup();
                    if a.nozzles.len() > 1 {
                        format!("{}x {}", a.nozzles.len(), names.join(" / "))
                    } else {
                        names.join(" / ")
                    }
                };
                kv(ui, "Nozzle", &nozzle_summary);
                kv(ui, "Compressors", &format!("{} HP / {} LP stages", s.hp_comp_stages, s.lp_comp_stages));
                let (hp_cap, hp_need) = s.hp_turb_load();
                let (lp_cap, lp_need) = s.lp_turb_load();
                let turb_str = if lp_need > 0.0 || s.lp_turb_stages > 0 {
                    format!("{:.1}/{:.1} Core, {:.1}/{:.1} Fan", hp_cap, hp_need, lp_cap, lp_need)
                } else {
                    format!("{:.1}/{:.1} Core stages", hp_cap, hp_need)
                };
                kv(ui, "Turbines", &turb_str);
                kv(ui, "Pressure Ratio", &format!("{:.1}", st.opr));
                if s.has_fan {
                    let bpr_str = if s.fan_size > s.core_size {
                        format!("{:.1} (auto)", st.bpr)
                    } else {
                        format!("{:.1}", st.bpr)
                    };
                    kv(ui, "Bypass Ratio", &bpr_str);
                }
                kv(ui, "Fuel Scale", &format!("{:.2}x", s.fuel_trim));
                if s.has_ab {
                    kv(ui, "Afterburner", &format!("{:.2}x", s.ab_boost));
                }
                if s.has_pto {
                    kv(ui, "Power Takeoff", &format!("{:.0} kW ({:.2}x / {:.0} RPS)", st.pto_max_kw, s.pto_gear_ratio, s.pto_gov_rps));
                }
                if s.nozzle_variable_area && s.nozzle_mode != crate::marks::JetNozzleMode::Turboshaft {
                    let targets = if s.has_ab {
                        "Idle ~0.46  Dry ~0.58  AB ~1.00"
                    } else {
                        "Idle ~0.46  Max Dry ~0.58"
                    };
                    kv(ui, "Nozzle Area", targets);
                    if ui.is_item_hovered() {
                        hover_tip(ui, "Target manual Nozzle Area (0..1) for your controller. Closing more than 0.12 below target raises backpressure, Exhaust Temp, and risks compressor surge.");
                    }
                }
                for d in &a.diagnostics {
                    ui.text_colored(if d.fatal { BAD } else { WARN }, format!("- {}", d.message));
                }
            }
        }

        let Some(_r) = right_pane(ui) else { return };
        heading(ui, "Sea-level static performance");
        let cols = [("Engine", 0.0), ("Pressure Ratio", 84.0), ("Dry Thrust", 72.0), ("Wet Thrust", 72.0), ("Fuel Economy", 82.0), ("Exhaust Temp", 80.0)];
        if let Some(_t) = table(ui, "##modjets", &cols) {
            headers(ui, &cols, 1);
            for (k, a) in asms.iter().enumerate() {
                let st = &a.static_spec;
                ui.table_next_row();
                ui.table_set_column_index(0);
                swatch(ui, color(k), &format!("#{} {} {}", k + 1, a.spec.core_size.label(), cycle_label(&a.spec)));
                if !a.spec.valid {
                    ui.table_set_column_index(1);
                    right(ui, "Invalid", Some(BAD));
                    continue;
                }
                let wet_str = if a.spec.has_ab && a.spec.nozzle_count > 0 {
                    format!("{:.1} kN", st.wet_thrust_kn)
                } else {
                    "-".into()
                };
                let tsfc_str = if st.tsfc_dry > 0.0 {
                    format!("{:.0}", st.tsfc_dry)
                } else {
                    "-".into()
                };
                let vals = [
                    format!("{:.1}", st.opr),
                    format!("{:.1} kN", st.dry_thrust_kn),
                    wet_str,
                    tsfc_str,
                    format!("{:.0}°C", st.max_egt_c),
                ];
                for (i, v) in vals.iter().enumerate() {
                    ui.table_set_column_index(1 + i);
                    right(ui, v, if i == 4 && st.max_egt_c > 1050.0 && !a.spec.has_ab { Some(WARN) } else { None });
                    if i == 3 && ui.is_item_hovered() {
                        hover_tip(ui, "Fuel Economy (TSFC) at sea-level max dry thrust, kg / (kN·h). Lower is more fuel-efficient.");
                    }
                }
            }
        }

        ui.dummy([0.0, 6.0]);
        heading(ui, "Thrust against Mach");
        let alt_bits = self.modjet_alt.to_bits();
        if self.modjet_curves.as_ref().is_none_or(|c| (c.0, c.1, c.2) != (m_ptr, marks_gen, alt_bits)) {
            let alt = self.modjet_alt as f64;
            let computed: Vec<(Vec<f64>, Vec<f64>)> = asms
                .iter()
                .map(|a| {
                    let dry: Vec<f64> = MODJET_MACHS.iter().map(|&mach| a.spec.predict_at_mach(mach, alt, false)).collect();
                    let wet: Vec<f64> = if a.spec.has_ab && a.spec.nozzle_count > 0 {
                        MODJET_MACHS.iter().map(|&mach| a.spec.predict_at_mach(mach, alt, true)).collect()
                    } else {
                        Vec::new()
                    };
                    (dry, wet)
                })
                .collect();
            self.modjet_curves = Some((m_ptr, marks_gen, alt_bits, computed));
        }

        let Some((_, _, _, curves)) = self.modjet_curves.as_ref() else {
            return;
        };
        let mut labels: Vec<String> = Vec::new();
        let mut meta: Vec<([f32; 4], usize, bool)> = Vec::new();
        for (k, a) in asms.iter().enumerate() {
            if !a.spec.valid || a.spec.nozzle_count == 0 {
                continue;
            }
            let c = color(k);
            labels.push(format!("Engine #{} Dry (kN)", k + 1));
            meta.push((c, k, false));
            if !curves[k].1.is_empty() {
                let wet_col = [
                    (c[0] + 0.35).min(1.0),
                    (c[1] + 0.35).min(1.0),
                    (c[2] + 0.35).min(1.0),
                    1.0,
                ];
                labels.push(format!("Engine #{} Wet (kN)", k + 1));
                meta.push((wet_col, k, true));
            }
        }
        if labels.is_empty() {
            ui.text_colored(DIM, "No valid nozzle-equipped modular jet engines to plot.");
            return;
        }
        let series: Vec<(&str, [f32; 4], Vec<f64>)> = labels
            .iter()
            .zip(&meta)
            .map(|(lbl, &(col, k, wet))| {
                let ys = if wet { curves[k].1.clone() } else { curves[k].0.clone() };
                (lbl.as_str(), col, ys)
            })
            .collect();
        let avail = ui.content_region_avail();
        let x_label = format!("Mach number at {:.0} m altitude (ideal manual nozzle area)", self.modjet_alt);
        plot(ui, "modjet_mach", [avail[0], (avail[1] - 4.0).max(180.0)], &MODJET_MACHS, &series, series.len(), &x_label);
    }

    /// Settings for all vehicles (kept in aero.xml), and the workbench vehicle's own (stored on its
    /// parts like the marks). A setting that needs another sits under it, and greys out with it.
    pub(super) fn tab_settings(&mut self, ui: &Ui) {
        use crate::game::flight::{ENABLED, GROUND, PROPS, VRS};
        const FLY_TIP: &str = "Replace stock aerodynamics with the custom flight model (wings, aerofoils, fuselage lift/drag, and propellers/rotors). Water physics are unchanged.";
        const PROPS_TIP: &str = "Simulate propellers and rotors with blade-element theory, including blade pitch, stall, engine load, and propwash over wings and tails.";
        const VRS_TIP: &str = "Simulate vortex ring state when a rotor descends into its own downwash, causing lift loss that worsens with collective. Recover by moving forward or sideways.";
        const ADDON_TIP: &str = "Apply the custom flight model to addon and mission (NPC) vehicles. When off, NPC vehicles use stock aerodynamics unless they have wing marks or a per-vehicle override.";
        const GROUND_TIP: &str = "Reduce induced drag when wings are within roughly one wingspan of the ground or water.";
        const BLUR_TIP: &str = "Draw motion blur on fast-spinning propeller and rotor blades.";
        let hooked = crate::game::flight::HOOKED.load(Ordering::Relaxed);
        let props_hooked = crate::game::flight::PROPS_HOOKED.load(Ordering::Relaxed);
        let vehicle = self.snapshot.is_some() && editor::editor_active();
        // In multiplayer only the host's plugin moves the vehicles: a client's boxes change nothing.
        let host = !crate::game::flight::net_client();
        let on = |f: &AtomicBool| f.load(Ordering::Relaxed);
        // On a multiplayer client the rows show the host's settings (they arrive with its vehicles).
        use crate::game::flight::{setting, S_ADDONS, S_FLEX_AERO, S_FLY, S_GFORCE, S_GROUND, S_JET, S_PROPS, S_VRS};
        // What is in force for all vehicles, and for this one: a setting under one that is off does nothing.
        let fly = (hooked && on(setting(S_FLY)), hooked && self.des.sw.fly.unwrap_or(on(setting(S_FLY))));
        let props = (props_hooked && fly.0 && on(setting(S_PROPS)), props_hooked && fly.1 && self.des.sw.props.unwrap_or(on(setting(S_PROPS))));
        let mut sw = self.des.sw;
        let mut saved = false;

        heading(ui, "Flight");
        if let Some(_t) = table(ui, "##flight", &SETTING_COLS) {
            headers(ui, &SETTING_COLS, 3);
            let fly_tip = if hooked { FLY_TIP } else { "Unavailable: flight hooks failed to install (see aero.log)." };
            let props_tip = if props_hooked { PROPS_TIP } else { "Unavailable: propeller hooks failed to install (see aero.log). Using stock propellers." };
            saved |= setting_row(ui, 0, "Plugin flight model", fly_tip, setting(S_FLY), (hooked && host, hooked && vehicle), Some(&mut sw.fly));
            saved |= setting_row(ui, 1, "Addon and mission vehicles", ADDON_TIP, setting(S_ADDONS), (fly.0 && host, false), None);
            saved |= setting_row(ui, 1, "Propeller and rotor model", props_tip, setting(S_PROPS), (props_hooked && fly.0 && host, props_hooked && fly.1 && vehicle), Some(&mut sw.props));
            saved |= setting_row(ui, 2, "Vortex ring state", VRS_TIP, setting(S_VRS), (props.0 && host, props.1 && vehicle), Some(&mut sw.vrs));
            saved |= setting_row(ui, 1, "Ground effect", GROUND_TIP, setting(S_GROUND), (fly.0 && host, fly.1 && vehicle), Some(&mut sw.ground));
            saved |= setting_row(ui, 1, "Jet engine tweaks", "Increase jet thrust with airspeed (ram-air effect). When off, thrust depends only on altitude.", setting(S_JET), (fly.0 && host, fly.1 && vehicle), Some(&mut sw.jet));
            saved |= setting_row(
                ui,
                1,
                "Wing flexibility & flutter",
                "Bend and twist wings under lift, G-loads, touchdown bounce, and flutter.",
                &crate::game::flight::WING_FLEX,
                (true, false),
                None,
            );
            saved |= setting_row(
                ui,
                2,
                "Wing flex affects flight",
                "Wing bending, twisting, and flutter affect lift, roll control, and handling.",
                setting(S_FLEX_AERO),
                (fly.0 && host && on(&crate::game::flight::WING_FLEX), false),
                None,
            );
            const G_TIP: &str = "Simulate G-force vision effects, blackout, and damage on seated players.";
            saved |= setting_row(ui, 1, "G-forces on player", G_TIP, setting(S_GFORCE), (fly.0 && host, false), None);
        }
        if let Some(_t) = table(ui, "##flight_g_slider", &SETTING_SLIDER_COLS) {
            let g_en = fly.0 && host && on(setting(S_GFORCE));
            let mut g_int = crate::game::flight::g_force_intensity();
            let (chg, commit) = setting_slider_row(
                ui,
                2,
                "G-force intensity",
                "##gforce_int",
                "",
                g_en,
                &mut self.gforce_slider,
                &mut g_int,
                0.25,
                3.0,
                1.0,
                "%.2fx",
                "%.2f",
                true,
            );
            if chg && host {
                crate::game::flight::G_FORCE_INTENSITY.store(g_int.clamp(0.25, 3.0).to_bits(), Ordering::Relaxed);
            }
            if commit && host {
                saved = true;
            }
        }
        ui.dummy([0.0, 6.0]);
        heading(ui, "Display");
        if let Some(_t) = table(ui, "##display", &SETTING_COLS) {
            saved |= setting_row(ui, 0, "Rotor blur", BLUR_TIP, &crate::rotor::blur::ENABLED, (true, false), None);
            saved |= setting_row(ui, 0, "Jet exhaust smoke", "Enable exhaust smoke on jet engines.", &crate::game::hooks::JET_SMOKE, (true, false), None);
            saved |= setting_row(ui, 0, "Effects", "Show wingtip vortices, condensation, Mach clouds, rotor wash dust, and jet heat haze.", &crate::fx::ENABLED, (true, false), None);
            saved |= setting_row(ui, 1, "Condensation in any weather", "Force maximum humidity for condensation effects. When off, uses the game's current humidity.", &crate::fx::ANY_WEATHER, (crate::fx::ENABLED.load(Ordering::Relaxed), false), None);
            saved |= setting_row(ui, 1, "Mach clouds", "Show transonic vapor cones around aircraft near Mach 1 in humid air.", &crate::fx::MACH_CLOUDS, (crate::fx::ENABLED.load(Ordering::Relaxed), false), None);
            saved |= setting_row(ui, 1, "Rotor wash dust", "Show dust, snow and spray kicked up by rotor downwash near the ground.", &crate::fx::DUST, (crate::fx::ENABLED.load(Ordering::Relaxed), false), None);
            saved |= setting_row(ui, 1, "Heat haze", "Refract the view behind hot jet exhausts, with or without afterburner.", &crate::fx::HEAT_HAZE, (crate::fx::ENABLED.load(Ordering::Relaxed), false), None);
        }

        if saved {
            crate::settings::save();
            log_line(&format!("settings: flight model {}, propellers {}, vortex ring {}, ground effect {}", on(&ENABLED), on(&PROPS), on(&VRS), on(&GROUND)));
        }
        if sw != self.des.sw {
            self.push_undo(self.des.clone());
            self.des.sw = sw;
            self.designations_changed();
        }
    }
}

// ---------- layout helpers ----------

/// Controls column on the left; `right_pane` after it takes the rest of the row.
pub(super) fn left_pane(ui: &Ui) -> Option<imgui::ChildWindowToken<'_>> {
    let h = ui.content_region_avail()[1];
    ui.child_window("##controls").size([LEFT_W, h]).begin()
}

pub(super) fn right_pane(ui: &Ui) -> Option<imgui::ChildWindowToken<'_>> {
    ui.same_line_with_spacing(0.0, 14.0);
    let h = ui.content_region_avail()[1];
    ui.child_window("##results").size([0.0, h]).begin()
}

/// Key points of an AoA sweep, under its plot and as wide as the plot area.
fn sweep_readout(ui: &Ui, x: &[f64], up: &[Coeffs]) {
    let best = |f: &dyn Fn(&Coeffs) -> f64| up.iter().enumerate().map(|(i, c)| (i, f(c))).filter(|p| p.1.is_finite()).fold((0, f64::MIN), |a, b| if b.1 > a.1 { b } else { a });
    let (imax, clmax) = best(&|c| c.cl);
    let (ild, ldmax) = best(&|c| c.cl / c.cd);
    // First upward zero crossing of CL, interpolated.
    let zero = (1..x.len()).find(|&i| up[i - 1].cl <= 0.0 && up[i].cl > 0.0).map(|i| x[i - 1] + (x[i] - x[i - 1]) * up[i - 1].cl / (up[i - 1].cl - up[i].cl));
    let cols = ["CL max", "Stall", "Best L/D", "Zero lift"];
    let vals = [
        format!("{clmax:.3}"),
        format!("{:.1}°", x[imax]),
        format!("{ldmax:.1} at {:.1}°", x[ild]),
        zero.map_or("-".into(), |z| format!("{z:.1}°")),
    ];
    ui.indent_by(PLOT_PAD_L);
    let t = ui.begin_table_with_sizing(
        "##keys",
        cols.len(),
        TableFlags::ROW_BG | TableFlags::BORDERS_INNER_H | TableFlags::PAD_OUTER_X,
        [ui.content_region_avail()[0] - PLOT_PAD_R, 0.0],
        0.0,
    );
    ui.unindent_by(PLOT_PAD_L);
    let Some(_t) = t else { return };
    for name in cols {
        ui.table_setup_column_with(TableColumnSetup { flags: TableColumnFlags::WIDTH_STRETCH, ..TableColumnSetup::new(name) });
    }
    ui.table_next_row_with_flags(TableRowFlags::HEADERS);
    for (i, name) in cols.iter().enumerate() {
        ui.table_set_column_index(i);
        right(ui, name, Some(DIM));
    }
    ui.table_next_row();
    for (i, v) in vals.iter().enumerate() {
        ui.table_set_column_index(i);
        right(ui, v, None);
    }
}
