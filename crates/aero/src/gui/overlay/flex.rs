//! Workbench wing-flex visualizer, live 3D workbench bend preview, wing stiffness control,
//! and F7 Wings-tab deformed face rendering.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

use hudhook::imgui::{self, Ui};
use stormworks_core::canvas2d::Canvas;

use super::workbench::face_panel;
use super::Overlay;
use crate::game::editor;
use crate::gui::view::{self, Face};
use crate::gui::widgets::*;
use crate::math::V3;
use crate::physics::flex::WingFlexState;
use crate::physics::model::{LiveBody, Model};

/// What the workbench pre-UI pass draws the flex connections from (set while they are shown).
static WORKBENCH_FLEX_OVERLAY: Mutex<Option<(Arc<Model>, Vec<WingFlexState>, Vec<LiveBody>)>> = Mutex::new(None);

fn set_flex_overlay(v: Option<(Arc<Model>, Vec<WingFlexState>, Vec<LiveBody>)>) {
    *WORKBENCH_FLEX_OVERLAY.lock().unwrap_or_else(|p| p.into_inner()) = v;
}

/// The wing-flex connections over the workbench vehicle, under the game's workbench UI.
pub(super) fn draw_flex_pre_ui(canvas: &mut Canvas, size: [f32; 2]) {
    if !stormworks_core::toolbar::workbench_ui_clear() || stormworks_core::ui_pass::pause_open() {
        return;
    }
    let overlay = WORKBENCH_FLEX_OVERLAY.lock().unwrap_or_else(|p| p.into_inner());
    let (Some((m, states, lbs)), Some(clip)) = (overlay.as_ref(), *editor::WORLD_CLIP.lock().unwrap_or_else(|p| p.into_inner())) else {
        return;
    };
    let pr = view::Projection::from_clip(clip, size[0].max(1.0) as usize, size[1].max(1.0) as usize);
    let proj_wb = |p: V3| -> Option<[f32; 2]> {
        let (x, y, z) = pr.project(p);
        (z > 0.05).then_some([x as f32, y as f32])
    };
    draw_flex_overlay(canvas, &proj_wb, m, states, lbs, true);
}

/// The 2D drawing `draw_flex_overlay` needs: the F7 window's ImGui list or the workbench canvas.
pub(super) trait Draw2d {
    fn line(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32);
    fn rect_filled(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4]);
    fn circle_filled(&mut self, c: [f32; 2], r: f32, col: [f32; 4]);
    fn circle_stroke(&mut self, c: [f32; 2], r: f32, col: [f32; 4], thick: f32);
    fn text(&mut self, pos: [f32; 2], col: [f32; 4], s: &str);
}

impl Draw2d for imgui::DrawListMut<'_> {
    fn line(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32) {
        self.add_line(a, b, col).thickness(thick).build();
    }
    fn rect_filled(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4]) {
        self.add_rect(a, b, col).filled(true).build();
    }
    fn circle_filled(&mut self, c: [f32; 2], r: f32, col: [f32; 4]) {
        self.add_circle(c, r, col).filled(true).build();
    }
    fn circle_stroke(&mut self, c: [f32; 2], r: f32, col: [f32; 4], thick: f32) {
        self.add_circle(c, r, col).thickness(thick).build();
    }
    fn text(&mut self, pos: [f32; 2], col: [f32; 4], s: &str) {
        self.add_text(pos, col, s);
    }
}

impl Draw2d for Canvas {
    fn line(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32) {
        Canvas::line(self, a, b, col, thick);
    }
    fn rect_filled(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4]) {
        Canvas::rect_filled(self, a, b, col);
    }
    fn circle_filled(&mut self, c: [f32; 2], r: f32, col: [f32; 4]) {
        Canvas::circle_filled(self, c, r, col);
    }
    fn circle_stroke(&mut self, c: [f32; 2], r: f32, col: [f32; 4], thick: f32) {
        Canvas::circle_stroke(self, c, r, col, thick);
    }
    fn text(&mut self, pos: [f32; 2], col: [f32; 4], s: &str) {
        Canvas::text(self, pos, col, s);
    }
}

impl Overlay {
    pub(super) fn clear_workbench_flex(&mut self) {
        set_flex_overlay(None);
        if self.flex_pub_key.take().is_some() {
            *crate::flex::WORKBENCH_FLEX.lock().unwrap_or_else(|p| p.into_inner()) = None;
        }
    }

    /// Left-pane "Wing flex" controls in the F7 Wings tab.
    pub(super) fn draw_wing_flex_controls(&mut self, ui: &Ui, m: &Model, flex_states: &[WingFlexState], active_wings: &[usize]) {
        heading(ui, "Wing flex");
        ui.checkbox("Show connections##flex_conn", &mut self.flex_show_conn);
        if ui.is_item_hovered() {
            hover_tip(
                ui,
                "Overlay wing elastic axes (cyan), continuous followers like wingtips and flaps (green), and rigid riders like pylons and landing gear (orange).",
            );
        }
        {
            let in_ed = editor::editor_active();
            let _d = ui.begin_disabled(!in_ed);
            if ui.checkbox("Preview in workbench##flex_wb", &mut self.flex_bench_live) {
                if !self.flex_bench_live {
                    self.clear_workbench_flex();
                }
            }
            if ui.is_item_hovered() {
                hover_tip(
                    ui,
                    "Bend the live 3D vehicle in the workbench and draw wing-flex connections over it. Works with Mechanisms Workbench Pose.",
                );
            }
        }
        if crate::gui::toolbar::POSE_AVAILABLE.load(Ordering::Relaxed) && editor::editor_active() {
            let mut posed = crate::gui::toolbar::POSE_ON.load(Ordering::Relaxed);
            if ui.checkbox("Workbench Pose##flex_pose", &mut posed) {
                crate::gui::toolbar::POSE_ON.store(posed, Ordering::Relaxed);
                self.mech_polled = None;
            }
            if ui.is_item_hovered() {
                hover_tip(ui, "Apply Mechanisms Workbench Angle / Offset settings so posed wingtips, swing wings, flaps, and gear flex in their posed orientation.");
            }
        }

        // Per-vehicle wing stiffness (saved on the vehicle XML marks, used in flight too).
        ui.dummy([0.0, 2.0]);
        ui.text_colored(DIM, "Wing stiffness (saved)");
        let mut k = self.des.flex_stiffness() as f32;
        let stiff_w = (ui.content_region_avail()[0] - 32.0).max(80.0);
        let (k_chg, k_commit) = alt_slider_f32(
            ui,
            &mut self.stiff_slider,
            "##flex_stiffness",
            &mut k,
            0.1,
            3.0,
            "%.2fx",
            "%.2f",
            stiff_w,
            true,
            "Per-vehicle wing stiffness multiplier (higher = stiffer). Alt+Click to type.",
        );
        ui.same_line_with_spacing(0.0, 4.0);
        let reset_k = ui.small_button("1x##fs_rst");
        if ui.is_item_hovered() {
            hover_tip(ui, "Reset wing stiffness to 1.0x.");
        }
        if reset_k && self.des.flex_stiffness.is_some() {
            let before = self.des.clone();
            self.des.flex_stiffness = None;
            self.push_undo(before);
            self.designations_changed();
            self.stiff_before_drag = None;
        } else if k_chg || k_commit {
            if self.stiff_before_drag.is_none() {
                self.stiff_before_drag = Some(self.des.clone());
            }
            let next = ((k as f64 * 100.0).round() / 100.0).clamp(0.1, 3.0);
            let next = ((next - 1.0).abs() >= 0.005).then_some(next);
            if next != self.des.flex_stiffness {
                self.des.flex_stiffness = next;
                self.store_marks();
                self.view_dirty = true;
            }
            if k_commit {
                if let Some(before) = self.stiff_before_drag.take() {
                    if before != self.des {
                        self.push_undo(before);
                        self.designations_changed();
                    }
                }
            }
        }

        // Editor test load (G) — preview only, not saved.
        ui.text_colored(DIM, "Test load (preview)");
        let (g_chg, _) = alt_slider_f32(
            ui,
            &mut self.flex_load_slider,
            "##flex_g",
            &mut self.flex_load_g,
            -3.0,
            10.0,
            "%+.1f G",
            "%.1f",
            ui.content_region_avail()[0].max(80.0),
            false,
            "Simulated load factor (G) for previewing how wings, wingtips, flaps, and pylons bend. Alt+Click to type a value.",
        );
        if g_chg {
            self.view_dirty = true;
        }
        for (idx, g) in [0.0f32, 1.0, 5.0, 8.0].iter().enumerate() {
            if idx > 0 {
                ui.same_line_with_spacing(0.0, 4.0);
            }
            if ui.small_button(format!("{}G##fg{idx}", *g as i32)) {
                self.flex_load_g = *g;
                self.view_dirty = true;
            }
        }

        if self.flex_show_conn {
            ui.dummy([0.0, 3.0]);
            swatch(ui, [0.15, 0.90, 1.0, 1.0], "Elastic axis");
            swatch(ui, [0.25, 0.95, 0.45, 1.0], "Follower (tip/ctrl)");
            swatch(ui, [1.0, 0.60, 0.15, 1.0], "Rider (pylon/gear)");
        }
        if !active_wings.is_empty() {
            ui.dummy([0.0, 3.0]);
            ui.text_colored(
                DIM,
                format!("{} flexing · {} follow · {} ride", active_wings.len(), m.flex_followers.len(), m.flex_rides.len()),
            );
            for (wi, &pi) in active_wings.iter().take(6).enumerate() {
                let sp = &m.flex_specs[pi];
                let st = &flex_states[pi];
                let h_cm = st.q[0] * 100.0;
                let col = if st.strain > 1.0 {
                    BAD
                } else if st.strain > 0.7 {
                    WARN
                } else {
                    DIM
                };
                ui.text_colored(col, format!("W{wi} {:.1}m: {:+.0}cm ({:.0}%)", sp.visual_span.max(sp.span), h_cm, st.strain * 100.0));
            }
        }
        ui.dummy([0.0, 4.0]);
    }

    /// Publish live workbench bending, and the connections for the workbench pre-UI pass.
    pub(super) fn update_workbench_flex(&mut self) {
        if !self.flex_bench_live || !editor::editor_active() {
            self.clear_workbench_flex();
            return;
        }
        let Some(m) = self.model.clone() else {
            self.clear_workbench_flex();
            return;
        };
        let stiff = self.des.flex_stiffness();
        let key = (Arc::as_ptr(&m) as usize, self.flex_load_g.to_bits(), (stiff as f32).to_bits(), self.mech_posed);
        let need_pub = self.flex_pub_key != Some(key);
        if !self.flex_show_conn {
            set_flex_overlay(None);
            if !need_pub {
                return;
            }
        }
        let states = m.flex_static_states(self.flex_load_g as f64, stiff);
        let lbs = m.workbench_live_bodies();
        if need_pub {
            self.flex_pub_key = Some(key);
            let mut h = std::collections::hash_map::DefaultHasher::new();
            std::hash::Hash::hash(&key, &mut h);
            let pub_key = std::hash::Hasher::finish(&h).max(1);
            let geom_key = (Arc::as_ptr(&m) as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ u64::from(self.mech_posed);
            let bodies = m.flex_visual_bodies(&lbs, &states, geom_key);
            *crate::flex::WORKBENCH_FLEX.lock().unwrap_or_else(|p| p.into_inner()) = Some((pub_key, bodies));
        }
        if self.flex_show_conn {
            set_flex_overlay(Some((m, states, lbs)));
        }
    }
}

/// Inverse of an orthonormal `Pose` (maps posed aero coords back to body-local aero coords).
fn pose_inv_apply(t: &crate::pose::Pose, p: V3) -> V3 {
    let d = p - t.trans;
    let c0 = crate::math::v3(t.rot[0].x, t.rot[1].x, t.rot[2].x);
    let c1 = crate::math::v3(t.rot[0].y, t.rot[1].y, t.rot[2].y);
    let c2 = crate::math::v3(t.rot[0].z, t.rot[1].z, t.rot[2].z);
    crate::math::v3(c0.dot(d), c1.dot(d), c2.dot(d))
}

/// Deform a copy of `faces` (already in posed aero space) under `states` for the F7 3D preview.
pub(super) fn deform_preview_faces(m: &Model, faces: &[Face], states: &[WingFlexState], lbs: &[LiveBody]) -> Vec<Face> {
    faces
        .iter()
        .map(|f| {
            let body = m.comps[f.comp as usize].body as usize;
            let p_idx = face_panel(m, f);
            let pose = m.poses.get(body);
            let poly: Vec<V3> = f
                .poly
                .iter()
                .map(|&p_posed| {
                    let p_local = pose.map_or(p_posed, |t| pose_inv_apply(t, p_posed));
                    m.deform_preview_point(body, p_idx, p_local, states, lbs)
                })
                .collect();
            let normal = if poly.len() >= 3 {
                let n = (poly[1] - poly[0]).cross(poly[2] - poly[0]).norm();
                if n.len() > 1e-6 {
                    if n.dot(f.normal) < 0.0 { -n } else { n }
                } else {
                    f.normal
                }
            } else {
                f.normal
            };
            Face { poly, normal, comp: f.comp, cell: f.cell, moving: f.moving }
        })
        .collect()
}

/// Draw wing-flex elastic axes (cyan), unbent ghost axes (white), continuous followers (green),
/// and rigid riders (orange) onto `dl` using `project(aero_point) -> Option<screen_px>`.
pub(super) fn draw_flex_overlay<D: Draw2d>(
    dl: &mut D,
    project: &dyn Fn(V3) -> Option<[f32; 2]>,
    m: &Model,
    states: &[WingFlexState],
    lbs: &[LiveBody],
    show_labels: bool,
) {
    let outline = [0.0, 0.0, 0.0, 0.8];
    let cyan = [0.15, 0.90, 1.0, 1.0];
    let ghost = [1.0, 1.0, 1.0, 0.40];
    let green = [0.25, 0.95, 0.45, 0.95];
    let orange = [1.0, 0.60, 0.15, 0.95];
    let stroke = |dl: &mut D, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32| {
        dl.line(a, b, outline, thick + 2.5);
        dl.line(a, b, col, thick);
    };
    let ea_point_local = |spec: &crate::physics::flex::WingFlexSpec, eta: f64| -> V3 {
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let s_rel = eta * vspan;
        let s = spec.s_root + s_rel;
        let u = spec.ea_u - s_rel * spec.ea_sweep;
        spec.e_s * s + spec.e_u * u + spec.e_n * spec.n_mid
    };
    let panel_body = |pi: usize| m.panel_body(&m.panels[pi]);

    let mut wing_num = std::collections::HashMap::new();
    for (i, spec) in m.flex_specs.iter().enumerate() {
        if spec.active {
            let id = wing_num.len();
            wing_num.insert(i, id);
        }
    }

    for (&pi, &wi) in &wing_num {
        let spec = &m.flex_specs[pi];
        let st = &states[pi];
        let pb = panel_body(pi);
        let total_h = st.q[0];
        let pose_apply = |p: V3| m.poses.get(pb).map_or(p, |t| t.apply(p));
        let root_p = pose_apply(ea_point_local(spec, 0.0));
        let tip_unbent = pose_apply(ea_point_local(spec, 1.0));
        let tip_bent = m.deform_preview_point(pb, Some(pi), ea_point_local(spec, 1.0), states, lbs);

        if total_h.abs() > 0.01 {
            if let (Some(a), Some(b)) = (project(root_p), project(tip_unbent)) {
                dl.line(a, b, ghost, 1.5);
            }
            if let (Some(a), Some(b)) = (project(tip_unbent), project(tip_bent)) {
                dl.line(a, b, [0.95, 0.95, 0.4, 0.75], 1.5);
            }
        }

        let mut prev = project(root_p);
        for step in 1..=16 {
            let eta = step as f64 / 16.0;
            let p_def = m.deform_preview_point(pb, Some(pi), ea_point_local(spec, eta), states, lbs);
            let cur = project(p_def);
            if let (Some(a), Some(b)) = (prev, cur) {
                stroke(dl, a, b, cyan, 3.0);
            }
            prev = cur;
        }
        if let Some(s) = project(root_p) {
            dl.rect_filled([s[0] - 4.5, s[1] - 4.5], [s[0] + 4.5, s[1] + 4.5], outline);
            dl.rect_filled([s[0] - 3.0, s[1] - 3.0], [s[0] + 3.0, s[1] + 3.0], [1.0, 1.0, 1.0, 1.0]);
        }
        if let Some(s) = project(tip_bent) {
            dl.circle_filled(s, 5.5, outline);
            dl.circle_filled(s, 4.0, cyan);
            if show_labels {
                let lbl = if total_h.abs() > 0.005 {
                    format!("W{wi} {:+.0}cm", total_h * 100.0)
                } else {
                    format!("W{wi}")
                };
                dl.text([s[0] + 8.0, s[1] - 7.0], outline, &lbl);
                dl.text([s[0] + 7.0, s[1] - 8.0], cyan, &lbl);
            }
        }
    }

    for fl in &m.flex_followers {
        let Some(spec) = m.flex_specs.get(fl.parent_panel).filter(|s| s.active) else { continue };
        let Some(cp) = m.panels.get(fl.child_panel) else { continue };
        let c_local = m.poses.get(fl.child_body).map_or(cp.centroid, |t| pose_inv_apply(t, cp.centroid));
        let c_def = m.deform_preview_point(fl.child_body, Some(fl.child_panel), c_local, states, lbs);
        let c_in_parent = if fl.child_body == fl.parent_body {
            c_local
        } else if let (Some(lb_p), Some(lb_c)) = (lbs.get(fl.parent_body), lbs.get(fl.child_body)) {
            let w = lb_c.to_world(c_local);
            let g = lb_p.world_to_grid(w);
            crate::math::v3(g.z, g.x, -g.y)
        } else {
            c_local
        };
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let eta = ((c_in_parent.dot(spec.e_s) - spec.s_root) / vspan).clamp(0.0, 1.0);
        let spar_def = m.deform_preview_point(fl.parent_body, Some(fl.parent_panel), ea_point_local(spec, eta), states, lbs);
        if let (Some(a), Some(b)) = (project(spar_def), project(c_def)) {
            stroke(dl, a, b, green, 2.0);
            dl.circle_filled(b, 5.0, outline);
            dl.circle_filled(b, 3.5, green);
            if fl.whole_body {
                dl.circle_stroke(b, 6.5, green, 1.5);
            }
        }
    }

    for r in &m.flex_rides {
        let Some(spec) = m.flex_specs.get(r.parent_panel).filter(|s| s.active) else { continue };
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let eta = ((r.anchor_aero.dot(spec.e_s) - spec.s_root) / vspan).clamp(0.0, 1.0);
        let spar_def = m.deform_preview_point(r.parent_body, Some(r.parent_panel), ea_point_local(spec, eta), states, lbs);
        let anchor_def = m.deform_preview_point(r.parent_body, Some(r.parent_panel), r.anchor_aero, states, lbs);
        let (sum, cnt) = m
            .comps
            .iter()
            .filter(|c| c.body as usize == r.child_body)
            .fold((V3::ZERO, 0usize), |(s, n), c| (s + crate::physics::body::aero_pos(c.pos), n + 1));
        if cnt == 0 {
            continue;
        }
        let child_center = m.deform_preview_point(r.child_body, None, sum * (1.0 / cnt as f64), states, lbs);
        if let (Some(s_pt), Some(a_pt)) = (project(spar_def), project(anchor_def)) {
            stroke(dl, s_pt, a_pt, orange, 2.0);
            dl.circle_filled(a_pt, 4.5, outline);
            dl.circle_filled(a_pt, 3.0, orange);
            if let Some(c_pt) = project(child_center) {
                stroke(dl, a_pt, c_pt, orange, 2.0);
                dl.circle_stroke(c_pt, 6.0, outline, 3.5);
                dl.circle_stroke(c_pt, 6.0, orange, 2.0);
            }
        }
    }
}

/// Human-readable wing-flex role summary for the hovered part/panel in the F7 Wings tab.
pub(super) fn flex_role_summary(m: &Model, body: usize, panel_opt: Option<usize>, states: &[WingFlexState]) -> (String, [f32; 4]) {
    let wing_num = |target_pi: usize| -> usize { (0..target_pi).filter(|&i| m.flex_specs[i].active).count() };
    if let Some(pi) = panel_opt {
        if let Some(spec) = m.flex_specs.get(pi).filter(|s| s.active) {
            let st = &states[pi];
            let wi = wing_num(pi);
            return (
                format!(
                    "Flex: Primary wing W{wi}  span {:.2} m  tip {:+.1} cm  twist {:+.1}°  strain {:.0}%",
                    spec.visual_span.max(spec.span),
                    st.q[0] * 100.0,
                    st.q[1].to_degrees(),
                    st.strain * 100.0
                ),
                [0.15, 0.90, 1.0, 1.0],
            );
        }
        if let Some(fl) = m.flex_followers.iter().find(|fl| fl.child_panel == pi) {
            let wi = wing_num(fl.parent_panel);
            let kind = if fl.whole_body { "outboard wingtip sub-grid" } else { "control surface / wing strip" };
            return (format!("Flex: Continuous follower of W{wi} ({kind})"), [0.25, 0.95, 0.45, 1.0]);
        }
    }
    if let Some(fl) = m.flex_followers.iter().find(|fl| fl.whole_body && fl.child_body == body) {
        let wi = wing_num(fl.parent_panel);
        return (format!("Flex: Continuous follower of W{wi} (whole-body wingtip)"), [0.25, 0.95, 0.45, 1.0]);
    }
    if let Some(r) = m.flex_rides.iter().find(|r| r.child_body == body) {
        let wi = wing_num(r.parent_panel);
        let spec = &m.flex_specs[r.parent_panel];
        let eta = ((r.anchor_aero.dot(spec.e_s) - spec.s_root) / spec.visual_span.max(spec.span).max(0.25)).clamp(0.0, 1.0);
        return (format!("Flex: Rigid rider on W{wi} (anchor η = {eta:.2})"), [1.0, 0.60, 0.15, 1.0]);
    }
    ("Flex: Rigid (not attached to a flexing wing)".into(), DIM)
}
