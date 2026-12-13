//! Workbench wing tools, voxel view, picking, hover preview, and vehicle painting.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

use hudhook::imgui::{self, MouseButton, Ui};

use super::analysis::{left_pane, right_pane};
use super::flex::{deform_preview_faces, draw_flex_overlay, flex_role_summary};
use super::{Overlay, PickCache, Press, SlowLog, Tool, VIEW_H, VIEW_W};
use crate::game::editor;
use crate::gui::view::{self, Face};
use crate::gui::widgets::*;
use crate::logging::log_line;
use crate::math::V3;
use crate::physics::model::{Designations, Model};
use crate::physics::wing::{Role, AEROFOILS};
use crate::voxel::{EMPTY, INTERIOR};

/// The hover preview as the workbench pre-UI pass draws it.
struct HoverOverlaySnap {
    faces: Arc<Vec<Face>>,
    /// Faces of the wing chosen by Merge wings' first click.
    chosen: Vec<usize>,
    /// Faces a press here would change, lit with `tint`.
    hover: Vec<usize>,
    tint: [f32; 4],
    /// Text beside the cursor, and where.
    hint: Option<(String, [f32; 2])>,
}

static HOVER_OVERLAY: Mutex<Option<HoverOverlaySnap>> = Mutex::new(None);

fn set_hover_overlay(v: Option<HoverOverlaySnap>) {
    *HOVER_OVERLAY.lock().unwrap_or_else(|p| p.into_inner()) = v;
}

/// The hover preview over the workbench vehicle, under the game's workbench UI.
pub(super) fn draw_hover_pre_ui(canvas: &mut stormworks_core::canvas2d::Canvas, size: [f32; 2]) {
    if !stormworks_core::toolbar::workbench_ui_clear() || stormworks_core::ui_pass::pause_open() {
        return;
    }
    let snap = HOVER_OVERLAY.lock().unwrap_or_else(|p| p.into_inner());
    let (Some(snap), Some(clip)) = (snap.as_ref(), *editor::WORLD_CLIP.lock().unwrap_or_else(|p| p.into_inner())) else {
        return;
    };
    let pr = view::Projection::from_clip(clip, size[0] as usize, size[1] as usize);
    for (i, tint) in snap.chosen.iter().map(|&i| (i, [1.0, 1.0, 1.0, 0.45])).chain(snap.hover.iter().map(|&i| (i, snap.tint))) {
        let Some(face) = snap.faces.get(i) else { continue };
        let pts: Vec<[f32; 2]> = face.poly.iter().map(|p| pr.project(*p)).filter(|q| q.2 > 0.05).map(|q| [q.0 as f32, q.1 as f32]).collect();
        if pts.len() == face.poly.len() && pts.len() >= 3 {
            canvas.convex_poly_filled(&pts, tint);
        }
    }
    if let Some((text, at)) = &snap.hint {
        canvas.text([at[0] + 1.0, at[1] + 1.0], [0.0, 0.0, 0.0, 0.9], text);
        canvas.text(*at, [1.0, 1.0, 1.0, 0.95], text);
    }
}

impl Overlay {
    /// The game's "Aero wings" toolbar mode: paint on, a small tool window, clicks on the vehicle
    /// applied with the current tool.
    pub(super) fn bench_mode(&mut self, ui: &Ui) {
        let on = crate::gui::toolbar::active();
        let live_flex = self.flex_bench_live && editor::editor_active();
        editor::PICK_WANTED.store(on || live_flex, Ordering::Relaxed);
        if on != self.bench {
            self.bench = on;
            // The workbench paint is on exactly while the Aero wings mode is.
            self.set_world(on);
            if on {
                let _ = crate::gui::toolbar::take_click(); // a press from before the mode
            } else if !live_flex {
                // The model's poll (`pump_model`) stops with the mode: the pose goes now.
                let _ = crate::game::mechlink::show_pose(false);
            }
        }
        if !on {
            set_hover_overlay(None);
            crate::gui::toolbar::RESET_REQ.store(false, Ordering::Relaxed);
            crate::gui::toolbar::DETECT_REQ.store(false, Ordering::Relaxed);
            self.stroke = None;
            return;
        }
        // Tool, role and aerofoil come from the game-style side shelves.
        let tool = [Tool::Wing, Tool::Role, Tool::Foil][crate::gui::toolbar::TOOL.load(Ordering::Relaxed).min(2)];
        if tool != self.tool {
            self.tool = tool;
            self.view_dirty = true;
        }
        self.role_pick = crate::gui::toolbar::ROLE.load(Ordering::Relaxed).min(4);
        self.foil_pick = crate::gui::toolbar::foil().min(AEROFOILS.len() - 1);
        crate::gui::toolbar::CAN_UNDO.store(!self.undo.is_empty(), Ordering::Relaxed);
        crate::gui::toolbar::CAN_REDO.store(!self.redo.is_empty(), Ordering::Relaxed);
        for _ in 0..crate::gui::toolbar::UNDO_REQ.swap(0, Ordering::Relaxed) {
            self.undo_designation();
        }
        for _ in 0..crate::gui::toolbar::REDO_REQ.swap(0, Ordering::Relaxed) {
            self.redo_designation();
        }
        if crate::gui::toolbar::RESET_REQ.swap(false, Ordering::Relaxed) {
            self.reset_designations();
        }
        if crate::gui::toolbar::RESET_ASKING.load(Ordering::Relaxed) {
            set_hover_overlay(None);
            let _ = crate::gui::toolbar::take_click(); // clicks belong to the game's confirm screen
            return;
        }
        let Some(m) = self.model.clone() else {
            set_hover_overlay(None);
            let _ = crate::gui::toolbar::take_click();
            return;
        };
        // Workbench Pose (toolbar): sub-grids are shown moved, so nothing is marked meanwhile.
        if crate::gui::toolbar::POSE_ON.load(Ordering::Relaxed) {
            if crate::gui::toolbar::take_click().is_some() {
                self.status = "Workbench Pose is on: turn it off to mark".into();
            }
            crate::gui::toolbar::DETECT_REQ.store(false, Ordering::Relaxed);
            (self.stroke, self.merge_from, self.hover_key) = (None, None, None);
            self.hover_faces.clear();
            set_hover_overlay(None);
            return;
        }
        if self.tool != Tool::Wing || crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed) != 2 {
            self.merge_from = None;
        }
        if crate::gui::toolbar::DETECT_REQ.swap(false, Ordering::Relaxed) {
            self.detect(&m);
        }
        self.stroke_step(ui, &m);
        self.hover_preview(ui, &m);
        if let Some(at) = crate::gui::toolbar::take_click() {
            let io = ui.io();
            let clip = editor::WORLD_CLIP.lock().map(|c| c.is_some()).unwrap_or(false);
            self.stroke_start = self.des.clone();
            let pick = self.pick_world(at, io.display_size, true);
            let (cell, comp) = pick.and_then(|f| self.faces.get(f)).map_or((usize::MAX, u32::MAX), |f| (f.cell, f.comp));
            log_line(&format!(
                "bench pick at {at:?}: camera {} face {pick:?} cell {cell} comp {comp} tool {:?}",
                if clip { "ok" } else { "MISSING" },
                self.tool
            ));
            match pick {
                Some(face) => {
                    let mode = crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed);
                    let shift = crate::settings::WING_SELECT_KEY.down(ui) && mode < 2;
                    self.apply_tool(&m, face, crate::settings::WING_PICK_KEY.down(ui) && mode != 2, shift)
                }
                // Off the vehicle: the wing selection goes.
                None if self.tool == Tool::Wing && crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed) < 2 => {
                    (self.selected, self.target, self.sel_pos, self.hover_key) = (false, 0, None, None);
                    self.status = "no wing selected".into();
                    self.view_dirty = true;
                }
                None => self.status = "no block under the cursor".into(),
            }
        }
    }

    /// Publish the workbench paint (voxel colours per body) when the model or colouring changed.
    pub(super) fn publish_paint(&mut self) {
        let _slow = SlowLog("paint publish", std::time::Instant::now());
        let Some(m) = self.model.clone() else { return };
        let key = (Arc::as_ptr(&m) as usize, self.tool.colours(), self.des.wings.len() + self.des.splits.len(), self.target, self.selected, self.sel_pos);
        if self.paint_key == Some(key) {
            return;
        }
        self.paint_key = Some(key);
        self.sel_wing = self.selected_wing(&m);
        let g = &m.grid;
        let mut per_body: Vec<crate::paint::VoxelColours> = Vec::new();
        for cell in 0..g.owner.len() {
            let o = g.owner[cell];
            let Some(col) = self.cell_color(&m, cell, self.tool.colours()) else {
                continue;
            };
            let b = if o != EMPTY && o != INTERIOR {
                m.comps[o as usize].body as usize
            } else {
                continue;
            };
            if per_body.len() <= b {
                per_body.resize_with(b + 1, Default::default);
            }
            per_body[b].insert(g.cell(cell), crate::paint::rgba(col));
        }
        // The other parts' cells of a painted body, as colour 0 (`voxel::colour_runs`).
        for cell in 0..g.owner.len() {
            let o = g.owner[cell];
            if o == EMPTY || o == INTERIOR {
                continue;
            }
            if let Some(v) = per_body.get_mut(m.comps[o as usize].body as usize).filter(|v| !v.is_empty()) {
                v.entry(g.cell(cell)).or_insert(0);
            }
        }
        let mut h = std::collections::hash_map::DefaultHasher::new();
        std::hash::Hash::hash(&key, &mut h);
        let key = std::hash::Hasher::finish(&h);
        // Moving meshes drawn outside the voxel paint (missile fins, control surfaces): by part.
        let tints: Vec<([i32; 3], u32)> = m
            .comps
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let col = match m.fin_of.get(&(i as u32)) {
                    Some(&(p, _)) => self.panel_color(&m, p, self.tool.colours()),
                    None => g.index(c.pos).filter(|&k| g.owner[k] == i as u32).and_then(|k| self.cell_color(&m, k, self.tool.colours()))?,
                };
                Some((c.pos, crate::paint::rgba(col)))
            })
            .collect();
        *editor::PAINT.lock().unwrap_or_else(|p| p.into_inner()) = Some((key, per_body.into_iter().map(Arc::new).collect(), Arc::new(tints)));
    }


    /// Face of the workbench vehicle under a view point (normalised, x right, y down, -1..1),
    /// through the editor camera: a CPU id render at half resolution, kept while the camera and
    /// the model stay. Without `now` (the hover preview) a moved camera is not rendered until it
    /// has stood still for a moment, so moving the view costs nothing. A moment, not a frame: the
    /// game moves the camera per tick, so frames in between repeat the last view.
    fn pick_world(&mut self, at: [f32; 2], display: [f32; 2], now: bool) -> Option<usize> {
        let clip = (*editor::WORLD_CLIP.lock().unwrap_or_else(|p| p.into_inner()))?;
        let (w, h) = (((display[0] / 2.0) as usize).max(16), ((display[1] / 2.0) as usize).max(16));
        let key = (Arc::as_ptr(&self.faces) as usize, clip.map(f64::to_bits), w, h);
        if self.pick_clip.is_none_or(|c| c.0 != clip) {
            self.pick_clip = Some((clip, std::time::Instant::now()));
        }
        let settled = self.pick_clip.is_some_and(|c| c.1.elapsed().as_millis() >= 200);
        if self.pick.as_ref().is_none_or(|p| p.key != key) {
            // A click or drag (the camera moving, the model rebuilt per block): only the face under
            // the point, not a whole id render per frame (that one made drag painting while
            // turning the view crawl). The hover preview keeps the render, for `visible`.
            if now {
                let (dw, dh) = (display[0].max(1.0) as f64, display[1].max(1.0) as f64);
                let pr = view::Projection::from_clip(clip, dw as usize, dh as usize);
                return view::pick_point(&self.faces, &pr, (at[0] as f64 + 1.0) * 0.5 * dw, (at[1] as f64 + 1.0) * 0.5 * dh);
            }
            if !settled {
                return None;
            }
            // The hover preview's render (50-100 ms in game) runs on a worker, one at a time;
            // the hover shows once it is done.
            match &self.pick_job {
                Some((k, out)) => {
                    let Some(done) = out.lock().ok().and_then(|mut o| o.take()) else { return None };
                    let fits = *k == key;
                    self.pick = Some(done);
                    self.pick_job = None;
                    if !fits {
                        return None;
                    }
                }
                None => {
                    let (faces, out) = (self.faces.clone(), Arc::new(Mutex::new(None)));
                    self.pick_job = Some((key, out.clone()));
                    std::thread::spawn(move || {
                        let img = view::render_with(&faces, &|_| [0, 0, 0], &view::Projection::from_clip(clip, w, h), w, h, [0; 4]);
                        let mut visible = vec![false; faces.len()];
                        img.id.iter().filter(|&&id| id != 0).for_each(|&id| visible[id as usize - 1] = true);
                        if let Ok(mut o) = out.lock() {
                            *o = Some(PickCache { key, id: img.id, visible });
                        }
                    });
                    return None;
                }
            }
        }
        let (fx, fy) = ((at[0] + 1.0) * 0.5 * w as f32, (at[1] + 1.0) * 0.5 * h as f32);
        if !(0.0..w as f32).contains(&fx) || !(0.0..h as f32).contains(&fy) {
            return None;
        }
        self.pick.as_ref()?.id.get(fy as usize * w + fx as usize).filter(|&&id| id != 0).map(|&id| id as usize - 1)
    }

    pub(super) fn tab_voxels(&mut self, ui: &Ui, m: &Arc<Model>) {
        let stiff = self.des.flex_stiffness();
        let flex_states = m.flex_static_states(self.flex_load_g as f64, stiff);
        let lbs = m.workbench_live_bodies();
        let active_wings: Vec<usize> = (0..m.panels.len()).filter(|&i| m.flex_specs[i].active).collect();

        if let Some(_c) = left_pane(ui) {
            self.draw_wing_flex_controls(ui, m, &flex_states, &active_wings);
            heading(ui, "Colours");
            for (name, c) in [
                ("Body", [150u8, 150, 150]),
                ("Wing", [90, 150, 230]),
                ("Pitch", [240, 140, 40]),
                ("Roll", [220, 70, 220]),
                ("Yaw", [70, 210, 90]),
                ("Flap", [230, 220, 60]),
                ("Marked, no panel", [40, 60, 150]),
            ] {
                swatch(ui, rgb(c), name);
            }
            ui.dummy([0.0, 6.0]);
            if ui.button_with_size("Reset view", [-1.0, 0.0]) {
                self.frame_camera(m);
                self.view_dirty = true;
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        let avail = ui.content_region_avail();
        let aspect = VIEW_H as f32 / VIEW_W as f32;
        let w = avail[0].min((avail[1] - 54.0) / aspect).max(200.0);
        let size = [w, w * aspect];
        let origin = ui.cursor_screen_pos();
        if let Some(tex) = self.tex {
            imgui::Image::new(tex, size).build(ui);
            ui.set_cursor_screen_pos(origin);
        }
        // An Image is not an item that takes the mouse, so a drag on it moved the window:
        // an invisible button over it claims clicks and drags.
        ui.invisible_button("##view_input", size);
        let hovered = ui.is_item_hovered();
        let io = ui.io();
        let to_px = |p: [f32; 2]| {
            let x = (p[0] - origin[0]) / size[0] * VIEW_W as f32;
            let y = (p[1] - origin[1]) / size[1] * VIEW_H as f32;
            (x >= 0.0 && y >= 0.0 && x < VIEW_W as f32 && y < VIEW_H as f32).then_some((x as usize, y as usize))
        };
        if hovered {
            let d = io.mouse_delta;
            if ui.is_mouse_dragging(MouseButton::Left) && (d[0] != 0.0 || d[1] != 0.0) {
                self.cam.yaw += d[0] as f64 * 0.01;
                self.cam.pitch = (self.cam.pitch + d[1] as f64 * 0.01).clamp(-1.55, 1.55);
                self.view_dirty = true;
            }
            if ui.is_mouse_dragging(MouseButton::Right) && (d[0] != 0.0 || d[1] != 0.0) {
                let pr = self.cam.projection(VIEW_W, VIEW_H);
                let k = self.cam.dist * 0.0016;
                let (r, u) = pr.axes();
                self.cam.target = self.cam.target - r * (d[0] as f64 * k) + u * (d[1] as f64 * k);
                self.view_dirty = true;
            }
            if io.mouse_wheel != 0.0 {
                self.cam.dist = (self.cam.dist * (1.0 - io.mouse_wheel as f64 * 0.1)).clamp(1.0, 2000.0);
                self.view_dirty = true;
            }
            let hover = to_px(io.mouse_pos).and_then(|(x, y)| self.img.as_ref().map(|i| i.id[y * i.w + x])).filter(|&id| id != 0).map(|id| id as usize - 1);
            if hover != self.hover_face {
                self.hover_face = hover;
                self.view_dirty = true;
            }
        } else if self.hover_face.is_some() {
            self.hover_face = None;
            self.view_dirty = true;
        }

        // Markers: CoM (yellow), aerodynamic centre (cyan), and optional wing-flex connection overlay.
        let pr = self.cam.projection(VIEW_W, VIEW_H);
        let mut dl = ui.get_window_draw_list();
        let proj_f7 = |p: V3| -> Option<[f32; 2]> {
            let (x, y, z) = pr.project(p);
            (z > 0.0).then_some([origin[0] + x as f32 / VIEW_W as f32 * size[0], origin[1] + y as f32 / VIEW_H as f32 * size[1]])
        };
        if self.flex_show_conn {
            draw_flex_overlay(&mut dl, &proj_f7, m, &flex_states, &lbs, true);
        }
        let marker = |p: V3, col: [f32; 4], label: &str| {
            if let Some(s) = proj_f7(p) {
                dl.add_circle(s, 6.0, col).filled(true).build();
                dl.add_circle(s, 6.0, [0.0, 0.0, 0.0, 1.0]).build();
                dl.add_text([s[0] + 8.0, s[1] - 7.0], col, label);
            }
        };
        marker(m.com, [1.0, 0.9, 0.1, 1.0], "CoM");
        if let Some(np) = m.neutral_point(0.2, 0.0) {
            marker(np, [0.2, 0.9, 1.0, 1.0], "CoL");
        }
        drop(dl);

        // Hovered part.
        if let Some(f) = self.hover_face.and_then(|f| self.faces.get(f)) {
            let c = &m.comps[f.comp as usize];
            let body = c.body as usize;
            let p_idx = face_panel(m, f);
            ui.text(format!("{}  {}, {}, {}  body {}", c.def, c.pos[0], c.pos[1], c.pos[2], c.body));
            if let Some(p) = p_idx.and_then(|p| m.panels.get(p)) {
                ui.text_colored(
                    DIM,
                    format!(
                        "Panel  area {:.2} m²  semispan {:.2} m  MAC {:.2} m  AR {:.2}  taper {:.2}  sweep {:.0}°  {}  {}",
                        p.area,
                        p.b,
                        p.mac,
                        p.ar,
                        p.taper,
                        p.tan_sweep.atan().to_degrees(),
                        p.role.name(),
                        AEROFOILS[p.foil.min(AEROFOILS.len() - 1)].name
                    ),
                );
            }
            let flex_note = flex_role_summary(m, body, p_idx, &flex_states);
            ui.text_colored(flex_note.1, flex_note.0);
        }
    }

    /// A press on `face`. `ctrl`: Ctrl is held in Mark blocks or Fill body (the blocks go to a new
    /// wing) or in the Eraser (the whole wing goes).
    /// `shift`: Shift is held in Mark blocks or Fill body, so a click selects the wing under it.
    fn apply_tool(&mut self, m: &Arc<Model>, face: usize, ctrl: bool, shift: bool) {
        let faces = self.faces.clone();
        let Some(f) = faces.get(face) else {
            return;
        };
        let comp = &m.comps[f.comp as usize];
        let before = self.des.clone();
        self.stroke = None;
        match self.tool {
            Tool::Inspect => return,
            Tool::Wing => match crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed) {
                // Fill body: every block of the clicked body, however thick (a flying wing).
                1 => {
                    let body: Vec<[i32; 3]> = m.comps.iter().filter(|c| c.body == comp.body).map(|c| c.pos).collect();
                    match self.press(m, f, ctrl, shift) {
                        Press::Mark(n) => {
                            self.marking(n, comp.pos);
                            self.paint_wing(m, &body);
                        }
                        Press::Select(n) => return self.select(n, comp.pos),
                        Press::Nothing => return self.status = NO_WING.into(),
                        Press::NotWing => return self.status = "that block is not part of a wing".into(),
                    }
                }
                // Merge wings: the first click chooses a wing, the second wing clicked joins it.
                2 => {
                    let wing = wing_blocks(m, f);
                    if wing.is_empty() {
                        self.status = "that block is not part of a wing".into();
                        return;
                    }
                    let Some((first, body)) = self.merge_from.take() else {
                        self.merge_from = Some((wing.into_iter().collect(), comp.body));
                        return;
                    };
                    if first.contains(&comp.pos) {
                        return; // the chosen wing again: un-chosen
                    }
                    let mut n = first.iter().find_map(|p| self.des.splits.get(p).copied()).unwrap_or(0);
                    // Plain wings on different bodies stay apart (a fixed sub-grid wingtip): only
                    // a wing number joins them, so both get a new one.
                    if n == 0 && body != comp.body {
                        n = self.des.splits.values().max().copied().unwrap_or(0) + 1;
                        for p in &first {
                            self.des.wings.insert(*p);
                            self.des.splits.insert(*p, n);
                        }
                    }
                    let target = std::mem::replace(&mut self.target, n);
                    self.paint_wing(m, &wing);
                    self.target = if target == 0 { 0 } else { n };
                }
                // Eraser: the blocks dragged over leave their wing (Ctrl: the clicked wing goes).
                3 => {
                    if ctrl {
                        let wing = erase_wing(m, f, &self.des);
                        for p in &wing {
                            self.des.wings.remove(p);
                            self.des.splits.remove(p);
                        }
                    } else {
                        self.stroke = Some((false, f.comp));
                        self.stroke_block(m, comp.pos, false);
                    }
                }
                // Mark blocks: marks into the selected wing (Ctrl: a new one); the drag goes on
                // in `stroke_step`, into the same wing.
                _ => match self.press(m, f, ctrl, shift) {
                    Press::Mark(n) => {
                        self.marking(n, comp.pos);
                        self.stroke = Some((true, f.comp));
                        self.stroke_block(m, comp.pos, true);
                    }
                    Press::Select(n) => return self.select(n, comp.pos),
                    Press::Nothing => return self.status = NO_WING.into(),
                    Press::NotWing => return self.status = "that block is not part of a wing".into(),
                },
            },
            Tool::Foil => {
                let Some(pi) = face_panel(m, f) else {
                    self.status = "that block is not part of a lifting panel".into();
                    return;
                };
                // The whole wing: its panels and the surfaces on it.
                let targets: Vec<usize> = (0..m.panels.len()).filter(|&j| m.wing_of[j] == m.wing_of[pi]).collect();
                for j in targets {
                    // One mark per panel: drop the old ones, then mark one of its blocks.
                    let owners: Vec<[i32; 3]> = match m.fin_comp[j] {
                        Some(c) => vec![m.comps[c as usize].pos],
                        None => m.panels[j].cells.iter().filter_map(|&c| m.comps.get(m.grid.owner[c] as usize)).map(|o| o.pos).collect(),
                    };
                    for pos in &owners {
                        self.des.foils.remove(pos);
                    }
                    let default = if m.fin_comp[j].is_some() { self.des.default_fin.unwrap_or(crate::physics::wing::FIN_DEFAULT) } else { self.des.default_foil };
                    if self.foil_pick != default {
                        let at = if j == pi { comp.pos } else { owners[0] };
                        self.des.foils.insert(at, self.foil_pick);
                    }
                }
            }
            Tool::Role => {
                let role = Role::ALL[self.role_pick.min(4)];
                // One entry per body (or per vanilla control surface): drop older ones first.
                let body = comp.body;
                let is_cs = self.kinds.get(&comp.def).is_some_and(|k| k.0);
                if is_cs {
                    self.des.roles.remove(&comp.pos);
                } else {
                    let same_body: Vec<[i32; 3]> = m.comps.iter().filter(|c| c.body == body).map(|c| c.pos).collect();
                    for p in same_body {
                        self.des.roles.remove(&p);
                    }
                }
                if role != Role::None {
                    self.des.roles.insert(comp.pos, role);
                    // A sub-grid with no wing blocks yet: all of it becomes the surface (marked,
                    // so the Wing tool can trim it).
                    if !is_cs {
                        if let Some(snap) = &self.snapshot {
                            let kinds = &self.kinds;
                            self.des.wings.extend(crate::physics::model::bare_role_blocks(&snap.comps, &self.des, &mut |k| kinds.get(k).copied().unwrap_or_default()));
                        }
                    }
                }
            }
        }
        self.commit(before);
    }

    /// Keep a change: one undo step (`before`), marks stored on the parts, model rebuilt.
    fn commit(&mut self, before: Designations) {
        if self.des != before {
            self.push_undo(before);
            self.designations_changed();
        }
    }


    /// One block of a drag: marked into the selected wing, or (Eraser) unmarked from any wing.
    fn stroke_block(&mut self, m: &Model, pos: [i32; 3], add: bool) {
        if add {
            self.paint_wing(m, &[pos]);
        } else {
            self.des.wings.remove(&pos);
            self.des.splits.remove(&pos);
        }
    }

    /// Drag painting: while the button stays down, each new block under the mouse gets what
    /// the press started (marking or unmarking). The whole drag is one undo step.
    fn stroke_step(&mut self, ui: &Ui, m: &Arc<Model>) {
        let Some((add, last)) = self.stroke else { return };
        let t0 = std::time::Instant::now();
        let _slow = SlowLog("drag paint step", t0);
        if !ui.io().mouse_down[0] || ui.io().want_capture_mouse || self.tool != Tool::Wing {
            self.stroke = None;
            return;
        }
        let Some(face) = crate::gui::toolbar::pointer().and_then(|at| self.pick_world(at, ui.io().display_size, true)) else { return };
        let Some(f) = self.faces.get(face).filter(|f| f.comp != last) else { return };
        let (comp, pos) = (f.comp, m.comps[f.comp as usize].pos);
        self.stroke = Some((add, comp));
        let before = self.des.clone();
        self.stroke_block(m, pos, add);
        if self.des != before {
            // The press already took the undo step, unless it changed nothing.
            if self.undo.last().is_none_or(|u| *u != self.stroke_start) {
                self.push_undo(self.stroke_start.clone());
            }
            self.designations_changed();
        }
    }

    /// What a press on `f` does in Mark blocks and Fill body. `new_wing` (Ctrl): mark into the
    /// next free wing number. `select` (Shift): select the wing under it. Else mark into the
    /// selected wing (over another wing's blocks too), if there is one.
    fn press(&self, m: &Model, f: &Face, new_wing: bool, select: bool) -> Press {
        let pos = m.comps[f.comp as usize].pos;
        if new_wing {
            Press::Mark(self.des.splits.values().max().copied().unwrap_or(0) + 1)
        } else if select {
            match self.des.wings.contains(&pos) {
                true => Press::Select(self.des.splits.get(&pos).copied().unwrap_or(0)),
                false => Press::NotWing,
            }
        } else if self.selected {
            Press::Mark(self.target)
        } else {
            Press::Nothing
        }
    }

    /// Wing `n` (with the block at `pos`) becomes the one marked into.
    fn select(&mut self, n: u32, pos: [i32; 3]) {
        (self.target, self.selected, self.sel_pos, self.hover_key) = (n, true, Some(pos), None);
        self.status = if n == 0 { "wing selected".into() } else { format!("wing {n} selected") };
        self.view_dirty = true;
    }

    /// A press marks into wing `n` from `pos`: a new wing (Ctrl) becomes the selected one.
    fn marking(&mut self, n: u32, pos: [i32; 3]) {
        if !self.selected || n != self.target {
            self.select(n, pos);
        } else if self.sel_pos.is_none_or(|p| !self.des.wings.contains(&p)) {
            self.sel_pos = Some(pos);
        }
    }

    /// The selected wing's `Model::wing_of`: the wing of the panel holding `sel_pos`.
    fn selected_wing(&self, m: &Model) -> Option<usize> {
        let pos = self.sel_pos.filter(|_| self.selected)?;
        (0..m.panels.len()).find(|&j| m.panels[j].cells.iter().any(|&c| m.comps.get(m.grid.owner[c] as usize).is_some_and(|o| o.pos == pos))).map(|j| m.wing_of[j])
    }

    /// The colour a wing takes: `n` and its `Model::wing_hue`.
    fn hue_of_wing(m: &Model, wing: usize) -> Option<usize> {
        (0..m.panels.len()).find(|&j| m.wing_of[j] == wing).map(|j| m.wing_hue[j])
    }

    /// Detect wings: `Model::detect`'s guesses added to the marks, as one undo step.
    fn detect(&mut self, m: &Model) {
        let before = self.des.clone();
        let found = match self.lib.lock() {
            Ok(mut lib) => m.detect(&self.des, &mut lib),
            Err(_) => return,
        };
        let (wings, roles) = (found.wings.len() - before.wings.len(), found.roles.len() - before.roles.len());
        self.des = found;
        self.commit(before);
        self.status = format!("detected {wings} wing blocks and {roles} control surface roles");
    }

    /// Blocks a press at `face` would change, for the hover preview.
    fn affected(&self, m: &Model, face: usize, ctrl: bool) -> std::collections::HashSet<[i32; 3]> {
        let Some(f) = self.faces.get(face) else { return Default::default() };
        let comp = &m.comps[f.comp as usize];
        let wing = || wing_blocks(m, f);
        let body = || m.comps.iter().filter(|c| c.body == comp.body).map(|c| c.pos).collect::<Vec<_>>();
        let out = match self.tool {
            Tool::Inspect => Vec::new(),
            Tool::Wing => match (crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed), self.hover_press) {
                (3, _) if ctrl => erase_wing(m, f, &self.des),
                (3, _) => vec![comp.pos].into_iter().filter(|p| self.des.wings.contains(p)).collect(),
                (_, Some(Press::Select(_))) | (2, _) => wing(),
                (_, Some(Press::Nothing | Press::NotWing)) => Vec::new(),
                (1, _) => body(),
                _ => vec![comp.pos],
            },
            Tool::Foil => wing(),
            Tool::Role if self.kinds.get(&comp.def).is_some_and(|k| k.0) => vec![comp.pos],
            Tool::Role => body(),
        };
        out.into_iter().collect()
    }

    /// Hover preview: the faces a press here would change, lit up over the vehicle.
    fn hover_preview(&mut self, ui: &Ui, m: &Arc<Model>) {
        let _slow = SlowLog("hover preview", std::time::Instant::now());
        // Nothing shows under the game's dialogs and pause menu.
        if !stormworks_core::toolbar::workbench_ui_clear() || stormworks_core::ui_pass::pause_open() {
            set_hover_overlay(None);
            return;
        }
        let io = ui.io();
        let mode = crate::gui::toolbar::WING_MODE.load(Ordering::Relaxed);
        let ctrl = crate::settings::WING_PICK_KEY.down(ui) && self.tool == Tool::Wing && mode != 2;
        let new_wing = ctrl && mode < 2;
        let select = crate::settings::WING_SELECT_KEY.down(ui) && self.tool == Tool::Wing && mode < 2;
        let face = if io.want_capture_mouse { None } else { crate::gui::toolbar::pointer().and_then(|at| self.pick_world(at, io.display_size, false)) };
        let key = face.map(|f| (f, self.tool, mode, (ctrl, select), Arc::as_ptr(m) as usize, self.des.wings.len() + self.des.splits.len()));
        if key != self.hover_key {
            self.hover_key = key;
            self.hover_press = face.and_then(|f| self.faces.get(f)).filter(|_| self.tool == Tool::Wing && mode < 2).map(|f| self.press(m, f, new_wing, select));
            let blocks = face.map(|f| self.affected(m, f, ctrl)).unwrap_or_default();
            let seen = &self.pick.as_ref().map(|p| &p.visible);
            self.hover_faces = (0..self.faces.len())
                .filter(|&i| seen.is_some_and(|v| v[i]) && blocks.contains(&m.comps[self.faces[i].comp as usize].pos))
                .take(6000)
                .collect();
        }
        // Marking shows in the colour of the wing the blocks will join, unmarking dark.
        let press = match self.stroke {
            Some((true, _)) => Some(Press::Mark(self.target)),
            _ => self.hover_press,
        };
        let erasing = self.tool == Tool::Wing && mode == 3;
        let tint = match press {
            _ if erasing => [0.0, 0.0, 0.0, 0.5],
            Some(Press::Mark(n)) => {
                // The selected wing's own colour; a new wing's first one.
                let hue = self.sel_wing.filter(|_| self.selected && n == self.target).and_then(|w| Self::hue_of_wing(m, w));
                let wing = wing_color(n, hue.unwrap_or(if n == 0 { 0 } else { n as usize - 1 })).map(|v| v as f32 / 255.0);
                [wing[0], wing[1], wing[2], 0.6]
            }
            _ => [1.0, 1.0, 1.0, 0.38],
        };
        // Beside the cursor, what a click does when it is not marking into the selected wing.
        let hint = match press.filter(|_| face.is_some() && self.stroke.is_none()) {
            Some(Press::Nothing) => Some("Shift + click a wing to select it, or Ctrl + click to start a new wing"),
            Some(Press::Select(_)) => Some("Select this wing"),
            Some(Press::NotWing) => Some("Not a wing block"),
            Some(Press::Mark(_)) if new_wing => Some("New wing"),
            _ => None,
        };
        let hint = hint.map(|text| (text.to_string(), [io.mouse_pos[0] + 18.0, io.mouse_pos[1] + 14.0]));
        // Merge wings: the wing chosen by the first click stays lit until the second.
        let seen = self.pick.as_ref().map(|p| &p.visible);
        let faces = &self.faces;
        let chosen: Vec<usize> = match &self.merge_from {
            Some((set, _)) => (0..faces.len()).filter(|&i| seen.is_some_and(|v| v[i]) && set.contains(&m.comps[faces[i].comp as usize].pos)).take(6000).collect(),
            None => Vec::new(),
        };
        set_hover_overlay(Some(HoverOverlaySnap { faces: self.faces.clone(), chosen, hover: self.hover_faces.clone(), tint, hint }));
    }

    /// Reset (confirmed on the game's dialog): every wing block, separate wing, role and aerofoil goes.
    fn reset_designations(&mut self) {
        let before = self.des.clone();
        let d = &mut self.des;
        (d.wings.clear(), d.splits.clear(), d.roles.clear(), d.foils.clear());
        (d.default_foil, d.default_fin, d.flex_stiffness, self.target, self.selected, self.sel_pos) = (0, None, None, 0, false, None);
        if self.des != before {
            self.push_undo(before);
            self.designations_changed();
        }
    }

    /// Mark blocks as wing blocks of the target wing. Blocks taken from another wing leave their
    /// aerofoil mark on a block that stays there, so that wing keeps its aerofoil.
    fn paint_wing(&mut self, m: &Model, add: &[[i32; 3]]) {
        let wing_no = |d: &Designations, p: &[i32; 3]| d.splits.get(p).copied().unwrap_or(0);
        let moved: std::collections::HashSet<[i32; 3]> =
            add.iter().copied().filter(|p| self.des.wings.contains(p) && wing_no(&self.des, p) != self.target).collect();
        for p in add {
            self.des.wings.insert(*p);
            if self.target == 0 {
                self.des.splits.remove(p);
            } else {
                self.des.splits.insert(*p, self.target);
            }
        }
        let pos_of = |c: usize| m.comps.get(m.grid.owner[c] as usize).map(|o| o.pos);
        for p in &moved {
            let Some(foil) = self.des.foils.remove(p) else { continue };
            // The old wing: the panels sharing a wing with the moved block's panel.
            let Some(pi) = (0..m.panels.len()).find(|&j| m.panels[j].cells.iter().any(|&c| pos_of(c) == Some(*p))) else { continue };
            let stay: Vec<[i32; 3]> = (0..m.panels.len())
                .filter(|&j| m.wing_of[j] == m.wing_of[pi])
                .flat_map(|j| m.panels[j].cells.iter().filter_map(|&c| pos_of(c)))
                .filter(|q| !moved.contains(q))
                .collect();
            if let Some(q) = stay.iter().find(|q| !self.des.foils.contains_key(*q)).filter(|_| !stay.iter().any(|q| self.des.foils.contains_key(q))) {
                self.des.foils.insert(*q, foil);
            }
        }
    }


    /// Wing colour of a grid cell (role, or aerofoil in the aerofoil tool); None for non-wing cells.
    fn cell_color(&self, m: &Model, cell: usize, colours: u8) -> Option<[u8; 3]> {
        let o = m.grid.owner[cell];
        match m.panel_of[cell] {
            // A missile part: its body is no wing; it stands for its fins only when they are not
            // separate solids (fins in its static mesh).
            usize::MAX if o != EMPTY && o != INTERIOR && m.fin_of.contains_key(&o) => m.fin_of.get(&o).filter(|f| !f.1).map(|f| self.panel_color(m, f.0, colours)),
            usize::MAX if o != EMPTY && o != INTERIOR && self.des.wings.contains(&m.comps[o as usize].pos) => Some([40, 60, 150]),
            usize::MAX => None,
            p => Some(self.panel_color(m, p, colours)),
        }
    }

    /// `colours`: see `Tool::colours`.
    fn panel_color(&self, m: &Model, p: usize, colours: u8) -> [u8; 3] {
        match colours {
            1 => FOIL_COLORS[m.panels[p].foil % FOIL_COLORS.len()],
            // Wing block tools: one colour per whole wing; the wing being painted into lighter.
            2 => {
                let n = m.separate.get(p).copied().unwrap_or(0);
                let c = wing_color(n, m.wing_hue.get(p).copied().unwrap_or(0));
                if self.sel_wing.is_some_and(|w| m.wing_of.get(p) == Some(&w)) { lighter(c) } else { c }
            }
            _ => view::role_color(m.panels[p].role),
        }
    }

    fn face_color(&self, m: &Model, face: usize, hover_comp: Option<u32>) -> [u8; 3] {
        let f = &self.faces[face];
        let mut c = view::face_color(m, &self.des, f);
        if hover_comp == Some(f.comp) {
            c = c.map(|v: u8| v.saturating_add(70));
        }
        c
    }

    pub(super) fn refresh_view(&mut self) {
        let Some(m) = self.model.clone() else { return };
        if !self.view_dirty || self.upload {
            return;
        }
        self.view_dirty = false;
        let hover_comp = self.hover_face.and_then(|f| self.faces.get(f)).map(|f| f.comp);
        let color = |face: usize| self.face_color(&m, face, hover_comp);
        let img = if self.flex_load_g.abs() > 1e-4 {
            let stiff = self.des.flex_stiffness();
            let states = m.flex_static_states(self.flex_load_g as f64, stiff);
            let lbs = m.workbench_live_bodies();
            let deformed = deform_preview_faces(&m, &self.faces, &states, &lbs);
            view::render(&deformed, &|i| color(i), &self.cam, VIEW_W, VIEW_H)
        } else {
            view::render(&self.faces, &|i| color(i), &self.cam, VIEW_W, VIEW_H)
        };
        self.img = Some(img);
        self.upload = true;
    }
}

const NO_WING: &str = "select a wing first: Shift + click a wing, or Ctrl + click to start a new one";

/// Eraser with Ctrl: the marked blocks of the wing under `f` (its panels' blocks, or the block
/// alone if it makes no panel), or nothing on an unmarked block.
fn erase_wing(m: &Model, f: &Face, des: &Designations) -> Vec<[i32; 3]> {
    let pos = m.comps[f.comp as usize].pos;
    if !des.wings.contains(&pos) {
        return Vec::new();
    }
    let mut wing: Vec<[i32; 3]> = wing_blocks(m, f).into_iter().filter(|p| des.wings.contains(p)).collect();
    if !wing.contains(&pos) {
        wing.push(pos);
    }
    wing
}

fn wing_blocks(m: &Model, f: &Face) -> Vec<[i32; 3]> {
    let Some(pi) = face_panel(m, f) else { return Vec::new() };
    let owners = |j: usize| m.panels[j].cells.iter().filter_map(|&c| m.comps.get(m.grid.owner[c] as usize)).map(|o| o.pos);
    (0..m.panels.len()).filter(|&j| m.wing_of[j] == m.wing_of[pi]).flat_map(owners).collect()
}

/// Lifting panel a view face belongs to: a missile fin's own solids (or, when its fins are not
/// separate solids, the whole part) pick the fin panel; other faces their cell's panel.
pub(super) fn face_panel(m: &Model, f: &view::Face) -> Option<usize> {
    if let Some(&(p, moving)) = m.fin_of.get(&f.comp) {
        if f.moving || !moving {
            return Some(p);
        }
    }
    m.panel_of.get(f.cell).copied().filter(|&p| p != usize::MAX)
}

/// Colour of a wing: a wing the player started (number `n` > 0) takes a red, pink or brown;
/// the plain ones (wings by not touching another) take teal and green shades. Neither palette
/// has a colour of the role view (`view::role_color`: blue, orange, magenta, green, yellow) or the
/// dark blue of marked blocks outside a panel, so a wing never reads as a control role; every
/// pair is at least about 16 apart in CIEDE2000. Every colour is well away from white and grey
/// (channels at least 50 apart, one at most 170, also when lit as the selected wing, `lighter`):
/// vehicles are white or light grey by default, and a pale wing colour vanished on them.
const MADE: [[u8; 3]; crate::physics::model::NUMBERED_HUES] = [[200, 30, 30], [250, 120, 150], [150, 90, 40], [190, 30, 110], [120, 30, 50]];
const PLAIN: [[u8; 3]; crate::physics::model::PLAIN_HUES] = [[20, 170, 170], [20, 110, 120], [120, 230, 230], [30, 140, 100]];

/// A wing's colour: wing number `n` (0 plain) and its colour index (`Model::wing_hue`).
fn wing_color(n: u32, hue: usize) -> [u8; 3] {
    match n {
        0 => PLAIN[hue % PLAIN.len()],
        _ => MADE[hue % MADE.len()],
    }
}

/// Panel colour per aerofoil (index into `AEROFOILS`) in the aerofoil tool.
const FOIL_COLORS: [[u8; 3]; 9] =
    [[90, 150, 230], [230, 120, 40], [80, 200, 90], [200, 80, 200], [230, 220, 60], [60, 210, 210], [150, 90, 40], [240, 90, 110], [120, 120, 255]];

/// The selected wing's colour: a little lighter, still clear of white.
fn lighter(c: [u8; 3]) -> [u8; 3] {
    // In u16: (255 - v) * 3 overflows a u8 below v = 170.
    c.map(|v| v + ((255 - v) as u16 * 3 / 10) as u8)
}
