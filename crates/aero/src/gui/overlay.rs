//! The workbench analysis window (F7), modelled on FAR's editor GUI: Sweep, Stability,
//! Simulation, Area rule, plus a voxel view where wings and control roles are designated,
//! propeller and rotor peaks, and settings.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock, Mutex};

use hudhook::imgui::{self, Condition, Context, Io, MouseButton, TableColumnFlags, TableColumnSetup, TableFlags, TableRowFlags, TextureId, Ui};
use hudhook::{ImguiRenderLoop, MessageFilter, RenderContext};

use crate::defs::Library;
use crate::game::editor::{self, Snapshot};
use crate::logging::log_line;
use crate::math::{xf_dir, xf_point, V3};
use crate::physics::model::{Coeffs, Cond, Designations, Model, Stability};
use crate::gui::widgets::*;
use crate::vehicle::Comp;
use crate::gui::view::{self, Camera, Face, Image};
use crate::voxel::{EMPTY, INTERIOR};
use crate::physics::wing::{Role, AEROFOILS};

const VIEW_W: usize = 760;
const VIEW_H: usize = 460;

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
const CURVE_COLORS: [[f32; 4]; 4] = [CL_COLOR, CM_COLOR, LD_COLOR, CD_COLOR];
const FLAPS: [&str; 4] = ["Up", "Climb", "Takeoff", "Landing"];

#[derive(Clone, Copy, PartialEq, Debug)]
enum Tool {
    Inspect,
    Wing,
    Role,
    Foil,
}

impl Tool {
    /// What the vehicle's colours show: 0 control roles, 1 aerofoils, 2 which wing (wing block tools).
    fn colours(self) -> u8 {
        match self {
            Tool::Inspect | Tool::Role => 0,
            Tool::Foil => 1,
            Tool::Wing => 2,
        }
    }
}

struct PickCache {
    /// Faces, camera and size it was rendered for.
    key: (usize, [u64; 16], usize, usize),
    /// Face index + 1 per pixel, and whether each face shows anywhere.
    id: Vec<u32>,
    visible: Vec<bool>,
}

struct Built {
    model: Model,
    faces: Vec<Face>,
    /// Workbench snapshot the parts came from.
    gen: u64,
}

struct Sweep {
    mach_sweep: bool,
    x: Vec<f64>,
    up: Vec<Coeffs>,
    down: Vec<Coeffs>,
}

pub(crate) struct Overlay {
    open: bool,
    lib: Arc<Mutex<Library>>,
    status: String,

    // Vehicle source.
    snapshot: Option<Arc<Snapshot>>,
    des: Designations,

    // Model, built off the render thread.
    model: Option<Arc<Model>>,
    faces: Arc<Vec<Face>>,
    model_dirty: bool,
    /// The mechanisms plugin's marks generation last seen (None: not loaded), and when polled.
    mech_gen: Option<u64>,
    mech_polled: Option<std::time::Instant>,
    /// The model was built at the workbench pose (`toolbar::POSE_ON`).
    mech_posed: bool,
    building: Arc<AtomicBool>,
    built: Arc<Mutex<Option<Built>>>,

    // Static analysis.
    sweep_mach: bool,
    aoa_lo: f32,
    aoa_hi: f32,
    mach_lo: f32,
    mach_hi: f32,
    npts: i32,
    other_aoa: f32,
    other_mach: f32,
    alt: f32,
    flap: usize,
    pitch: f32,
    sweep: Option<Sweep>,

    // Stability.
    st_alt: f32,
    st_mach: f32,
    st_flap: usize,
    stab: Option<Stability>,

    // Simulation.
    sim_lateral: bool,
    sim_x0: [f32; 4],
    sim_end: f32,
    sim_dt: f32,
    sim: Option<(Vec<f64>, Vec<[f64; 4]>)>,

    // Transonic.
    show_area: bool,
    show_curv: bool,
    show_cp: bool,

    /// Propellers tab, per `Model::props`: shaft RPS asked for, and its peak (rps, result).
    prop_rps: Vec<f32>,
    prop_peaks: Vec<Option<(f32, Option<(f64, f64, f64, f64)>)>>,
    /// Per propeller: thrust (kN) at `CURVE_SPEEDS` at its best pitch, for (shaft RPS, pitch).
    prop_curves: Vec<Option<(f32, f64, Vec<f64>)>>,

    // Voxel view.
    cam: Camera,
    tool: Tool,
    /// Wing number the block tools paint into (0: the plain wings), lit lighter.
    target: u32,
    /// A wing is selected (a click on it, or Ctrl + click for a new one): Mark blocks and Fill
    /// body mark only then, so no wing is started by accident.
    selected: bool,
    /// A block of the selected wing (the one Shift + clicked, or the first marked into a new one),
    /// so a plain wing among others can be told apart: lit lighter, its colour in the preview.
    sel_pos: Option<[i32; 3]>,
    /// The selected wing's `Model::wing_of` in the model last painted (`publish_paint`).
    sel_wing: Option<usize>,
    /// What a press under the mouse would do in Mark blocks / Fill body (`press`), for the hover
    /// preview and its hint.
    hover_press: Option<Press>,
    /// Drag painting in progress: marking (or unmarking), and the last block it touched.
    stroke: Option<(bool, u32)>,
    /// The designations when the press that started the drag came (its undo step).
    stroke_start: Designations,
    /// Id render of the vehicle through the workbench camera (`pick_world`).
    pick: Option<PickCache>,
    /// The id render in progress on a worker thread (`pick_world`): its key, and the result.
    pick_job: Option<((usize, [u64; 16], usize, usize), Arc<Mutex<Option<PickCache>>>)>,
    /// `model::part_kind` per definition of the workbench parts, filled while the snapshot
    /// arrives, so edits need no library lock (a model build holds it for tens of ms).
    kinds: std::collections::HashMap<String, (bool, bool)>,
    /// The camera last seen, and since when it has not moved.
    pick_clip: Option<([f64; 16], std::time::Instant)>,
    /// Hover preview: what it was worked out for, and the faces to light up.
    hover_key: Option<(usize, Tool, usize, (bool, bool), usize, usize)>,
    hover_faces: Vec<usize>,
    role_pick: usize,
    foil_pick: usize,
    tex: Option<TextureId>,
    img: Option<Image>,
    upload: bool,
    view_dirty: bool,
    hover_face: Option<usize>,
    /// Designations before each wing / role edit (Ctrl+Z).
    undo: Vec<Designations>,
    /// Designations undone, for redo (cleared by a new edit).
    redo: Vec<Designations>,

    /// Workbench vehicle painted by wing role / aerofoil (while in the Aero wings mode).
    world: bool,
    /// The game's "Aero wings" toolbar mode is on (picking on the real vehicle).
    bench: bool,
    /// What the published paint was computed from: (model, colouring, marked block count, wing being marked).
    paint_key: Option<(usize, u8, usize, u32, bool, Option<[i32; 3]>)>,
    /// Merge wings: the blocks and body of the wing chosen by the first click.
    merge_from: Option<(std::collections::HashSet<[i32; 3]>, u32)>,
    /// Snapshot `faces` were built from.
    faces_gen: Option<u64>,
    /// Flight data readout (F9).
    flight_data: bool,
    /// F8: the vehicle list (watch camera).
    vehicles: bool,
    /// F9: vehicle ids in the order their flight data is shown.
    flight_order: Vec<u32>,
    /// F8 list: rows of static vehicles (map scenery) left out.
    hide_fixed: bool,
    /// Frames left to keep the mouse from the game after the F8 list closed.
    mouse_hold: u8,
    /// Settings tab: Alt+Click numeric edit state for sliders.
    stiff_slider: AltSliderState,
    gforce_slider: AltSliderState,
    /// Wings tab: wing-flex connection visualizer & live workbench bend preview.
    flex_show_conn: bool,
    flex_bench_live: bool,
    flex_load_g: f32,
    flex_load_slider: AltSliderState,
    prebend_slider: AltSliderState,
    prebend_before_drag: Option<Designations>,
    /// Memoization key for published workbench flex preview: (model_ptr, load_g, stiff, prebend, posed).
    flex_pub_key: Option<(usize, u32, u32, u32, bool)>,
}

impl Overlay {
    pub(crate) fn new(game: PathBuf, appdata: PathBuf) -> Self {
        Overlay {
            open: false,
            lib: Arc::new(Mutex::new(Library::new(&game, &appdata))),
            status: String::new(),
            snapshot: None,
            des: Designations::default(),
            model: None,
            faces: Arc::new(Vec::new()),
            faces_gen: None,
            merge_from: None,
            model_dirty: false,
            mech_gen: None,
            mech_polled: None,
            mech_posed: false,
            building: Arc::new(AtomicBool::new(false)),
            built: Arc::new(Mutex::new(None)),
            sweep_mach: false,
            aoa_lo: 0.0,
            aoa_hi: 25.0,
            mach_lo: 0.0,
            mach_hi: 1.5,
            npts: 100,
            other_aoa: 2.0,
            other_mach: 0.2,
            alt: 0.0,
            flap: 0,
            pitch: 0.0,
            sweep: None,
            st_alt: 500.0,
            st_mach: 0.2,
            st_flap: 0,
            stab: None,
            sim_lateral: false,
            sim_x0: [0.0, 0.0, 5.0, 0.0],
            sim_end: 10.0,
            sim_dt: 0.01,
            sim: None,
            show_area: true,
            show_curv: true,
            show_cp: false,
            prop_rps: Vec::new(),
            prop_peaks: Vec::new(),
            prop_curves: Vec::new(),
            cam: Camera { yaw: 0.6, pitch: 0.45, dist: 25.0, target: V3::ZERO },
            tool: Tool::Inspect,
            target: 0,
            selected: false,
            sel_pos: None,
            sel_wing: None,
            hover_press: None,
            stroke: None,
            stroke_start: Designations::default(),
            pick: None,
            pick_clip: None,
            pick_job: None,
            kinds: std::collections::HashMap::new(),
            hover_key: None,
            hover_faces: Vec::new(),
            role_pick: 1,
            foil_pick: 1,
            tex: None,
            img: None,
            upload: false,
            view_dirty: true,
            hover_face: None,
            undo: Vec::new(),
            redo: Vec::new(),
            world: false,
            paint_key: None,
            bench: false,
            flight_data: false,
            vehicles: false,
            flight_order: Vec::new(),
            hide_fixed: true,
            mouse_hold: 0,
            stiff_slider: AltSliderState::default(),
            gforce_slider: AltSliderState::default(),
            flex_show_conn: true,
            flex_bench_live: false,
            flex_load_g: 0.0,
            flex_load_slider: AltSliderState::default(),
            prebend_slider: AltSliderState::default(),
            prebend_before_drag: None,
            flex_pub_key: None,
        }
    }

    /// Paint the workbench vehicle by wing role / aerofoil, or stop.
    fn set_world(&mut self, on: bool) {
        self.world = on;
        self.paint_key = None;
        if !on {
            *editor::PAINT.lock().unwrap_or_else(|p| p.into_inner()) = None;
        }
    }

    /// FAR-style flight data for the vehicles the plugin flies (click-through: never takes keys).
    fn draw_flight_data(&mut self, ui: &Ui) {
        let mut data = crate::game::flight::DEBUG.lock().map(|d| d.clone()).unwrap_or_default();
        // Fastest first, but an order once shown holds until one is clearly faster: a missile on its
        // rail and the aircraft carrying it must not trade places each time their speeds cross.
        let order = &mut self.flight_order;
        order.retain(|id| data.iter().any(|v| v.id == *id));
        order.extend(data.iter().map(|v| v.id).filter(|id| !order.contains(id)).collect::<Vec<_>>());
        let speed = |id: u32| data.iter().find(|v| v.id == id).map_or(0.0, |v| v.airspeed);
        for i in 1..order.len() {
            let mut j = i;
            while j > 0 && speed(order[j]) > speed(order[j - 1]) * 1.1 + 5.0 {
                order.swap(j, j - 1);
                j -= 1;
            }
        }
        data.sort_by_key(|v| order.iter().position(|id| *id == v.id));
        let flags =
            imgui::WindowFlags::NO_INPUTS | imgui::WindowFlags::NO_FOCUS_ON_APPEARING | imgui::WindowFlags::ALWAYS_AUTO_RESIZE | imgui::WindowFlags::NO_NAV;
        ui.window("Flight data##flight").position([12.0, 120.0], Condition::FirstUseEver).bg_alpha(0.75).flags(flags).build(|| {
            if data.is_empty() {
                if crate::game::flight::setting(crate::game::flight::S_FLY).load(Ordering::Relaxed) {
                    ui.text_colored(DIM, "No vehicle in flight");
                } else {
                    ui.text_colored(WARN, "Plugin flight model is off (F7, Settings)");
                }
            }
            for (n, v) in data.iter().take(3).enumerate() {
                if n > 0 {
                    ui.dummy([0.0, 6.0]);
                }
                ui.text(format!("Vehicle {}", v.id));
                if !v.designations.is_empty() {
                    ui.same_line_with_spacing(0.0, 10.0);
                    ui.text_colored(DIM, &v.designations);
                }
                flight_vehicle(ui, n, v);
            }
        });
    }

    /// F8: every vehicle the plugin models, nearest the camera's orbit point first, each with Watch.
    fn draw_vehicle_list(&mut self, ui: &Ui) {
        let focus = crate::game::flight::debug_focus();
        let mut rows: Vec<(f64, crate::game::watch::Row)> = crate::game::watch::rows().into_iter().map(|r| (focus.map_or(0.0, |e| (r.com - e).len()), r)).collect();
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let watched = crate::game::watch::watched();
        let fixed = rows.iter().filter(|r| r.1.fixed).count();
        if self.hide_fixed {
            rows.retain(|r| !r.1.fixed || watched == Some(r.1.id));
        }
        let mut hide_fixed = self.hide_fixed;
        let can_watch = crate::game::watch::AVAILABLE.load(Ordering::Relaxed);
        let mut open = self.vehicles;
        ui.window("Vehicles##vehicles")
            .position([12.0, 120.0], Condition::FirstUseEver)
            .flags(imgui::WindowFlags::ALWAYS_AUTO_RESIZE | imgui::WindowFlags::NO_COLLAPSE)
            .opened(&mut open)
            .build(|| {
                match watched {
                    Some(id) => {
                        ui.text_colored(WARN, format!("Watching vehicle {id}"));
                        ui.same_line_with_spacing(0.0, 12.0);
                        if ui.small_button("Return to player") {
                            crate::game::watch::set(None);
                        }
                        ui.text_colored(DIM, "Close this list (F8) to orbit with the mouse.");
                    }
                    None if can_watch => ui.text_colored(DIM, "Select Watch to move the camera to a vehicle. Unloaded vehicles take a moment to appear."),
                    None => ui.text_colored(WARN, "Watch camera unavailable (see aero.log)"),
                }
                if fixed > 0 {
                    ui.checkbox(format!("Hide map assets ({fixed})"), &mut hide_fixed);
                }
                ui.dummy([0.0, 4.0]);
                if rows.is_empty() {
                    ui.text_colored(DIM, if crate::game::flight::setting(crate::game::flight::S_FLY).load(Ordering::Relaxed) { "No vehicles spawned" } else { "Plugin flight model is off (F7, Settings)" });
                    return;
                }
                let cols = [("Vehicle", 1.5), ("Distance", 1.0), ("Speed", 1.0), ("Altitude", 1.0), ("Mass", 0.9), ("Parts", 0.7), ("", 0.9)];
                // Scrolls only past 16 rows; shorter lists size to their rows.
                let scroll = rows.len() > 16;
                let flags = TableFlags::ROW_BG | TableFlags::BORDERS_INNER_H | TableFlags::PAD_OUTER_X | TableFlags::SIZING_STRETCH_PROP | if scroll { TableFlags::SCROLL_Y } else { TableFlags::empty() };
                let h = if scroll { 17.0 * (ui.frame_height() + 4.0) } else { 0.0 };
                let Some(_t) = ui.begin_table_with_sizing("##vehicle_list", cols.len(), flags, [620.0, h], 0.0) else { return };
                ui.table_setup_scroll_freeze(0, 1);
                for &(name, w) in &cols {
                    ui.table_setup_column_with(TableColumnSetup { flags: TableColumnFlags::WIDTH_STRETCH, init_width_or_weight: w, ..TableColumnSetup::new(name) });
                }
                headers(ui, &cols, 1);
                let dist = |d: f64| if d < 1000.0 { format!("{d:.0} m") } else { format!("{:.1} km", d / 1000.0) };
                for (d, r) in &rows {
                    ui.table_next_row();
                    let this = watched == Some(r.id);
                    let col = this.then_some(WARN);
                    ui.table_set_column_index(0);
                    match col {
                        Some(c) => ui.text_colored(c, r.id.to_string()),
                        None => ui.text(r.id.to_string()),
                    }
                    if !r.loaded {
                        ui.same_line();
                        ui.text_colored(DIM, "not loaded");
                    }
                    let known = |s: String| if r.modelled { s } else { "-".into() };
                    let cells = [
                        if focus.is_some() { dist(*d) } else { "-".into() },
                        known(format!("{:.0} km/h", r.vel.len() * 3.6)),
                        format!("{:.0} m", r.com.y),
                        known(if r.mass < 1000.0 { format!("{:.0} kg", r.mass) } else { format!("{:.1} t", r.mass / 1000.0) }),
                        known(r.parts.to_string()),
                    ];
                    for (k, s) in cells.iter().enumerate() {
                        ui.table_set_column_index(k + 1);
                        right(ui, s, col.or((k == 4).then_some(DIM)));
                    }
                    ui.table_set_column_index(6);
                    if this {
                        right(ui, "Watching", Some(WARN));
                    } else if can_watch && right_button(ui, &format!("Watch##w{}", r.id)) {
                        crate::game::watch::set(Some(r.id));
                    }
                }
            });
        self.vehicles = open;
        self.hide_fixed = hide_fixed;
    }

    /// The game's "Aero wings" toolbar mode: paint on, a small tool window, clicks on the vehicle
    /// applied with the current tool.
    fn bench_mode(&mut self, ui: &Ui) {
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
            let _ = crate::gui::toolbar::take_click(); // clicks belong to the game's confirm screen
            return;
        }
        let Some(m) = self.model.clone() else {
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
    fn publish_paint(&mut self) {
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

    /// Workbench: the designations live on the parts (saved in the vehicle file, carried by copy/paste).
    fn store_marks(&self) {
        if let Some(s) = &self.snapshot {
            crate::marks::store(&self.des, &s.comps, &s.ptrs);
        }
    }

    /// New workbench snapshot: the parts' marks are the designations.
    fn sync_marks(&mut self) {
        let Some(snap) = self.snapshot.clone() else {
            return;
        };
        let mut d = crate::marks::designations(&snap.comps, &snap.ptrs).unwrap_or_default();
        // Diagnostics (issue #10): how this vehicle's parts got their marks, when that changes.
        {
            static LAST: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());
            static LOGS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            let o = stormworks_core::marks::origins(&snap.ptrs);
            let mut last = LAST.lock().unwrap_or_else(|p| p.into_inner());
            if *last != o && LOGS.fetch_add(1, Ordering::Relaxed) < 40 {
                log_line(&format!("workbench marks: {o}"));
            }
            *last = o;
        }
        // An old vehicle's role-only sub-grids: their blocks marked, so the Wing tool reaches them
        // (stored on the parts with the next edit).
        if let Ok(mut lib) = self.lib.lock() {
            for c in &snap.comps {
                if !self.kinds.contains_key(&c.def) {
                    self.kinds.insert(c.def.clone(), crate::physics::model::part_kind(&mut lib, &c.def));
                }
            }
        }
        let kinds = &self.kinds;
        d.wings.extend(crate::physics::model::bare_role_blocks(&snap.comps, &d, &mut |k| kinds.get(k).copied().unwrap_or_default()));
        if d != self.des {
            self.des = d;
            self.model_dirty = true;
        }
        // The selected wing is gone (unmarked, undone, another vehicle): nothing is selected.
        if self.selected && !self.des.wings.iter().any(|p| self.des.splits.get(p).copied().unwrap_or(0) == self.target) {
            (self.selected, self.target, self.sel_pos) = (false, 0, None);
        }
        if self.sel_pos.is_some_and(|p| !self.des.wings.contains(&p)) {
            self.sel_pos = None;
        }
    }

    fn designations_changed(&mut self) {
        if let Some(snap) = &self.snapshot {
            let kinds = &self.kinds;
            crate::physics::model::drop_bare_roles(&snap.comps, &mut self.des, &mut |k| kinds.get(k).copied().unwrap_or_default());
        }
        self.model_dirty = true;
        self.store_marks();
        self.status = if crate::markhooks::HOOKED.load(Ordering::Relaxed) {
            "marks are stored on the parts: save the vehicle to keep them".into()
        } else {
            "marks are kept for this session only (the game's save could not be hooked, see aero.log)".into()
        };
    }

    fn current_comps(&self) -> Option<Vec<Comp>> {
        self.snapshot.as_ref().map(|s| s.comps.clone())
    }

    /// Pick up finished builds and start a new one when the inputs changed.
    fn pump_model(&mut self) {
        let done = self.built.lock().unwrap_or_else(|p| p.into_inner()).take();
        if let Some(b) = done {
            let first = self.model.is_none();
            if first || self.cam.dist <= 0.0 {
                self.frame_camera(&b.model);
            }
            let moved = self.model.as_ref().is_none_or(|m| m.poses != b.model.poses);
            self.model = Some(Arc::new(b.model));
            self.prop_peaks.clear();
            self.prop_curves.clear();
            // Faces follow the parts and the workbench pose alone: marking blocks keeps them, and the
            // pick image with them (rendering it anew per marked block made drag marking stutter).
            if self.faces_gen != Some(b.gen) || self.faces.len() != b.faces.len() || moved {
                self.faces = Arc::new(b.faces);
                self.faces_gen = Some(b.gen);
            }
            self.view_dirty = true;
            self.sweep = None;
            self.stab = None;
            self.sim = None;
        }
        let latest = editor::LATEST.lock().unwrap_or_else(|p| p.into_inner()).clone();
        if latest.as_ref().map(|s| s.gen) != self.snapshot.as_ref().map(|s| s.gen) {
            self.snapshot = latest;
            self.model_dirty = true;
            self.sync_marks();
        }
        // Joint settings changed in the mechanisms plugin (or it was loaded or unloaded).
        if self.mech_polled.is_none_or(|t| t.elapsed() > std::time::Duration::from_millis(250)) {
            self.mech_polled = Some(std::time::Instant::now());
            let g = crate::game::mechlink::gen();
            // Workbench Pose: the mechanisms plugin draws it while Aero wings mode or live flex preview is on.
            let posed = crate::gui::toolbar::POSE_ON.load(Ordering::Relaxed);
            let can = crate::game::mechlink::show_pose(posed && (crate::gui::toolbar::active() || self.flex_bench_live));
            crate::gui::toolbar::POSE_AVAILABLE.store(can, Ordering::Relaxed);
            if g != self.mech_gen || posed != self.mech_posed {
                (self.mech_gen, self.mech_posed) = (g, posed);
                self.model_dirty = true;
            }
        }
        if !self.model_dirty || self.building.load(Ordering::Acquire) {
            return;
        }
        let Some(comps) = self.current_comps() else {
            return;
        };
        self.model_dirty = false;
        self.building.store(true, Ordering::Release);
        let (lib, des, building, built) = (self.lib.clone(), self.des.clone(), self.building.clone(), self.built.clone());
        let posed = self.mech_posed;
        let gen = self.snapshot.as_ref().map_or(0, |s| s.gen as u64);
        let ptrs = self.snapshot.as_ref().map(|s| s.ptrs.clone()).unwrap_or_default();
        let _ = std::thread::Builder::new().name("aero-build".into()).spawn(move || {
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let _fault = crate::fault::enter(crate::fault::stage::ANALYSIS);
                let mut lib = lib.lock().unwrap_or_else(|p| p.into_inner());
                let t = std::time::Instant::now();
                // At the workbench joint settings the mechanisms plugin holds while Workbench Pose
                // is on (the game's view shows them then); as built otherwise.
                let joints = if posed { crate::game::mechlink::joints(&comps, &ptrs) } else { None };
                let model = Model::build(comps, &mut lib, &des);
                let model = match &joints {
                    Some(js) => model.posed(js, &mut lib),
                    None => model,
                };
                let mut faces = view::faces(&model.grid);
                // Workbench pose: each face where its body is turned to (`Model::posed`).
                for f in &mut faces {
                    if let Some(t) = model.poses.get(model.comps[f.comp as usize].body as usize) {
                        f.poly.iter_mut().for_each(|p| *p = t.apply(*p));
                        f.normal = t.dir(f.normal);
                    }
                }
                log_line(&format!(
                    "model: {} comps, {} voxels, {} panels, {} faces, missing defs {:?}, {}, {} ms",
                    model.comps.len(),
                    model.grid.count_filled(),
                    model.panels.len(),
                    faces.len(),
                    model.grid.missing,
                    match &joints {
                        None => "as built (Workbench Pose off or mechanisms plugin not loaded)".to_string(),
                        Some(_) => format!("{} of {} bodies posed", model.poses.iter().filter(|p| **p != crate::pose::Pose::IDENTITY).count(), model.poses.len()),
                    },
                    t.elapsed().as_millis()
                ));
                Built { model, faces, gen }
            }));
            match result {
                Ok(b) => *built.lock().unwrap_or_else(|p| p.into_inner()) = Some(b),
                Err(_) => log_line("model build panicked"),
            }
            building.store(false, Ordering::Release);
        });
    }

    fn frame_camera(&mut self, m: &Model) {
        let g = &m.grid;
        let lo = crate::physics::body::aero_pos(g.min);
        let hi = crate::physics::body::aero_pos([g.min[0] + g.dims[0] as i32, g.min[1] + g.dims[1] as i32, g.min[2] + g.dims[2] as i32]);
        let size = (hi - lo).len();
        self.cam.target = (lo + hi) * 0.5;
        self.cam.dist = size * 1.4;
    }

    /// Vehicle stats on one line, then anything that needs attention.
    fn header(&mut self, ui: &Ui) {
        if !editor::editor_active() {
            ui.text_colored(WARN, "Open a vehicle in the workbench to analyse it.");
        }
        match &self.model {
            Some(m) => {
                let items = [
                    ("Mass", format!("{:.0} kg", m.mass)),
                    ("Wing area", format!("{:.2} m²", m.s_ref)),
                    ("MAC", format!("{:.2} m", m.mac_ref)),
                    ("Span", format!("{:.2} m", m.b_ref)),
                    ("Panels", m.panels.len().to_string()),
                    ("Parts", m.comps.len().to_string()),
                ];
                for (i, (k, v)) in items.iter().enumerate() {
                    if i > 0 {
                        ui.same_line_with_spacing(0.0, 22.0);
                    }
                    ui.text_colored(DIM, k);
                    ui.same_line_with_spacing(0.0, 6.0);
                    ui.text(v);
                }
                if m.panels.is_empty() {
                    ui.text_colored(WARN, "No wings marked");
                    if ui.is_item_hovered() {
                        hover_tip(ui, "Mark wing blocks using the Aero Wings toolbar tool. Without marked wings, reference area and length use the fuselage.");
                    }
                }
                if !m.grid.missing.is_empty() {
                    ui.text_colored(WARN, format!("Unknown parts, counted as one block each: {}", m.grid.missing.join(", ")));
                }
            }
            None if self.building.load(Ordering::Relaxed) => ui.text_colored(DIM, "Building model..."),
            None => ui.text_colored(DIM, "No vehicle"),
        }
        if !self.status.is_empty() {
            ui.text_colored(DIM, &self.status);
        }
        ui.dummy([0.0, 2.0]);
    }

    fn tab_static(&mut self, ui: &Ui, m: &Arc<Model>) {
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

    fn tab_stability(&mut self, ui: &Ui, m: &Arc<Model>) {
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
                kv(ui, "Ixx", &sci(s.inertia[0]));
                kv(ui, "Iyy", &sci(s.inertia[1]));
                kv(ui, "Izz", &sci(s.inertia[2]));
                kv(ui, "Ixz", &sci(s.inertia[5]));
            }
        }
        let Some(_c) = right_pane(ui) else { return };
        let Some(s) = &self.stab else {
            ui.text_colored(DIM, "Not calculated");
            if ui.is_item_hovered() {
                hover_tip(ui, "Computes level-flight trim (lift = weight) at this condition, then evaluates stability derivatives.");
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
        if !s.trim_note.is_empty() {
            ui.text_colored(WARN, "Cannot trim for level flight at this speed. Showing closest AoA.");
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

    fn tab_sim(&mut self, ui: &Ui) {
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

    fn tab_transonic(&mut self, ui: &Ui, m: &Arc<Model>) {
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

    fn tab_voxels(&mut self, ui: &Ui, m: &Arc<Model>) {
        let stiff = crate::game::flight::wing_flex_stiffness();
        let flex_states = m.flex_static_states(self.flex_load_g as f64, stiff);
        let lbs = m.workbench_live_bodies();
        let active_wings: Vec<usize> = (0..m.panels.len()).filter(|&i| m.flex_specs[i].active).collect();

        if let Some(_c) = left_pane(ui) {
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

            // Static per-vehicle wing pre-bend (saved on the vehicle XML marks, active in flight too).
            ui.dummy([0.0, 2.0]);
            ui.text_colored(DIM, "Pre-bend (saved)");
            let mut pb_pct = (self.des.flex_prebend * 100.0) as f32;
            let prebend_w = (ui.content_region_avail()[0] - 32.0).max(80.0);
            let (pb_chg, pb_commit) = alt_slider_f32(
                ui,
                &mut self.prebend_slider,
                "##flex_prebend",
                &mut pb_pct,
                -15.0,
                15.0,
                "%+.1f%%",
                "%.1f",
                prebend_w,
                false,
                "Static wing pre-bend at 0G (% of wing span). Negative = ground droop (e.g. B-52), positive = upward pre-camber. Saved on the vehicle and active in flight. Alt+Click to type a value.",
            );
            ui.same_line_with_spacing(0.0, 4.0);
            let reset_pb = ui.small_button("0##pb_rst");
            if ui.is_item_hovered() {
                hover_tip(ui, "Reset static pre-bend to 0%.");
            }
            if reset_pb && self.des.flex_prebend.abs() >= 1e-4 {
                let before = self.des.clone();
                self.des.flex_prebend = 0.0;
                self.push_undo(before);
                self.designations_changed();
                self.prebend_before_drag = None;
            } else if pb_chg || pb_commit {
                if self.prebend_before_drag.is_none() {
                    self.prebend_before_drag = Some(self.des.clone());
                }
                let next = ((pb_pct as f64 / 100.0) * 1000.0).round() / 1000.0;
                let next = if next.abs() < 0.0005 { 0.0 } else { next.clamp(-0.20, 0.20) };
                if (next - self.des.flex_prebend).abs() > 1e-6 {
                    self.des.flex_prebend = next;
                    self.model_dirty = true;
                    self.store_marks();
                    self.view_dirty = true;
                }
                if pb_commit {
                    if let Some(before) = self.prebend_before_drag.take() {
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
                    let h_cm = (sp.prebend_h + st.q[0]) * 100.0;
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
        let dl = ui.get_window_draw_list();
        let proj_f7 = |p: V3| -> Option<[f32; 2]> {
            let (x, y, z) = pr.project(p);
            (z > 0.0).then_some([origin[0] + x as f32 / VIEW_W as f32 * size[0], origin[1] + y as f32 / VIEW_H as f32 * size[1]])
        };
        if self.flex_show_conn {
            draw_flex_overlay(&dl, &proj_f7, m, &flex_states, &lbs, true);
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
                self.redo.clear();
                self.undo.push(self.stroke_start.clone());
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
        let Some(clip) = *editor::WORLD_CLIP.lock().unwrap_or_else(|p| p.into_inner()) else { return };
        let pr = view::Projection::from_clip(clip, io.display_size[0] as usize, io.display_size[1] as usize);
        let dl = ui.get_background_draw_list();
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
        if let Some(text) = hint {
            let at = [io.mouse_pos[0] + 18.0, io.mouse_pos[1] + 14.0];
            dl.add_text([at[0] + 1.0, at[1] + 1.0], [0.0, 0.0, 0.0, 0.9], text);
            dl.add_text(at, [1.0, 1.0, 1.0, 0.95], text);
        }
        // Merge wings: the wing chosen by the first click stays lit until the second.
        let seen = self.pick.as_ref().map(|p| &p.visible);
        let faces = &self.faces;
        let chosen: Vec<usize> = match &self.merge_from {
            Some((set, _)) => (0..faces.len()).filter(|&i| seen.is_some_and(|v| v[i]) && set.contains(&m.comps[faces[i].comp as usize].pos)).take(6000).collect(),
            None => Vec::new(),
        };
        for (i, tint) in chosen.into_iter().map(|i| (i, [1.0, 1.0, 1.0, 0.45])).chain(self.hover_faces.iter().map(|&i| (i, tint))) {
            let pts: Vec<[f32; 2]> = self.faces[i].poly.iter().map(|p| pr.project(*p)).filter(|q| q.2 > 0.05).map(|q| [q.0 as f32, q.1 as f32]).collect();
            if pts.len() == self.faces[i].poly.len() && pts.len() >= 3 {
                dl.add_polyline(pts, tint).filled(true).build();
            }
        }
    }

    /// Reset (confirmed on the game's dialog): every wing block, separate wing, role and aerofoil goes.
    fn reset_designations(&mut self) {
        let before = self.des.clone();
        let d = &mut self.des;
        (d.wings.clear(), d.splits.clear(), d.roles.clear(), d.foils.clear());
        (d.default_foil, d.default_fin, d.flex_prebend, self.target, self.selected, self.sel_pos) = (0, None, 0.0, 0, false, None);
        if self.des != before {
            self.redo.clear();
            self.undo.push(before);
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

    /// Propellers and rotors: what the player sets on the left (one group per part, keyed by its
    /// colour), what each gives at its best pitch on the right.
    fn tab_props(&mut self, ui: &Ui, m: &Arc<Model>) {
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

    /// Settings for all vehicles (kept in aero.xml), and the workbench vehicle's own (stored on its
    /// parts like the marks). A setting that needs another sits under it, and greys out with it.
    fn tab_settings(&mut self, ui: &Ui) {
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
        let mut des = self.des.clone();
        let mut saved = false;

        heading(ui, "Flight");
        if let Some(_t) = table(ui, "##flight", &SETTING_COLS) {
            headers(ui, &SETTING_COLS, 3);
            let fly_tip = if hooked { FLY_TIP } else { "Unavailable: flight hooks failed to install (see aero.log)." };
            let props_tip = if props_hooked { PROPS_TIP } else { "Unavailable: propeller hooks failed to install (see aero.log). Using stock propellers." };
            saved |= setting_row(ui, 0, "Plugin flight model", fly_tip, setting(S_FLY), (hooked && host, hooked && vehicle), Some(&mut des.sw.fly));
            saved |= setting_row(ui, 1, "Addon and mission vehicles", ADDON_TIP, setting(S_ADDONS), (fly.0 && host, false), None);
            saved |= setting_row(ui, 1, "Propeller and rotor model", props_tip, setting(S_PROPS), (props_hooked && fly.0 && host, props_hooked && fly.1 && vehicle), Some(&mut des.sw.props));
            saved |= setting_row(ui, 2, "Vortex ring state", VRS_TIP, setting(S_VRS), (props.0 && host, props.1 && vehicle), Some(&mut des.sw.vrs));
            saved |= setting_row(ui, 1, "Ground effect", GROUND_TIP, setting(S_GROUND), (fly.0 && host, fly.1 && vehicle), Some(&mut des.sw.ground));
            saved |= setting_row(ui, 1, "Jet engine tweaks", "Increase jet thrust with airspeed (ram-air effect). When off, thrust depends only on altitude.", setting(S_JET), (fly.0 && host, fly.1 && vehicle), Some(&mut des.sw.jet));
            const G_TIP: &str = "Simulate G-force vision effects, blackout, and damage on seated players.";
            saved |= setting_row(ui, 1, "G-forces on player", G_TIP, setting(S_GFORCE), (fly.0 && host, false), None);
        }
        if let Some(_t) = table(ui, "##flight_g_slider", &SETTING_SLIDER_COLS) {
            let g_en = fly.0 && host && on(setting(S_GFORCE));
            let mut g_int = crate::game::flight::g_force_intensity();
            let gp = crate::pilot::gforce::Params::default().scaled(g_int);
            let g_tip = format!(
                "Scales G-force thresholds, endurance, and blackout severity (Alt+Click to type).\n\
                Grey-out: +{:.1} G | Blackout: +{:.1} G | G-LOC: +{:.1} G\n\
                Red-out: -{:.1} to -{:.1} G | Reserve: {:.1} s | Out: {:.1} s\n\
                Damage: >{:.1} G ({:.1} hp/s)",
                gp.grey, gp.black, gp.gloc, gp.red_start, gp.red_full, gp.reserve_s, gp.out_s, gp.dmg_gz_start, gp.dmg_rate
            );
            let (chg, commit) = setting_slider_row(
                ui,
                2,
                "G-force intensity",
                "##gforce_int",
                &g_tip,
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
            saved |= setting_row(ui, 0, "Aerodynamic effects", "Show wingtip vortex trails and wing condensation in humid air during high-G pulls or transonic flight.", &crate::fx::ENABLED, (true, false), None);
            saved |= setting_row(ui, 1, "Condensation in any weather", "Force maximum humidity for condensation effects. When off, uses the game's current humidity.", &crate::fx::ANY_WEATHER, (crate::fx::ENABLED.load(Ordering::Relaxed), false), None);
            saved |= setting_row(
                ui,
                0,
                "Wing flexibility & flutter",
                "Visually bend and twist wings under lift, G-loads, touchdown bounce, and aeroelastic flutter. Visual only; does not change physics.",
                &crate::game::flight::WING_FLEX,
                (true, false),
                None,
            );
            saved |= setting_row(
                ui,
                1,
                "Aeroelastic force feedback",
                "Feed wing elastic twist, sweep washout, aileron reversal and flutter into flight physics.",
                setting(S_FLEX_AERO),
                (fly.0 && host, false),
                None,
            );
        }
        if let Some(_t) = table(ui, "##display_sliders", &SETTING_SLIDER_COLS) {
            let flex_en = fly.0 && host;
            let mut k = crate::game::flight::wing_flex_stiffness() as f32;
            let mut flex_tip = format!(
                "Global wing structural stiffness multiplier (Alt+Click to type).\n\
                Deflection: {:.0}% | Flutter speed: {:.0}%",
                100.0 / k.max(0.1),
                k.max(0.1).sqrt() * 100.0,
            );
            if let Some(m) = &self.model {
                if m.flex_specs.iter().any(|sp| sp.active) {
                    let s1 = m.flex_static_states(1.0, k as f64);
                    let s5 = m.flex_static_states(5.0, k as f64);
                    let max_cm = |st: &[crate::physics::flex::WingFlexState]| {
                        m.flex_specs.iter().zip(st).filter(|(sp, _)| sp.active).map(|(_, s)| s.q[0].abs() * 100.0).fold(0.0f64, f64::max)
                    };
                    flex_tip.push_str(&format!("\nCurrent vehicle: {:.1} cm at 1G | {:.1} cm at 5G", max_cm(&s1), max_cm(&s5)));
                }
            }
            let (chg, commit) = setting_slider_row(
                ui,
                1,
                "Wing stiffness",
                "##flex_k",
                &flex_tip,
                flex_en,
                &mut self.stiff_slider,
                &mut k,
                0.1,
                10.0,
                1.0,
                "%.2fx",
                "%.2f",
                true,
            );
            if chg && host {
                crate::game::flight::WING_FLEX_STIFFNESS.store(k.clamp(0.1, 10.0).to_bits(), Ordering::Relaxed);
                self.view_dirty = true;
            }
            if commit && host {
                saved = true;
            }
        }

        if saved {
            crate::settings::save();
            log_line(&format!("settings: flight model {}, propellers {}, vortex ring {}, ground effect {}", on(&ENABLED), on(&PROPS), on(&VRS), on(&GROUND)));
        }
        if des != self.des {
            self.push_undo(self.des.clone());
            self.des = des;
            self.designations_changed();
        }
    }

    fn push_undo(&mut self, before: Designations) {
        self.redo.clear();
        self.undo.push(before);
        if self.undo.len() > 200 {
            self.undo.remove(0);
        }
    }

    fn undo_designation(&mut self) {
        match self.undo.pop() {
            Some(d) => {
                self.redo.push(std::mem::replace(&mut self.des, d));
                self.designations_changed();
            }
            None => self.status = "nothing to undo".into(),
        }
    }

    fn redo_designation(&mut self) {
        match self.redo.pop() {
            Some(d) => {
                self.undo.push(std::mem::replace(&mut self.des, d));
                self.designations_changed();
            }
            None => self.status = "nothing to redo".into(),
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

    fn clear_workbench_flex(&mut self) {
        if self.flex_pub_key.take().is_some() {
            *editor::FLEX.lock().unwrap_or_else(|p| p.into_inner()) = None;
        }
    }

    /// Publish live workbench bending + draw the 3D connection overlay over the workbench camera.
    fn update_workbench_flex(&mut self, ui: &Ui) {
        if !self.flex_bench_live || !editor::editor_active() {
            self.clear_workbench_flex();
            return;
        }
        let Some(m) = self.model.clone() else {
            self.clear_workbench_flex();
            return;
        };
        let stiff = crate::game::flight::wing_flex_stiffness();
        let states = m.flex_static_states(self.flex_load_g as f64, stiff);
        let lbs = m.workbench_live_bodies();
        let key = (
            Arc::as_ptr(&m) as usize,
            self.flex_load_g.to_bits(),
            (stiff as f32).to_bits(),
            (self.des.flex_prebend as f32).to_bits(),
            self.mech_posed,
        );
        if self.flex_pub_key != Some(key) {
            self.flex_pub_key = Some(key);
            let mut h = std::collections::hash_map::DefaultHasher::new();
            std::hash::Hash::hash(&key, &mut h);
            let pub_key = std::hash::Hasher::finish(&h).max(1);
            // Geom key depends only on model + pose (so dragging G-load updates GPU vertices smoothly without rebuilding shadow IBOs!).
            let geom_key = (Arc::as_ptr(&m) as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ u64::from(self.mech_posed);
            let bodies = m.flex_visual_bodies(&lbs, &states, geom_key);
            *editor::FLEX.lock().unwrap_or_else(|p| p.into_inner()) = Some((pub_key, bodies));
        }
        if self.flex_show_conn {
            if let Some(clip) = *editor::WORLD_CLIP.lock().unwrap_or_else(|p| p.into_inner()) {
                let size = ui.io().display_size;
                let pr = view::Projection::from_clip(clip, size[0].max(1.0) as usize, size[1].max(1.0) as usize);
                let dl = ui.get_background_draw_list();
                let proj_wb = |p: V3| -> Option<[f32; 2]> {
                    let (x, y, z) = pr.project(p);
                    (z > 0.05).then_some([x as f32, y as f32])
                };
                draw_flex_overlay(&dl, &proj_wb, &m, &states, &lbs, true);
            }
        }
    }

    fn refresh_view(&mut self) {
        let Some(m) = self.model.clone() else { return };
        if !self.view_dirty || self.upload {
            return;
        }
        self.view_dirty = false;
        let hover_comp = self.hover_face.and_then(|f| self.faces.get(f)).map(|f| f.comp);
        let color = |face: usize| self.face_color(&m, face, hover_comp);
        let stiff = crate::game::flight::wing_flex_stiffness();
        let has_deform = self.flex_load_g.abs() > 1e-4
            || m.flex_specs.iter().any(|s| s.active && s.prebend_h.abs() > 1e-5);
        let img = if has_deform {
            let states = m.flex_static_states(self.flex_load_g as f64, stiff);
            let lbs = m.workbench_live_bodies();
            let deformed = deform_preview_faces(&m, &self.faces, &states, &lbs);
            view::render(&deformed, &|i| color(i), &self.cam, VIEW_W, VIEW_H)
        } else {
            let faces = self.faces.clone();
            view::render(&faces, &|i| color(i), &self.cam, VIEW_W, VIEW_H)
        };
        self.img = Some(img);
        self.upload = true;
    }
}

/// Blocks of the whole wing a face belongs to: its panels and the surfaces on it.
/// What a press does in Mark blocks and Fill body (`Overlay::press`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Press {
    /// Mark into this wing (and select it).
    Mark(u32),
    /// Select this wing.
    Select(u32),
    /// Nothing: no wing is selected.
    Nothing,
    /// Nothing: Shift + click on a block of no wing.
    NotWing,
}

/// Logs (rate-limited) when the guarded scope took over 4 ms: where a slow frame goes.
struct SlowLog(&'static str, std::time::Instant);

impl Drop for SlowLog {
    fn drop(&mut self) {
        static LAST: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let ms = self.1.elapsed().as_secs_f64() * 1e3;
        let now = crate::game::editor::now_ms();
        if ms > 4.0 && now.saturating_sub(LAST.load(Ordering::Relaxed)) > 1000 {
            LAST.store(now, Ordering::Relaxed);
            log_line(&format!("slow: {} took {ms:.1} ms", self.0));
        }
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

/// One vehicle's block in the F9 flight data: label / value pairs in two columns, then its
/// propellers and rotors.
fn flight_vehicle(ui: &Ui, n: usize, v: &crate::game::flight::VehicleDebug) {
    type Cell = (&'static str, String, Option<[f32; 4]>);
    let rows = |id: &str, rows: &[[Cell; 2]]| {
        let cols = [("", 1.0), ("", 1.0), ("", 1.15), ("", 0.85)];
        let Some(_t) = f9_table(ui, &format!("{id}{n}"), &cols) else { return };
        for row in rows {
            ui.table_next_row();
            for (j, (k, val, col)) in row.iter().enumerate() {
                ui.table_set_column_index(2 * j);
                ui.text_colored(DIM, k);
                ui.table_set_column_index(2 * j + 1);
                right(ui, val, *col);
            }
        }
    };
    // kN, and the weight of that many kg.
    let kn = |f: f64| format!("{:.1} kN", f / 1000.0);
    let sea = f64::from_bits(crate::physics::model::SEA_LEVEL_RHO.load(Ordering::Relaxed)).max(1e-6);
    heading(ui, "Air");
    rows(
        "##air",
        &[
            [("Airspeed", format!("{:.1} m/s", v.airspeed), None), ("Mach", format!("{:.2}", v.mach), None)],
            [("", format!("{:.0} km/h", v.airspeed * 3.6), Some(DIM)), ("", format!("{:.0} kt", v.airspeed * 1.943_84), Some(DIM))],
            [("Altitude", format!("{:.0} m", v.alt), None), ("Dyn. pressure", format!("{:.2} kPa", v.q / 1000.0), None)],
            [("Density", format!("{:.3} kg/m³", v.rho), None), ("", format!("{:.0}% sea level", v.rho / sea * 100.0), Some(DIM))],
            [("AoA", format!("{:.1}°", v.aoa.to_degrees()), None), ("Sideslip", format!("{:.1}°", v.beta.to_degrees()), None)],
        ],
    );
    // Coefficients are lift and drag over q·S: meaningless near standstill (hover, taxi).
    let slow = v.airspeed < 5.0;
    let coef = |c: f64, d: usize| if slow { "-".to_string() } else { format!("{c:.d$}") };
    let ld = if v.drag > 1e-6 && !slow { format!("{:.1}", v.lift / v.drag) } else { "-".into() };
    let w = v.weight.max(1e-9);
    let thrust = v.thrust_exact.unwrap_or(v.thrust);
    heading(ui, "Wings and body");
    rows(
        "##aero",
        &[
            [("CL", coef(v.cl, 3), None), ("CD", coef(v.cd, 4), None)],
            [("Lift", kn(v.lift), None), ("L/D", ld, None)],
            [("Drag", kn(v.drag), None), ("Lift / weight", format!("{:.2}", v.lift / w), None)],
        ],
    );
    heading(ui, "Vehicle");
    let mut vehicle = vec![
        [("Mass", format!("{:.2} t", v.mass / 1000.0), None), ("Physics step", format!("{:.1} ms", v.step * 1000.0), Some(DIM))],
        [("Thrust", kn(thrust), None), ("Thrust / weight", format!("{:.2}", thrust / w), None)],
    ];
    if let Some(sm) = v.margin {
        let pct = sm / v.mac.max(1e-6) * 100.0;
        let col = if sm >= 0.0 { GOOD } else { BAD };
        vehicle.push([("Static margin", format!("{pct:.0}% MAC"), Some(col)), ("", if sm >= 0.0 { "stable".into() } else { "unstable".into() }, Some(col))]);
    }
    if let Some((h, phi)) = v.ground.filter(|g| g.1 < 0.99) {
        vehicle.push([("Ground effect", format!("{h:.1} m"), None), ("Induced drag", format!("×{phi:.2}"), None)]);
    }
    if crate::game::flight::WING_FLEX.load(Ordering::Relaxed)
        || crate::game::flight::setting(crate::game::flight::S_FLEX_AERO).load(Ordering::Relaxed)
    {
        let fl_col = if v.flex_flutter >= 1.0 { Some(BAD) } else if v.flex_strain >= 0.75 { Some(WARN) } else { None };
        vehicle.push([
            ("Wing flex", format!("{:+.3} m / {:+.1}°", v.flex_tip_m, v.flex_twist_deg), fl_col),
            ("Strain", format!("{:.0}%", v.flex_strain * 100.0), fl_col),
        ]);
    }
    rows("##veh", &vehicle);
    ui.text_colored(DIM, format!("Thrust from {}", if v.thrust_source.is_empty() { "nothing" } else { &v.thrust_source }));
    if v.flex_flutter >= 1.0 {
        swatch(ui, BAD, &format!("Wing flutter (index {:.1})", v.flex_flutter));
    }
    if v.stalled > 0 {
        swatch(ui, BAD, &format!("Stall: {} of {} panels", v.stalled, v.panels));
    }
    if v.props.is_empty() {
        return;
    }
    heading(ui, "Propellers and rotors");
    let cols = [("", 1.5), ("Shaft RPS", 0.8), ("Blade RPS", 0.8), ("Angle", 0.55), ("Thrust", 0.7), ("Power", 0.7), ("", 0.85)];
    let Some(_t) = f9_table(ui, &format!("##props{n}"), &cols) else { return };
    headers(ui, &cols, 1);
    for p in &v.props {
        ui.table_next_row();
        ui.table_set_column_index(0);
        ui.text(&p.name);
        ui.table_set_column_index(1);
        right(ui, &format!("{:.1}", p.shaft), None);
        ui.table_set_column_index(2);
        right(ui, &format!("{:.1}", p.rps), None);
        ui.table_set_column_index(3);
        right(ui, &format!("{:.1}°", p.blade_deg), if p.stalled > 0.05 { Some(BAD) } else { None });
        ui.table_set_column_index(4);
        right(ui, &kn(p.thrust), None);
        ui.table_set_column_index(5);
        right(ui, &format!("{:.0} kW", p.power / 1000.0), None);
        ui.table_set_column_index(6);
        // A few % is one azimuth step of the outer blade; more is a real stall.
        if p.stalled > 0.05 {
            right(ui, &format!("Stall {:.0}%", p.stalled * 100.0), Some(BAD));
        } else if p.vrs > 0.05 {
            right(ui, &format!("Vortex ring {:.0}%", p.vrs * 100.0), Some(WARN));
        }
    }
}

// ---------- layout helpers ----------

/// Controls column on the left; `right_pane` after it takes the rest of the row.
fn left_pane(ui: &Ui) -> Option<imgui::ChildWindowToken<'_>> {
    let h = ui.content_region_avail()[1];
    ui.child_window("##controls").size([LEFT_W, h]).begin()
}

fn right_pane(ui: &Ui) -> Option<imgui::ChildWindowToken<'_>> {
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

impl ImguiRenderLoop for Overlay {
    fn initialize<'a>(&'a mut self, ctx: &mut Context, render_context: &'a mut dyn RenderContext) {
        stormworks_core::unload::note_window();
        ctx.set_ini_filename(None);
        let blank = vec![0u8; VIEW_W * VIEW_H * 4];
        match render_context.load_texture(&blank, VIEW_W as u32, VIEW_H as u32) {
            Ok(t) => self.tex = Some(t),
            Err(e) => log_line(&format!("voxel view texture failed: {e:?}")),
        }
        log_line("overlay initialised (F7 toggles the aero analysis window)");
    }

    fn before_render<'a>(&'a mut self, _ctx: &mut Context, render_context: &'a mut dyn RenderContext) {
        if self.upload {
            self.upload = false;
            if let (Some(tex), Some(img)) = (self.tex, self.img.as_ref()) {
                if let Err(e) = render_context.replace_texture(tex, &img.rgba, img.w as u32, img.h as u32) {
                    log_line(&format!("voxel view upload failed: {e:?}"));
                }
            }
        }
    }

    fn render(&mut self, ui: &mut Ui) {
        #[cfg(feature = "logging")]
        crate::hang::FRAMES.fetch_add(1, Ordering::Relaxed);
        // A panic here would unwind into the game's wglSwapBuffers and abort it.
        let ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.frame(ui))).is_ok();
        if !ok {
            self.open = false;
            self.flex_bench_live = false;
            self.clear_workbench_flex();
            self.set_world(false);
            editor::WANTED.store(false, Ordering::Relaxed);
            log_line("overlay frame panicked; window closed (see the PANIC line above)");
        }
    }

    fn message_filter(&self, io: &Io) -> MessageFilter {
        self.filter(io)
    }
}

impl Overlay {
    fn frame(&mut self, ui: &Ui) {
        let _fault = crate::fault::enter(crate::fault::stage::OVERLAY_RENDER);
        crate::paint::new_frame();
        crate::gui::toolbar::upload_icons();
        // imgui-rs builds the draw-list slice from a null pointer when a frame draws nothing,
        // which panics under debug assertions (and is UB anyway): always emit one invisible quad.
        ui.get_foreground_draw_list().add_rect([-4.0, -4.0], [-3.0, -3.0], [0.0, 0.0, 0.0, 0.01]).filled(true).build();
        if crate::settings::ANALYSIS_KEY.pressed(ui) {
            self.open = !self.open;
        }
        if crate::settings::FLIGHT_DATA_KEY.pressed(ui) {
            self.flight_data = !self.flight_data;
        }
        crate::game::flight::DEBUG_WANTED.store(self.flight_data, Ordering::Relaxed);
        if crate::settings::VEHICLES_KEY.pressed(ui) {
            self.vehicles = !self.vehicles;
        }
        if self.vehicles {
            self.draw_vehicle_list(ui);
        }
        crate::game::watch::FREE_CURSOR.store(self.vehicles, Ordering::Relaxed);
        // A couple of frames more without mouse input after closing: the game's last cursor
        // position is stale and the first move would jerk the view.
        self.mouse_hold = if self.vehicles { 2 } else { self.mouse_hold.saturating_sub(1) };
        if self.flight_data {
            self.draw_flight_data(ui);
            draw_force_arrows(ui);
        }
        editor::WANTED.store(self.open || self.world || self.flex_bench_live, Ordering::Relaxed);
        if self.open || self.world || self.flex_bench_live {
            self.pump_model();
        }
        self.bench_mode(ui);
        if self.world {
            self.publish_paint();
        }
        self.update_workbench_flex(ui);
        if !self.open {
            return;
        }
        let mut open = self.open;
        ui.window("Aero analysis##aero").size([840.0, 700.0], Condition::FirstUseEver).opened(&mut open).build(|| {
            if crate::settings::UNDO_KEY.pressed(ui) && ui.is_window_focused_with_flags(imgui::WindowFocusedFlags::ROOT_AND_CHILD_WINDOWS) {
                self.undo_designation();
            }
            self.header(ui);
            if let Some(_bar) = ui.tab_bar("##aero_tabs") {
                if let Some(m) = self.model.clone() {
                    if let Some(_t) = ui.tab_item("Sweep") {
                        ui.dummy([0.0, 4.0]);
                        self.tab_static(ui, &m);
                    }
                    if let Some(_t) = ui.tab_item("Stability") {
                        ui.dummy([0.0, 4.0]);
                        self.tab_stability(ui, &m);
                    }
                    if let Some(_t) = ui.tab_item("Simulation") {
                        ui.dummy([0.0, 4.0]);
                        self.tab_sim(ui);
                    }
                    if let Some(_t) = ui.tab_item("Area rule") {
                        ui.dummy([0.0, 4.0]);
                        self.tab_transonic(ui, &m);
                    }
                    if let Some(_t) = ui.tab_item("Wings") {
                        ui.dummy([0.0, 4.0]);
                        self.tab_voxels(ui, &m);
                    }
                    if !m.props.is_empty() {
                        if let Some(_t) = ui.tab_item("Rotors") {
                            ui.dummy([0.0, 4.0]);
                            self.tab_props(ui, &m);
                        }
                    }
                }
                if let Some(_t) = ui.tab_item("Settings") {
                    ui.dummy([0.0, 4.0]);
                    self.tab_settings(ui);
                }
            }
        });
        self.open = open;
        self.refresh_view();
    }

    fn filter(&self, io: &Io) -> MessageFilter {
        let mut f = MessageFilter::empty();
        // The F8 list owns the mouse while open (the view must not turn under the cursor);
        // keys still go to the game.
        if self.vehicles || self.mouse_hold > 0 {
            f |= MessageFilter::InputMouse | MessageFilter::InputRaw;
        }
        if !self.open && !self.bench {
            return f;
        }
        if io.want_capture_mouse {
            f |= MessageFilter::InputMouse | MessageFilter::InputRaw;
        }
        // While the window has focus the workbench gets no keys (Ctrl+Z here must not undo a
        // build step too); click outside the window to give the keyboard back to the game.
        if io.want_text_input || io.want_capture_keyboard {
            f |= MessageFilter::InputKeyboard | MessageFilter::InputRaw;
        }
        f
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
fn deform_preview_faces(
    m: &Model,
    faces: &[Face],
    states: &[crate::physics::flex::WingFlexState],
    lbs: &[crate::physics::model::LiveBody],
) -> Vec<Face> {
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
fn draw_flex_overlay(
    dl: &imgui::DrawListMut,
    project: &dyn Fn(V3) -> Option<[f32; 2]>,
    m: &Model,
    states: &[crate::physics::flex::WingFlexState],
    lbs: &[crate::physics::model::LiveBody],
    show_labels: bool,
) {
    let outline = [0.0, 0.0, 0.0, 0.8];
    let cyan = [0.15, 0.90, 1.0, 1.0];
    let ghost = [1.0, 1.0, 1.0, 0.40];
    let green = [0.25, 0.95, 0.45, 0.95];
    let orange = [1.0, 0.60, 0.15, 0.95];
    let stroke = |a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32| {
        dl.add_line(a, b, outline).thickness(thick + 2.5).build();
        dl.add_line(a, b, col).thickness(thick).build();
    };
    let ea_point_local = |spec: &crate::physics::flex::WingFlexSpec, eta: f64| -> V3 {
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let s_rel = eta * vspan;
        let s = spec.s_root + s_rel;
        let u = spec.ea_u - s_rel * spec.ea_sweep;
        spec.e_s * s + spec.e_u * u + spec.e_n * spec.n_mid
    };
    let panel_body = |pi: usize| m.panel_body(&m.panels[pi]);

    // Map active primary panel index -> short display number W0, W1, ...
    let mut wing_num = std::collections::HashMap::new();
    for (i, spec) in m.flex_specs.iter().enumerate() {
        if spec.active {
            let id = wing_num.len();
            wing_num.insert(i, id);
        }
    }

    // 1. Primary flexing wings: unbent ghost line + curved bent elastic axis + root/tip markers.
    for (&pi, &wi) in &wing_num {
        let spec = &m.flex_specs[pi];
        let st = &states[pi];
        let pb = panel_body(pi);
        let total_h = spec.prebend_h + st.q[0];
        let pose_apply = |p: V3| m.poses.get(pb).map_or(p, |t| t.apply(p));
        let root_p = pose_apply(ea_point_local(spec, 0.0));
        let tip_unbent = pose_apply(ea_point_local(spec, 1.0));
        let tip_bent = m.deform_preview_point(pb, Some(pi), ea_point_local(spec, 1.0), states, lbs);

        // Unbent reference ghost axis when visibly deformed (> 1 cm).
        if total_h.abs() > 0.01 {
            if let (Some(a), Some(b)) = (project(root_p), project(tip_unbent)) {
                dl.add_line(a, b, ghost).thickness(1.5).build();
            }
            if let (Some(a), Some(b)) = (project(tip_unbent), project(tip_bent)) {
                dl.add_line(a, b, [0.95, 0.95, 0.4, 0.75]).thickness(1.5).build();
            }
        }

        // Smooth 16-segment bent swept elastic axis.
        let mut prev = project(root_p);
        for step in 1..=16 {
            let eta = step as f64 / 16.0;
            let p_def = m.deform_preview_point(pb, Some(pi), ea_point_local(spec, eta), states, lbs);
            let cur = project(p_def);
            if let (Some(a), Some(b)) = (prev, cur) {
                stroke(a, b, cyan, 3.0);
            }
            prev = cur;
        }
        // Root clamp square (white) and tip circle (cyan).
        if let Some(s) = project(root_p) {
            dl.add_rect([s[0] - 4.5, s[1] - 4.5], [s[0] + 4.5, s[1] + 4.5], outline).filled(true).build();
            dl.add_rect([s[0] - 3.0, s[1] - 3.0], [s[0] + 3.0, s[1] + 3.0], [1.0, 1.0, 1.0, 1.0]).filled(true).build();
        }
        if let Some(s) = project(tip_bent) {
            dl.add_circle(s, 5.5, outline).filled(true).build();
            dl.add_circle(s, 4.0, cyan).filled(true).build();
            if show_labels {
                let lbl = if total_h.abs() > 0.005 {
                    format!("W{wi} {:+.0}cm", total_h * 100.0)
                } else {
                    format!("W{wi}")
                };
                dl.add_text([s[0] + 8.0, s[1] - 7.0], outline, &lbl);
                dl.add_text([s[0] + 7.0, s[1] - 8.0], cyan, &lbl);
            }
        }
    }

    // 2. Continuous followers (outboard wingtips, flaps, ailerons): green link from parent EA to follower centroid.
    for fl in &m.flex_followers {
        let Some(spec) = m.flex_specs.get(fl.parent_panel).filter(|s| s.active) else { continue };
        let Some(cp) = m.panels.get(fl.child_panel) else { continue };
        // `cp.centroid` is already in posed aero space; invert pose to get child body-local centroid.
        let c_local = m.poses.get(fl.child_body).map_or(cp.centroid, |t| pose_inv_apply(t, cp.centroid));
        let c_def = m.deform_preview_point(fl.child_body, Some(fl.child_panel), c_local, states, lbs);
        // Project follower centroid onto parent elastic axis to find its attachment point on the spar.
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
            stroke(a, b, green, 2.0);
            dl.add_circle(b, 5.0, outline).filled(true).build();
            dl.add_circle(b, 3.5, green).filled(true).build();
            if fl.whole_body {
                dl.add_circle(b, 6.5, green).thickness(1.5).build();
            }
        }
    }

    // 3. Rigid riders (pylons, tanks, landing gear, pods): orange link from parent EA -> anchor -> sub-grid CoM.
    for r in &m.flex_rides {
        let Some(spec) = m.flex_specs.get(r.parent_panel).filter(|s| s.active) else { continue };
        let vspan = spec.visual_span.max(spec.span).max(0.25);
        let eta = ((r.anchor_aero.dot(spec.e_s) - spec.s_root) / vspan).clamp(0.0, 1.0);
        let spar_def = m.deform_preview_point(r.parent_body, Some(r.parent_panel), ea_point_local(spec, eta), states, lbs);
        let anchor_def = m.deform_preview_point(r.parent_body, Some(r.parent_panel), r.anchor_aero, states, lbs);
        // Compute child sub-grid geometric centre from its components.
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
            stroke(s_pt, a_pt, orange, 2.0);
            dl.add_circle(a_pt, 4.5, outline).filled(true).build();
            dl.add_circle(a_pt, 3.0, orange).filled(true).build();
            if let Some(c_pt) = project(child_center) {
                stroke(a_pt, c_pt, orange, 2.0);
                dl.add_circle(c_pt, 6.0, outline).thickness(3.5).build();
                dl.add_circle(c_pt, 6.0, orange).thickness(2.0).build();
            }
        }
    }
}

/// Human-readable wing-flex role summary for the hovered part/panel in the F7 Wings tab.
fn flex_role_summary(
    m: &Model,
    body: usize,
    panel_opt: Option<usize>,
    states: &[crate::physics::flex::WingFlexState],
) -> (String, [f32; 4]) {
    let wing_num = |target_pi: usize| -> usize {
        (0..target_pi).filter(|&i| m.flex_specs[i].active).count()
    };
    if let Some(pi) = panel_opt {
        if let Some(spec) = m.flex_specs.get(pi).filter(|s| s.active) {
            let st = &states[pi];
            let wi = wing_num(pi);
            return (
                format!(
                    "Flex: Primary wing W{wi}  span {:.2} m  tip {:+.1} cm  twist {:+.1}°  strain {:.0}%",
                    spec.visual_span.max(spec.span),
                    (spec.prebend_h + st.q[0]) * 100.0,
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

/// Lifting panel a view face belongs to: a missile fin's own solids (or, when its fins are not
/// separate solids, the whole part) pick the fin panel; other faces their cell's panel.
fn face_panel(m: &Model, f: &view::Face) -> Option<usize> {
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

/// FAR-style lift (green, cyan on the fuselage) and drag (red) arrows, one per surface, totals at the CoM.
fn draw_force_arrows(ui: &Ui) {
    // Camera and alpha as the game drew this frame (taken around its draw, not now).
    let frame = crate::game::flight::frame_snap();
    let Some(vp) = frame.map(|f| f.vp).or_else(crate::game::flight::main_viewproj) else {
        return;
    };
    let data = crate::game::flight::DEBUG.lock().map(|d| d.clone()).unwrap_or_default();
    publish_track(&data);
    let size = ui.io().display_size;
    let dl = ui.get_background_draw_list();
    let arrow = |from: V3, vec: V3, col: [f32; 4], thick: f32| {
        let (Some(a), Some(b)) = (view::project(&vp, from, size), view::project(&vp, from + vec, size)) else {
            return;
        };
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dy * dy).sqrt();
        if len < 2.0 {
            return;
        }
        let (ux, uy, h) = (dx / len, dy / len, (len * 0.3).min(8.0 + 3.0 * thick));
        let l = [b[0] - ux * h - uy * h * 0.5, b[1] - uy * h + ux * h * 0.5];
        let r = [b[0] - ux * h + uy * h * 0.5, b[1] - uy * h - ux * h * 0.5];
        let base = [b[0] - ux * h * 0.8, b[1] - uy * h * 0.8];
        let outline = [0.0, 0.0, 0.0, 0.6];
        dl.add_line(a, base, outline).thickness(thick + 3.0).build();
        dl.add_triangle(b, l, r, outline).thickness(3.0).build();
        dl.add_line(a, base, col).thickness(thick).build();
        dl.add_triangle(b, l, r, col).filled(true).build();
        dl.add_circle(a, thick * 0.9, col).filled(true).build();
    };
    for v in &data {
        // Logarithmic length: small loads stay visible, high-g supersonic loads don't fill the screen.
        // A surface arrow is 6.4 m at 1× weight, 10.3 m at 3×, 14.9 m at 10×; totals 1.2× those.
        let w = v.weight.max(1.0);
        let scaled = |f: V3, len: f64| {
            let n = f.len();
            if n < 1e-9 {
                V3::ZERO
            } else {
                f * (len * (1.0 + 4.0 * n / w).ln() / n)
            }
        };
        // Grid-local point on `body`, placed with the matrix the game drew it with (world fallback).
        let place_on = |body: usize, local: V3, world: V3| {
            smoothed_matrix(body, frame).map(|m| xf_point(&m, local)).filter(|p| (*p - world).len() < 100.0).unwrap_or(world)
        };
        // The CoM rides on the main body (the fuselage arrow's), shifted by the same render offset.
        let mut com_shift = V3::ZERO;
        for a in &v.arrows {
            let placed = smoothed_matrix(a.body, frame).map(|m| (xf_point(&m, a.local_at), xf_dir(&m, a.local_lift), xf_dir(&m, a.local_drag)));
            // Fall back to the physics-tick placement if the render matrix disagrees wildly (wrong frame).
            let (at, lift, drag) = match placed {
                Some(p) if (p.0 - a.at).len() < 100.0 => p, // the drawn pose trails physics by up to one tick
                _ => (a.at, a.lift, a.drag),
            };
            if !a.wing {
                com_shift = at - a.at;
                note_render_motion(at, (at - a.at).len());
            }
            arrow(at, scaled(lift, 4.0), if a.wing { [0.2, 1.0, 0.2, 1.0] } else { [0.2, 0.9, 1.0, 1.0] }, 4.0);
            arrow(at, scaled(drag, 4.0), [1.0, 0.25, 0.2, 1.0], 4.0);
        }
        // CG (yellow), live centre of lift (blue), centre of thrust (magenta) on the main body; the neutral
        // point (stability reference, hollow ring) too.
        let place = |(world, local): (V3, V3)| place_on(v.main_body, local, world);
        let cot = v.thrust_at.map(|(p, _)| p);
        for (pt, fill, label) in [(v.cg, [1.0, 0.85, 0.1, 1.0], "CG"), (v.lift_at, [0.25, 0.6, 1.0, 1.0], "CoL"), (cot, [1.0, 0.3, 1.0, 1.0], "CoT")] {
            let Some(s) = pt.and_then(|p| view::project(&vp, place(p), size)) else {
                continue;
            };
            dl.add_circle(s, 9.0, [0.0, 0.0, 0.0, 0.8]).filled(true).build();
            dl.add_circle(s, 7.0, fill).filled(true).build();
            dl.add_text([s[0] + 11.0, s[1] - 8.0], fill, label);
        }
        if let Some(s) = v.col.and_then(|p| view::project(&vp, place(p), size)) {
            dl.add_circle(s, 7.0, [0.0, 0.0, 0.0, 0.8]).thickness(4.0).build();
            dl.add_circle(s, 7.0, [0.5, 0.9, 1.0, 1.0]).thickness(2.0).build();
            dl.add_text([s[0] + 11.0, s[1] + 2.0], [0.5, 0.9, 1.0, 1.0], "NP");
        }
        if let Some((p, t)) = v.thrust_at {
            arrow(place(p), scaled(t, 4.8), [1.0, 0.3, 1.0, 1.0], 6.0);
        }
        for p in &v.props {
            // Point and direction on the propeller's body as the game drew it (world fallback, as above).
            let mat = smoothed_matrix(p.body, frame).filter(|m| (xf_point(m, p.hub.1) - p.hub.0).len() < 100.0);
            let dir = |(world, d): (V3, V3)| mat.map_or(world, |m| xf_dir(&m, d));
            let hub = place_on(p.body, p.hub.1, p.hub.0);
            // Each propeller's own force: red when it drags (windmilling, braking); its thrust only
            // when there are several, since one propeller's is the centre-of-thrust arrow.
            if p.thrust < 0.0 || v.props.len() > 1 {
                arrow(hub, scaled(dir(p.force), 4.0), if p.thrust < 0.0 { [1.0, 0.25, 0.2, 1.0] } else { [1.0, 0.3, 1.0, 1.0] }, 4.0);
            }
            // The load the drive has to meet: the air's torque and power, the 2 s peak, the stalled share.
            if let Some(sp) = view::project(&vp, hub, size) {
                let mut text = format!("{:.1} kNm  {:.0} kW (peak {:.0})", p.torque / 1000.0, p.power / 1000.0, p.peak_power / 1000.0);
                if p.stalled > 0.05 {
                    text += &format!("  stall {:.0}%", p.stalled * 100.0);
                }
                let at = [sp[0] + 12.0, sp[1] + 6.0];
                dl.add_text([at[0] + 1.0, at[1] + 1.0], [0.0, 0.0, 0.0, 0.9], &text);
                dl.add_text(at, [1.0, 0.85, 0.6, 1.0], &text);
            }
            if let Some((axis, [radius, v0, vi, circ])) = p.wash {
                draw_propwash(&dl, ui.time(), &vp, size, crate::physics::model::Slipstream { hub, axis: dir(axis).norm(), radius, v0, vi }, circ);
            }
        }
        let lift = v.arrows.iter().fold(V3::ZERO, |s, a| s + a.lift);
        let drag = v.arrows.iter().fold(V3::ZERO, |s, a| s + a.drag);
        arrow(v.com + com_shift, scaled(lift, 4.8), [1.0, 1.0, 0.2, 1.0], 6.0);
        arrow(v.com + com_shift, scaled(drag, 4.8), [1.0, 0.6, 0.1, 1.0], 6.0);
    }
}

/// A propeller's slipstream (`Slipstream::wash_lines`) through the main camera, on the arrows'
/// draw list (imgui allows one borrow of the background list at a time: a second panics).
fn draw_propwash(dl: &imgui::DrawListMut, time: f64, vp: &[f64; 16], size: [f32; 2], sl: crate::physics::model::Slipstream, circ: f64) {
    let (mut drawn, mut total) = (0u32, 0u32);
    for (a, b, alpha, thick) in sl.wash_lines(circ, time) {
        total += 1;
        if let (Some(a), Some(b)) = (view::project(vp, a, size), view::project(vp, b, size)) {
            drawn += 1;
            // Dark under-stroke: pale lines alone vanish against the sky.
            dl.add_line(a, b, [0.0, 0.1, 0.2, 0.8 * alpha]).thickness(thick + 2.0).build();
            dl.add_line(a, b, [0.85, 0.97, 1.0, alpha]).thickness(thick).build();
        }
    }
    // One line per ~10 s of drawing: tells "not drawn" from "drawn but hard to see".
    static CALLS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if cfg!(feature = "logging") && CALLS.fetch_add(1, Ordering::Relaxed) % 600 == 0 {
        log_line(&format!("propwash: {drawn} of {total} segments in view, radius {:.2} m, speeds {:.1} + {:.1} m/s", sl.radius, sl.v0, sl.vi));
    }
}

/// One log line per 600 frames: how often the fuselage arrow's render placement moved between frames
/// (every frame = interpolated, smooth; ~tick rate = the matrix is per physics tick) and its offset from physics.
fn note_render_motion(at: V3, off: f64) {
    static S: Mutex<(V3, u32, u32, f64)> = Mutex::new((V3::ZERO, 0, 0, 0.0));
    let mut s = S.lock().unwrap_or_else(|p| p.into_inner());
    if at != s.0 {
        s.2 += 1;
    }
    s.0 = at;
    s.1 += 1;
    s.3 = s.3.max(off);
    if s.1 >= 600 {
        log_line(&format!("arrows: render placement moved in {} of {} frames, max {:.2} m from tick position", s.2, s.1, s.3));
        *s = (at, 0, 0, 0.0);
    }
}

/// The exact matrix the game drew this body with in the frame `f`: its interpolation between the two
/// builds ending at `f.ts`, by `f.alpha`.
fn smoothed_matrix(body: usize, f: Option<crate::game::flight::FrameSnap>) -> Option<[f64; 16]> {
    // Exact: the matrix the game drew this body with (draw capture), when it was matched.
    if let Some(m) = crate::game::drawcap::drawn(body) {
        diag(|d| d.cases[3] += 1);
        return Some(m);
    }
    let Some(f) = f else {
        return crate::game::flight::body_render_matrix(body);
    };
    let h = crate::game::flight::BUILT_HISTORY.lock().ok()?.get(&body).cloned().unwrap_or_default();
    let (prev, cur, case) = match h.iter().position(|(t, _)| *t == f.ts) {
        Some(i) => (h[i.saturating_sub(1)].1, h[i].1, 0),
        // The game built again after our last record (update thread hasn't reached our hook yet):
        // that build's pose is already in body+0x308.
        None if h.last().is_some_and(|(t, _)| *t < f.ts) => (h.last()?.1, crate::game::flight::body_built_matrix(body)?, 1),
        None => {
            let m = h.first().map(|x| x.1).or_else(|| crate::game::flight::body_built_matrix(body))?;
            (m, m, 2)
        }
    };
    diag(|d| {
        d.frames += 1;
        d.cases[case] += 1;
        d.alpha_min = d.alpha_min.min(f.alpha);
        d.alpha_max = d.alpha_max.max(f.alpha);
    });
    Some(interp(&prev, &cur, f.alpha))
}

#[derive(Default)]
struct Diag {
    frames: u32,
    cases: [u32; 4],
    alpha_min: f32,
    alpha_max: f32,
}

/// Smoothing diagnostics, one log line per 4000 samples.
fn diag(f: impl FnOnce(&mut Diag)) {
    static D: LazyLock<Mutex<Diag>> = LazyLock::new(|| Mutex::new(Diag { alpha_min: 9.0, ..Default::default() }));
    let mut d = D.lock().unwrap_or_else(|p| p.into_inner());
    f(&mut d);
    if d.frames + d.cases[3] >= 4000 {
        log_line(&format!(
            "arrows smoothing: {} exact from the draw, else {} matched a recorded build, {} one build newer, {} no match; alpha {:.2}..{:.2}",
            d.cases[3], d.cases[0], d.cases[1], d.cases[2], d.alpha_min, d.alpha_max
        ));
        *d = Diag { alpha_min: 9.0, ..Default::default() };
    }
}

/// The game's `matrix_interp_prev_cur` on f32 copies, translations taken relative to `cur` (exact: the
/// translation part is a linear lerp), so f32 keeps millimetres far from the origin.
fn interp(prev: &[f64; 16], cur: &[f64; 16], alpha: f32) -> [f64; 16] {
    let t = [cur[12], cur[13], cur[14]];
    let rel = |m: &[f64; 16]| -> [f32; 16] { std::array::from_fn(|k| (if (12..15).contains(&k) { m[k] - t[k - 12] } else { m[k] }) as f32) };
    let (p, c) = (rel(prev), rel(cur));
    let mut out = [0f32; 16];
    match crate::game::flight::MATRIX_INTERP.get() {
        Some(f) => unsafe { f(p.as_ptr(), c.as_ptr(), alpha, out.as_mut_ptr()) },
        None => out = std::array::from_fn(|k| p[k] + (c[k] - p[k]) * alpha),
    }
    std::array::from_fn(|k| out[k] as f64 + if (12..15).contains(&k) { t[k - 12] } else { 0.0 })
}

/// Bodies the next frame's draw capture should look for, with their recorded poses [build n-1, build n].
fn publish_track(data: &[crate::game::flight::VehicleDebug]) {
    let mut track: Vec<usize> = Vec::new();
    for a in data.iter().flat_map(|v| v.arrows.iter()) {
        if !track.contains(&a.body) {
            track.push(a.body);
        }
    }
    *crate::game::drawcap::TRACK.lock().unwrap_or_else(|p| p.into_inner()) = track;
}


