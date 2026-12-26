//! The workbench analysis window (F7), modelled on FAR's editor GUI: Sweep, Stability,
//! Simulation, Area rule, plus a voxel view where wings and control roles are designated,
//! propeller and rotor peaks, and settings.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use imgui::{self, Condition, Context, Io, TextureId, Ui};
use stormworks_core::overlay::{InputFilter, OverlayApp, TextureStore};

use crate::defs::Library;
use crate::game::editor::{self, Snapshot};
use crate::logging::log_line;
use crate::math::V3;
use crate::physics::model::{Coeffs, Designations, Model, Stability};
use crate::gui::widgets::*;
use crate::vehicle::Comp;
use crate::gui::view::{self, Camera, Face, Image};

const VIEW_W: usize = 760;
const VIEW_H: usize = 460;

mod analysis;
mod flex;
mod flight_hud;
mod vehicles;
mod workbench;

/// Workbench pre-UI pass (`stormworks_core::ui_pass`): drawn under the game's workbench UI.
pub(crate) fn draw_workbench_pre_ui(canvas: &mut stormworks_core::canvas2d::Canvas, size: [f32; 2]) {
    flex::draw_flex_pre_ui(canvas, size);
    workbench::draw_hover_pre_ui(canvas, size);
}

/// In-flight pre-UI pass (`stormworks_core::ui_pass`): drawn under the game's HUD.
pub(crate) fn draw_flight_pre_ui(canvas: &mut stormworks_core::canvas2d::Canvas, size: [f32; 2]) {
    flight_hud::draw_force_arrows_pre_ui(canvas, size);
}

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
    gforce_slider: AltSliderState,
    /// Wings tab: wing-flex connection visualizer & live workbench bend preview.
    flex_show_conn: bool,
    flex_bench_live: bool,
    flex_load_g: f32,
    flex_load_slider: AltSliderState,
    stiff_slider: AltSliderState,
    stiff_before_drag: Option<Designations>,
    /// Memoization key for published workbench flex preview: (model_ptr, load_g, stiff, posed).
    flex_pub_key: Option<(usize, u32, u32, bool)>,
    /// Cached modular jet engine topology analysis for the workbench vehicle: (model_ptr, marks_gen, engines).
    modjet_cache: Option<(usize, u64, Vec<crate::modjet::graph::EngineAssembly>)>,
    /// Modular Jets tab: sweep altitude (m) and cached Mach curves: (model_ptr, marks_gen, alt_bits, per-engine (dry_kn, wet_kn)).
    modjet_alt: f32,
    modjet_curves: Option<(usize, u64, u32, Vec<(Vec<f64>, Vec<f64>)>)>,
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
            gforce_slider: AltSliderState::default(),
            flex_show_conn: true,
            flex_bench_live: false,
            flex_load_g: 0.0,
            flex_load_slider: AltSliderState::default(),
            stiff_slider: AltSliderState::default(),
            stiff_before_drag: None,
            flex_pub_key: None,
            modjet_cache: None,
            modjet_alt: 0.0,
            modjet_curves: None,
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
}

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

impl OverlayApp for Overlay {
    fn initialize(&mut self, ctx: &mut Context, textures: &mut dyn TextureStore) {
        stormworks_core::unload::note_window();
        ctx.set_ini_filename(None);
        let blank = vec![0u8; VIEW_W * VIEW_H * 4];
        match textures.load_texture(&blank, VIEW_W as u32, VIEW_H as u32) {
            Ok(t) => self.tex = Some(t),
            Err(e) => log_line(&format!("voxel view texture failed: {e}")),
        }
        log_line("overlay initialised (F7 toggles the aero analysis window)");
    }

    fn before_render(&mut self, _ctx: &mut Context, textures: &mut dyn TextureStore) {
        if self.upload {
            self.upload = false;
            if let (Some(tex), Some(img)) = (self.tex, self.img.as_ref()) {
                if let Err(e) = textures.replace_texture(tex, &img.rgba, img.w as u32, img.h as u32) {
                    log_line(&format!("voxel view upload failed: {e}"));
                }
            }
        }
    }

    fn render(&mut self, ui: &mut Ui) {
        #[cfg(feature = "logging")]
        crate::hang::FRAMES.fetch_add(1, Ordering::Relaxed);
        // A panic here would unwind into the game's SwapBuffers and abort it.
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

    fn input_filter(&self, io: &Io) -> InputFilter {
        self.filter(io)
    }
}

#[cfg(feature = "standalone")]
impl hudhook::ImguiRenderLoop for Overlay {
    fn initialize<'a>(&'a mut self, ctx: &mut Context, render_context: &'a mut dyn hudhook::RenderContext) {
        struct Adapter<'a>(&'a mut dyn hudhook::RenderContext);
        impl TextureStore for Adapter<'_> {
            fn load_texture(&mut self, rgba: &[u8], width: u32, height: u32) -> Result<TextureId, String> {
                self.0.load_texture(rgba, width, height).map_err(|e| format!("{e:?}"))
            }
            fn replace_texture(&mut self, id: TextureId, rgba: &[u8], width: u32, height: u32) -> Result<(), String> {
                self.0.replace_texture(id, rgba, width, height).map_err(|e| format!("{e:?}"))
            }
        }
        OverlayApp::initialize(self, ctx, &mut Adapter(render_context));
    }

    fn before_render<'a>(&'a mut self, ctx: &mut Context, render_context: &'a mut dyn hudhook::RenderContext) {
        struct Adapter<'a>(&'a mut dyn hudhook::RenderContext);
        impl TextureStore for Adapter<'_> {
            fn load_texture(&mut self, rgba: &[u8], width: u32, height: u32) -> Result<TextureId, String> {
                self.0.load_texture(rgba, width, height).map_err(|e| format!("{e:?}"))
            }
            fn replace_texture(&mut self, id: TextureId, rgba: &[u8], width: u32, height: u32) -> Result<(), String> {
                self.0.replace_texture(id, rgba, width, height).map_err(|e| format!("{e:?}"))
            }
        }
        OverlayApp::before_render(self, ctx, &mut Adapter(render_context));
    }

    fn render(&mut self, ui: &mut Ui) {
        OverlayApp::render(self, ui);
    }

    fn message_filter(&self, io: &Io) -> hudhook::MessageFilter {
        let f = self.filter(io);
        let mut out = hudhook::MessageFilter::empty();
        if f.contains(InputFilter::KEYBOARD) {
            out |= hudhook::MessageFilter::InputKeyboard;
        }
        if f.contains(InputFilter::MOUSE) {
            out |= hudhook::MessageFilter::InputMouse;
        }
        if f.contains(InputFilter::RAW) {
            out |= hudhook::MessageFilter::InputRaw;
        }
        out
    }
}

impl Overlay {
    /// The F8 list shows over the 3D game view only (not the pause menu or map).
    fn vehicles_visible(&self) -> bool {
        self.vehicles && crate::game::flight::main_viewproj().is_some() && !stormworks_core::ui_pass::pause_open() && !stormworks_core::ui_pass::map_open()
    }

    /// The F7 window hides under the pause menu, the game's workbench dialogs and the in-game map.
    fn open_visible(&self) -> bool {
        self.open
            && !stormworks_core::ui_pass::pause_open()
            && !(editor::editor_active() && !stormworks_core::toolbar::workbench_ui_clear())
            && !(stormworks_core::ui_pass::sim_rendering() && stormworks_core::ui_pass::map_open())
    }

    /// Whether a flight-time overlay window (F8 or F7) currently needs the cursor unlocked and
    /// mouse input withheld from the 3D camera.
    fn free_cursor_wanted(&self) -> bool {
        self.vehicles_visible() || (self.open_visible() && stormworks_core::ui_pass::in_flight_3d())
    }

    /// F7 / F8 / F9 toggle only while no pause menu or workbench dialog is up.
    fn hotkeys_allowed(&self) -> bool {
        !stormworks_core::ui_pass::pause_open() && !(editor::editor_active() && !stormworks_core::toolbar::workbench_ui_clear())
    }

    fn frame(&mut self, ui: &Ui) {
        crate::rotor::audio::watchdog();
        crate::modjet::audio::watchdog();
        let _fault = crate::fault::enter(crate::fault::stage::OVERLAY_RENDER);
        crate::paint::new_frame();
        crate::gui::toolbar::upload_icons();
        // imgui-rs builds the draw-list slice from a null pointer when a frame draws nothing,
        // which panics under debug assertions (and is UB anyway): always emit one invisible quad.
        ui.get_foreground_draw_list().add_rect([-4.0, -4.0], [-3.0, -3.0], [0.0, 0.0, 0.0, 0.01]).filled(true).build();
        crate::settings::poll_keys();
        let hotkeys = self.hotkeys_allowed() && !ui.io().want_text_input;
        if (hotkeys && crate::settings::ANALYSIS_KEY.pressed(ui)) || crate::settings::take_fallback_analysis() {
            self.open = !self.open;
        }
        if (hotkeys && crate::settings::FLIGHT_DATA_KEY.pressed(ui)) || crate::settings::take_fallback_flight_data() {
            self.flight_data = !self.flight_data;
        }
        crate::game::flight::DEBUG_WANTED.store(self.flight_data, Ordering::Relaxed);
        flight_hud::FLIGHT_DATA_ON.store(self.flight_data, Ordering::Relaxed);
        if (hotkeys && crate::settings::VEHICLES_KEY.pressed(ui)) || crate::settings::take_fallback_vehicles() {
            self.vehicles = !self.vehicles;
        }
        let vehicles = self.vehicles_visible();
        if vehicles {
            self.draw_vehicle_list(ui);
        }
        let free_cursor = self.free_cursor_wanted();
        crate::game::watch::FREE_CURSOR.store(free_cursor, Ordering::Relaxed);
        // A couple of frames more without mouse input after closing: the game's last cursor
        // position is stale and the first move would jerk the view.
        self.mouse_hold = if free_cursor { 2 } else { self.mouse_hold.saturating_sub(1) };
        if self.flight_data && stormworks_core::ui_pass::in_flight_3d() {
            self.draw_flight_data(ui);
        }
        editor::WANTED.store(self.open || self.world || self.flex_bench_live, Ordering::Relaxed);
        if self.open || self.world || self.flex_bench_live {
            self.pump_model();
        }
        self.bench_mode(ui);
        if self.world {
            self.publish_paint();
        }
        self.update_workbench_flex();
        if !self.open_visible() {
            return;
        }
        let mut open = self.open;
        ui.window("Aero analysis##aero").size([840.0, 700.0], Condition::FirstUseEver).opened(&mut open).build(|| {
            if crate::settings::UNDO_KEY.pressed(ui) && ui.is_window_focused_with_flags(imgui::WindowFocusedFlags::ROOT_AND_CHILD_WINDOWS) {
                self.undo_designation();
            }
            self.header(ui);
            if let Some(m) = self.model.clone() {
                self.refresh_modjets(&m);
            } else {
                self.modjet_cache = None;
                self.modjet_curves = None;
            }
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
                    if self.modjet_cache.as_ref().is_some_and(|c| !c.2.is_empty()) {
                        if let Some(_t) = ui.tab_item("Modular Jets") {
                            ui.dummy([0.0, 4.0]);
                            self.tab_modjets(ui, &m);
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

    fn filter(&self, io: &Io) -> InputFilter {
        let mut f = InputFilter::NONE;
        // The F8 list (and F7 in flight) owns the mouse while open (the view must not turn under
        // the cursor); keys still go to the game.
        if self.free_cursor_wanted() || self.mouse_hold > 0 {
            f |= InputFilter::MOUSE | InputFilter::RAW;
        }
        let bench = self.bench && stormworks_core::toolbar::workbench_ui_clear() && !stormworks_core::ui_pass::pause_open();
        if !self.open_visible() && !bench {
            return f;
        }
        if io.want_capture_mouse {
            f |= InputFilter::MOUSE | InputFilter::RAW;
        }
        // While the window has focus the workbench gets no keys (Ctrl+Z here must not undo a
        // build step too); click outside the window to give the keyboard back to the game.
        if io.want_text_input || io.want_capture_keyboard {
            f |= InputFilter::KEYBOARD | InputFilter::RAW;
        }
        f
    }
}
