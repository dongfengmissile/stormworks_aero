//! Native "Aero wings" button in the workbench top toolbar (after the game's own buttons,
//! `stormworks_core::toolbar`).
//!
//! The toggle switches the editor to the inert tool mode and the plugin owns left clicks in the 3D
//! view (picking on the vehicle, applied by the overlay). Its side shelves pick the tool, role and
//! aerofoil. See re-workbench round 13.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;

use stormworks_core::toolbar::*;

use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};

/// Our action id (the game's run to ~62; unknown ids only play the click sound).
const MY_ID: i32 = 200;
const ICON: &str = "propulsion";

/// Tool picked on the side shelf (0 wing blocks, 1 control role, 2 aerofoil), the role (index into
/// `Role::ALL`) and the aerofoil (index into `AEROFOILS`); set from the shelf clicks.
pub(crate) static TOOL: AtomicUsize = AtomicUsize::new(0);
pub(crate) static ROLE: AtomicUsize = AtomicUsize::new(1);
/// Aerofoil shelf category (0 lifting surfaces, 1 missile fins) and the pick in each.
pub(crate) static FOIL_CAT: AtomicUsize = AtomicUsize::new(0);
pub(crate) static FOIL: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(crate::physics::wing::FIN_DEFAULT)];

/// The aerofoil picked on the shelves (index into `AEROFOILS`).
pub(crate) fn foil() -> usize {
    FOIL[FOIL_CAT.load(Ordering::Relaxed).min(1)].load(Ordering::Relaxed)
}

/// `AEROFOILS` range offered in each aerofoil category (the grid section is never offered).
fn foil_range(cat: usize) -> std::ops::Range<usize> {
    use crate::physics::wing::{FoilKind, AEROFOILS};
    let kind = if cat == 0 { FoilKind::Wing } else { FoilKind::Fin };
    let first = AEROFOILS.iter().position(|a| a.kind == kind).unwrap_or(0);
    first..first + AEROFOILS[first..].iter().take_while(|a| a.kind == kind).count()
}
/// Wing blocks tool: 0 mark blocks, 1 fill body, 2 merge wings, 3 eraser.
pub(crate) static WING_MODE: AtomicUsize = AtomicUsize::new(0);
const ID_WING: i32 = 231;
const ID_UNDO: i32 = 241;
const ID_REDO: i32 = 242;
const ID_RESET: i32 = 243;
const ID_RESET_YES: i32 = 244;
const ID_RESET_NO: i32 = 245;
const ID_DETECT: i32 = 247;
const ID_POSE: i32 = 248;
/// A click on Detect wings the overlay has not applied yet.
pub(crate) static DETECT_REQ: AtomicBool = AtomicBool::new(false);
/// Workbench Pose (a standalone toggle, off at start): sub-grids shown and analysed at the
/// mechanisms plugin's workbench joint settings. Every other button of the mode is greyed out
/// while it is on, so nothing is marked on a moved sub-grid.
pub(crate) static POSE_ON: AtomicBool = AtomicBool::new(false);
/// The mechanisms plugin is loaded and can show the pose (the overlay's poll).
pub(crate) static POSE_AVAILABLE: AtomicBool = AtomicBool::new(false);
static POSE_BTN: AtomicUsize = AtomicUsize::new(0);
/// Every other button of the mode's shelves, greyed out while the pose shows.
static LOCKED_BTNS: Mutex<Vec<usize>> = Mutex::new(Vec::new());
/// Mouse over the 3D view (no UI element under it) while the mode is on: normalised view
/// position as `CLICK`. For the hover preview and drag painting.
static POINTER: Mutex<Option<[f32; 2]>> = Mutex::new(None);

pub(crate) fn pointer() -> Option<[f32; 2]> {
    *POINTER.lock().ok()?
}
/// A confirmed Reset the overlay has not applied yet.
pub(crate) static RESET_REQ: AtomicBool = AtomicBool::new(false);
/// The game's confirm dialog with our Reset text (built with the shelves, child of the interface),
/// and whether it is up (clicks then belong to it, not to the vehicle).
static RESET_DIALOG: AtomicUsize = AtomicUsize::new(0);
pub(crate) static RESET_ASKING: AtomicBool = AtomicBool::new(false);
/// Undo / redo clicks not yet applied by the overlay.
pub(crate) static UNDO_REQ: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
/// The Undo / Redo buttons of the first shelf, so their enabled state can follow the history.
static UNDO_BTN: AtomicUsize = AtomicUsize::new(0);
static REDO_BTN: AtomicUsize = AtomicUsize::new(0);
/// Whether the overlay has anything to undo / redo; a click with nothing to do is ignored.
pub(crate) static CAN_UNDO: AtomicBool = AtomicBool::new(false);
pub(crate) static CAN_REDO: AtomicBool = AtomicBool::new(false);
pub(crate) static REDO_REQ: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
const ID_TOOL: i32 = 201;
const ID_ROLE: i32 = 211;
const ID_FOIL_CAT: i32 = 291;
/// Aerofoil buttons: `ID_FOIL` + index into `AEROFOILS`.
const ID_FOIL: i32 = 301;

/// Side shelves (game thread): tools, wing modes, roles, aerofoil categories, lifting-surface
/// aerofoils, missile-fin aerofoils, the toolbar they were built for, and the help tips
/// (`build_tips` order).
static SHELVES: Mutex<(usize, [usize; 6], [usize; 9])> = Mutex::new((0, [0; 6], [0; 9]));

/// Our button.
static BUTTON: AtomicUsize = AtomicUsize::new(0);
/// The plugin's wing mode is on (button selected and the editor idle).
static ACTIVE: AtomicBool = AtomicBool::new(false);
/// A left press in the 3D view while active: normalised view position (x right, y down, -1..1).
static CLICK: Mutex<Option<[f32; 2]>> = Mutex::new(None);

pub(crate) fn active() -> bool {
    ACTIVE.load(Ordering::Relaxed) && crate::game::editor::editor_active()
}

pub(crate) fn take_click() -> Option<[f32; 2]> {
    CLICK.lock().ok()?.take()
}

/// Our icons (tools/icons.py): DXT5 mips 64..4 px, written into the free lower half of the game's
/// icon atlas (1024², DXT5, 11 mips) on a 64-aligned grid so every mip stays block aligned.
#[cfg(feature = "standalone")]
const ICONS: [(&str, &[u8]); 23] = [
    ("aero_foil", include_bytes!("../../assets/icons/aero_foil.bc3")),
    ("aero_x1", include_bytes!("../../assets/icons/aero_x1.bc3")),
    ("aero_twinotter", include_bytes!("../../assets/icons/aero_twinotter.bc3")),
    ("aero_cessna", include_bytes!("../../assets/icons/aero_cessna.bc3")),
    ("aero_spitfire", include_bytes!("../../assets/icons/aero_spitfire.bc3")),
    ("aero_extra", include_bytes!("../../assets/icons/aero_extra.bc3")),
    ("aero_f86", include_bytes!("../../assets/icons/aero_f86.bc3")),
    ("aero_a320", include_bytes!("../../assets/icons/aero_a320.bc3")),
    ("aero_f4", include_bytes!("../../assets/icons/aero_f4.bc3")),
    ("aero_f104", include_bytes!("../../assets/icons/aero_f104.bc3")),
    ("aero_role_none", include_bytes!("../../assets/icons/aero_role_none.bc3")),
    ("aero_pitch", include_bytes!("../../assets/icons/aero_pitch.bc3")),
    ("aero_roll", include_bytes!("../../assets/icons/aero_roll.bc3")),
    ("aero_yaw", include_bytes!("../../assets/icons/aero_yaw.bc3")),
    ("aero_flap", include_bytes!("../../assets/icons/aero_flap.bc3")),
    ("aero_wingblocks", include_bytes!("../../assets/icons/aero_wingblocks.bc3")),
    ("aero_detect", include_bytes!("../../assets/icons/aero_detect.bc3")),
    ("aero_missile", include_bytes!("../../assets/icons/aero_missile.bc3")),
    ("aero_m_sparrow", include_bytes!("../../assets/icons/aero_m_sparrow.bc3")),
    ("aero_m_amraam", include_bytes!("../../assets/icons/aero_m_amraam.bc3")),
    ("aero_m_sidewinder", include_bytes!("../../assets/icons/aero_m_sidewinder.bc3")),
    ("aero_m_hellfire", include_bytes!("../../assets/icons/aero_m_hellfire.bc3")),
    ("aero_m_rocket", include_bytes!("../../assets/icons/aero_m_rocket.bc3")),
];
#[cfg(not(feature = "standalone"))]
const ICON_NAMES: [&str; 23] = [
    "aero_foil", "aero_x1", "aero_twinotter", "aero_cessna", "aero_spitfire", "aero_extra",
    "aero_f86", "aero_a320", "aero_f4", "aero_f104", "aero_role_none", "aero_pitch",
    "aero_roll", "aero_yaw", "aero_flap", "aero_wingblocks", "aero_detect", "aero_missile",
    "aero_m_sparrow", "aero_m_amraam", "aero_m_sidewinder", "aero_m_hellfire", "aero_m_rocket",
];
/// Aircraft / missile icon per aerofoil, in `AEROFOILS` order (the grid section is not offered).
const FOIL_ICONS: [&str; 15] = [
    "aero_x1",
    "aero_twinotter",
    "aero_cessna",
    "aero_spitfire",
    "aero_extra",
    "aero_f86",
    "aero_a320",
    "aero_f4",
    "aero_f104",
    "aero_m_sparrow",
    "aero_m_amraam",
    "aero_m_sidewinder",
    "aero_m_hellfire",
    "aero_m_rocket",
    "mechanics",
];
const _: () = assert!(FOIL_ICONS.len() >= crate::physics::wing::AEROFOILS.len());

/// Atlas pixel origin of icon `i` (8 per row, 128 px apart, from (64, 576)).
fn icon_origin(i: usize) -> (u32, u32) {
    (64 + 128 * (i as u32 % 8), 576 + 128 * (i as u32 / 8))
}

/// GL texture of the icon atlas our regions point into (render thread uploads when it changes).
static ICON_TEX: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
static ICONS_UPLOADED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Register our icon regions in the UI context (game thread, before buttons use them). False if
/// the atlas could not be found (buttons then fall back to stock icons).
unsafe fn register_icons(f: &Fns, ctx: usize) -> bool {
    let Some((tex, gl, size)) = atlas_of(f, ctx, "propulsion") else { return false };
    if size != [1024, 1024] {
        log_line("toolbar: icon atlas is not the expected 1024² texture; stock icons");
        return false;
    }
    #[cfg(feature = "standalone")]
    let names = ICONS.iter().map(|(n, _)| *n);
    #[cfg(not(feature = "standalone"))]
    let names = ICON_NAMES.iter().copied();
    for (i, name) in names.enumerate() {
        if (f.icon_find)(ctx, &mut gstr(f, name)) == 0 {
            let (x, y) = icon_origin(i);
            (f.icon_add_region)(ctx, &mut gstr(f, name), tex, x, x + 64, y, y + 64);
        }
    }
    ICON_TEX.store(gl, Ordering::SeqCst);
    // The game thread normally draws too: then the pixels go in now and the buttons have their
    // icons from the first frame, instead of once the overlay has started.
    if gl_current() {
        upload_icons();
    }
    true
}

/// An OpenGL context is current on this thread. Checked before `paint::gl()`, which would cache
/// "no GL" for good if first asked without one.
fn gl_current() -> bool {
    let Some(f) = crate::paint::gl_proc(c"wglGetCurrentContext") else { return false };
    unsafe { std::mem::transmute::<usize, unsafe extern "system" fn() -> usize>(f)() != 0 }
}

/// GL context current (render thread, or the game thread at registration): write our icon pixels
/// into the atlas texture once per texture.
pub(crate) fn upload_icons() {
    let tex = ICON_TEX.load(Ordering::SeqCst);
    if tex == 0 || ICONS_UPLOADED.load(Ordering::Relaxed) == tex {
        return;
    }
    let Some(gl) = crate::paint::gl() else { return };
    ICONS_UPLOADED.store(tex, Ordering::Relaxed);
    unsafe {
        let (mut prev, mut pbo) = (0i32, 0i32);
        (gl.get_integerv)(0x8069, &mut prev); // GL_TEXTURE_BINDING_2D
        (gl.get_integerv)(0x88EF, &mut pbo); // GL_PIXEL_UNPACK_BUFFER_BINDING: a bound PBO turns our pointer into an offset
        (gl.bind_buffer)(0x88EC, 0);
        (gl.bind_texture)(0x0DE1, tex);
        let mut uploaded = 0usize;
        #[cfg(feature = "standalone")]
        for (i, (_, data)) in ICONS.iter().enumerate() {
            let (x0, y0) = icon_origin(i);
            let mut off = 0usize;
            for k in 0..5 {
                let side = 64u32 >> k;
                let len = (side as usize / 4).pow(2) * 16;
                let Some(level) = data.get(off..off + len) else {
                    break;
                };
                (gl.compressed_tex_sub_image_2d)(
                    0x0DE1,
                    k as i32,
                    (x0 >> k) as i32,
                    (y0 >> k) as i32,
                    side as i32,
                    side as i32,
                    0x83F3,
                    len as i32,
                    level.as_ptr().cast(),
                );
                off += len;
            }
            uploaded += 1;
        }
        #[cfg(not(feature = "standalone"))]
        for (i, name) in ICON_NAMES.iter().enumerate() {
            let Some(data) = swml::assets::read(&format!("icons/{name}.bc3")) else {
                continue;
            };
            let (x0, y0) = icon_origin(i);
            let mut off = 0usize;
            for k in 0..5 {
                let side = 64u32 >> k;
                let len = (side as usize / 4).pow(2) * 16;
                let Some(level) = data.get(off..off + len) else {
                    break;
                };
                (gl.compressed_tex_sub_image_2d)(
                    0x0DE1,
                    k as i32,
                    (x0 >> k) as i32,
                    (y0 >> k) as i32,
                    side as i32,
                    side as i32,
                    0x83F3,
                    len as i32,
                    level.as_ptr().cast(),
                );
                off += len;
            }
            uploaded += 1;
        }
        (gl.bind_texture)(0x0DE1, prev as u32);
        (gl.bind_buffer)(0x88EC, pbo as u32);
        log_line(&format!("toolbar: {uploaded} icons written into atlas texture {tex}"));
    }
}

/// The three side shelves for the current interface (game thread, after it finished building).
unsafe fn build_shelves(f: &Fns, iface: usize, ctx: usize) -> [usize; 6] {
    use crate::physics::wing::{Role, AEROFOILS};
    // Old buttons die with the old interface: never call into them if this build fails.
    UNDO_BTN.store(0, Ordering::SeqCst);
    REDO_BTN.store(0, Ordering::SeqCst);
    POSE_BTN.store(0, Ordering::SeqCst);
    LOCKED_BTNS.lock().unwrap_or_else(|p| p.into_inner()).clear();
    let own = register_icons(f, ctx);
    let tools = [
        (if own { "aero_wingblocks" } else { "blocks" }, "Wing Blocks", "Mark blocks as wing surfaces."),
        ("vehicle_control", "Control Role", "Click a control surface or hinged sub-grid to assign the selected control role."),
        (
            if own { "aero_foil" } else { "mechanics" },
            "Aerofoil",
            "Click a wing to assign the selected aerofoil.",
        ),
    ];
    let wing_items = [
        ("paint_mode", "Mark Blocks", "Shift+Click a wing to select it, then click or drag over blocks to add them to it, over other wings too. Ctrl+Click or drag starts a new wing. Click off the vehicle to deselect."),
        ("paint_fill", "Fill Body", "Click a block to add its entire sub-grid to the selected wing (Shift+Click: select a wing, Ctrl+Click: a new wing)."),
        ("component", "Merge Wings", "Click a wing, then click another wing to merge them."),
        ("erase", "Eraser", "Click or drag over wing blocks to unmark them. Ctrl+Click unmarks a whole wing."),
    ];
    let wing_actions = [
        (if own { "aero_detect" } else { "mechanics" }, "Detect Wings", "Automatically detect thin wing structures and assign control surface roles.", ID_DETECT, false),
    ];
    let icons =
        if own { ["aero_role_none", "aero_pitch", "aero_roll", "aero_yaw", "aero_flap"] } else { ["action_cross", "arrows", "rotate", "orbit", "resize"] };
    let roles: Vec<(String, String)> = Role::ALL
        .iter()
        .map(|r| {
            (
                format!("Role: {}", r.name()),
                match r {
                    Role::None => "Fixed wing (no control input).".to_string(),
                    Role::Pitch => "Pitch control surface (elevator / stabilator).".to_string(),
                    Role::Roll => "Roll control surface (aileron).".to_string(),
                    Role::Yaw => "Yaw control surface (rudder).".to_string(),
                    Role::Flap => "Flap (increases lift and drag when deployed).".to_string(),
                },
            )
        })
        .collect();
    let role_items: Vec<(&str, &str, &str)> = roles.iter().zip(icons).map(|((t, d), i)| (i, t.as_str(), d.as_str())).collect();
    let foil_items = |cat: usize| -> Vec<(&str, &str, &str)> {
        foil_range(cat).map(|i| (if own { FOIL_ICONS[i] } else { "mechanics" }, AEROFOILS[i].name, AEROFOILS[i].note)).collect()
    };
    let cats = [
        (if own { "aero_foil" } else { "mechanics" }, "Lifting Surfaces", "Aerofoils for wings, tails, and control surfaces."),
        (
            if own { "aero_missile" } else { "mechanics" },
            "Missile Fins",
            "Aerofoils for rocket and missile fins.",
        ),
    ];
    let pick = |cat: usize| FOIL[cat].load(Ordering::Relaxed).saturating_sub(foil_range(cat).start);
    let tool_actions = [
        ("undo", "Undo", "Undo the last wing, role, or aerofoil change.", ID_UNDO, false),
        ("redo", "Redo", "Redo the last undone change.", ID_REDO, false),
        ("action_cross", "Reset", "Clear all wing marks, control roles, and aerofoils on this vehicle.", ID_RESET, false),
        (
            "mechanics",
            "Workbench Pose",
            "Show and analyse sub-grids at their Workbench Angle and Offset settings (needs the Mechanisms plugin). Marking is off while the pose shows.",
            ID_POSE,
            true,
        ),
    ];
    let mut locked = Vec::new();
    let mut shelf = |x: f32, items: &[(&str, &str, &str)], id0: i32, sel: usize, actions: &[(&str, &str, &str, i32, bool)]| {
        let (s, items, actions) = build_shelf(f, iface, ctx, x, items, id0, sel, actions);
        locked.extend(items.iter().chain(&actions).copied().filter(|&b| b != 0));
        (s, actions)
    };
    let (tools_shelf, b) = shelf(0.0, &tools, ID_TOOL, TOOL.load(Ordering::Relaxed), &tool_actions);
    UNDO_BTN.store(b.first().copied().unwrap_or(0), Ordering::SeqCst);
    REDO_BTN.store(b.get(1).copied().unwrap_or(0), Ordering::SeqCst);
    let pose = b.get(3).copied().unwrap_or(0);
    let shelves = [
        tools_shelf,
        shelf(0.17, &wing_items, ID_WING, WING_MODE.load(Ordering::Relaxed).min(3), &wing_actions).0,
        shelf(0.17, &role_items, ID_ROLE, ROLE.load(Ordering::Relaxed), &[]).0,
        shelf(0.17, &cats, ID_FOIL_CAT, FOIL_CAT.load(Ordering::Relaxed), &[]).0,
        shelf(0.34, &foil_items(0), ID_FOIL + foil_range(0).start as i32, pick(0), &[]).0,
        shelf(0.34, &foil_items(1), ID_FOIL + foil_range(1).start as i32, pick(1), &[]).0,
    ];
    // Undo and Redo follow the history on their own (`tick`).
    let (undo, redo) = (UNDO_BTN.load(Ordering::SeqCst), REDO_BTN.load(Ordering::SeqCst));
    locked.retain(|&b| b != pose && b != undo && b != redo);
    *LOCKED_BTNS.lock().unwrap_or_else(|p| p.into_inner()) = locked;
    POSE_BTN.store(pose, Ordering::SeqCst);
    shelves
}

/// The bottom-left `(i)` tips of the mode, hidden until `tick` shows them: select wing, new wing
/// (mark), new wing (fill), deselect, merge, erase wing, role, aerofoil, pose.
unsafe fn build_tips(iface: usize, ctx: usize) -> [usize; 9] {
    let key = |b: &stormworks_core::bind::Bind| Some(b.bracket_label()).filter(|l| !l.is_empty()).unwrap_or_else(|| "[unbound]".into());
    let (sel, pick) = (key(&crate::settings::WING_SELECT_KEY), key(&crate::settings::WING_PICK_KEY));
    [
        format!("Hold {sel} + click a wing to select it"),
        format!("Hold {pick} + click or drag to start a new wing"),
        format!("Hold {pick} + click a sub-grid to start a new wing"),
        "Click empty space to deselect wing".into(),
        "Click a wing, then click another wing to merge them".into(),
        format!("Hold {pick} + click to unmark a whole wing"),
        "Click a control surface or hinged sub-grid to assign role".into(),
        "Click a wing to assign the selected aerofoil".into(),
        "Workbench Pose is active (turn it off to edit wings)".into(),
    ]
    .map(|t| add_help_tip(iface, ctx, &t))
}

unsafe fn append(f: &Fns, toolbar: usize, shelf: usize, ctx: usize) {
    BUTTON.store(add_tool_toggle(f, toolbar, shelf, ctx, ICON, MY_ID, "Aero Wings", "Mark wings, assign control roles, and pick aerofoils directly on the vehicle."), Ordering::SeqCst);
}

unsafe fn event(editor: usize, i: i32) {
    if i == ID_POSE {
        POSE_ON.store(!POSE_ON.load(Ordering::Relaxed) && POSE_AVAILABLE.load(Ordering::Relaxed), Ordering::Relaxed);
        return;
    }
    // The pose shows: the mode's other buttons are greyed out (a click that still comes is dropped).
    if POSE_ON.load(Ordering::Relaxed) && i != MY_ID && i != ID_RESET_NO {
        return;
    }
    if (ID_TOOL..ID_TOOL + 3).contains(&i) {
        TOOL.store((i - ID_TOOL) as usize, Ordering::Relaxed);
    } else if (ID_ROLE..ID_ROLE + 5).contains(&i) {
        ROLE.store((i - ID_ROLE) as usize, Ordering::Relaxed);
    } else if i == ID_UNDO {
        if CAN_UNDO.load(Ordering::Relaxed) {
            UNDO_REQ.fetch_add(1, Ordering::Relaxed);
        }
    } else if i == ID_REDO {
        if CAN_REDO.load(Ordering::Relaxed) {
            REDO_REQ.fetch_add(1, Ordering::Relaxed);
        }
    } else if i == ID_RESET {
        set_shown(RESET_DIALOG.load(Ordering::SeqCst), true, false);
    } else if i == ID_RESET_YES || i == ID_RESET_NO {
        set_shown(RESET_DIALOG.load(Ordering::SeqCst), false, false);
        RESET_REQ.store(i == ID_RESET_YES, Ordering::Relaxed);
    } else if i == ID_DETECT {
        DETECT_REQ.store(true, Ordering::Relaxed);
    } else if (ID_WING..ID_WING + 4).contains(&i) {
        WING_MODE.store((i - ID_WING) as usize, Ordering::Relaxed);
    } else if (ID_FOIL_CAT..ID_FOIL_CAT + 2).contains(&i) {
        FOIL_CAT.store((i - ID_FOIL_CAT) as usize, Ordering::Relaxed);
    } else if (ID_FOIL..ID_FOIL + crate::physics::wing::AEROFOILS.len() as i32).contains(&i) {
        let a = (i - ID_FOIL) as usize;
        if let Some(cat) = (0..2).find(|&c| foil_range(c).contains(&a)) {
            FOIL[cat].store(a, Ordering::Relaxed);
        }
    } else if i == MY_ID {
        mode_clicked(editor, BUTTON.load(Ordering::SeqCst));
    }
}

unsafe fn click(_editor: usize, at: [f32; 2]) {
    if ACTIVE.load(Ordering::Relaxed) && workbench_ui_clear() && !stormworks_core::ui_pass::pause_open() {
        *CLICK.lock().unwrap_or_else(|p| p.into_inner()) = Some(at);
    }
}

/// Editor tick (game thread): the shelves, the reset dialog, the mode.
unsafe fn tick(f: &Fns, editor: usize, bar: Option<(usize, usize)>) {
    let Some((toolbar, iface)) = bar else {
        ACTIVE.store(false, Ordering::Relaxed);
        return;
    };
    let on = selected(BUTTON.load(Ordering::SeqCst)) && idle(editor);
    // Side shelves: built once per interface (children of it, freed with it), shown with the mode.
    let mut sh = SHELVES.lock().unwrap_or_else(|p| p.into_inner());
    if sh.0 != toolbar {
        sh.1 = build_shelves(f, iface, editor + OFF_UI_CTX);
        sh.2 = build_tips(iface, editor + OFF_UI_CTX);
        sh.0 = toolbar;
        // The game's own confirm screen (as Clear vehicle's), with our text and button ids.
        let (mut title, mut body) = (gstr(f, "RESET WINGS"), gstr(f, "Clear all wing marks, control roles, and aerofoils from this vehicle?"));
        let dlg = (f.op_new)(0xE8);
        if dlg >= PTR_MIN {
            (f.dialog_ctor)(dlg, &mut title, &mut body, 1, 1, ID_RESET_YES, ID_RESET_NO);
            (f.add_child)(iface, editor + OFF_UI_CTX, dlg);
            stormworks_core::toolbar::track_added(iface, dlg);
        }
        RESET_DIALOG.store(dlg, Ordering::SeqCst);
        log_line(&format!("toolbar: side shelves built {:x?}", sh.1));
    }
    let dlg = RESET_DIALOG.load(Ordering::SeqCst);
    let mut asking = dlg >= PTR_MIN && readable(dlg + 0x81, 1) && *((dlg + 0x81) as *const u8) != 0;
    if asking && !on {
        set_shown(dlg, false, true);
        asking = false;
    }
    // The dark screen behind a dialog is the interface's own background element (the game fades
    // it in for its dialog states): held on while ours is up, as any state change turns it off.
    let bg = if readable(iface + OFF_IFACE_BACKGROUND, 8) { read_usize_at(iface + OFF_IFACE_BACKGROUND) } else { 0 };
    let was = RESET_ASKING.swap(asking, Ordering::Relaxed);
    if bg >= PTR_MIN && readable(bg, 0x70) {
        if asking {
            *((bg + 0x1C) as *mut u8) = 1; // visible, so its fade runs
            *((bg + 0x6C) as *mut u8) = 1; // fade in
        } else if was {
            *((bg + 0x6C) as *mut u8) = 0; // fades out and hides itself
        }
    }
    let tool = TOOL.load(Ordering::Relaxed);
    let cat = FOIL_CAT.load(Ordering::Relaxed);
    // Shelves hide under the game's own dialogs and the pause menu.
    let editing = iface_editing(iface) && !stormworks_core::ui_pass::pause_open();
    for (k, &shelf) in sh.1.iter().enumerate() {
        // Aerofoil: its category shelf, then the picked category's sections beside it. The
        // shelves draw over the dialog's background, so they go while it asks.
        let want = on && !asking && editing && (k == 0 || k == tool + 1 || (tool == 2 && k == 4 + cat));
        if shelf >= PTR_MIN && readable(shelf + 0x81, 1) && (*((shelf + 0x81) as *const u8) != 0) != want {
            set_shown(shelf, want, false);
        }
    }
    let tips = sh.2;
    drop(sh);
    *POINTER.lock().unwrap_or_else(|p| p.into_inner()) = if on && !asking { pointer_over_view(editor) } else { None };
    // Workbench Pose: only with the mechanisms plugin; while on, the rest of the mode is greyed out.
    let ctx = editor + OFF_UI_CTX;
    if !POSE_AVAILABLE.load(Ordering::Relaxed) {
        POSE_ON.store(false, Ordering::Relaxed);
    }
    let posed = POSE_ON.load(Ordering::Relaxed);
    let pose_btn = POSE_BTN.load(Ordering::SeqCst);
    set_enabled(pose_btn, ctx, POSE_AVAILABLE.load(Ordering::Relaxed));
    set_lit(pose_btn, posed);
    for &b in LOCKED_BTNS.lock().unwrap_or_else(|p| p.into_inner()).iter() {
        set_enabled(b, ctx, !posed);
    }
    set_enabled(UNDO_BTN.load(Ordering::SeqCst), ctx, CAN_UNDO.load(Ordering::Relaxed) && !posed);
    set_enabled(REDO_BTN.load(Ordering::SeqCst), ctx, CAN_REDO.load(Ordering::Relaxed) && !posed);
    let tips_on = on && !asking && editing;
    let wing_mode = WING_MODE.load(Ordering::Relaxed).min(3);
    let wing = tips_on && !posed && tool == 0;
    let want = [
        wing && wing_mode <= 1,
        wing && wing_mode == 0,
        wing && wing_mode == 1,
        wing && wing_mode <= 1,
        wing && wing_mode == 2,
        wing && wing_mode == 3,
        tips_on && !posed && tool == 1,
        tips_on && !posed && tool == 2,
        tips_on && posed,
    ];
    for (popup, show) in tips.into_iter().zip(want) {
        set_help_tip_shown(iface, ctx, popup, show);
    }
    if ACTIVE.swap(on, Ordering::Relaxed) != on {
        log_line(&format!("toolbar: Aero wings mode {}", if on { "on" } else { "off" }));
    }
}

/// The toolbar hooks with the Aero wings button. Call under `crate::hook::Exclusive`.
pub(crate) unsafe fn install() {
    if let Err(e) = stormworks_core::toolbar::install(Plugin { append, event, click, tick }) {
        log_line(&format!("{e} (Aero wings button)"));
    }
    if let Some(rva) = stormworks_core::addrs::get().panel_show {
        let base = crate::state::MODULE_BASE.load(Ordering::SeqCst);
        if let Err(e) = install_jet_panel(base, rva) {
            log_line(&e);
        }
    }
}

type PanelShow = unsafe extern "system" fn(usize, u8);
static ORIGINAL_PANEL_SHOW: stormworks_core::hook::Original<PanelShow> = stormworks_core::hook::Original::new();
/// Embedded editor component properties panel offset inside `game_state_vehicle_editor`.
const OFF_EDITOR_PANEL: usize = 0x8F0;

unsafe fn install_jet_panel(base: usize, rva: usize) -> Result<(), String> {
    #[cfg(feature = "standalone")]
    {
        crate::hook::install_rva("jet panel", base, Some(rva), panel_show_detour as *mut std::ffi::c_void, &ORIGINAL_PANEL_SHOW).map(|_| ())
    }
    #[cfg(not(feature = "standalone"))]
    {
        let at = base + rva;
        if crate::hook::verify(at, &[]) && swml::hook_address!(at, panel_show_detour, ORIGINAL_PANEL_SHOW) {
            Ok(())
        } else {
            Err(format!("jet panel hook failed at {at:#x}"))
        }
    }
}

unsafe extern "system" fn panel_show_detour(panel: usize, show: u8) {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_PANEL_SHOW) else { return };
    if show != 0 && panel >= PTR_MIN && readable(panel, 0x38) {
        let win = read_usize_at(panel + 0x20);
        let opening = win >= PTR_MIN && readable(win + 0x60, 1) && *((win + 0x60) as *const u8) == 0;
        if opening {
            let comp = read_usize_at(panel);
            let ctx = panel.wrapping_sub(OFF_EDITOR_PANEL) + OFF_UI_CTX;
            let _ = std::panic::catch_unwind(|| add_jet_rows(comp, ctx, panel));
        }
    }
    orig(panel, show);
}

pub(crate) unsafe fn install_prop_panel(base: usize, rva: usize) -> Result<(), String> {
    #[cfg(feature = "standalone")]
    {
        crate::hook::install_rva("prop panel", base, Some(rva), prop_panel_detour as *mut std::ffi::c_void, &ORIGINAL_PROP_PANEL).map(|_| ())
    }
    #[cfg(not(feature = "standalone"))]
    {
        let at = base + rva;
        if crate::hook::verify(at, &[]) && swml::hook_address!(at, prop_panel_detour, ORIGINAL_PROP_PANEL) {
            Ok(())
        } else {
            Err(format!("prop panel hook failed at {at:#x}"))
        }
    }
}

// --- Blade width row in the part's configuration panel (knowledge/editor-ui.md "Component
// configuration panel").

pub(crate) static ORIGINAL_PROP_PANEL: stormworks_core::hook::Original<PartPanel> = stormworks_core::hook::Original::new();

/// Blade width, % of the part's own.
static WIDTH: SliderRow = SliderRow::new();
/// Rotor mast tilt, degrees (+ toward the part's front, the way forward cyclic tilts the disc).
static TILT: SliderRow = SliderRow::new();
/// Rotor hub type: `Hub::ALL` in order.
static HUB: DropdownRow = DropdownRow::new();
/// Blade count of a teetering rotor or a tail rotor head that fixes it: only that count
/// (replaces the game's 2..8 row).
static BLADES: DropdownRow = DropdownRow::new();
/// Tail rotor head (`marks::TailStyle::ALL` in order) and cant, degrees (`marks::TAIL_CANT_RANGE`).
static TAIL_STYLE: DropdownRow = DropdownRow::new();
static TAIL_CANT: SliderRow = SliderRow::new();
/// Rotor blade stiffness, % of a typical blade's.
static STIFF: SliderRow = SliderRow::new();
/// Rotor lag damping, % of the hub's own (not on teetering heads).
static LAG: SliderRow = SliderRow::new();
/// Blade length, the game's own setting (`comp+0x294`, the blades drawn at `0.8 + 0.4 x` their
/// size), shown as the game shows it (`x` in %), 0..400 % instead of the game's 0..100 %.
static LENGTH: SliderRow = SliderRow::new();
const LENGTH_MAX: f32 = 400.0;
/// Aircraft Propeller look and thrust line (`marks::PropStyle`).
static PROP_BLADE: DropdownRow = DropdownRow::new();
static SPINNER: DropdownRow = DropdownRow::new();
static SPINNER_SIZE: SliderRow = SliderRow::new();
static SPINNER_MOUNT: DropdownRow = DropdownRow::new();
static SPINNER_PAINT: DropdownRow = DropdownRow::new();
static SIDE_THRUST: SliderRow = SliderRow::new();
static DOWN_THRUST: SliderRow = SliderRow::new();
/// Modular jet part Select-menu settings (`marks::JetMark`).
static JET_INTAKE: DropdownRow = DropdownRow::new();
static JET_BPR: SliderRow = SliderRow::new();
static JET_SPOOL: DropdownRow = DropdownRow::new();
static JET_COMP_TYPE: DropdownRow = DropdownRow::new();
static JET_COMP_STAGES: SliderRow = SliderRow::new();
static JET_TURB_STAGES: SliderRow = SliderRow::new();
static JET_STAGE_PR: SliderRow = SliderRow::new();
static JET_SPOOL_RATE: SliderRow = SliderRow::new();
static JET_PLUME_SCALE: SliderRow = SliderRow::new();
static JET_FUEL_TRIM: SliderRow = SliderRow::new();
static JET_GEAR: SliderRow = SliderRow::new();
static JET_GOV_RPS: SliderRow = SliderRow::new();
static JET_REHEAT: SliderRow = SliderRow::new();
static JET_PLUME: DropdownRow = DropdownRow::new();
static JET_NOZZLE_STYLE: DropdownRow = DropdownRow::new();
static JET_TVC_STYLE: DropdownRow = DropdownRow::new();
static JET_VEC_MODE: DropdownRow = DropdownRow::new();
static JET_MAX_ANGLE: SliderRow = SliderRow::new();
static JET_NOZZLE_SIZE: DropdownRow = DropdownRow::new();
static JET_OFF_X: SliderRow = SliderRow::new();
static JET_OFF_Y: SliderRow = SliderRow::new();
static JET_OFF_Z: SliderRow = SliderRow::new();
static JET_CANT_P: SliderRow = SliderRow::new();
static JET_CANT_Y: SliderRow = SliderRow::new();
static JET_NOZZLE_CAP: CheckboxRow = CheckboxRow::new();
static JET_SHOW_TUNNEL: CheckboxRow = CheckboxRow::new();
/// Definition flag of the parts the game gives its own Blade Length row (the coaxial rotors).
const DEF_FLAG_LENGTH_ROW: u32 = 0x4000_0000;
const DEF_FLAG_WATER: u32 = 2;

pub(crate) unsafe extern "system" fn prop_panel_detour(comp: usize, ctx: usize, panel: usize) {
    let Some(orig) = stormworks_core::hook::get_orig(&ORIGINAL_PROP_PANEL) else { return };
    // The game's own Blade Length row (coaxial rotors, 0..100 %) would clamp a longer blade and
    // write it back every frame: its flag is cleared while the game builds the panel and ours is
    // added instead. The workbench builds panels on the main thread, with the sim stopped.
    let flags = if readable(comp + 0x58, 8) { read_usize_at(comp + 0x58) + crate::offsets::OFF_DEF_PROP_FLAGS } else { 0 };
    let had = flags >= PTR_MIN && readable(flags, 4) && read_u32_at(flags) & DEF_FLAG_LENGTH_ROW != 0;
    if had {
        *(flags as *mut u32) &= !DEF_FLAG_LENGTH_ROW;
    }
    // A teetering rotor has two blades, a tail rotor head may fix its count: the game's 2..8 row
    // is left out the same way (its test byte cleared) and `add_prop_rows` adds one with only that.
    let addrs = stormworks_core::addrs::get();
    let lock = locked_blades(comp).filter(|_| addrs.blade_row_test.is_some());
    let test = if lock.is_some() { read_usize_at(comp + 0x58) } else { 0 };
    let test = if test >= PTR_MIN && readable(test, 8) { read_usize_at(test) + crate::offsets::OFF_DEF_MESH1 } else { 0 };
    let shown = test >= PTR_MIN && readable(test, 1) && *(test as *const u8) != 0;
    if let Some(n) = lock {
        *((comp + crate::offsets::OFF_PROP_BLADES) as *mut u32) = n;
    }
    if shown {
        *(test as *mut u8) = 0;
    }
    // Aircraft Propeller and tail rotor: Collective is the blade pitch, so the game's Blade Pitch
    // row (a fixed offset added to it) goes, and selecting the part sets that offset to 0. The
    // water bit hides the row; with flags & 4 the game's Blade Count row still shows (`flags&2 && flags&4`).
    let def_flags = if flags >= PTR_MIN && readable(flags, 4) { read_u32_at(flags) } else { 0 };
    let prop = def_flags & (DEF_FLAG_WATER | 4) == 4
        && crate::game::editor::def_name(read_usize_at(comp + 0x58)).is_some_and(|n| crate::marks::aircraft_propeller(&n) || crate::marks::tail_rotor(&n))
        && addrs.pitch_row_test.is_some()
        && readable(comp + crate::offsets::OFF_PROP_PITCH, 4);
    let hide_count = prop && lock.is_some();
    if prop {
        *((comp + crate::offsets::OFF_PROP_PITCH) as *mut i32) = 0;
        *(flags as *mut u32) |= DEF_FLAG_WATER;
        if hide_count {
            *(flags as *mut u32) &= !4;
        }
    }
    orig(comp, ctx, panel);
    if prop {
        if hide_count {
            *(flags as *mut u32) |= 4;
        }
        *(flags as *mut u32) &= !DEF_FLAG_WATER;
    }
    if shown {
        *(test as *mut u8) = 1;
    }
    if had {
        *(flags as *mut u32) |= DEF_FLAG_LENGTH_ROW;
    }
    let _ = std::panic::catch_unwind(|| add_prop_rows(comp, ctx, panel));
}

unsafe fn add_prop_rows(comp: usize, ctx: usize, panel: usize) {
    if !readable(comp + 0x58, 8) {
        return;
    }
    // Air propellers and rotors with blades, the parts the plugin flies (`defs`: air_blades).
    let def = read_usize_at(comp + 0x58);
    if def < PTR_MIN || !readable(def + crate::offsets::OFF_DEF_PROP_FLAGS, 4) || read_u32_at(def + crate::offsets::OFF_DEF_PROP_FLAGS) & 2 != 0 {
        return;
    }
    let mesh = read_usize_at(def);
    if mesh < PTR_MIN || !readable(mesh + crate::offsets::OFF_DEF_MESH1, 8) || read_usize_at(mesh + crate::offsets::OFF_DEF_MESH1) == 0 {
        return;
    }
    let mark = crate::marks::get(comp).unwrap_or_default();
    if let Some(n) = locked_blades(comp) {
        BLADES.add(comp, ctx, panel, "Blade Count", &[(n, format!("{n} Blades").as_str())], n);
    }
    if readable(comp + crate::offsets::OFF_PROP_LENGTH, 4) {
        let l = f32::from_bits(read_u32_at(comp + crate::offsets::OFF_PROP_LENGTH));
        let l = if l.is_finite() { (l * 100.0).round().clamp(0.0, LENGTH_MAX) } else { 50.0 };
        LENGTH.add(comp, ctx, panel, "Blade Length", "%.0f%%", l, (0.0, LENGTH_MAX, 1.0));
    }
    let w = mark.blade_width.unwrap_or(1.0);
    let (lo, hi) = crate::marks::BLADE_WIDTH_RANGE;
    WIDTH.add(comp, ctx, panel, "Blade Width", "%.0f%%", (w * 100.0).round(), (lo * 100.0, hi * 100.0, 5.0));
    if crate::game::editor::def_name(def).is_some_and(|n| crate::marks::aircraft_propeller(&n)) {
        add_propeller_rows(comp, ctx, panel, mark.prop.unwrap_or_default());
    }
    if crate::game::editor::def_name(def).is_some_and(|n| crate::marks::tail_rotor(&n)) {
        use crate::marks::TailStyle;
        let opts: Vec<(u32, &str)> = TailStyle::ALL.iter().enumerate().map(|(i, s)| (i as u32, s.label())).collect();
        let style = TailStyle::of(mark.tail, prop_blades(comp));
        TAIL_STYLE.add(comp, ctx, panel, "Tail Rotor Style", &opts, style.index() as u32);
        let (lo, hi) = crate::marks::TAIL_CANT_RANGE;
        TAIL_CANT.add(comp, ctx, panel, "Cant Angle", "%.0f deg", mark.mast_tilt.unwrap_or(0.0).round(), (lo, hi, 1.0));
    }
    // Rotors (cyclic and collective: `PropDef::rotor`), not propellers or tail rotors; a coaxial
    // head stacks on the shaft, so it has no tilt.
    let coaxial = mark.hub.is_some_and(crate::physics::prop::Hub::coaxial);
    if read_u32_at(def + crate::offsets::OFF_DEF_PROP_FLAGS) & 4 == 0 && !coaxial {
        let (lo, hi) = crate::marks::MAST_TILT_RANGE;
        TILT.add(comp, ctx, panel, "Mast Tilt", "%.0f deg", mark.mast_tilt.unwrap_or(0.0).round(), (lo, hi, 1.0));
    }
    // Parts flown as rotors (flapping blades): rotors with cyclic.
    if read_u32_at(def + crate::offsets::OFF_DEF_PROP_FLAGS) & 4 == 0 {
        use crate::physics::prop::Hub;
        // The coaxial heads only on parts with a top power connection to stack on.
        let stacks = top_connection(def);
        let opts: Vec<(u32, &str)> = Hub::ALL.iter().enumerate().filter(|(_, h)| stacks || !h.coaxial() || mark.hub == Some(**h)).map(|(i, h)| (i as u32, h.name())).collect();
        let hub = Hub::of(mark.hub);
        let v = Hub::ALL.iter().position(|&x| x == hub).unwrap_or(0) as u32;
        HUB.add(comp, ctx, panel, "Hub Type", &opts, v);
        let (lo, hi) = crate::marks::BLADE_STIFFNESS_RANGE;
        STIFF.add(comp, ctx, panel, "Blade Stiffness", "%.0f%%", (mark.blade_stiffness.unwrap_or(1.0) * 100.0).round(), (lo * 100.0, hi * 100.0, 5.0));
        if hub != Hub::Teetering {
            let (lo, hi) = crate::marks::LAG_DAMPING_RANGE;
            LAG.add(comp, ctx, panel, "Lag Damping", "%.0f%%", (mark.lag_damping.unwrap_or(1.0) * 100.0).round(), (lo * 100.0, hi * 100.0, 5.0));
        }
    }
}

/// The Aircraft Propeller's own rows: its look and thrust line.
unsafe fn add_propeller_rows(comp: usize, ctx: usize, panel: usize, p: crate::marks::PropStyle) {
    use crate::marks::*;
    fn opts<T: Copy>(all: &[T], label: fn(T) -> &'static str) -> Vec<(u32, &'static str)> {
        all.iter().enumerate().map(|(i, &v)| (i as u32, label(v))).collect()
    }
    PROP_BLADE.add(comp, ctx, panel, "Blade Shape", &opts(BladeShape::ALL, BladeShape::label), p.blade.index() as u32);
    // Pass-through (the last shape) only with its power connection hooked in.
    let mut shapes = opts(SpinnerShape::ALL, SpinnerShape::label);
    if !crate::rotor::propport::hooks::live() {
        shapes.retain(|s| s.0 as usize != SpinnerShape::PassThrough.index());
    }
    SPINNER.add(comp, ctx, panel, "Spinner", &shapes, p.spinner.index() as u32);
    SPINNER_SIZE.add(comp, ctx, panel, "Spinner Size", "%.0f", p.spinner_size as f32, (SPINNER_BLOCKS.0 as f32, SPINNER_BLOCKS.1 as f32, 1.0));
    SPINNER_MOUNT.add(comp, ctx, panel, "Spinner Mount", &opts(SpinnerMount::ALL, SpinnerMount::label), p.mount.index() as u32);
    SPINNER_PAINT.add(comp, ctx, panel, "Spinner Paint", &opts(SpinnerPaint::ALL, SpinnerPaint::label), p.paint.index() as u32);
    let m = THRUST_OFFSET_MAX;
    SIDE_THRUST.add(comp, ctx, panel, "Side Thrust", "%.1f deg", p.side as f32 / 10.0, (-m, m, 0.5));
    DOWN_THRUST.add(comp, ctx, panel, "Down Thrust", "%.1f deg", p.down as f32 / 10.0, (-m, m, 0.5));
}

/// Change a part's propeller style (none left when it is back to the defaults).
fn set_style(comp: usize, f: impl FnOnce(&mut crate::marks::PropStyle)) {
    let mut m = crate::marks::get(comp).unwrap_or_default();
    let mut p = m.prop.unwrap_or_default();
    f(&mut p);
    m.prop = (p != crate::marks::PropStyle::default()).then_some(p);
    crate::marks::set(comp, Some(m), true);
}

/// Change a modular jet part's Select-menu settings (cleared when back to defaults).
fn set_jet_mark(comp: usize, f: impl FnOnce(&mut crate::marks::JetMark)) {
    let mut m = crate::marks::get(comp).unwrap_or_default();
    let mut j = m.jet.unwrap_or_default();
    f(&mut j);
    m.jet = (j != crate::marks::JetMark::default()).then_some(j);
    crate::marks::set(comp, Some(m), true);
}

unsafe fn jet_spec(comp: usize) -> Option<&'static crate::modjet::catalog::PartSpec> {
    if comp < PTR_MIN || !readable(comp + crate::offsets::OFF_COMP_DEF, 8) {
        return None;
    }
    let def = read_usize_at(comp + crate::offsets::OFF_COMP_DEF);
    crate::modjet::catalog::lookup(&crate::game::editor::def_name(def)?)
}

/// True when `comp` is a turbofan whose bypass ratio is determined geometrically by fan vs core size.
unsafe fn fan_uses_dynamic_bpr(comp: usize, fan_size: crate::modjet::catalog::SizeClass) -> bool {
    use crate::modjet::catalog::SizeClass;
    if fan_size >= SizeClass::Huge {
        return true;
    }
    if fan_size == SizeClass::Small {
        return false;
    }
    let veh = crate::game::editor::editor_vehicle();
    if veh == 0 {
        return false;
    }
    let Some((comps, _, ptrs)) = crate::game::editor::vehicle_comps(veh) else {
        return false;
    };
    let nodes: Vec<crate::modjet::graph::NodeInput> = comps
        .iter()
        .zip(&ptrs)
        .enumerate()
        .filter(|(_, (c, _))| crate::modjet::catalog::lookup(&c.def).is_some())
        .map(|(i, (c, &p))| crate::modjet::graph::NodeInput {
            index: i,
            comp_ptr: p,
            def: c.def.clone(),
            pos: c.pos,
            rot: c.rot,
            body: c.body,
            mirror: c.mirror,
            mark: crate::marks::get(p).and_then(|m| m.jet).unwrap_or_default(),
        })
        .collect();
    let links = crate::game::editor::vehicle_rope_links(veh);
    let asms = crate::modjet::graph::analyze_nodes_with_links(&nodes, &links);
    asms.iter().any(|a| a.comp_ptrs.contains(&comp) && a.spec.fan_size > a.spec.core_size)
}

/// Add native Select-menu dropdowns and sliders for modular jet (`aj_*`) parts.
unsafe fn add_jet_rows(comp: usize, ctx: usize, panel: usize) {
    use crate::marks::*;
    use crate::modjet::catalog::{PartKind, SizeClass};
    let Some(spec) = jet_spec(comp) else {
        return;
    };
    let j = crate::marks::get(comp).and_then(|m| m.jet).unwrap_or_default();
    fn opts<T: Copy>(all: &[T], label: fn(T) -> &'static str) -> Vec<(u32, &'static str)> {
        all.iter().enumerate().map(|(i, &v)| (i as u32, label(v))).collect()
    }
    fn selected<T: PartialEq>(styles: &[T], style: T) -> u32 {
        styles.iter().position(|v| *v == style).unwrap_or(0) as u32
    }
    fn nozzle_sizes(size: SizeClass) -> &'static [(u32, &'static str)] {
        match size {
            SizeClass::Small => &[(0, "1x1"), (1, "2x2")],
            SizeClass::Medium => &[(0, "3x3"), (1, "4x4")],
            SizeClass::Large => &[(0, "5x5"), (1, "6x6"), (2, "7x7")],
            SizeClass::Huge => &[(0, "7x7")],
            SizeClass::Wide => &[(0, "9x9")],
            SizeClass::Jumbo => &[(0, "11x11")],
            SizeClass::Mega => &[(0, "13x13")],
        }
    }
    match spec.kind {
        PartKind::Intake if spec.is_block_variant() => {}
        PartKind::Intake => {
            let styles = JetIntakeType::for_size(spec.size);
            JET_INTAKE.add(comp, ctx, panel, "Intake Style", &opts(styles, JetIntakeType::label), selected(styles, j.intake_for_size(spec.size)));
        }
        PartKind::Fan => {
            if !fan_uses_dynamic_bpr(comp, spec.size) {
                let (lo, hi) = JET_BPR_RANGE;
                JET_BPR.add(comp, ctx, panel, "Bypass Ratio", "%.1f", j.bpr(), (lo, hi, 0.1));
            }
        }
        PartKind::Compressor => {
            let (s_lo, s_hi) = j.comp_stages_range();
            let (p_lo, p_hi) = JET_STAGE_PR_RANGE;
            JET_COMP_TYPE.add(comp, ctx, panel, "Compressor Type", &opts(JetSpool::ALL, JetSpool::comp_label), j.spool.index() as u32);
            JET_COMP_STAGES.add(comp, ctx, panel, "Stages", "%.0f", j.comp_stages() as f32, (s_lo as f32, s_hi as f32, 1.0));
            JET_STAGE_PR.add(comp, ctx, panel, "Stage Pressure", "%.2f:1", j.stage_pr(), (p_lo, p_hi, 0.01));
        }
        PartKind::Combustor => {
            let (lo, hi) = JET_FUEL_TRIM_RANGE;
            JET_FUEL_TRIM.add(comp, ctx, panel, "Fuel Scale", "%.2f", j.fuel_trim(), (lo, hi, 0.05));
            let (lo, hi) = JET_SPOOL_RATE_RANGE;
            JET_SPOOL_RATE.add(comp, ctx, panel, "Spool Speed", "%.1fx", j.spool_rate(), (lo, hi, 0.1));
        }
        PartKind::Turbine => {
            let (t_lo, t_hi) = JET_TURB_STAGES_RANGE;
            JET_SPOOL.add(comp, ctx, panel, "Drive Shaft", &opts(JetSpool::ALL, JetSpool::label), j.spool.index() as u32);
            JET_TURB_STAGES.add(comp, ctx, panel, "Stages", "%.0f", j.turb_stages() as f32, (t_lo as f32, t_hi as f32, 1.0));
        }
        PartKind::Pto => {
            let (glo, ghi) = JET_GEAR_RANGE;
            JET_GEAR.add(comp, ctx, panel, "Gear Ratio", "%.2f", j.gear_ratio(), (glo, ghi, 0.05));
            let (rlo, rhi) = JET_GOV_RPS_RANGE;
            JET_GOV_RPS.add(comp, ctx, panel, "Target RPS", "%.0f RPS", j.gov_rps_f32(), (rlo, rhi, 1.0));
        }
        PartKind::Afterburner => {
            let (lo, hi) = JET_REHEAT_RANGE;
            JET_REHEAT.add(comp, ctx, panel, "Afterburner Boost", "%.2fx", j.reheat_boost(), (lo, hi, 0.05));
            JET_PLUME.add(comp, ctx, panel, "Exhaust Flame", &opts(JetPlumeStyle::ALL, JetPlumeStyle::label), j.plume.index() as u32);
            let (lo, hi) = JET_PLUME_SCALE_RANGE;
            JET_PLUME_SCALE.add(comp, ctx, panel, "Flame Scale", "%.2fx", j.plume_scale(), (lo, hi, 0.05));
        }
        PartKind::NozzleVar => {
            let styles = JetNozzleStyle::for_size(spec.size);
            let style = j.nozzle_style.clamp_for_size(spec.size);
            JET_NOZZLE_STYLE.add(comp, ctx, panel, "Nozzle Style", &opts(styles, JetNozzleStyle::label), selected(styles, style));
            let size_opts = nozzle_sizes(spec.size);
            let cur_extra = j.nozzle_size_extra.min(spec.size.max_nozzle_extra()) as u32;
            JET_NOZZLE_SIZE.add(comp, ctx, panel, "Nozzle Size", size_opts, cur_extra);
            let off = j.nozzle_offset_m();
            let (olo, ohi) = JET_NOZZLE_OFFSET_RANGE;
            JET_OFF_X.add(comp, ctx, panel, "Offset X", "%.3f m", off[0], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            JET_OFF_Y.add(comp, ctx, panel, "Offset Y", "%.3f m", off[1], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            JET_OFF_Z.add(comp, ctx, panel, "Offset Z", "%.3f m", off[2], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            let (clo, chi) = JET_NOZZLE_CANT_RANGE;
            JET_CANT_P.add(comp, ctx, panel, "Cant Pitch", "%.1f deg", j.nozzle_cant_pitch_deg(), (clo, chi, 0.5));
            JET_CANT_Y.add(comp, ctx, panel, "Cant Yaw", "%.1f deg", j.nozzle_cant_yaw_deg(), (clo, chi, 0.5));
            JET_NOZZLE_CAP.add(comp, ctx, panel, "Inner Bulkhead", j.nozzle_cap_enabled());
        }
        PartKind::NozzleTvc => {
            let styles = JetTvcStyle::for_size(spec.size);
            let style = j.tvc_style.clamp_for_size(spec.size);
            JET_TVC_STYLE.add(comp, ctx, panel, "Nozzle Style", &opts(styles, JetTvcStyle::label), selected(styles, style));
            let modes: Vec<(u32, &'static str)> = JetVectorMode::ALL
                .iter()
                .enumerate()
                .filter(|(_, &m)| {
                    if style.is_2d() {
                        m == JetVectorMode::Pitch2D
                    } else {
                        style.allow_vtol() || m != JetVectorMode::Vtol90
                    }
                })
                .map(|(i, &m)| (i as u32, m.label()))
                .collect();
            let cur = if style.is_2d() {
                JetVectorMode::Pitch2D
            } else {
                let vm = j.vec_mode.unwrap_or_else(|| style.default_vec_mode());
                if !style.allow_vtol() && vm == JetVectorMode::Vtol90 {
                    style.default_vec_mode()
                } else {
                    vm
                }
            };
            JET_VEC_MODE.add(comp, ctx, panel, "Vector Mode", &modes, cur.index() as u32);
            let (lo, hi) = JET_MAX_ANGLE_RANGE;
            JET_MAX_ANGLE.add(comp, ctx, panel, "Max Gimbal", "%.0f deg", j.max_angle_deg(), (lo, hi, 1.0));
            let size_opts = nozzle_sizes(spec.size);
            let cur_extra = j.nozzle_size_extra.min(spec.size.max_nozzle_extra()) as u32;
            JET_NOZZLE_SIZE.add(comp, ctx, panel, "Nozzle Size", size_opts, cur_extra);
            let off = j.nozzle_offset_m();
            let (olo, ohi) = JET_NOZZLE_OFFSET_RANGE;
            JET_OFF_X.add(comp, ctx, panel, "Offset X", "%.3f m", off[0], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            JET_OFF_Y.add(comp, ctx, panel, "Offset Y", "%.3f m", off[1], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            JET_OFF_Z.add(comp, ctx, panel, "Offset Z", "%.3f m", off[2], (olo, ohi, JET_NOZZLE_OFFSET_STEP));
            let (clo, chi) = JET_NOZZLE_CANT_RANGE;
            JET_CANT_P.add(comp, ctx, panel, "Cant Pitch", "%.1f deg", j.nozzle_cant_pitch_deg(), (clo, chi, 0.5));
            JET_CANT_Y.add(comp, ctx, panel, "Cant Yaw", "%.1f deg", j.nozzle_cant_yaw_deg(), (clo, chi, 0.5));
            JET_NOZZLE_CAP.add(comp, ctx, panel, "Inner Bulkhead", j.nozzle_cap_enabled());
        }
        PartKind::FlexDuct => {
            JET_SHOW_TUNNEL.add(comp, ctx, panel, "Show Tunnel", !j.hide_tunnel);
        }
        PartKind::Duct | PartKind::Bend | PartKind::Splitter | PartKind::Adapter => {}
    }
}

/// A bladed part flown as a rotor with the teetering head (it takes two blades).
unsafe fn teetering(comp: usize) -> bool {
    if comp < PTR_MIN || !readable(comp + 0x58, 8) {
        return false;
    }
    let def = read_usize_at(comp + 0x58);
    if def < PTR_MIN || !readable(def + crate::offsets::OFF_DEF_PROP_FLAGS, 4) {
        return false;
    }
    let flags = read_u32_at(def + crate::offsets::OFF_DEF_PROP_FLAGS);
    let mark = crate::marks::get(comp).unwrap_or_default();
    flags & 2 == 0 && flags & 4 == 0 && crate::physics::prop::Hub::of(mark.hub) == crate::physics::prop::Hub::Teetering
}

/// A part's blade count setting (0 if unreadable).
unsafe fn prop_blades(comp: usize) -> u32 {
    if readable(comp + crate::offsets::OFF_PROP_BLADES, 4) {
        read_u32_at(comp + crate::offsets::OFF_PROP_BLADES)
    } else {
        0
    }
}

/// The blade count a tail rotor's head fixes (`marks::TailStyle::locked_blades`).
unsafe fn tail_locked_blades(comp: usize) -> Option<u32> {
    if comp < PTR_MIN || !readable(comp + 0x58, 8) || !crate::game::editor::def_name(read_usize_at(comp + 0x58)).is_some_and(|n| crate::marks::tail_rotor(&n)) {
        return None;
    }
    crate::marks::TailStyle::of(crate::marks::get(comp).and_then(|m| m.tail), prop_blades(comp)).locked_blades()
}

/// The only blade count the part's head takes: 2 on a teetering rotor, or its tail rotor head's.
unsafe fn locked_blades(comp: usize) -> Option<u32> {
    if teetering(comp) {
        Some(2)
    } else {
        tail_locked_blades(comp)
    }
}

/// A coaxial rotor part with a top power connection (`rotor_coaxial_*` but the `_end` parts):
/// `def.flags & 0x40000000`, knowledge/vehicle-model.md "Top power connection".
unsafe fn top_connection(def: usize) -> bool {
    read_u32_at(def + crate::offsets::OFF_DEF_PROP_FLAGS) & DEF_FLAG_LENGTH_ROW != 0 && crate::game::editor::def_name(def).is_some_and(|n| !n.ends_with("_end"))
}

/// Editor tick: a moved slider sets the selected part's mark (the workbench re-reads it).
pub(crate) unsafe fn panel_rows_tick(editor: usize) {
    if let Some((comp, v)) = LENGTH.moved(editor) {
        if readable(comp + crate::offsets::OFF_PROP_LENGTH, 4) {
            *((comp + crate::offsets::OFF_PROP_LENGTH) as *mut f32) = v.round().clamp(0.0, LENGTH_MAX) / 100.0;
        }
    }
    if let Some((comp, v)) = WIDTH.moved(editor) {
        let (lo, hi) = crate::marks::BLADE_WIDTH_RANGE;
        let w = ((v).round() / 100.0).clamp(lo, hi);
        let mut m = crate::marks::get(comp).unwrap_or_default();
        m.blade_width = (w != 1.0).then_some(w);
        crate::marks::set(comp, Some(m), true);
    }
    // A tail rotor's cant is its mast tilt, over a wider range.
    for (row, (lo, hi)) in [(&TILT, crate::marks::MAST_TILT_RANGE), (&TAIL_CANT, crate::marks::TAIL_CANT_RANGE)] {
        if let Some((comp, v)) = row.moved(editor) {
            let d = v.round().clamp(lo, hi);
            let mut m = crate::marks::get(comp).unwrap_or_default();
            m.mast_tilt = (d != 0.0).then_some(d);
            crate::marks::set(comp, Some(m), true);
        }
    }
    if let Some((comp, v)) = TAIL_STYLE.moved(editor) {
        use crate::marks::TailStyle;
        let mut m = crate::marks::get(comp).unwrap_or_default();
        let was = TailStyle::of(m.tail, prop_blades(comp)).locked_blades();
        let style = TailStyle::ALL[(v as usize).min(TailStyle::ALL.len() - 1)];
        m.tail = Some(style);
        crate::marks::set(comp, Some(m), true);
        if let Some(n) = style.locked_blades().filter(|_| readable(comp + crate::offsets::OFF_PROP_BLADES, 4)) {
            *((comp + crate::offsets::OFF_PROP_BLADES) as *mut u32) = n;
        }
        // The Blade Count row is the head's fixed count or the game's 2..8 one: build the panel again.
        if style.locked_blades() != was && !stormworks_core::toolbar::rebuild_panel(editor, comp) {
            crate::logging::log_line("part panel: not rebuilt (unknown game build); select the part again to see Blade Count change");
        }
    }
    if let Some((comp, v)) = HUB.moved(editor) {
        use crate::physics::prop::Hub;
        let mut m = crate::marks::get(comp).unwrap_or_default();
        let rows = |h: Option<Hub>| (Hub::of(h).coaxial(), Hub::of(h) == Hub::Teetering);
        let was = rows(m.hub);
        m.hub = Hub::ALL.get(v as usize).copied();
        if m.hub.is_some_and(Hub::coaxial) {
            m.mast_tilt = None;
        }
        let now = rows(m.hub);
        crate::marks::set(comp, Some(m), true);
        // The Mast Tilt row comes and goes with the coaxial heads, the 2..8 Blade Count row with
        // the teetering one (which sets 2 blades): build the panel again.
        if now != was && !stormworks_core::toolbar::rebuild_panel(editor, comp) {
            crate::logging::log_line("part panel: not rebuilt (unknown game build); select the part again to see Mast Tilt and Blade Count change");
        }
    }
    {
        use crate::marks::*;
        let pick = |all_len: usize, v: u32| (v as usize).min(all_len - 1);
        if let Some((comp, v)) = PROP_BLADE.moved(editor) {
            set_style(comp, |p| p.blade = BladeShape::ALL[pick(BladeShape::ALL.len(), v)]);
        }
        if let Some((comp, v)) = SPINNER.moved(editor) {
            set_style(comp, |p| p.spinner = SpinnerShape::ALL[pick(SpinnerShape::ALL.len(), v)]);
        }
        if let Some((comp, v)) = SPINNER_SIZE.moved(editor) {
            set_style(comp, |p| p.spinner_size = v.round().clamp(SPINNER_BLOCKS.0 as f32, SPINNER_BLOCKS.1 as f32) as u16);
        }
        if let Some((comp, v)) = SPINNER_MOUNT.moved(editor) {
            set_style(comp, |p| p.mount = SpinnerMount::ALL[pick(SpinnerMount::ALL.len(), v)]);
        }
        if let Some((comp, v)) = SPINNER_PAINT.moved(editor) {
            set_style(comp, |p| p.paint = SpinnerPaint::ALL[pick(SpinnerPaint::ALL.len(), v)]);
        }
        let tenths = |v: f32| (v.clamp(-THRUST_OFFSET_MAX, THRUST_OFFSET_MAX) * 10.0).round() as i16;
        if let Some((comp, v)) = SIDE_THRUST.moved(editor) {
            set_style(comp, |p| p.side = tenths(v));
        }
        if let Some((comp, v)) = DOWN_THRUST.moved(editor) {
            set_style(comp, |p| p.down = tenths(v));
        }
    }
    if let Some((comp, v)) = BLADES.moved(editor) {
        if readable(comp + crate::offsets::OFF_PROP_BLADES, 4) {
            *((comp + crate::offsets::OFF_PROP_BLADES) as *mut u32) = v.clamp(2, 8);
        }
    }
    if let Some((comp, v)) = STIFF.moved(editor) {
        let (lo, hi) = crate::marks::BLADE_STIFFNESS_RANGE;
        let b = (v.round() / 100.0).clamp(lo, hi);
        let mut m = crate::marks::get(comp).unwrap_or_default();
        m.blade_stiffness = (b != 1.0).then_some(b);
        crate::marks::set(comp, Some(m), true);
    }
    if let Some((comp, v)) = LAG.moved(editor) {
        let (lo, hi) = crate::marks::LAG_DAMPING_RANGE;
        let d = (v.round() / 100.0).clamp(lo, hi);
        let mut m = crate::marks::get(comp).unwrap_or_default();
        m.lag_damping = (d != 1.0).then_some(d);
        crate::marks::set(comp, Some(m), true);
    }
    {
        use crate::marks::*;
        let pick = |all_len: usize, v: u32| (v as usize).min(all_len - 1);
        let sized = |(comp, v): (usize, u32)| Some((comp, v as usize, jet_spec(comp)?.size));
        if let Some((comp, v, size)) = JET_INTAKE.moved(editor).and_then(sized) {
            if let Some(&style) = JetIntakeType::for_size(size).get(v) {
                set_jet_mark(comp, |j| j.intake = (v != 0).then_some(style));
            }
        }
        if let Some((comp, v)) = JET_BPR.moved(editor) {
            set_jet_mark(comp, |j| j.set_bpr(v));
        }
        if let Some((comp, v)) = JET_SPOOL.moved(editor) {
            set_jet_mark(comp, |j| j.spool = JetSpool::ALL[pick(JetSpool::ALL.len(), v)]);
        }
        if let Some((comp, v)) = JET_COMP_TYPE.moved(editor) {
            let spool = JetSpool::ALL[pick(JetSpool::ALL.len(), v)];
            set_jet_mark(comp, |j| j.set_comp_spool(spool));
            let _ = stormworks_core::toolbar::rebuild_panel(editor, comp);
        }
        if let Some((comp, v)) = JET_COMP_STAGES.moved(editor) {
            set_jet_mark(comp, |j| j.set_comp_stages(v));
        }
        if let Some((comp, v)) = JET_TURB_STAGES.moved(editor) {
            set_jet_mark(comp, |j| j.set_turb_stages(v));
        }
        if let Some((comp, v)) = JET_STAGE_PR.moved(editor) {
            set_jet_mark(comp, |j| j.set_stage_pr(v));
        }
        if let Some((comp, v)) = JET_SPOOL_RATE.moved(editor) {
            set_jet_mark(comp, |j| j.set_spool_rate(v));
        }
        if let Some((comp, v)) = JET_PLUME_SCALE.moved(editor) {
            set_jet_mark(comp, |j| j.set_plume_scale(v));
        }
        if let Some((comp, v)) = JET_FUEL_TRIM.moved(editor) {
            set_jet_mark(comp, |j| j.set_fuel_trim(v));
        }
        if let Some((comp, v)) = JET_GEAR.moved(editor) {
            set_jet_mark(comp, |j| j.set_gear_ratio(v));
        }
        if let Some((comp, v)) = JET_GOV_RPS.moved(editor) {
            set_jet_mark(comp, |j| j.set_gov_rps(v));
        }
        if let Some((comp, v)) = JET_REHEAT.moved(editor) {
            set_jet_mark(comp, |j| j.set_reheat_boost(v));
        }
        if let Some((comp, v)) = JET_PLUME.moved(editor) {
            set_jet_mark(comp, |j| j.plume = JetPlumeStyle::ALL[pick(JetPlumeStyle::ALL.len(), v)]);
        }
        if let Some((comp, v, size)) = JET_NOZZLE_STYLE.moved(editor).and_then(sized) {
            let Some(&style) = JetNozzleStyle::for_size(size).get(v) else { return };
            set_jet_mark(comp, |j| j.nozzle_style = style);
        }
        if let Some((comp, v, size)) = JET_TVC_STYLE.moved(editor).and_then(sized) {
            let Some(&style) = JetTvcStyle::for_size(size).get(v) else { return };
            set_jet_mark(comp, |j| {
                j.tvc_style = style;
                j.vec_mode = None;
            });
            let _ = stormworks_core::toolbar::rebuild_panel(editor, comp);
        }
        if let Some((comp, v, size)) = JET_VEC_MODE.moved(editor).and_then(sized) {
            if let Some(&mode) = JetVectorMode::ALL.get(v) {
                set_jet_mark(comp, |j| {
                    let style = j.tvc_style.clamp_for_size(size);
                    j.vec_mode = (style.default_vec_mode() != mode).then_some(mode);
                });
            }
        }
        if let Some((comp, v)) = JET_MAX_ANGLE.moved(editor) {
            set_jet_mark(comp, |j| j.set_max_angle(v));
        }
        if let Some((comp, v)) = JET_NOZZLE_SIZE.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_size_extra(v as u8));
        }
        if let Some((comp, v)) = JET_OFF_X.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_off_x(v));
        }
        if let Some((comp, v)) = JET_OFF_Y.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_off_y(v));
        }
        if let Some((comp, v)) = JET_OFF_Z.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_off_z(v));
        }
        if let Some((comp, v)) = JET_CANT_P.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_cant_pitch(v));
        }
        if let Some((comp, v)) = JET_CANT_Y.moved(editor) {
            set_jet_mark(comp, |j| j.set_nozzle_cant_yaw(v));
        }
        if let Some((comp, on)) = JET_NOZZLE_CAP.toggled(editor) {
            set_jet_mark(comp, |j| j.nozzle_cap = Some(on));
        }
        if let Some((comp, show)) = JET_SHOW_TUNNEL.toggled(editor) {
            set_jet_mark(comp, |j| j.hide_tunnel = !show);
        }
    }
}
