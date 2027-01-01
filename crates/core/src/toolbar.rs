//! The workbench top toolbar, shared by the plugins (knowledge/editor-ui.md): each plugin appends
//! its own tool toggles after the game's, with the game's own constructors (game allocator, game
//! strings) and in the same tool group, and its own side shelves. A plugin hands its callbacks to
//! `install`; the toolbar init, editor event and mouse button hooks call them (both plugins hook
//! them, chained through `crate::hook`).

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};

use crate::logging::log_line;
use crate::memory::{read_u32_at, read_usize_at, readable, PTR_MIN};
use crate::state::MODULE_BASE;

/// Inert tool mode: past the game's tools (0..=10), so every per-mode switch takes its default
/// and no tool acts on hover, clicks or keys. Not 6 or 7: those poll a save / upload task that only
/// the save / upload action creates (null otherwise: crash at 0x7DA6C8).
pub const MODE_IDLE: i32 = 11;
pub const OFF_TOOL_MODE: usize = 0xeb4;
pub const OFF_MOUSE_X: usize = 0xb58;
pub const OFF_UI_CTX: usize = 0x448;
pub const OFF_UI_PRESSED: usize = 0x5D8;
pub const OFF_INTERFACE: usize = 0x8A8;
pub const OFF_TOP_TOOLBAR: usize = 0x60;
/// `c_ui_element_background` of the interface: the dark screen behind its dialogs.
pub const OFF_IFACE_BACKGROUND: usize = 0x98;
/// The interface's settings box (u8 `+0x58`, read by `iface_editing`).
pub const OFF_IFACE_SETTINGS_BOX: usize = 0x80;
/// `c_ui_help_popup_container` of the interface: the bottom-left `(i)` tip pills.
pub const OFF_IFACE_HELP_POPUPS: usize = 0x168;
/// The microcontroller editor tool mode (its own full-screen UI covers the 3D view).
const MODE_MC_EDITOR: u32 = 9;
pub const TOOLBAR_SHELF: usize = 0x130;
pub const TOOLBAR_GROUP: usize = 0x88;
pub const BTN_SELECTED: usize = 0x128;

#[repr(C)]
pub struct GStr {
    pub data: *mut u8,
    pub len: u32,
    pub cap: u32,
}

pub struct Fns {
    pub op_new: unsafe extern "system" fn(usize) -> usize,
    pub gstr_reserve: unsafe extern "system" fn(*mut GStr, u32),
    pub make_toggle: unsafe extern "system" fn(usize, f32, f32, u32, *mut GStr, i32, usize, usize) -> usize,
    pub add_child: unsafe extern "system" fn(usize, usize, usize),
    pub separator: unsafe extern "system" fn(usize, usize, f32),
    pub capsule_tooltip: unsafe extern "system" fn(usize, f32, f32, f32, f32, u32, u32) -> usize,
    pub set_tooltip_holder: unsafe extern "system" fn(usize, usize, usize) -> usize,
    pub basic_tooltip: unsafe extern "system" fn(usize, *mut GStr, *mut GStr, f32) -> usize,
    pub set_tooltip_content: unsafe extern "system" fn(usize, usize, usize),
    pub set_tool_mode: unsafe extern "system" fn(usize, i32, usize),
    pub slide_shelf_ctor: unsafe extern "system" fn(usize, f32, f32, f32, f32, i32, usize, usize) -> usize,
    pub slide_shelf_init_bg: unsafe extern "system" fn(usize, usize),
    pub rounded_rect_ctor: unsafe extern "system" fn(usize, f32, f32, f32, f32, i32, u32, *mut GStr) -> usize,
    pub rounded_rect_set_size: unsafe extern "system" fn(usize, usize, f32, f32),
    pub group_select: unsafe extern "system" fn(usize, usize, usize),
    pub icon_find: unsafe extern "system" fn(usize, *mut GStr) -> usize,
    pub make_action: unsafe extern "system" fn(usize, f32, f32, usize, *mut GStr, i32) -> usize,
    pub icon_add_region: unsafe extern "system" fn(usize, *mut GStr, i32, u32, u32, u32, u32),
    /// `ui_confirm_cancel_dialog_basic_ctor(obj, title, body, show_cancel, show_confirm, confirm_id, cancel_id)`.
    pub dialog_ctor: unsafe extern "system" fn(usize, *mut GStr, *mut GStr, u8, u8, i32, i32) -> usize,
}

/// Game functions, resolved dynamically at startup.
pub fn fns() -> Option<&'static Fns> {
    static F: OnceLock<Option<Fns>> = OnceLock::new();
    F.get_or_init(|| unsafe {
        let base = MODULE_BASE.load(Ordering::SeqCst);
        let a = crate::addrs::get();
        let at = |name: &str, rva: Option<usize>| -> Option<usize> {
            match rva {
                Some(r) => Some(base + r),
                None => {
                    log_line(&format!("toolbar: {name} not resolved; no toolbar buttons"));
                    None
                }
            }
        };
        Some(Fns {
            op_new: std::mem::transmute::<usize, _>(at("op_new", a.op_new)?),
            gstr_reserve: std::mem::transmute::<usize, _>(at("gstr_reserve", a.gstr_reserve)?),
            make_toggle: std::mem::transmute::<usize, _>(at("make_toggle", a.make_toggle)?),
            add_child: std::mem::transmute::<usize, _>(at("add_child", a.add_child)?),
            separator: std::mem::transmute::<usize, _>(at("separator", a.separator)?),
            capsule_tooltip: std::mem::transmute::<usize, _>(at("capsule_tooltip", a.capsule_tooltip)?),
            set_tooltip_holder: std::mem::transmute::<usize, _>(at("set_tooltip_holder", a.set_tooltip_holder)?),
            basic_tooltip: std::mem::transmute::<usize, _>(at("basic_tooltip", a.basic_tooltip)?),
            set_tooltip_content: std::mem::transmute::<usize, _>(at("set_tooltip_content", a.set_tooltip_content)?),
            set_tool_mode: std::mem::transmute::<usize, _>(at("set_tool_mode", a.set_tool_mode)?),
            slide_shelf_ctor: std::mem::transmute::<usize, _>(at("slide_shelf_ctor", a.slide_shelf_ctor)?),
            slide_shelf_init_bg: std::mem::transmute::<usize, _>(at("slide_shelf_init_bg", a.slide_shelf_init_bg)?),
            rounded_rect_ctor: std::mem::transmute::<usize, _>(at("rounded_rect_ctor", a.rounded_rect_ctor)?),
            rounded_rect_set_size: std::mem::transmute::<usize, _>(at("rounded_rect_set_size", a.rounded_rect_set_size)?),
            make_action: std::mem::transmute::<usize, _>(at("make_action", a.make_action)?),
            icon_find: std::mem::transmute::<usize, _>(at("icon_find", a.icon_find)?),
            icon_add_region: std::mem::transmute::<usize, _>(at("icon_add_region", a.icon_add_region)?),
            dialog_ctor: std::mem::transmute::<usize, _>(at("dialog_ctor", a.dialog_ctor)?),
            group_select: std::mem::transmute::<usize, _>(at("group_select", a.group_select)?),
        })
    })
    .as_ref()
}


/// The help popup container's `add(container, ctx, text) -> popup` and
/// `set_shown(container + 0x58, ctx, popup, show)`.
pub struct HelpFns {
    pub add: unsafe extern "system" fn(usize, usize, *mut GStr) -> usize,
    pub set_shown: unsafe extern "system" fn(usize, usize, usize, u8),
}

/// Resolved apart from `fns` so missing tip functions only cost the tips, not the toolbar.
pub fn help_fns() -> Option<&'static HelpFns> {
    static F: OnceLock<Option<HelpFns>> = OnceLock::new();
    F.get_or_init(|| unsafe {
        let base = MODULE_BASE.load(Ordering::SeqCst);
        let a = crate::addrs::get();
        let (Some(add), Some(set_shown)) = (a.help_popup_add, a.help_popup_set_shown) else {
            log_line("toolbar: help popup functions not resolved; no tips");
            return None;
        };
        Some(HelpFns { add: std::mem::transmute::<usize, _>(base + add), set_shown: std::mem::transmute::<usize, _>(base + set_shown) })
    })
    .as_ref()
}

/// The interface's help popup container, if it looks alive.
unsafe fn help_container(iface: usize) -> Option<usize> {
    if iface < PTR_MIN || !readable(iface + OFF_IFACE_HELP_POPUPS, 8) {
        return None;
    }
    let container = read_usize_at(iface + OFF_IFACE_HELP_POPUPS);
    (container >= PTR_MIN && readable(container + 0x58, 8)).then_some(container)
}

/// Adds a bottom-left `(i)` tip with `text` to the interface's help popups (starts hidden).
/// Returns the popup, 0 when it could not be made.
pub unsafe fn add_help_tip(iface: usize, ctx: usize, text: &str) -> usize {
    let (Some(f), Some(hf), Some(container)) = (fns(), help_fns(), help_container(iface)) else { return 0 };
    let popup = (hf.add)(container, ctx, &mut gstr(f, text));
    if popup < PTR_MIN {
        return 0;
    }
    added(container, popup, Added::HelpPopup);
    popup
}

/// Shows or hides a tip from `add_help_tip`.
pub unsafe fn set_help_tip_shown(iface: usize, ctx: usize, popup: usize, show: bool) {
    if popup < PTR_MIN {
        return;
    }
    let (Some(hf), Some(container)) = (help_fns(), help_container(iface)) else { return };
    (hf.set_shown)(container + 0x58, ctx, popup, show as u8);
}

/// A game string allocated by the game (the UI takes ownership and frees it).
pub unsafe fn gstr(f: &Fns, s: &str) -> GStr {
    let mut g = GStr { data: std::ptr::null_mut(), len: 0, cap: 0 };
    (f.gstr_reserve)(&mut g, s.len() as u32 + 1);
    if !g.data.is_null() {
        std::ptr::copy_nonoverlapping(s.as_ptr(), g.data, s.len());
        *g.data.add(s.len()) = 0;
        g.len = s.len() as u32;
    }
    g
}


/// The UI context's texture index, GL texture and size of the atlas holding icon `name`.
pub unsafe fn atlas_of(f: &Fns, ctx: usize, name: &str) -> Option<(i32, u32, [u32; 2])> {
    let reg = (f.icon_find)(ctx, &mut gstr(f, name));
    if reg < PTR_MIN || !readable(reg, 40) {
        return None;
    }
    let tex = *((reg + 16) as *const i32);
    let (items, cap, offset) = (read_usize_at(ctx + 0x148), read_u32_at(ctx + 0x150), read_u32_at(ctx + 0x154));
    if items < PTR_MIN || cap == 0 || tex < 0 {
        return None;
    }
    let entry = items + 32 * ((tex as u32 + offset) % cap) as usize;
    let texobj = if readable(entry + 24, 8) { read_usize_at(entry + 24) } else { 0 };
    if texobj < PTR_MIN || !readable(texobj + 0x28, 4) {
        return None;
    }
    Some((tex, read_u32_at(texobj + 0x28), [read_u32_at(entry + 16), read_u32_at(entry + 20)]))
}


/// UV rect (l, r, b, t) of a game icon, from the atlas XMLs.
pub fn icon_uv(game: &std::path::Path, name: &str) -> Option<[f32; 4]> {
    let key = format!("name=\"{name}\"");
    ["gameicons", "gameicons2", "gameicons3"].iter().find_map(|d| {
        let s = std::fs::read_to_string(game.join(format!("rom/graphics/ui/{d}/atlas_{d}.xml"))).ok()?;
        let line = s.lines().find(|l| l.contains(&key))?;
        let num = |k: &str| line.split(&format!(" {k}=\"")).nth(1)?.split('"').next()?.parse::<f32>().ok();
        Some([num("l")?, num("r")?, num("b")?, num("t")?])
    })
}

/// An atlas region's pixels, RGBA rows top first (render thread, GL context current).
pub fn read_region(tex: u32, uv: [f32; 4]) -> Option<(Vec<u8>, u32, u32)> {
    let gl = crate::paint::gl()?;
    unsafe {
        let q = |p: u32| {
            let mut v = 0i32;
            (gl.get_integerv)(p, &mut v);
            v
        };
        // Pack state the game may have left set would make GL write past our buffer.
        if q(0x0D02) != 0 || q(0x0D03) != 0 || q(0x0D04) != 0 {
            return None; // GL_PACK_ROW_LENGTH, _SKIP_ROWS, _SKIP_PIXELS
        }
        let (prev, pbo) = (q(0x8069), q(0x88ED)); // texture 2D, pixel pack buffer bindings
        (gl.bind_buffer)(0x88EB, 0);
        (gl.bind_texture)(0x0DE1, tex);
        let (mut w, mut h) = (0i32, 0i32);
        (gl.get_tex_level_parameteriv)(0x0DE1, 0, 0x1000, &mut w);
        (gl.get_tex_level_parameteriv)(0x0DE1, 0, 0x1001, &mut h);
        let ok = (1..=8192).contains(&w) && (1..=8192).contains(&h);
        let mut all = vec![0u8; if ok { (w * h * 4) as usize } else { 0 }];
        if ok {
            (gl.get_tex_image)(0x0DE1, 0, 0x1908, 0x1401, all.as_mut_ptr().cast()); // RGBA, unsigned byte
        }
        (gl.bind_texture)(0x0DE1, prev as u32);
        (gl.bind_buffer)(0x88EB, pbo as u32);
        if !ok {
            return None;
        }
        let [l, r, b, t] = uv;
        let (w, h) = (w as u32, h as u32);
        let (x0, x1) = ((l * w as f32).round() as u32, (r * w as f32).round() as u32);
        let (y0, y1) = ((b * h as f32).round() as u32, (t * h as f32).round() as u32);
        if x1 <= x0 || y1 <= y0 || x1 > w || y1 > h {
            return None;
        }
        // The atlas is stored bottom row first (tools/icons.py).
        let px = (y0..y1).rev().flat_map(|y| {
            let row = ((y * w + x0) * 4) as usize;
            all[row..row + ((x1 - x0) * 4) as usize].to_vec()
        });
        Some((px.collect(), x1 - x0, y1 - y0))
    }
}

/// A game tooltip (title, description) on a shelf button.
pub unsafe fn tooltip(f: &Fns, btn: usize, ctx: usize, title: &str, desc: &str, side: bool) {
    let tt = (f.op_new)(0xA8);
    let cont = (f.op_new)(0xA0);
    if tt < PTR_MIN || cont < PTR_MIN {
        return;
    }
    if side {
        (f.capsule_tooltip)(tt, 0.119, -0.07, 0.0, 0.0, 0xFF27_292A, 3);
    } else {
        (f.capsule_tooltip)(tt, 0.07, -0.119, 0.0, 0.0, 0xFF27_292A, 1);
    }
    let holder = (f.set_tooltip_holder)(btn, ctx, tt);
    let (mut t, mut d) = (gstr(f, title), gstr(f, desc));
    (f.basic_tooltip)(cont, &mut t, &mut d, 0.56);
    if holder >= PTR_MIN {
        (f.set_tooltip_content)(holder, ctx, cont);
    }
}

/// Slide shelf's virtual `set_shown(show, instant)` (vtable +0x128).
pub unsafe fn set_shown(shelf: usize, show: bool, instant: bool) {
    if shelf < PTR_MIN || !readable(shelf, 0x88) {
        return;
    }
    let vt = read_usize_at(shelf);
    if vt < PTR_MIN || !readable(vt + 0x128, 8) {
        return;
    }
    let f: unsafe extern "system" fn(usize, u8, u8) = std::mem::transmute(read_usize_at(vt + 0x128));
    f(shelf, show as u8, instant as u8);
}

/// One vertical slide shelf at the left edge (`x` from it), like the game's selection shelf:
/// exclusive toggles (left orange bar) with ids `id0..`, `selected` picked. Starts hidden.
/// Returns the shelf, the item buttons and the action buttons (0 where one could not be made).
pub unsafe fn build_shelf(
    f: &Fns,
    iface: usize,
    ctx: usize,
    x: f32,
    items: &[(&str, &str, &str)],
    id0: i32,
    selected: usize,
    actions: &[(&str, &str, &str, i32, bool)],
) -> (usize, Vec<usize>, Vec<usize>) {
    let s = (f.op_new)(0xF0);
    if s < PTR_MIN {
        return (0, Vec::new(), Vec::new());
    }
    let mut action_btns = vec![0; actions.len()];
    let mut item_btns = vec![0; items.len()];
    let n = (items.len() + actions.len()) as f32;
    let h = 0.14 * n;
    (f.slide_shelf_ctor)(s, x, 0.0, 0.14, 0.0, 3, 0, 0);
    std::ptr::write_bytes((s + 0x88) as *mut u8, 0, 0xF0 - 0x88); // derived part: panel ptr, toggle group
    *((s + 0x90 + 0x18) as *mut u8) = 1; // group: one always selected
    (f.add_child)(iface, ctx, s);
    added(iface, s, Added::Shelf);
    // Drawn before the dialogs' dark background, so the game's dialogs cover the shelf.
    if readable(iface + OFF_IFACE_BACKGROUND, 8) {
        move_child_before(iface, s, read_usize_at(iface + OFF_IFACE_BACKGROUND));
    }
    let w = ((s + 0x10) as *const f32).read_unaligned();
    ((s + 0x6C) as *mut f32).write_unaligned(-(w + x));
    ((s + 0x70) as *mut f32).write_unaligned(0.0);
    (f.slide_shelf_init_bg)(s, ctx);
    set_shown(s, false, true);
    // Dark rounded panel; beside the first shelf only as wide as this one (it would cover it).
    let pw = if x > 0.0 { 0.16 } else { 0.28 };
    let bg = (f.op_new)(0xC8);
    if bg >= PTR_MIN {
        let mut name = gstr(f, "main_ui_circle");
        (f.rounded_rect_ctor)(bg, 0.01, 0.0, pw, 0.0, 5, 0xEB14_1616, &mut name);
        (f.add_child)(s, ctx, bg);
    }
    let mut chosen = 0;
    for (i, (icon, title, desc)) in items.iter().enumerate() {
        let mut name = gstr(f, icon);
        let btn = (f.make_toggle)(0, 0.0, -0.14 * i as f32, 0, &mut name, id0 + i as i32, 2, s + 0x90);
        if btn < PTR_MIN {
            continue;
        }
        (f.add_child)(s, ctx, btn);
        tooltip(f, btn, ctx, title, desc, true);
        item_btns[i] = btn;
        if i == selected || chosen == 0 {
            chosen = btn;
        }
    }
    for (j, (icon, title, desc, id, toggle)) in actions.iter().enumerate() {
        let mut name = gstr(f, icon);
        let y = -0.14 * (items.len() + j) as f32;
        // Group 0: the game flips the toggle itself on a click, then sends the id.
        let btn = if *toggle { (f.make_toggle)(0, 0.0, y, 0, &mut name, *id, 2, 0) } else { (f.make_action)(0, 0.0, y, 0, &mut name, *id) };
        if btn >= PTR_MIN {
            (f.add_child)(s, ctx, btn);
            tooltip(f, btn, ctx, title, desc, true);
            action_btns[j] = btn;
        }
    }
    ((s + 0x14) as *mut f32).write_unaligned(h);
    if bg >= PTR_MIN {
        (f.rounded_rect_set_size)(bg, ctx, pw, h + 0.05);
    }
    if chosen != 0 {
        (f.group_select)(s + 0x90, 0, chosen + 0x100);
    }
    (s, item_btns, action_btns)
}

pub fn selected(btn: usize) -> bool {
    btn >= PTR_MIN && readable(btn + BTN_SELECTED, 1) && unsafe { *((btn + BTN_SELECTED) as *const u8) } != 0
}


/// Grey a button out the way the game does: `ui_point_button_set_enabled` (vtable +0x128, RVA
/// 0x24ac40 on c38c03ff756b). A no-op when the enabled byte (+0xA0) already matches.
pub unsafe fn set_enabled(btn: usize, ctx: usize, enabled: bool) {
    if btn < PTR_MIN || ctx < PTR_MIN || !readable(btn, 0xA8) {
        return;
    }
    let vt = read_usize_at(btn);
    if vt < PTR_MIN || !readable(vt + 0x128, 8) {
        return;
    }
    let f: unsafe extern "system" fn(usize, usize, u8) = std::mem::transmute(read_usize_at(vt + 0x128));
    f(btn, ctx, enabled as u8);
}


/// Sets a toggle's lit state (knowledge/editor-ui.md: the byte alone drives the draw).
pub unsafe fn set_lit(btn: usize, on: bool) {
    if btn >= PTR_MIN && readable(btn + BTN_SELECTED, 1) {
        *((btn + BTN_SELECTED) as *mut u8) = on as u8;
    }
}

/// Appends a tool-mode toggle to the toolbar's tool shelf, laid out as the game lays out its own.
pub unsafe fn add_tool_toggle(f: &Fns, toolbar: usize, shelf: usize, ctx: usize, icon: &str, id: i32, title: &str, desc: &str) -> usize {
    let mut name = gstr(f, icon);
    let btn = (f.make_toggle)(0, 0.0, 0.0, 0, &mut name, id, 0, toolbar + TOOLBAR_GROUP);
    if btn < PTR_MIN {
        log_line("toolbar: button constructor returned null");
        return 0;
    }
    (f.add_child)(shelf, ctx, btn);
    added(shelf, btn, Added::Toggle);
    // Next x on the shelf cursor, then grow the shelf.
    let f32_at = |a: usize| (a as *const f32).read_unaligned();
    let set = |a: usize, v: f32| (a as *mut f32).write_unaligned(v);
    let x = f32_at(shelf + 0x58);
    set(btn + 8, x);
    set(btn + 0xC, 0.0);
    let end = x + f32_at(btn + 0x10);
    set(shelf + 0x58, end);
    set(shelf + 0x10, end);
    set(shelf + 0x14, f32_at(shelf + 0x14).max(f32_at(btn + 0x14)));
    tooltip(f, btn, ctx, title, desc, false);
    log_line(&format!("toolbar: {title} button added ({btn:#x}, toolbar {toolbar:#x})"));
    btn
}

/// A mode toggle was clicked: on, the editor leaves its tool for the inert mode (toggles untouched);
/// off, back to the default tool.
pub unsafe fn mode_clicked(editor: usize, btn: usize) {
    let Some(f) = fns() else { return };
    if selected(btn) {
        (f.set_tool_mode)(editor, MODE_IDLE, 0);
    } else if readable(editor + OFF_TOOL_MODE, 4) && read_u32_at(editor + OFF_TOOL_MODE) == MODE_IDLE as u32 {
        (f.set_tool_mode)(editor, 0, 0);
    }
}

/// The editor is in the inert mode a plugin mode puts it in.
pub unsafe fn idle(editor: usize) -> bool {
    readable(editor + OFF_TOOL_MODE, 4) && read_u32_at(editor + OFF_TOOL_MODE) == MODE_IDLE as u32
}

/// The workbench interface is in its editing state: no dialog background shown.
pub unsafe fn iface_editing(iface: usize) -> bool {
    if iface < PTR_MIN || !readable(iface + OFF_IFACE_SETTINGS_BOX, 8) || !readable(iface + OFF_IFACE_BACKGROUND, 8) {
        return false;
    }
    let (settings, bg) = (read_usize_at(iface + OFF_IFACE_SETTINGS_BOX), read_usize_at(iface + OFF_IFACE_BACKGROUND));
    let byte = |at: usize| readable(at, 1).then(|| *(at as *const u8));
    byte(settings + 0x58).is_some_and(|b| b != 0) && byte(bg + 0x6C) == Some(0)
}

/// Whether the last editor tick saw the 3D view uncovered (no dialog, MC editor or pause menu).
static WORKBENCH_UI_CLEAR: AtomicBool = AtomicBool::new(true);
/// `pointer_over_view` of the last editor tick (None while the view is covered).
static VIEW_POINTER: Mutex<Option<[f32; 2]>> = Mutex::new(None);

pub fn workbench_ui_clear() -> bool {
    WORKBENCH_UI_CLEAR.load(Ordering::Relaxed)
}

pub fn view_pointer() -> Option<[f32; 2]> {
    *VIEW_POINTER.lock().unwrap_or_else(|e| e.into_inner())
}

/// The mouse over the 3D view (no UI element under it): normalised view position (x right, y down,
/// -1..1).
pub unsafe fn pointer_over_view(editor: usize) -> Option<[f32; 2]> {
    if !WORKBENCH_UI_CLEAR.load(Ordering::Relaxed) || crate::ui_pass::pause_open() {
        return None;
    }
    let hovered = editor + OFF_UI_CTX + 0x188; // the UI element under the mouse
    if !readable(hovered, 8) || read_usize_at(hovered) != 0 || !readable(editor + OFF_MOUSE_X, 8) {
        return None;
    }
    let at = ((editor + OFF_MOUSE_X) as *const [f32; 2]).read_unaligned();
    (at[0].is_finite() && at[1].is_finite()).then_some(at)
}

// ---------------------------------------------------------------------------------------------
// Hooks
// ---------------------------------------------------------------------------------------------

/// What a plugin does with the toolbar.
pub struct Plugin {
    /// The toolbar was built: add the plugin's toggles to `shelf` (the tool shelf).
    pub append: unsafe fn(f: &Fns, toolbar: usize, shelf: usize, ctx: usize),
    /// A button id was sent (any id: each plugin keeps to its own).
    pub event: unsafe fn(editor: usize, id: i32),
    /// A left press in the 3D view that no UI element took: normalised view position.
    pub click: unsafe fn(editor: usize, at: [f32; 2]),
    /// Every editor tick, with the top toolbar and its interface (None while there is none).
    pub tick: unsafe fn(f: &Fns, editor: usize, bar: Option<(usize, usize)>),
}

static PLUGIN: OnceLock<Plugin> = OnceLock::new();
static APPENDED_TOOLBAR: AtomicUsize = AtomicUsize::new(0);

/// Adds the separator and the plugin's toggles. Game thread.
unsafe fn append(toolbar: usize, ctx: usize) {
    let (Some(f), Some(p)) = (fns(), PLUGIN.get()) else { return };
    let shelf = read_usize_at(toolbar + TOOLBAR_SHELF);
    if shelf < PTR_MIN || !readable(shelf, 0x60) {
        log_line("toolbar: tool shelf not found; no toolbar buttons");
        return;
    }
    // Entries of an earlier toolbar went with its interface.
    ADDED.lock().unwrap_or_else(|e| e.into_inner()).clear();
    crate::markhooks::clear_editor_caches();
    let cursor = |a: usize| (a as *const f32).read_unaligned();
    let (x0, w0) = (cursor(shelf + 0x58), cursor(shelf + 0x10));
    (f.separator)(shelf, ctx, 0.05);
    if let Some(sep) = last_child(shelf) {
        added(shelf, sep, Added::Separator);
    }
    (p.append)(f, toolbar, shelf, ctx);
    *TOOL_SHELF.lock().unwrap_or_else(|e| e.into_inner()) = (shelf, x0, w0, cursor(shelf + 0x58));
    APPENDED_TOOLBAR.store(toolbar, Ordering::SeqCst);
}

// --- Taking the plugin's UI out again (plugin unload). A UI element's children: a ring buffer of
// pointers at +0x30, capacity +0x38, first slot +0x3C, count +0x40 (`ui_add_child`, 0x8FADE0).

#[derive(Clone, Copy, PartialEq)]
enum Added {
    Shelf,
    Toggle,
    Separator,
    HelpPopup,
    Other,
}

/// What the plugin added to the current toolbar's UI: (parent, child, what).
static ADDED: Mutex<Vec<(usize, usize, Added)>> = Mutex::new(Vec::new());
/// The tool shelf, its cursor and width before our separator, and the cursor after our toggles.
static TOOL_SHELF: Mutex<(usize, f32, f32, f32)> = Mutex::new((0, 0.0, 0.0, 0.0));
/// 1: the unload asks the editor tick to take the UI out; 3: claimed / running; 2: done.
static TAKE_OUT: AtomicU8 = AtomicU8::new(0);
/// Whether any `SliderRow`/`DropdownRow`/`CheckboxRow` was added to the part configuration panel (its target
/// pointers live in this DLL, so unload must reset the panel before the DLL unmaps).
static PANEL_ROWS_ADDED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The editor whose panel those rows went into, for an unload outside the editor tick.
static PANEL_EDITOR: AtomicUsize = AtomicUsize::new(0);

/// A plugin row went into `panel` (the editor's part panel, `editor + OFF_EDITOR_PANEL`).
fn note_panel_rows(panel: usize) {
    PANEL_EDITOR.store(panel.wrapping_sub(OFF_EDITOR_PANEL), Ordering::SeqCst);
    PANEL_ROWS_ADDED.store(true, Ordering::SeqCst);
}

fn added(parent: usize, child: usize, what: Added) {
    ADDED.lock().unwrap_or_else(|e| e.into_inner()).push((parent, child, what));
}

/// Registers an extra UI child (e.g. a confirm dialog) for removal on plugin unload.
pub fn track_added(parent: usize, child: usize) {
    added(parent, child, Added::Other);
}

unsafe fn child_slot(parent: usize, i: u32) -> Option<*mut usize> {
    if !readable(parent + 0x30, 0x14) {
        return None;
    }
    let (buf, cap, head, n) = (read_usize_at(parent + 0x30), read_u32_at(parent + 0x38), read_u32_at(parent + 0x3C), read_u32_at(parent + 0x40));
    (buf >= PTR_MIN && cap != 0 && n <= cap && i < n).then(|| (buf + ((head as u64 + i as u64) % cap as u64) as usize * 8) as *mut usize)
}

/// Moves `child` to just before `anchor` in `parent`'s children (drawn before it), if after it.
unsafe fn move_child_before(parent: usize, child: usize, anchor: usize) -> bool {
    let n = read_u32_at(parent + 0x40);
    let find = |c: usize| (0..n).find(|&i| child_slot(parent, i).is_some_and(|s| *s == c));
    let (Some(ci), Some(ai)) = (find(child), find(anchor)) else { return false };
    if ci <= ai {
        return false;
    }
    for j in (ai..ci).rev() {
        let (Some(a), Some(b)) = (child_slot(parent, j), child_slot(parent, j + 1)) else { return false };
        *b = *a;
    }
    let Some(a) = child_slot(parent, ai) else { return false };
    *a = child;
    true
}

unsafe fn last_child(parent: usize) -> Option<usize> {
    let n = readable(parent + 0x40, 4).then(|| read_u32_at(parent + 0x40))?;
    Some(*child_slot(parent, n.checked_sub(1)?)?)
}

/// Takes `child` out of `parent`'s children; the object itself is left (other game state may point at it).
unsafe fn remove_child(parent: usize, child: usize) -> bool {
    let n = read_u32_at(parent + 0x40);
    let Some(i) = (0..n).find(|&i| child_slot(parent, i).is_some_and(|s| *s == child)) else { return false };
    for j in i..n - 1 {
        let (Some(a), Some(b)) = (child_slot(parent, j), child_slot(parent, j + 1)) else { return false };
        *a = *b;
    }
    *((parent + 0x40) as *mut u32) = n - 1;
    true
}

/// Editor tick (or direct unload when workbench is closed): removes the plugin's buttons and
/// shelves from the toolbar it built them in, and resets the part configuration panel if any
/// plugin slider/dropdown pointed into this DLL. `editor == 0` when called outside the workbench.
unsafe fn take_out_now(editor: usize, toolbar: Option<usize>) {
    let saved = PANEL_EDITOR.swap(0, Ordering::SeqCst);
    let panel_editor = if editor >= PTR_MIN { editor } else { saved };
    if panel_editor >= PTR_MIN && PANEL_ROWS_ADDED.swap(false, Ordering::SeqCst) {
        clear_part_panel(panel_editor);
    }
    let items = std::mem::take(&mut *ADDED.lock().unwrap_or_else(|e| e.into_inner()));
    let expected = APPENDED_TOOLBAR.swap(0, Ordering::SeqCst);
    if toolbar.is_none() || toolbar != Some(expected) {
        return; // not this toolbar's: they went with their interface
    }
    for &(parent, child, what) in items.iter().rev() {
        match what {
            Added::Toggle if selected(child) => {
                *((child + BTN_SELECTED) as *mut u8) = 0;
                if editor >= PTR_MIN {
                    if let (true, Some(f)) = (idle(editor), fns()) {
                        (f.set_tool_mode)(editor, 0, 0);
                    }
                }
            }
            Added::Shelf => set_shown(child, false, true),
            // The container keeps its own list of popups: hidden in place, not unlinked.
            Added::HelpPopup => {
                if child >= PTR_MIN && readable(child, 0xEC) {
                    *((child + 0xE8) as *mut u8) = 0;
                    *((child + 0x1C) as *mut u8) = 0;
                }
                continue;
            }
            _ => {}
        }
        if !remove_child(parent, child) {
            log_line(&format!("toolbar: {child:#x} not found under {parent:#x}"));
        }
    }
    // Ours were the last on the tool shelf: its cursor and width back.
    let (shelf, x0, w0, end) = *TOOL_SHELF.lock().unwrap_or_else(|e| e.into_inner());
    if shelf >= PTR_MIN && readable(shelf + 0x58, 4) && ((shelf + 0x58) as *const f32).read_unaligned() == end {
        ((shelf + 0x58) as *mut f32).write_unaligned(x0);
        ((shelf + 0x10) as *mut f32).write_unaligned(w0);
    }
    log_line(&format!("toolbar: {} UI elements taken out", items.len()));
}

/// Unload (any thread): has the editor tick take the plugin's UI out if the workbench is open,
/// or removes it directly from the kept-alive hidden toolbar when unloading outside the workbench.
pub fn take_out() {
    let toolbar = APPENDED_TOOLBAR.load(Ordering::SeqCst);
    if toolbar == 0 && !PANEL_ROWS_ADDED.load(Ordering::SeqCst) {
        return;
    }
    TAKE_OUT.store(1, Ordering::SeqCst);
    let until = std::time::Instant::now() + std::time::Duration::from_millis(200);
    let wait_done_until = until + std::time::Duration::from_secs(2);
    loop {
        match TAKE_OUT.load(Ordering::SeqCst) {
            2 => return,
            3 => {
                // Editor tick claimed cleanup; wait until take_out_now finishes before unloading.
                if std::time::Instant::now() >= wait_done_until {
                    return;
                }
                std::thread::sleep(std::time::Duration::from_millis(5));
                continue;
            }
            _ => {}
        }
        if std::time::Instant::now() >= until {
            // Workbench is not ticking (e.g. unloading in flight), but Stormworks keeps the
            // toolbar alive in memory while hidden: claim cleanup via CAS and remove directly.
            if TAKE_OUT.compare_exchange(1, 3, Ordering::SeqCst, Ordering::SeqCst).is_ok() {
                struct MarkDone;
                impl Drop for MarkDone {
                    fn drop(&mut self) {
                        TAKE_OUT.store(2, Ordering::SeqCst);
                    }
                }
                let _done = MarkDone;
                unsafe {
                    let vt = crate::addrs::get().toolbar_vtable.map(|r| MODULE_BASE.load(Ordering::Relaxed) + r);
                    if let Some(vt) = vt.filter(|&vt| toolbar >= PTR_MIN && readable(toolbar, 0x138) && read_usize_at(toolbar) == vt) {
                        let _ = vt;
                        take_out_now(0, Some(toolbar));
                    } else {
                        ADDED.lock().unwrap_or_else(|e| e.into_inner()).clear();
                        APPENDED_TOOLBAR.store(0, Ordering::SeqCst);
                        log_line("toolbar: workbench closed and toolbar gone; nothing to remove");
                    }
                    PANEL_ROWS_ADDED.store(false, Ordering::SeqCst);
                }
                return;
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
}

type ToolbarInit = unsafe extern "system" fn(usize, usize);
static ORIGINAL_INIT: crate::hook::Original<ToolbarInit> = crate::hook::Original::new();

unsafe extern "system" fn toolbar_init_detour(toolbar: usize, ctx: usize) {
    let Some(orig) = crate::hook::get_orig(&ORIGINAL_INIT) else {
        return;
    };
    orig(toolbar, ctx);
    if crate::unload::STOP.load(Ordering::SeqCst) {
        return;
    }
    let _ = std::panic::catch_unwind(|| append(toolbar, ctx));
}

type EditorEvent = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize) -> u8;
static ORIGINAL_EVENT: crate::hook::Original<EditorEvent> = crate::hook::Original::new();

unsafe extern "system" fn editor_event_detour(editor: usize, a2: usize, a3: usize, a4: usize, a5: usize, id: usize) -> u8 {
    let Some(orig) = crate::hook::get_orig(&ORIGINAL_EVENT) else {
        return 0;
    };
    let r = orig(editor, a2, a3, a4, a5, id);
    if let Some(p) = PLUGIN.get() {
        let _ = std::panic::catch_unwind(|| (p.event)(editor, id as i32));
    }
    r
}

type MouseButton = unsafe extern "system" fn(usize, usize, usize, usize, usize, usize, usize, usize) -> u8;
static ORIGINAL_MOUSE: crate::hook::Original<MouseButton> = crate::hook::Original::new();

#[allow(clippy::too_many_arguments)]
unsafe extern "system" fn mouse_button_detour(editor: usize, a2: usize, a3: usize, a4: usize, a5: usize, a6: usize, button: usize, action: usize) -> u8 {
    let Some(orig) = crate::hook::get_orig(&ORIGINAL_MOUSE) else {
        return 0;
    };
    let r = orig(editor, a2, a3, a4, a5, a6, button, action);
    // The return is not a "UI took it" bool (tool paths leave junk in al: 11 was seen). The UI
    // root's pressed element (root +0x1E0 = editor+0x5D8) is set by a press a UI element takes and
    // cleared by one none does.
    let ui_took = !readable(editor + OFF_UI_PRESSED, 8) || read_usize_at(editor + OFF_UI_PRESSED) != 0;
    if !ui_took && button as u32 == 0 && action as u32 == 1 && readable(editor + OFF_MOUSE_X, 8) {
        let at = ((editor + OFF_MOUSE_X) as *const [f32; 2]).read_unaligned();
        let clear = WORKBENCH_UI_CLEAR.load(Ordering::Relaxed) && !crate::ui_pass::pause_open();
        if let (true, Some(p)) = (clear && at[0].is_finite() && at[1].is_finite(), PLUGIN.get()) {
            let _ = std::panic::catch_unwind(|| (p.click)(editor, at));
        }
    }
    r
}

/// Editor tick (game thread): appends to a toolbar built before the plugin loaded, then the
/// plugin's own tick.
pub unsafe fn on_tick(editor: usize) {
    let (Some(f), Some(p)) = (fns(), PLUGIN.get()) else { return };
    let bar = (|| {
        if !readable(editor + OFF_INTERFACE, 8) {
            return None;
        }
        let iface = read_usize_at(editor + OFF_INTERFACE);
        if iface < PTR_MIN || !readable(iface + OFF_TOP_TOOLBAR, 8) {
            return None;
        }
        let toolbar = read_usize_at(iface + OFF_TOP_TOOLBAR);
        let vt = MODULE_BASE.load(Ordering::Relaxed) + crate::addrs::get().toolbar_vtable?;
        (toolbar >= PTR_MIN && readable(toolbar, 0x138) && read_usize_at(toolbar) == vt).then_some((toolbar, iface))
    })();
    if crate::unload::STOP.load(Ordering::SeqCst) {
        if TAKE_OUT.compare_exchange(1, 3, Ordering::SeqCst, Ordering::SeqCst).is_ok() {
            struct MarkDone;
            impl Drop for MarkDone {
                fn drop(&mut self) {
                    TAKE_OUT.store(2, Ordering::SeqCst);
                }
            }
            let _done = MarkDone;
            take_out_now(editor, bar.map(|b| b.0));
        }
        return;
    }
    let clear = bar.is_some_and(|(_, iface)| iface_editing(iface))
        && !(readable(editor + OFF_TOOL_MODE, 4) && read_u32_at(editor + OFF_TOOL_MODE) == MODE_MC_EDITOR)
        && !crate::ui_pass::pause_open();
    WORKBENCH_UI_CLEAR.store(clear, Ordering::Relaxed);
    *VIEW_POINTER.lock().unwrap_or_else(|e| e.into_inner()) = if clear { pointer_over_view(editor) } else { None };
    if let Some((toolbar, _)) = bar {
        if APPENDED_TOOLBAR.load(Ordering::SeqCst) != toolbar {
            append(toolbar, editor + OFF_UI_CTX);
        }
    }
    (p.tick)(f, editor, bar);
}

/// The toolbar init, editor event and mouse button hooks: all three or none (a button that does
/// nothing, or a mode nobody leaves, is worse than none). Call under `crate::hook::Exclusive`.
pub unsafe fn install(plugin: Plugin) -> Result<(), String> {
    let base = MODULE_BASE.load(Ordering::SeqCst);
    let a = crate::addrs::get();
    #[cfg(feature = "standalone")]
    crate::hook::install_group(base, &[
        ("toolbar init", a.toolbar_init, toolbar_init_detour as *mut std::ffi::c_void, ORIGINAL_INIT.slot()),
        ("editor event", a.editor_event, editor_event_detour as *mut std::ffi::c_void, ORIGINAL_EVENT.slot()),
        ("editor mouse button", a.editor_mouse_button, mouse_button_detour as *mut std::ffi::c_void, ORIGINAL_MOUSE.slot()),
    ]).map_err(|e| format!("{e}; no toolbar buttons"))?;
    #[cfg(not(feature = "standalone"))]
    {
        let (Some(r1), Some(r2), Some(r3)) = (a.toolbar_init, a.editor_event, a.editor_mouse_button) else {
            return Err("toolbar hooks: address not resolved; no toolbar buttons".into());
        };
        let mut installed = Vec::new();
        let ok = swml::hook_address!(base + r1, toolbar_init_detour, ORIGINAL_INIT) && { installed.push(base + r1); true }
            && swml::hook_address!(base + r2, editor_event_detour, ORIGINAL_EVENT) && { installed.push(base + r2); true }
            && swml::hook_address!(base + r3, mouse_button_detour, ORIGINAL_MOUSE) && { installed.push(base + r3); true };
        if !ok {
            for at in installed.into_iter().rev() {
                let _ = swml::hooks::unhook(at);
            }
            return Err("toolbar hooks install failed; no toolbar buttons".into());
        }
    }
    let _ = PLUGIN.set(plugin);
    log_line("toolbar hooks installed");
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// Slider rows in a part's configuration panel (knowledge/editor-ui.md "Component configuration
// panel"). The panel shows one part at a time and its slider writes `*target` every frame, so one
// plugin-owned cell serves it; the editor tick copies a moved value into the part's marks.
// ---------------------------------------------------------------------------------------------

/// A part panel builder (`prop panel`, `joint panel`): (component, ctx, panel).
pub type PartPanel = unsafe extern "system" fn(usize, usize, usize);
const OFF_SELECTED_COMP: usize = 0x1588;
/// `(panel, ctx, label, fmt, min, max, step, float* target, scale)`, floats as raw bits.
type AddSliderRow = unsafe extern "system" fn(usize, usize, *mut GStr, *mut GStr, u32, u32, u32, *mut f32, u32);

/// A plugin-owned slider row: the panel shows one part at a time and its slider writes `cell`
/// every frame, so one cell per row kind serves it; `comp` is the part it was added for and
/// `seen` the value last synced into the part's marks.
pub struct SliderRow {
    cell: AtomicU32,
    comp: AtomicUsize,
    seen: AtomicU32,
    label: OnceLock<(usize, u32, u32)>,
}

impl SliderRow {
    pub const fn new() -> SliderRow {
        SliderRow { cell: AtomicU32::new(0), comp: AtomicUsize::new(0), seen: AtomicU32::new(0), label: OnceLock::new() }
    }

    /// Adds the row to `panel` for `comp`, showing `value` (`min..max` in `step`s, shown as `fmt`).
    pub unsafe fn add(&self, comp: usize, ctx: usize, panel: usize, label: &str, fmt: &str, value: f32, range: (f32, f32, f32)) {
        let base = MODULE_BASE.load(Ordering::Relaxed);
        let (Some(f), Some(rva_add)) = (fns(), crate::addrs::get().add_slider_row) else { return };
        self.cell.store(value.to_bits(), Ordering::SeqCst);
        self.seen.store(value.to_bits(), Ordering::SeqCst);
        self.comp.store(comp, Ordering::SeqCst);
        // The callee copies the label (and leaves it to us) and frees the format.
        let &(data, len, cap) = self.label.get_or_init(|| {
            let g = gstr(f, label);
            (g.data as usize, g.len, g.cap)
        });
        if data == 0 {
            return;
        }
        let mut label = GStr { data: data as *mut u8, len, cap };
        let mut fmt = gstr(f, fmt);
        let add: AddSliderRow = std::mem::transmute(base + rva_add);
        let (lo, hi, step) = range;
        add(panel, ctx, &mut label, &mut fmt, lo.to_bits(), hi.to_bits(), step.to_bits(), self.cell.as_ptr() as *mut f32, 1.0f32.to_bits());
        note_panel_rows(panel);
    }

    /// The part and its new value when the slider moved while that part is still selected.
    pub unsafe fn moved(&self, editor: usize) -> Option<(usize, f32)> {
        let comp = self.comp.load(Ordering::Relaxed);
        let bits = self.cell.load(Ordering::Relaxed);
        if comp == 0 || bits == self.seen.load(Ordering::Relaxed) || !readable(editor + OFF_SELECTED_COMP, 8) {
            return None;
        }
        self.seen.store(bits, Ordering::Relaxed);
        (read_usize_at(editor + OFF_SELECTED_COMP) == comp).then_some((comp, f32::from_bits(bits)))
    }
}


// Dropdown rows (knowledge/editor-ui.md "Dropdown row"): the vanilla Blade Count row's calls.
/// `(panel, ctx, label (copied, ours), u32* target) -> dropdown`.
type AddDropdownRow = unsafe extern "system" fn(usize, usize, *mut GStr, *mut u32) -> usize;
/// `(dropdown, ctx, value, text (the callee frees it))`.
type DropdownAddOption = unsafe extern "system" fn(usize, usize, u32, *mut GStr);
/// `(dropdown, value)`: selects the option with that value.
type DropdownSelect = unsafe extern "system" fn(usize, u32);

/// A plugin-owned dropdown row: as `SliderRow`, the row writes the chosen option's value into
/// `cell` every frame.
pub struct DropdownRow {
    cell: AtomicU32,
    comp: AtomicUsize,
    seen: AtomicU32,
    label: OnceLock<(usize, u32, u32)>,
}

impl DropdownRow {
    pub const fn new() -> DropdownRow {
        DropdownRow { cell: AtomicU32::new(0), comp: AtomicUsize::new(0), seen: AtomicU32::new(0), label: OnceLock::new() }
    }

    /// Adds the row to `panel` for `comp` with `options` (value, text), showing `value`.
    pub unsafe fn add(&self, comp: usize, ctx: usize, panel: usize, label: &str, options: &[(u32, &str)], value: u32) {
        let base = MODULE_BASE.load(Ordering::Relaxed);
        let a = crate::addrs::get();
        let (Some(f), Some(rva_add), Some(rva_opt), Some(rva_sel)) = (fns(), a.add_dropdown_row, a.dropdown_add_option, a.dropdown_select) else {
            return;
        };
        if options.is_empty() {
            return;
        }
        self.cell.store(value, Ordering::SeqCst);
        self.seen.store(value, Ordering::SeqCst);
        self.comp.store(comp, Ordering::SeqCst);
        let &(data, len, cap) = self.label.get_or_init(|| {
            let g = gstr(f, label);
            (g.data as usize, g.len, g.cap)
        });
        if data == 0 {
            return;
        }
        let mut label = GStr { data: data as *mut u8, len, cap };
        let add: AddDropdownRow = std::mem::transmute(base + rva_add);
        let dd = add(panel, ctx, &mut label, self.cell.as_ptr());
        // The row's per-frame update reads the chosen option's value: it needs at least one.
        if dd < PTR_MIN {
            return;
        }
        let option: DropdownAddOption = std::mem::transmute(base + rva_opt);
        for &(v, text) in options {
            let mut t = gstr(f, text);
            option(dd, ctx, v, &mut t);
        }
        let select: DropdownSelect = std::mem::transmute(base + rva_sel);
        select(dd, value);
        note_panel_rows(panel);
    }

    /// The part and its new value when the choice changed while that part is still selected.
    pub unsafe fn moved(&self, editor: usize) -> Option<(usize, u32)> {
        let comp = self.comp.load(Ordering::Relaxed);
        let v = self.cell.load(Ordering::Relaxed);
        if comp == 0 || v == self.seen.load(Ordering::Relaxed) || !readable(editor + OFF_SELECTED_COMP, 8) {
            return None;
        }
        self.seen.store(v, Ordering::Relaxed);
        (read_usize_at(editor + OFF_SELECTED_COMP) == comp).then_some((comp, v))
    }
}

/// `(panel, ctx, label (copied, ours), u8* target) -> row`.
type AddCheckboxRow = unsafe extern "system" fn(usize, usize, *const GStr, *mut u8) -> usize;

/// A plugin-owned checkbox row: as `SliderRow`, the row writes its state into `cell` every frame.
pub struct CheckboxRow {
    cell: AtomicU8,
    comp: AtomicUsize,
    seen: AtomicU8,
    label: OnceLock<(usize, u32, u32)>,
}

impl CheckboxRow {
    pub const fn new() -> Self {
        CheckboxRow { cell: AtomicU8::new(0), comp: AtomicUsize::new(0), seen: AtomicU8::new(0), label: OnceLock::new() }
    }

    /// Adds the row to `panel` for `comp`, showing `value`.
    pub unsafe fn add(&self, comp: usize, ctx: usize, panel: usize, label: &str, value: bool) {
        let base = MODULE_BASE.load(Ordering::Relaxed);
        let (Some(f), Some(rva_add)) = (fns(), crate::addrs::get().add_checkbox_row) else { return };
        self.cell.store(value as u8, Ordering::SeqCst);
        self.seen.store(value as u8, Ordering::SeqCst);
        self.comp.store(comp, Ordering::SeqCst);
        let &(data, len, cap) = self.label.get_or_init(|| {
            let g = gstr(f, label);
            (g.data as usize, g.len, g.cap)
        });
        if data == 0 {
            return;
        }
        let label = GStr { data: data as *mut u8, len, cap };
        let add: AddCheckboxRow = std::mem::transmute(base + rva_add);
        add(panel, ctx, &label, self.cell.as_ptr());
        note_panel_rows(panel);
    }

    /// The part and its new state when the box was toggled while that part is still selected.
    pub unsafe fn toggled(&self, editor: usize) -> Option<(usize, bool)> {
        let comp = self.comp.load(Ordering::Relaxed);
        let v = self.cell.load(Ordering::Relaxed);
        if comp == 0 || v == self.seen.load(Ordering::Relaxed) || !readable(editor + OFF_SELECTED_COMP, 8) {
            return None;
        }
        self.seen.store(v, Ordering::Relaxed);
        (read_usize_at(editor + OFF_SELECTED_COMP) == comp).then_some((comp, v != 0))
    }
}

/// `(this, x, y, w, h, anchor, text (the callee frees it), align, ABGR colour, scale, f32, auto height)`.
type TextElementCtor =
    unsafe extern "system" fn(*mut u8, f32, f32, f32, f32, i32, *mut GStr, i32, u32, f32, f32, u8) -> *mut u8;
/// The container the panel currently adds rows to; its vtable slot 0 is `add(container, ctx, element)`.
const OFF_PANEL_ROW_CONTAINER: usize = 0x28;

/// Adds a wrapped line of plain body text to `panel`, as the game does for a microcontroller
/// without properties. The panel owns the element.
pub unsafe fn add_panel_note(ctx: usize, panel: usize, text: &str) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let (Some(f), Some(rva_ctor)) = (fns(), crate::addrs::get().ui_text_element_ctor) else { return };
    if panel < PTR_MIN || !readable(panel + OFF_PANEL_ROW_CONTAINER, 8) {
        return;
    }
    let container = read_usize_at(panel + OFF_PANEL_ROW_CONTAINER);
    if container < PTR_MIN || !readable(container, 8) {
        return;
    }
    let vt = read_usize_at(container);
    if vt < PTR_MIN || !readable(vt, 8) {
        return;
    }
    let elem = (f.op_new)(0xC8) as *mut u8;
    if elem.is_null() {
        return;
    }
    let ctor: TextElementCtor = std::mem::transmute(base + rva_ctor);
    let add: unsafe extern "system" fn(usize, usize, *mut u8) = std::mem::transmute(read_usize_at(vt));
    ctor(elem, 0.0, 0.0, 0.0, 0.075, 0, &mut gstr(f, text), 0, 0xFF4F_5152, 0.0005, 0.8, 1);
    add(container, ctx, elem);
    note_panel_rows(panel);
}

// Rebuilding the part panel (knowledge/editor-ui.md "Component configuration panel"): what the
// editor does when it picks a part, without changing the selection.
const OFF_EDITOR_PANEL: usize = 0x8F0;
/// Slot 67 (`+0x218`): the part's panel builder `(comp, ctx, panel)`.
const OFF_VFN_BUILD_PANEL: usize = 0x218;

/// Rebuild the selected part's panel (rows that come and go with a setting): reset the panel,
/// run the part's builder and show it, as the editor's pick does (`0x80253A`..`0x80256D`). Only
/// from the editor tick (not while the rows update), and only for `comp` still selected.
pub unsafe fn rebuild_panel(editor: usize, comp: usize) -> bool {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let a = crate::addrs::get();
    let (Some(rva_reset), Some(rva_show)) = (a.panel_reset, a.panel_show) else {
        return false;
    };
    if comp < PTR_MIN || !readable(editor + OFF_SELECTED_COMP, 8) || read_usize_at(editor + OFF_SELECTED_COMP) != comp || !readable(comp, 8) {
        return false;
    }
    let vt = read_usize_at(comp);
    if vt < PTR_MIN || !readable(vt + OFF_VFN_BUILD_PANEL, 8) {
        return false;
    }
    let (panel, ctx) = (editor + OFF_EDITOR_PANEL, editor + OFF_UI_CTX);
    let reset: unsafe extern "system" fn(usize, usize) = std::mem::transmute(base + rva_reset);
    let show: unsafe extern "system" fn(usize, u8) = std::mem::transmute(base + rva_show);
    let build: unsafe extern "system" fn(usize, usize, usize) = std::mem::transmute(read_usize_at(vt + OFF_VFN_BUILD_PANEL));
    reset(panel, ctx);
    *(panel as *mut usize) = comp;
    build(comp, ctx, panel);
    show(panel, 1);
    true
}

/// Resets and hides the part configuration panel so its rows release pointers into this DLL
/// before unload.
unsafe fn clear_part_panel(editor: usize) {
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let a = crate::addrs::get();
    let (Some(rva_reset), Some(rva_show)) = (a.panel_reset, a.panel_show) else {
        return;
    };
    let (panel, ctx) = (editor + OFF_EDITOR_PANEL, editor + OFF_UI_CTX);
    if !readable(panel, 0x38) || !readable(ctx, 8) {
        return;
    }
    let reset: unsafe extern "system" fn(usize, usize) = std::mem::transmute(base + rva_reset);
    let show: unsafe extern "system" fn(usize, u8) = std::mem::transmute(base + rva_show);
    reset(panel, ctx);
    show(panel, 0);
}
