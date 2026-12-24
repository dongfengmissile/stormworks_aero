//! The game's own menus: look into them, change them, and add the game's own widgets to them.
//!
//! `watch` a menu by the name of its class; SWML then calls you when it opens (`Phase::Mount`), on each of its updates, when one of
//! your widgets is clicked or changed, and when it closes. Widgets can only be touched inside that callback: an `Element` kept for
//! later is refused with `Error::WRONG_THREAD`, never followed. The game's widgets can be changed but not removed; yours go
//! away with the menu. Not on a dedicated server.
use crate::json::{self, Value};
use crate::{Error, Result, check, guarded, raw, read_text};
use alloc::{string::{String, ToString}, vec::Vec};
use core::ffi::{CStr, c_char, c_void};

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Anchor { #[default] TopLeft = 0, TopCenter, TopRight, MiddleLeft, Center, MiddleRight, BottomLeft, BottomCenter, BottomRight }
/// In the game's own units, relative to the parent; y grows upwards.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Rect { pub x: f32, pub y: f32, pub width: f32, pub height: f32, anchor: u32 }
impl Rect {
    pub const fn new(x: f32, y: f32, width: f32, height: f32, anchor: Anchor) -> Self { Rect { x, y, width, height, anchor: anchor as u32 } }
    pub fn anchor(&self) -> Anchor {
        use Anchor::*;
        [TopLeft, TopCenter, TopRight, MiddleLeft, Center, MiddleRight, BottomLeft, BottomCenter, BottomRight].get(self.anchor as usize).copied().unwrap_or(TopLeft)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase { Mount, Update, Click, Unmount, Change }
/// `element` is what was clicked or changed; otherwise the same as `root`, the menu itself.
#[derive(Clone, Copy, Debug)]
pub struct Event { pub phase: Phase, pub root: Element, pub element: Element }
/// A widget, for as long as the callback runs or the next one of the same menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Element(u64);
#[derive(Debug, PartialEq, Eq)]
pub struct Watch(u64);

extern "C" fn event(e: *const raw::UiEvent, ctx: *mut c_void) {
    let f: fn(&Event) = unsafe { core::mem::transmute(ctx) };
    let e = unsafe { &*e };
    let phase = match e.kind { 1 => Phase::Mount, 2 => Phase::Update, 3 => Phase::Click, 4 => Phase::Unmount, 5 => Phase::Change, _ => return };
    let element = if e.element == 0 { e.root } else { e.element };
    guarded(|| f(&Event { phase, root: Element(e.root), element: Element(element) }));
}
/// Calls `f` for every menu of this class of the game, like c"c_ui_main_menu_interface".
pub fn watch(class: &CStr, f: fn(&Event)) -> Result<Watch> {
    let mut handle = 0;
    check(unsafe { raw::swml_rs_ui_watch(class.as_ptr(), core::ptr::null(), event, f as *mut c_void, &mut handle) })?;
    Ok(Watch(handle))
}
/// Like `watch`, only for menus with exactly these bounds (a height of -1 fits any).
pub fn watch_rect(class: &CStr, rect: Rect, f: fn(&Event)) -> Result<Watch> {
    let mut handle = 0;
    check(unsafe { raw::swml_rs_ui_watch(class.as_ptr(), &rect, event, f as *mut c_void, &mut handle) })?;
    Ok(Watch(handle))
}
impl Watch {
    /// No more callbacks. SWML takes your widgets away and puts back what you changed.
    pub fn stop(self) -> Result { check(unsafe { raw::swml_rs_ui_unwatch(self.0) }) }
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind { Container = 1, Label, Button, Checkbox, Slider, EditBox, NamedSlider, NamedToggle }
/// What a new widget looks like. Colours are the game's: 0xAABBGGRR.
#[derive(Clone, Copy, Debug)]
pub struct Look { pub foreground: u32, pub background: u32, pub hover: u32, pub pressed: u32, pub font_size: f32, pub align: Anchor, pub visible: bool, pub enabled: bool }
impl Default for Look {
    fn default() -> Self { Look { foreground: 0xffe6e6e6, background: 0xff27292a, hover: 0xffb49140, pressed: 0xff5678c0, font_size: 0.8, align: Anchor::Center, visible: true, enabled: true } }
}
/// The range of a slider, and how its number is shown (like c"%.0f Hz").
#[derive(Clone, Copy, Debug)]
pub struct Range<'a> { pub min: f64, pub max: f64, pub step: f64, pub format: Option<&'a CStr> }

/// What `swml_rs_ui_create` reads (bridge.cpp SwmlRustWidget).
#[repr(C)]
pub(crate) struct RawWidget {
    kind: u32, rect: Rect, text: *const u8, text_len: usize, foreground: u32, background: u32, hover: u32, pressed: u32, font_size: f32, align: u32, visible: bool, enabled: bool,
    min: f64, max: f64, step: f64, value: *const u8, value_len: usize, allowed: *const c_char, max_characters: u32, format: *const c_char, text_scale: f32,
}
fn widget(kind: Kind, rect: Rect, text: &str, look: &Look, value: &str) -> RawWidget {
    RawWidget { kind: kind as u32, rect, text: text.as_ptr(), text_len: text.len(), foreground: look.foreground, background: look.background, hover: look.hover, pressed: look.pressed,
                font_size: look.font_size, align: look.align as u32, visible: look.visible, enabled: look.enabled, min: 0.0, max: 1.0, step: 0.0, value: value.as_ptr(), value_len: value.len(),
                allowed: core::ptr::null(), max_characters: 255, format: core::ptr::null(), text_scale: 0.0 }
}

/// How a widget is now.
#[derive(Clone, Copy, Debug)]
pub struct Info { pub rect: Rect, pub visible: bool, pub enabled: bool, pub owned: bool }

impl Element {
    fn create(self, w: &RawWidget) -> Result<Element> {
        let mut out = 0;
        check(unsafe { raw::swml_rs_ui_create(self.0, w, &mut out) })?;
        Ok(Element(out))
    }
    /// An invisible box that holds other widgets.
    pub fn container(self, rect: Rect) -> Result<Element> { self.create(&widget(Kind::Container, rect, "", &Look::default(), "")) }
    /// A height of 0 lets the text decide.
    pub fn label(self, rect: Rect, text: &str, look: &Look) -> Result<Element> { self.create(&widget(Kind::Label, rect, text, look, "")) }
    /// A click arrives as `Phase::Click` with this element.
    pub fn button(self, rect: Rect, text: &str, look: &Look) -> Result<Element> { self.create(&widget(Kind::Button, rect, text, look, "")) }
    /// Changes arrive as `Phase::Change`; read them with `as_bool`.
    pub fn checkbox(self, rect: Rect, on: bool) -> Result<Element> { self.create(&widget(Kind::Checkbox, rect, "", &Look::default(), if on { "true" } else { "false" })) }
    /// Changes arrive as `Phase::Change`; read them with `as_f64`.
    pub fn slider(self, rect: Rect, range: &Range, value: f64) -> Result<Element> {
        let value = Value::Number(value).to_string();
        self.create(&range.on(widget(Kind::Slider, rect, "", &Look::default(), &value)))
    }
    /// A line to type in. `allowed`: the characters it takes, None for all printable ASCII. Read it with `text`.
    pub fn edit_box(self, rect: Rect, text: &str, max_characters: u32, allowed: Option<&CStr>) -> Result<Element> {
        let value = Value::from(text).to_string();
        let mut w = widget(Kind::EditBox, rect, "", &Look::default(), &value);
        w.max_characters = max_characters;
        w.allowed = allowed.map_or(core::ptr::null(), CStr::as_ptr);
        self.create(&w)
    }
    /// The game's own row with a name, a slider and its number, as in photo mode.
    pub fn named_slider(self, rect: Rect, name: &str, range: &Range, value: f64) -> Result<Element> {
        let value = Value::Number(value).to_string();
        self.create(&range.on(widget(Kind::NamedSlider, rect, name, &Look::default(), &value)))
    }
    /// The game's own row with a name and an Off/On switch.
    pub fn named_toggle(self, rect: Rect, name: &str, on: bool) -> Result<Element> { self.create(&widget(Kind::NamedToggle, rect, name, &Look::default(), if on { "true" } else { "false" })) }
    /// A slider row below the last one of a settings page; the page's class is `GENERAL_SETTINGS`. `Error::UNAVAILABLE` when the page has
    /// no room for another row.
    pub fn settings_slider(self, name: &str, range: &Range, value: f64) -> Result<Element> {
        let value = Value::Number(value).to_string();
        self.settings_row(&range.on(widget(Kind::NamedSlider, Rect::default(), name, &Look::default(), &value)))
    }
    /// An Off/On row below the last one of a settings page.
    pub fn settings_toggle(self, name: &str, on: bool) -> Result<Element> { self.settings_row(&widget(Kind::NamedToggle, Rect::default(), name, &Look::default(), if on { "true" } else { "false" })) }
    fn settings_row(self, w: &RawWidget) -> Result<Element> {
        let mut out = 0;
        check(unsafe { raw::swml_rs_ui_settings_row(self.0, w, &mut out) })?;
        Ok(Element(out))
    }
    /// Keeps a row made with `settings_slider` or `settings_toggle` in step with its page. Call it on every update of the page.
    pub fn sync_settings_row(self, row: Element) -> Result { check(unsafe { raw::swml_rs_ui_settings_sync(self.0, row.0) }) }

    /// Removes a widget of yours. The game's own can't be removed, only hidden.
    pub fn remove(self) -> Result { check(unsafe { raw::swml_rs_ui_destroy(self.0) }) }
    pub fn children(self) -> Result<Vec<Element>> {
        let mut out: Vec<u64> = alloc::vec![0; 64];
        loop {
            let mut needed = 0;
            match check(unsafe { raw::swml_rs_ui_children(self.0, out.as_mut_ptr(), out.len() as u32, &mut needed) }) {
                Ok(()) => { out.truncate(needed as usize); return Ok(out.into_iter().map(Element).collect()) }
                Err(Error::BUFFER_SMALL) if needed as usize > out.len() => out.resize(needed as usize, 0),
                Err(e) => return Err(e),
            }
        }
    }
    /// The widget of this class of the game inside this one; `nth` counts from 0.
    pub fn find(self, class: &CStr, nth: u32) -> Result<Element> {
        let mut out = 0;
        check(unsafe { raw::swml_rs_ui_find(self.0, class.as_ptr(), nth, &mut out) })?;
        Ok(Element(out))
    }
    pub fn info(self) -> Result<Info> {
        let mut i = raw::UiInfo::default();
        check(unsafe { raw::swml_rs_ui_info(self.0, &mut i) })?;
        Ok(Info { rect: i.rect, visible: i.visible != 0, enabled: i.enabled != 0, owned: i.owned != 0 })
    }
    pub fn set_rect(self, rect: Rect) -> Result { check(unsafe { raw::swml_rs_ui_set_rect(self.0, &rect) }) }
    pub fn set_visible(self, visible: bool) -> Result { check(unsafe { raw::swml_rs_ui_set_visible(self.0, visible) }) }
    pub fn set_enabled(self, enabled: bool) -> Result { check(unsafe { raw::swml_rs_ui_set_enabled(self.0, enabled) }) }
    /// The words of a label or button.
    pub fn text(self) -> Result<String> { read_text(|out, cap, needed| unsafe { raw::swml_rs_ui_text(self.0, out, cap, needed) }) }
    pub fn set_text(self, text: &str) -> Result { check(unsafe { raw::swml_rs_ui_set_text(self.0, text.as_ptr(), text.len()) }) }
    /// Sets the words of `label` inside this panel and makes the panel as high as they need. Call it on every update: the game may put
    /// its own size back.
    pub fn set_text_in_panel(self, label: Element, text: &str, bottom_padding: f32, minimum_height: f32) -> Result {
        check(unsafe { raw::swml_rs_ui_text_in_panel(self.0, label.0, text.as_ptr(), text.len(), bottom_padding, minimum_height) })
    }
    /// What a checkbox, slider or edit box holds.
    pub fn value(self) -> Result<Value> {
        let text = read_text(|out, cap, needed| unsafe { raw::swml_rs_ui_value(self.0, out, cap, needed) })?;
        json::parse(&text).map_err(|_| Error::INVALID)
    }
    pub fn set_value(self, value: &Value) -> Result {
        let text = value.to_string();
        check(unsafe { raw::swml_rs_ui_set_value(self.0, text.as_ptr(), text.len()) })
    }
}
impl Range<'_> {
    fn on(&self, mut w: RawWidget) -> RawWidget {
        (w.min, w.max, w.step) = (self.min, self.max, self.step);
        w.format = self.format.map_or(core::ptr::null(), CStr::as_ptr);
        w
    }
}
/// Settings > General, for `watch`.
pub const GENERAL_SETTINGS: &CStr = c"general_tab@c_ui_main_menu_settings_view";
