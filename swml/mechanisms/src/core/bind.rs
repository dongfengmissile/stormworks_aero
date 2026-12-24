//! Key bindings stored as atomics and polled against ImGui, shared by both loader backends.
//! Key names are ImGui's (`F7`, `Z`, `Space`), with `Ctrl+` / `Shift+` / `Alt+` in front for a
//! key pressed with modifiers.

use std::sync::atomic::{AtomicU32, Ordering};

use imgui::{Key, Ui};

/// A key binding, changed at runtime without locking.
pub struct Bind {
    default: &'static str,
    /// `UNSET` until set or first read; 0 = no key; else key index + 1 and the modifier bits.
    cur: AtomicU32,
}

const UNSET: u32 = u32::MAX;
const CTRL: u32 = 1 << 16;
const SHIFT: u32 = 1 << 17;
const ALT: u32 = 1 << 18;

/// `Ctrl+Z` -> its code; `Ctrl` alone (a held modifier) has no key bits. None: unknown name.
pub fn parse(s: &str) -> Option<u32> {
    if s.is_empty() || s == "None" {
        return Some(0);
    }
    let (mut code, mut key) = (0, None);
    for part in s.split('+').map(str::trim) {
        match part {
            "Ctrl" => code |= CTRL,
            "Shift" => code |= SHIFT,
            "Alt" => code |= ALT,
            name => key = Some(Key::VARIANTS.iter().position(|k| format!("{k:?}") == name)? as u32 + 1),
        }
    }
    Some(code | key.unwrap_or(0))
}

impl Bind {
    pub const fn new(default: &'static str) -> Bind {
        Bind { default, cur: AtomicU32::new(UNSET) }
    }

    pub const fn default_name(&self) -> &'static str {
        self.default
    }

    fn code(&self) -> u32 {
        match self.cur.load(Ordering::Relaxed) {
            UNSET => parse(self.default).unwrap_or(0),
            c => c,
        }
    }

    /// False for a name this imgui does not know: the binding stays as it was.
    pub fn set(&self, s: &str) -> bool {
        parse(s).map(|c| self.cur.store(c, Ordering::Relaxed)).is_some()
    }

    fn key(code: u32) -> Option<Key> {
        Key::VARIANTS.get(((code & 0xffff) as usize).checked_sub(1)?).copied()
    }

    /// The binding as UI text: `[shift]`, `[ctrl+z]`; empty when unbound.
    pub fn bracket_label(&self) -> String {
        let code = self.code();
        if code == 0 {
            return String::new();
        }
        let mut parts: Vec<String> = [(CTRL, "ctrl"), (SHIFT, "shift"), (ALT, "alt")].iter().filter(|(bit, _)| code & bit != 0).map(|(_, n)| n.to_string()).collect();
        parts.extend(Self::key(code).map(|k| format!("{k:?}").to_lowercase()));
        if parts.is_empty() {
            parts.push(self.default.to_lowercase());
        }
        format!("[{}]", parts.join("+"))
    }

    /// Pressed this frame with exactly its modifiers (repeats while held, as `is_key_pressed`).
    pub fn pressed(&self, ui: &Ui) -> bool {
        let code = self.code();
        let io = ui.io();
        let held = (io.key_ctrl as u32 * CTRL) | (io.key_shift as u32 * SHIFT) | (io.key_alt as u32 * ALT);
        Self::key(code).is_some_and(|k| code & !0xffff == held && ui.is_key_pressed(k))
    }

    /// Held now. A modifier on its own (`Ctrl`): that modifier.
    pub fn down(&self, ui: &Ui) -> bool {
        let code = self.code();
        let io = ui.io();
        match Self::key(code) {
            Some(k) => ui.is_key_down(k),
            None => (code & CTRL != 0 && io.key_ctrl) || (code & SHIFT != 0 && io.key_shift) || (code & ALT != 0 && io.key_alt),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bindings_parse_and_switch() {
        assert_eq!(parse("None"), Some(0));
        assert_eq!(parse("Ctrl"), Some(CTRL));
        let z = parse("Ctrl+Z").unwrap();
        assert_eq!(z & !0xffff, CTRL);
        assert_eq!(Bind::key(z), Some(Key::Z));
        assert_eq!(Bind::key(parse("F7").unwrap()), Some(Key::F7));
        assert_eq!(parse("Ctrl+Nope"), None);
        let b = Bind::new("F7");
        assert_eq!(Bind::key(b.code()), Some(Key::F7));
        assert!(b.set("Shift+Delete") && Bind::key(b.code()) == Some(Key::Delete));
        assert!(!b.set("Bogus") && Bind::key(b.code()) == Some(Key::Delete));
        assert_eq!(b.bracket_label(), "[shift+delete]");
        assert!(b.set("Ctrl") && b.bracket_label() == "[ctrl]");
        assert!(b.set("None") && b.bracket_label().is_empty());
    }
}
