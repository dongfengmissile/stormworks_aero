//! Loader-agnostic Dear ImGui overlay contract shared between the `standalone` (`hudhook`) and
//! `swml` (`api.on_present`) overlay backends.

use std::ops::{BitOr, BitOrAssign};

use imgui::{Context, Io, TextureId, Ui};

/// Window-message categories to withhold from the game while an overlay needs input.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InputFilter(u32);

impl InputFilter {
    pub const NONE: Self = Self(0);
    pub const KEYBOARD: Self = Self(1 << 0);
    pub const MOUSE: Self = Self(1 << 1);
    pub const RAW: Self = Self(1 << 2);

    pub const fn bits(self) -> u32 {
        self.0
    }

    pub const fn from_bits(bits: u32) -> Self {
        Self(bits & (Self::KEYBOARD.0 | Self::MOUSE.0 | Self::RAW.0))
    }

    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

impl BitOr for InputFilter {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self::Output {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for InputFilter {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

/// RGBA8 texture management exposed by the active overlay renderer.
pub trait TextureStore {
    fn load_texture(&mut self, rgba: &[u8], width: u32, height: u32) -> Result<TextureId, String>;
    fn replace_texture(&mut self, id: TextureId, rgba: &[u8], width: u32, height: u32) -> Result<(), String>;
}

/// Plugin overlay lifecycle implemented by `aero` and `mechanisms`.
pub trait OverlayApp: Send + Sync + 'static {
    fn initialize(&mut self, ctx: &mut Context, textures: &mut dyn TextureStore);
    fn before_render(&mut self, _ctx: &mut Context, _textures: &mut dyn TextureStore) {}
    fn render(&mut self, ui: &mut Ui);
    fn input_filter(&self, io: &Io) -> InputFilter;
}
