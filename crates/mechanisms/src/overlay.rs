//! The plugin's Dear ImGui overlay (hudhook, its own beside the aero plugin's): the Sequences
//! window while the Mechanisms mode is on. The joint labels draw under the game's UI
//! (`mechmode::draw_pre_ui`).

use std::sync::atomic::Ordering;

use imgui::{Context, Io, Ui};
use stormworks_core::overlay::{InputFilter, OverlayApp, TextureStore};

use crate::logging::log_line;

#[derive(Default)]
pub(crate) struct Overlay;

impl OverlayApp for Overlay {
    fn initialize(&mut self, ctx: &mut Context, _textures: &mut dyn TextureStore) {
        stormworks_core::unload::note_window();
        ctx.set_ini_filename(None);
        log_line("overlay initialised");
    }

    fn render(&mut self, ui: &mut Ui) {
        #[cfg(feature = "logging")]
        crate::hang::FRAMES.fetch_add(1, Ordering::Relaxed);
        // A panic here would unwind into the game's SwapBuffers and abort it.
        let ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _fault = crate::fault::enter(crate::fault::stage::OVERLAY_RENDER);
            crate::paint::new_frame();
            // imgui-rs builds the draw-list slice from a null pointer when a frame draws nothing,
            // which panics under debug assertions (and is UB anyway): always emit one invisible quad.
            ui.get_foreground_draw_list().add_rect([-4.0, -4.0], [-3.0, -3.0], [0.0, 0.0, 0.0, 0.01]).filled(true).build();
            let on = crate::toolbar::mech_active();
            // The aero plugin's Workbench Pose needs the analysis too, so the vehicle's snapshots.
            crate::editor::WANTED.store(on || crate::posing::aero_pose(), Ordering::Relaxed);
            crate::editor::PICK_WANTED.store(on, Ordering::Relaxed);
            crate::mechmode::SHIFT.store(crate::plugin::MECH_KEY.down(ui), Ordering::Relaxed);
            crate::mechmode::IMGUI_WANTS_MOUSE.store(ui.io().want_capture_mouse, Ordering::Relaxed);
            if on {
                crate::mechmode::draw_sequence(ui);
            }
        }))
        .is_ok();
        if !ok {
            crate::editor::WANTED.store(false, Ordering::Relaxed);
            log_line("overlay frame panicked (see the PANIC line above)");
        }
    }

    fn input_filter(&self, io: &Io) -> InputFilter {
        let mut f = InputFilter::NONE;
        if !crate::toolbar::mech_active() || !stormworks_core::toolbar::workbench_ui_clear() || stormworks_core::ui_pass::pause_open() {
            return f;
        }
        if io.want_capture_mouse {
            f |= InputFilter::MOUSE | InputFilter::RAW;
        }
        // While a field has focus the workbench gets no keys (typing a name must not build).
        if io.want_text_input || io.want_capture_keyboard {
            f |= InputFilter::KEYBOARD | InputFilter::RAW;
        }
        f
    }
}

#[cfg(feature = "standalone")]
impl hudhook::ImguiRenderLoop for Overlay {
    fn initialize<'a>(&'a mut self, ctx: &mut Context, _render_context: &'a mut dyn hudhook::RenderContext) {
        struct NoopTextures;
        impl TextureStore for NoopTextures {
            fn load_texture(&mut self, _rgba: &[u8], _w: u32, _h: u32) -> Result<imgui::TextureId, String> {
                Err("unused".into())
            }
            fn replace_texture(&mut self, _id: imgui::TextureId, _rgba: &[u8], _w: u32, _h: u32) -> Result<(), String> {
                Err("unused".into())
            }
        }
        OverlayApp::initialize(self, ctx, &mut NoopTextures);
    }

    fn render(&mut self, ui: &mut Ui) {
        OverlayApp::render(self, ui);
    }

    fn message_filter(&self, io: &Io) -> hudhook::MessageFilter {
        let f = self.input_filter(io);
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
