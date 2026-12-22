//! Native SWML Dear ImGui overlay driver on `api.on_present` + OpenGL 3 + `SetWindowSubclass`.
//!
//! Avoids `hudhook` and its bundled MinHook / DirectX / WinRT imports in SWML builds: SWML owns
//! the `SwapBuffers` hook and invokes `present_cb` on the render thread with the game's OpenGL
//! context current.

use std::ffi::{c_char, c_void, CStr};
use std::mem::{offset_of, size_of};
use std::ptr;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

use imgui::internal::RawWrapper;
use imgui::{Context, DrawCmd, DrawData, DrawIdx, DrawVert, Io, Key, MouseButton, TextureId};
use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows_sys::Win32::Graphics::Gdi::{WindowFromDC, HDC};
use windows_sys::Win32::System::LibraryLoader::{GetModuleHandleA, GetProcAddress};
use windows_sys::Win32::UI::Input::KeyboardAndMouse::*;
use windows_sys::Win32::UI::Input::{
    GetRawInputData, HRAWINPUT, MOUSE_MOVE_ABSOLUTE, RAWINPUT, RAWINPUTHEADER, RAWKEYBOARD, RAWMOUSE, RID_INPUT, RIM_TYPEKEYBOARD, RIM_TYPEMOUSE,
};
use windows_sys::Win32::UI::Shell::{DefSubclassProc, SetWindowSubclass};
use windows_sys::Win32::UI::WindowsAndMessaging::*;

use crate::logging::log_line;
use crate::overlay::{InputFilter, OverlayApp, TextureStore};

// --- OpenGL 3 constants & dynamic entry points (opengl32.dll + wglGetProcAddress only) ---

type GLenum = u32;
type GLuint = u32;
type GLint = i32;
type GLsizei = i32;
type GLboolean = u8;
type GLsizeiptr = isize;

const GL_FALSE: GLboolean = 0;
const GL_TRUE: GLboolean = 1;
const GL_TRIANGLES: GLenum = 0x0004;
const GL_UNSIGNED_BYTE: GLenum = 0x1401;
const GL_UNSIGNED_SHORT: GLenum = 0x1403;
const GL_UNSIGNED_INT: GLenum = 0x1405;
const GL_FLOAT: GLenum = 0x1406;
const GL_FRONT_AND_BACK: GLenum = 0x0408;
const GL_FILL: GLenum = 0x1B02;
const GL_CULL_FACE: GLenum = 0x0B44;
const GL_DEPTH_TEST: GLenum = 0x0B71;
const GL_STENCIL_TEST: GLenum = 0x0B90;
const GL_VIEWPORT: GLenum = 0x0BA2;
const GL_POLYGON_MODE: GLenum = 0x0B40;
const GL_BLEND: GLenum = 0x0BE2;
const GL_SCISSOR_BOX: GLenum = 0x0C10;
const GL_SCISSOR_TEST: GLenum = 0x0C11;
const GL_UNPACK_ROW_LENGTH: GLenum = 0x0CF2;
const GL_TEXTURE_2D: GLenum = 0x0DE1;
const GL_ONE: GLenum = 1;
const GL_SRC_ALPHA: GLenum = 0x0302;
const GL_ONE_MINUS_SRC_ALPHA: GLenum = 0x0303;
const GL_RGBA: GLenum = 0x1908;
const GL_LINEAR: GLint = 0x2601;
const GL_TEXTURE_MAG_FILTER: GLenum = 0x2800;
const GL_TEXTURE_MIN_FILTER: GLenum = 0x2801;
const GL_TEXTURE_BINDING_2D: GLenum = 0x8069;
const GL_FUNC_ADD: GLenum = 0x8006;
const GL_BLEND_EQUATION_RGB: GLenum = 0x8009;
const GL_BLEND_DST_RGB: GLenum = 0x80C8;
const GL_BLEND_SRC_RGB: GLenum = 0x80C9;
const GL_BLEND_DST_ALPHA: GLenum = 0x80CA;
const GL_BLEND_SRC_ALPHA: GLenum = 0x80CB;
const GL_TEXTURE0: GLenum = 0x84C0;
const GL_ACTIVE_TEXTURE: GLenum = 0x84E0;
const GL_VERTEX_ARRAY_BINDING: GLenum = 0x85B5;
const GL_BLEND_EQUATION_ALPHA: GLenum = 0x883D;
const GL_ARRAY_BUFFER: GLenum = 0x8892;
const GL_ELEMENT_ARRAY_BUFFER: GLenum = 0x8893;
const GL_ARRAY_BUFFER_BINDING: GLenum = 0x8894;
const GL_ELEMENT_ARRAY_BUFFER_BINDING: GLenum = 0x8895;
const GL_STREAM_DRAW: GLenum = 0x88E0;
const GL_SAMPLER_BINDING: GLenum = 0x8919;
const GL_FRAGMENT_SHADER: GLenum = 0x8B30;
const GL_VERTEX_SHADER: GLenum = 0x8B31;
const GL_COMPILE_STATUS: GLenum = 0x8B81;
const GL_LINK_STATUS: GLenum = 0x8B82;
const GL_CURRENT_PROGRAM: GLenum = 0x8B8D;

type WglGetProcAddress = unsafe extern "system" fn(*const u8) -> *const c_void;

unsafe fn gl_proc(name: &CStr) -> Option<*const c_void> {
    let gl32 = GetModuleHandleA(c"opengl32.dll".as_ptr().cast());
    if gl32.is_null() {
        return None;
    }
    if let Some(wgl) = GetProcAddress(gl32, c"wglGetProcAddress".as_ptr().cast()) {
        let wgl: WglGetProcAddress = std::mem::transmute(wgl);
        let p = wgl(name.as_ptr().cast());
        let a = p as usize;
        if a > 3 && a != usize::MAX {
            return Some(p);
        }
    }
    GetProcAddress(gl32, name.as_ptr().cast()).map(|f| f as *const c_void)
}

struct Gl {
    get_integerv: unsafe extern "system" fn(GLenum, *mut GLint),
    is_enabled: unsafe extern "system" fn(GLenum) -> GLboolean,
    enable: unsafe extern "system" fn(GLenum),
    disable: unsafe extern "system" fn(GLenum),
    viewport: unsafe extern "system" fn(GLint, GLint, GLsizei, GLsizei),
    scissor: unsafe extern "system" fn(GLint, GLint, GLsizei, GLsizei),
    polygon_mode: unsafe extern "system" fn(GLenum, GLenum),
    pixel_storei: unsafe extern "system" fn(GLenum, GLint),
    blend_equation: unsafe extern "system" fn(GLenum),
    blend_equation_separate: unsafe extern "system" fn(GLenum, GLenum),
    blend_func_separate: unsafe extern "system" fn(GLenum, GLenum, GLenum, GLenum),
    active_texture: unsafe extern "system" fn(GLenum),
    bind_texture: unsafe extern "system" fn(GLenum, GLuint),
    gen_textures: unsafe extern "system" fn(GLsizei, *mut GLuint),
    tex_parameteri: unsafe extern "system" fn(GLenum, GLenum, GLint),
    tex_image_2d: unsafe extern "system" fn(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, *const c_void),
    tex_sub_image_2d: unsafe extern "system" fn(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, *const c_void),
    bind_sampler: Option<unsafe extern "system" fn(GLuint, GLuint)>,
    create_program: unsafe extern "system" fn() -> GLuint,
    create_shader: unsafe extern "system" fn(GLenum) -> GLuint,
    shader_source: unsafe extern "system" fn(GLuint, GLsizei, *const *const c_char, *const GLint),
    compile_shader: unsafe extern "system" fn(GLuint),
    get_shaderiv: unsafe extern "system" fn(GLuint, GLenum, *mut GLint),
    attach_shader: unsafe extern "system" fn(GLuint, GLuint),
    link_program: unsafe extern "system" fn(GLuint),
    get_programiv: unsafe extern "system" fn(GLuint, GLenum, *mut GLint),
    delete_shader: unsafe extern "system" fn(GLuint),
    get_uniform_location: unsafe extern "system" fn(GLuint, *const c_char) -> GLint,
    get_attrib_location: unsafe extern "system" fn(GLuint, *const c_char) -> GLint,
    use_program: unsafe extern "system" fn(GLuint),
    uniform_1i: unsafe extern "system" fn(GLint, GLint),
    uniform_matrix_4fv: unsafe extern "system" fn(GLint, GLsizei, GLboolean, *const f32),
    gen_vertex_arrays: unsafe extern "system" fn(GLsizei, *mut GLuint),
    bind_vertex_array: unsafe extern "system" fn(GLuint),
    gen_buffers: unsafe extern "system" fn(GLsizei, *mut GLuint),
    bind_buffer: unsafe extern "system" fn(GLenum, GLuint),
    buffer_data: unsafe extern "system" fn(GLenum, GLsizeiptr, *const c_void, GLenum),
    enable_vertex_attrib_array: unsafe extern "system" fn(GLuint),
    vertex_attrib_pointer: unsafe extern "system" fn(GLuint, GLint, GLenum, GLboolean, GLsizei, *const c_void),
    draw_elements: unsafe extern "system" fn(GLenum, GLsizei, GLenum, *const c_void),
}

impl Gl {
    unsafe fn load() -> Result<Self, String> {
        macro_rules! req {
            ($name:literal) => {{
                let p = gl_proc($name).ok_or_else(|| format!("missing GL function {}", $name.to_string_lossy()))?;
                std::mem::transmute(p)
            }};
        }
        let bind_sampler = gl_proc(c"glBindSampler").map(|p| std::mem::transmute(p));
        Ok(Self {
            get_integerv: req!(c"glGetIntegerv"),
            is_enabled: req!(c"glIsEnabled"),
            enable: req!(c"glEnable"),
            disable: req!(c"glDisable"),
            viewport: req!(c"glViewport"),
            scissor: req!(c"glScissor"),
            polygon_mode: req!(c"glPolygonMode"),
            pixel_storei: req!(c"glPixelStorei"),
            blend_equation: req!(c"glBlendEquation"),
            blend_equation_separate: req!(c"glBlendEquationSeparate"),
            blend_func_separate: req!(c"glBlendFuncSeparate"),
            active_texture: req!(c"glActiveTexture"),
            bind_texture: req!(c"glBindTexture"),
            gen_textures: req!(c"glGenTextures"),
            tex_parameteri: req!(c"glTexParameteri"),
            tex_image_2d: req!(c"glTexImage2D"),
            tex_sub_image_2d: req!(c"glTexSubImage2D"),
            bind_sampler,
            create_program: req!(c"glCreateProgram"),
            create_shader: req!(c"glCreateShader"),
            shader_source: req!(c"glShaderSource"),
            compile_shader: req!(c"glCompileShader"),
            get_shaderiv: req!(c"glGetShaderiv"),
            attach_shader: req!(c"glAttachShader"),
            link_program: req!(c"glLinkProgram"),
            get_programiv: req!(c"glGetProgramiv"),
            delete_shader: req!(c"glDeleteShader"),
            get_uniform_location: req!(c"glGetUniformLocation"),
            get_attrib_location: req!(c"glGetAttribLocation"),
            use_program: req!(c"glUseProgram"),
            uniform_1i: req!(c"glUniform1i"),
            uniform_matrix_4fv: req!(c"glUniformMatrix4fv"),
            gen_vertex_arrays: req!(c"glGenVertexArrays"),
            bind_vertex_array: req!(c"glBindVertexArray"),
            gen_buffers: req!(c"glGenBuffers"),
            bind_buffer: req!(c"glBindBuffer"),
            buffer_data: req!(c"glBufferData"),
            enable_vertex_attrib_array: req!(c"glEnableVertexAttribArray"),
            vertex_attrib_pointer: req!(c"glVertexAttribPointer"),
            draw_elements: req!(c"glDrawElements"),
        })
    }

    unsafe fn int(&self, pname: GLenum) -> GLint {
        let mut v = 0;
        (self.get_integerv)(pname, &mut v);
        v
    }
}

struct GlTexture {
    handle: GLuint,
    width: u32,
    height: u32,
}

struct Gl3Renderer {
    gl: Gl,
    program: GLuint,
    projection_loc: GLint,
    texture_loc: GLint,
    position_loc: GLuint,
    uv_loc: GLuint,
    color_loc: GLuint,
    vao: GLuint,
    vbo: GLuint,
    ibo: GLuint,
    textures: Vec<GlTexture>,
}

impl Gl3Renderer {
    unsafe fn new() -> Result<Self, String> {
        let gl = Gl::load()?;
        let (program, projection_loc, texture_loc, position_loc, uv_loc, color_loc) = build_shader_program(&gl)?;
        let (mut vao, mut vbo, mut ibo) = (0, 0, 0);
        (gl.gen_vertex_arrays)(1, &mut vao);
        (gl.gen_buffers)(1, &mut vbo);
        (gl.gen_buffers)(1, &mut ibo);
        Ok(Self { gl, program, projection_loc, texture_loc, position_loc, uv_loc, color_loc, vao, vbo, ibo, textures: Vec::new() })
    }

    unsafe fn render(&self, draw_data: &DrawData) {
        let backup = StateBackup::capture(&self.gl);
        let [clip_off_x, clip_off_y] = draw_data.display_pos;
        let [clip_scale_x, clip_scale_y] = draw_data.framebuffer_scale;
        let fb_w = (draw_data.display_size[0] * clip_scale_x) as GLsizei;
        let fb_h = (draw_data.display_size[1] * clip_scale_y) as GLsizei;
        if fb_w <= 0 || fb_h <= 0 {
            backup.restore(&self.gl);
            return;
        }
        let l = draw_data.display_pos[0];
        let r = l + draw_data.display_size[0];
        let t = draw_data.display_pos[1];
        let b = t + draw_data.display_size[1];
        let ortho: [[f32; 4]; 4] = [
            [2.0 / (r - l), 0.0, 0.0, 0.0],
            [0.0, 2.0 / (t - b), 0.0, 0.0],
            [0.0, 0.0, -1.0, 0.0],
            [(r + l) / (l - r), (t + b) / (b - t), 0.0, 1.0],
        ];
        self.setup_render_state(fb_w, fb_h, &ortho);
        let idx_type = if size_of::<DrawIdx>() == 2 { GL_UNSIGNED_SHORT } else { GL_UNSIGNED_INT };

        for list in draw_data.draw_lists() {
            let vtx = list.vtx_buffer();
            let idx = list.idx_buffer();
            (self.gl.buffer_data)(GL_ARRAY_BUFFER, std::mem::size_of_val(vtx) as GLsizeiptr, vtx.as_ptr().cast(), GL_STREAM_DRAW);
            (self.gl.buffer_data)(GL_ELEMENT_ARRAY_BUFFER, std::mem::size_of_val(idx) as GLsizeiptr, idx.as_ptr().cast(), GL_STREAM_DRAW);

            for cmd in list.commands() {
                match cmd {
                    DrawCmd::Elements { count, cmd_params } => {
                        let [cx, cy, cz, cw] = cmd_params.clip_rect;
                        let min_x = (cx - clip_off_x) * clip_scale_x;
                        let min_y = (cy - clip_off_y) * clip_scale_y;
                        let max_x = (cz - clip_off_x) * clip_scale_x;
                        let max_y = (cw - clip_off_y) * clip_scale_y;
                        if max_x <= min_x || max_y <= min_y {
                            continue;
                        }
                        let Some(tex) = self.textures.get(cmd_params.texture_id.id()) else { continue };
                        (self.gl.scissor)(min_x as GLint, (fb_h as f32 - max_y) as GLint, (max_x - min_x) as GLsizei, (max_y - min_y) as GLsizei);
                        (self.gl.active_texture)(GL_TEXTURE0);
                        (self.gl.bind_texture)(GL_TEXTURE_2D, tex.handle);
                        (self.gl.draw_elements)(GL_TRIANGLES, count as GLsizei, idx_type, (cmd_params.idx_offset * size_of::<DrawIdx>()) as *const c_void);
                    }
                    DrawCmd::ResetRenderState => self.setup_render_state(fb_w, fb_h, &ortho),
                    DrawCmd::RawCallback { callback, raw_cmd } => callback(list.raw(), raw_cmd),
                }
            }
        }
        backup.restore(&self.gl);
    }

    unsafe fn setup_render_state(&self, fb_w: GLsizei, fb_h: GLsizei, ortho: &[[f32; 4]; 4]) {
        (self.gl.enable)(GL_BLEND);
        (self.gl.blend_equation)(GL_FUNC_ADD);
        (self.gl.blend_func_separate)(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        (self.gl.disable)(GL_CULL_FACE);
        (self.gl.disable)(GL_DEPTH_TEST);
        (self.gl.disable)(GL_STENCIL_TEST);
        (self.gl.enable)(GL_SCISSOR_TEST);
        (self.gl.polygon_mode)(GL_FRONT_AND_BACK, GL_FILL);
        (self.gl.viewport)(0, 0, fb_w, fb_h);
        (self.gl.use_program)(self.program);
        (self.gl.uniform_1i)(self.texture_loc, 0);
        (self.gl.uniform_matrix_4fv)(self.projection_loc, 1, GL_FALSE, ortho.as_ptr().cast());
        if let Some(bind_sampler) = self.gl.bind_sampler {
            bind_sampler(0, 0);
        }
        (self.gl.bind_vertex_array)(self.vao);
        (self.gl.bind_buffer)(GL_ARRAY_BUFFER, self.vbo);
        (self.gl.bind_buffer)(GL_ELEMENT_ARRAY_BUFFER, self.ibo);
        let stride = size_of::<DrawVert>() as GLsizei;
        (self.gl.enable_vertex_attrib_array)(self.position_loc);
        (self.gl.enable_vertex_attrib_array)(self.uv_loc);
        (self.gl.enable_vertex_attrib_array)(self.color_loc);
        (self.gl.vertex_attrib_pointer)(self.position_loc, 2, GL_FLOAT, GL_FALSE, stride, offset_of!(DrawVert, pos) as *const c_void);
        (self.gl.vertex_attrib_pointer)(self.uv_loc, 2, GL_FLOAT, GL_FALSE, stride, offset_of!(DrawVert, uv) as *const c_void);
        (self.gl.vertex_attrib_pointer)(self.color_loc, 4, GL_UNSIGNED_BYTE, GL_TRUE, stride, offset_of!(DrawVert, col) as *const c_void);
    }
}

impl TextureStore for Gl3Renderer {
    fn load_texture(&mut self, rgba: &[u8], width: u32, height: u32) -> Result<TextureId, String> {
        let expected = (width as usize).saturating_mul(height as usize).saturating_mul(4);
        if rgba.len() < expected {
            return Err(format!("texture buffer too small ({} < {expected})", rgba.len()));
        }
        unsafe {
            let prev_active = self.gl.int(GL_ACTIVE_TEXTURE);
            let prev_unpack = self.gl.int(GL_UNPACK_ROW_LENGTH);
            (self.gl.active_texture)(GL_TEXTURE0);
            let prev_tex = self.gl.int(GL_TEXTURE_BINDING_2D);
            let mut handle = 0;
            (self.gl.gen_textures)(1, &mut handle);
            (self.gl.bind_texture)(GL_TEXTURE_2D, handle);
            (self.gl.tex_parameteri)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            (self.gl.tex_parameteri)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            (self.gl.pixel_storei)(GL_UNPACK_ROW_LENGTH, 0);
            (self.gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA as GLint, width as GLsizei, height as GLsizei, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.as_ptr().cast());
            (self.gl.pixel_storei)(GL_UNPACK_ROW_LENGTH, prev_unpack);
            (self.gl.bind_texture)(GL_TEXTURE_2D, prev_tex as GLuint);
            (self.gl.active_texture)(prev_active as GLenum);
            let id = TextureId::from(self.textures.len());
            self.textures.push(GlTexture { handle, width, height });
            Ok(id)
        }
    }

    fn replace_texture(&mut self, id: TextureId, rgba: &[u8], width: u32, height: u32) -> Result<(), String> {
        let Some(tex) = self.textures.get(id.id()) else {
            return Err(format!("unknown texture id {}", id.id()));
        };
        if tex.width != width || tex.height != height {
            return Err(format!("texture size mismatch ({width}x{height} != {}x{})", tex.width, tex.height));
        }
        let expected = (width as usize).saturating_mul(height as usize).saturating_mul(4);
        if rgba.len() < expected {
            return Err(format!("texture buffer too small ({} < {expected})", rgba.len()));
        }
        unsafe {
            let prev_active = self.gl.int(GL_ACTIVE_TEXTURE);
            let prev_unpack = self.gl.int(GL_UNPACK_ROW_LENGTH);
            (self.gl.active_texture)(GL_TEXTURE0);
            let prev_tex = self.gl.int(GL_TEXTURE_BINDING_2D);
            (self.gl.bind_texture)(GL_TEXTURE_2D, tex.handle);
            (self.gl.pixel_storei)(GL_UNPACK_ROW_LENGTH, 0);
            (self.gl.tex_sub_image_2d)(GL_TEXTURE_2D, 0, 0, 0, width as GLsizei, height as GLsizei, GL_RGBA, GL_UNSIGNED_BYTE, rgba.as_ptr().cast());
            (self.gl.pixel_storei)(GL_UNPACK_ROW_LENGTH, prev_unpack);
            (self.gl.bind_texture)(GL_TEXTURE_2D, prev_tex as GLuint);
            (self.gl.active_texture)(prev_active as GLenum);
        }
        Ok(())
    }
}

unsafe fn build_shader_program(gl: &Gl) -> Result<(GLuint, GLint, GLint, GLuint, GLuint, GLuint), String> {
    const VS: &CStr = c"#version 130
uniform mat4 projection_matrix;
in vec2 position;
in vec2 uv;
in vec4 color;
out vec2 frag_uv;
out vec4 frag_color;
void main() {
    frag_uv = uv;
    frag_color = color;
    gl_Position = projection_matrix * vec4(position.xy, 0.0, 1.0);
}
";
    const FS: &CStr = c"#version 130
uniform sampler2D tex;
in vec2 frag_uv;
in vec4 frag_color;
out vec4 out_color;
void main() {
    out_color = frag_color * texture(tex, frag_uv.st);
}
";
    let vs = (gl.create_shader)(GL_VERTEX_SHADER);
    let fs = (gl.create_shader)(GL_FRAGMENT_SHADER);
    let vs_ptr = VS.as_ptr();
    let fs_ptr = FS.as_ptr();
    (gl.shader_source)(vs, 1, &vs_ptr, ptr::null());
    (gl.shader_source)(fs, 1, &fs_ptr, ptr::null());
    (gl.compile_shader)(vs);
    (gl.compile_shader)(fs);
    let (mut vs_ok, mut fs_ok) = (0, 0);
    (gl.get_shaderiv)(vs, GL_COMPILE_STATUS, &mut vs_ok);
    (gl.get_shaderiv)(fs, GL_COMPILE_STATUS, &mut fs_ok);
    if vs_ok == 0 || fs_ok == 0 {
        (gl.delete_shader)(vs);
        (gl.delete_shader)(fs);
        return Err("ImGui shader compile failed".into());
    }
    let prog = (gl.create_program)();
    (gl.attach_shader)(prog, vs);
    (gl.attach_shader)(prog, fs);
    (gl.link_program)(prog);
    (gl.delete_shader)(vs);
    (gl.delete_shader)(fs);
    let mut link_ok = 0;
    (gl.get_programiv)(prog, GL_LINK_STATUS, &mut link_ok);
    if link_ok == 0 {
        return Err("ImGui shader link failed".into());
    }
    let proj = (gl.get_uniform_location)(prog, c"projection_matrix".as_ptr());
    let tex = (gl.get_uniform_location)(prog, c"tex".as_ptr());
    let pos = (gl.get_attrib_location)(prog, c"position".as_ptr());
    let uv = (gl.get_attrib_location)(prog, c"uv".as_ptr());
    let col = (gl.get_attrib_location)(prog, c"color".as_ptr());
    if proj < 0 || tex < 0 || pos < 0 || uv < 0 || col < 0 {
        return Err("ImGui shader locations missing".into());
    }
    Ok((prog, proj, tex, pos as GLuint, uv as GLuint, col as GLuint))
}

struct StateBackup {
    active_texture: GLint,
    program: GLint,
    texture: GLint,
    sampler: GLint,
    array_buffer: GLint,
    element_array_buffer: GLint,
    vertex_array: GLint,
    polygon_mode: [GLint; 2],
    viewport: [GLint; 4],
    scissor_box: [GLint; 4],
    blend_src_rgb: GLint,
    blend_dst_rgb: GLint,
    blend_src_alpha: GLint,
    blend_dst_alpha: GLint,
    blend_eq_rgb: GLint,
    blend_eq_alpha: GLint,
    blend: bool,
    cull_face: bool,
    depth_test: bool,
    stencil_test: bool,
    scissor_test: bool,
}

impl StateBackup {
    unsafe fn capture(gl: &Gl) -> Self {
        let active_texture = gl.int(GL_ACTIVE_TEXTURE);
        (gl.active_texture)(GL_TEXTURE0);
        let program = gl.int(GL_CURRENT_PROGRAM);
        let texture = gl.int(GL_TEXTURE_BINDING_2D);
        let sampler = if gl.bind_sampler.is_some() { gl.int(GL_SAMPLER_BINDING) } else { 0 };
        let array_buffer = gl.int(GL_ARRAY_BUFFER_BINDING);
        let element_array_buffer = gl.int(GL_ELEMENT_ARRAY_BUFFER_BINDING);
        let vertex_array = gl.int(GL_VERTEX_ARRAY_BINDING);
        let mut polygon_mode = [GL_FILL as GLint; 2];
        (gl.get_integerv)(GL_POLYGON_MODE, polygon_mode.as_mut_ptr());
        let mut viewport = [0; 4];
        (gl.get_integerv)(GL_VIEWPORT, viewport.as_mut_ptr());
        let mut scissor_box = [0; 4];
        (gl.get_integerv)(GL_SCISSOR_BOX, scissor_box.as_mut_ptr());
        Self {
            active_texture,
            program,
            texture,
            sampler,
            array_buffer,
            element_array_buffer,
            vertex_array,
            polygon_mode,
            viewport,
            scissor_box,
            blend_src_rgb: gl.int(GL_BLEND_SRC_RGB),
            blend_dst_rgb: gl.int(GL_BLEND_DST_RGB),
            blend_src_alpha: gl.int(GL_BLEND_SRC_ALPHA),
            blend_dst_alpha: gl.int(GL_BLEND_DST_ALPHA),
            blend_eq_rgb: gl.int(GL_BLEND_EQUATION_RGB),
            blend_eq_alpha: gl.int(GL_BLEND_EQUATION_ALPHA),
            blend: (gl.is_enabled)(GL_BLEND) == GL_TRUE,
            cull_face: (gl.is_enabled)(GL_CULL_FACE) == GL_TRUE,
            depth_test: (gl.is_enabled)(GL_DEPTH_TEST) == GL_TRUE,
            stencil_test: (gl.is_enabled)(GL_STENCIL_TEST) == GL_TRUE,
            scissor_test: (gl.is_enabled)(GL_SCISSOR_TEST) == GL_TRUE,
        }
    }

    unsafe fn restore(self, gl: &Gl) {
        (gl.use_program)(self.program as GLuint);
        (gl.bind_texture)(GL_TEXTURE_2D, self.texture as GLuint);
        if let Some(bind_sampler) = gl.bind_sampler {
            bind_sampler(0, self.sampler as GLuint);
        }
        (gl.active_texture)(self.active_texture as GLenum);
        (gl.bind_vertex_array)(self.vertex_array as GLuint);
        (gl.bind_buffer)(GL_ARRAY_BUFFER, self.array_buffer as GLuint);
        (gl.bind_buffer)(GL_ELEMENT_ARRAY_BUFFER, self.element_array_buffer as GLuint);
        (gl.blend_equation_separate)(self.blend_eq_rgb as GLenum, self.blend_eq_alpha as GLenum);
        (gl.blend_func_separate)(self.blend_src_rgb as GLenum, self.blend_dst_rgb as GLenum, self.blend_src_alpha as GLenum, self.blend_dst_alpha as GLenum);
        let set_cap = |cap, on| if on { (gl.enable)(cap) } else { (gl.disable)(cap) };
        set_cap(GL_BLEND, self.blend);
        set_cap(GL_CULL_FACE, self.cull_face);
        set_cap(GL_DEPTH_TEST, self.depth_test);
        set_cap(GL_STENCIL_TEST, self.stencil_test);
        set_cap(GL_SCISSOR_TEST, self.scissor_test);
        (gl.polygon_mode)(GL_FRONT_AND_BACK, self.polygon_mode[0] as GLenum);
        (gl.viewport)(self.viewport[0], self.viewport[1], self.viewport[2], self.viewport[3]);
        (gl.scissor)(self.scissor_box[0], self.scissor_box[1], self.scissor_box[2], self.scissor_box[3]);
    }
}

// --- Win32 input subclassing & event dispatch ---

enum InputEvent {
    MousePos([f32; 2]),
    MouseDelta([f32; 2]),
    MouseButton(MouseButton, bool),
    MouseWheel([f32; 2]),
    Key(Key, bool),
    Mods { ctrl: bool, shift: bool, alt: bool, super_key: bool },
    Char(char),
}

struct SharedInput {
    filter: AtomicU32,
    tx: Sender<InputEvent>,
}

fn loword(v: usize) -> u16 {
    (v & 0xFFFF) as u16
}
fn hiword(v: usize) -> u16 {
    ((v >> 16) & 0xFFFF) as u16
}
fn is_vk_down(vk: u16) -> bool {
    unsafe { GetKeyState(vk as i32) < 0 }
}

fn map_vkey(wparam: u16, lparam: usize) -> u16 {
    match wparam {
        VK_SHIFT => unsafe {
            let sc = ((lparam & 0x00FF_0000) >> 16) as u32;
            match MapVirtualKeyW(sc, MAPVK_VSC_TO_VK_EX) {
                0 => wparam,
                vk => vk as u16,
            }
        },
        VK_CONTROL => if lparam & 0x0100_0000 != 0 { VK_RCONTROL } else { VK_LCONTROL },
        VK_MENU => if lparam & 0x0100_0000 != 0 { VK_RMENU } else { VK_LMENU },
        _ => wparam,
    }
}

fn vk_to_imgui(vk: u16) -> Option<Key> {
    Some(match vk {
        VK_TAB => Key::Tab,
        VK_LEFT => Key::LeftArrow,
        VK_RIGHT => Key::RightArrow,
        VK_UP => Key::UpArrow,
        VK_DOWN => Key::DownArrow,
        VK_PRIOR => Key::PageUp,
        VK_NEXT => Key::PageDown,
        VK_HOME => Key::Home,
        VK_END => Key::End,
        VK_INSERT => Key::Insert,
        VK_DELETE => Key::Delete,
        VK_BACK => Key::Backspace,
        VK_SPACE => Key::Space,
        VK_RETURN => Key::Enter,
        VK_ESCAPE => Key::Escape,
        VK_LCONTROL => Key::LeftCtrl,
        VK_LSHIFT => Key::LeftShift,
        VK_LMENU => Key::LeftAlt,
        VK_LWIN => Key::LeftSuper,
        VK_RCONTROL => Key::RightCtrl,
        VK_RSHIFT => Key::RightShift,
        VK_RMENU => Key::RightAlt,
        VK_RWIN => Key::RightSuper,
        VK_MENU => Key::Menu,
        VK_0 => Key::Alpha0,
        VK_1 => Key::Alpha1,
        VK_2 => Key::Alpha2,
        VK_3 => Key::Alpha3,
        VK_4 => Key::Alpha4,
        VK_5 => Key::Alpha5,
        VK_6 => Key::Alpha6,
        VK_7 => Key::Alpha7,
        VK_8 => Key::Alpha8,
        VK_9 => Key::Alpha9,
        VK_A => Key::A,
        VK_B => Key::B,
        VK_C => Key::C,
        VK_D => Key::D,
        VK_E => Key::E,
        VK_F => Key::F,
        VK_G => Key::G,
        VK_H => Key::H,
        VK_I => Key::I,
        VK_J => Key::J,
        VK_K => Key::K,
        VK_L => Key::L,
        VK_M => Key::M,
        VK_N => Key::N,
        VK_O => Key::O,
        VK_P => Key::P,
        VK_Q => Key::Q,
        VK_R => Key::R,
        VK_S => Key::S,
        VK_T => Key::T,
        VK_U => Key::U,
        VK_V => Key::V,
        VK_W => Key::W,
        VK_X => Key::X,
        VK_Y => Key::Y,
        VK_Z => Key::Z,
        VK_F1 => Key::F1,
        VK_F2 => Key::F2,
        VK_F3 => Key::F3,
        VK_F4 => Key::F4,
        VK_F5 => Key::F5,
        VK_F6 => Key::F6,
        VK_F7 => Key::F7,
        VK_F8 => Key::F8,
        VK_F9 => Key::F9,
        VK_F10 => Key::F10,
        VK_F11 => Key::F11,
        VK_F12 => Key::F12,
        VK_OEM_7 => Key::Apostrophe,
        VK_OEM_COMMA => Key::Comma,
        VK_OEM_MINUS => Key::Minus,
        VK_OEM_PERIOD => Key::Period,
        VK_OEM_2 => Key::Slash,
        VK_OEM_1 => Key::Semicolon,
        VK_OEM_PLUS => Key::Equal,
        VK_OEM_4 => Key::LeftBracket,
        VK_OEM_5 => Key::Backslash,
        VK_OEM_6 => Key::RightBracket,
        VK_OEM_3 => Key::GraveAccent,
        VK_CAPITAL => Key::CapsLock,
        VK_SCROLL => Key::ScrollLock,
        VK_NUMLOCK => Key::NumLock,
        VK_SNAPSHOT => Key::PrintScreen,
        VK_PAUSE => Key::Pause,
        VK_NUMPAD0 => Key::Keypad0,
        VK_NUMPAD1 => Key::Keypad1,
        VK_NUMPAD2 => Key::Keypad2,
        VK_NUMPAD3 => Key::Keypad3,
        VK_NUMPAD4 => Key::Keypad4,
        VK_NUMPAD5 => Key::Keypad5,
        VK_NUMPAD6 => Key::Keypad6,
        VK_NUMPAD7 => Key::Keypad7,
        VK_NUMPAD8 => Key::Keypad8,
        VK_NUMPAD9 => Key::Keypad9,
        VK_DECIMAL => Key::KeypadDecimal,
        VK_DIVIDE => Key::KeypadDivide,
        VK_MULTIPLY => Key::KeypadMultiply,
        VK_SUBTRACT => Key::KeypadSubtract,
        VK_ADD => Key::KeypadAdd,
        VK_LBUTTON => Key::MouseLeft,
        VK_RBUTTON => Key::MouseRight,
        VK_MBUTTON => Key::MouseMiddle,
        VK_XBUTTON1 => Key::MouseX1,
        VK_XBUTTON2 => Key::MouseX2,
        _ => return None,
    })
}

fn push_raw_mouse(tx: &Sender<InputEvent>, m: &RAWMOUSE) {
    let (flags, data) = unsafe { (m.Anonymous.Anonymous.usButtonFlags as u32, m.Anonymous.Anonymous.usButtonData) };
    let btn = |mask, button, down| {
        if flags & mask != 0 {
            let _ = tx.send(InputEvent::MouseButton(button, down));
        }
    };
    btn(RI_MOUSE_LEFT_BUTTON_DOWN, MouseButton::Left, true);
    btn(RI_MOUSE_LEFT_BUTTON_UP, MouseButton::Left, false);
    btn(RI_MOUSE_RIGHT_BUTTON_DOWN, MouseButton::Right, true);
    btn(RI_MOUSE_RIGHT_BUTTON_UP, MouseButton::Right, false);
    btn(RI_MOUSE_MIDDLE_BUTTON_DOWN, MouseButton::Middle, true);
    btn(RI_MOUSE_MIDDLE_BUTTON_UP, MouseButton::Middle, false);
    btn(RI_MOUSE_BUTTON_4_DOWN, MouseButton::Extra1, true);
    btn(RI_MOUSE_BUTTON_4_UP, MouseButton::Extra1, false);
    btn(RI_MOUSE_BUTTON_5_DOWN, MouseButton::Extra2, true);
    btn(RI_MOUSE_BUTTON_5_UP, MouseButton::Extra2, false);
    if flags & RI_MOUSE_WHEEL != 0 {
        let _ = tx.send(InputEvent::MouseWheel([0.0, (data as i16) as f32 / WHEEL_DELTA as f32]));
    }
    if flags & RI_MOUSE_HWHEEL != 0 {
        let _ = tx.send(InputEvent::MouseWheel([(data as i16) as f32 / WHEEL_DELTA as f32, 0.0]));
    }
    if m.lLastX != 0 || m.lLastY != 0 {
        let pt = [m.lLastX as f32, m.lLastY as f32];
        if (m.usFlags & MOUSE_MOVE_ABSOLUTE) != 0 {
            let _ = tx.send(InputEvent::MousePos(pt));
        } else {
            let _ = tx.send(InputEvent::MouseDelta(pt));
        }
    }
}

fn push_raw_keyboard(tx: &Sender<InputEvent>, kb: &RAWKEYBOARD) {
    if kb.VKey == 0 {
        return;
    }
    let flags = kb.Flags as u32;
    let mut sc = kb.MakeCode as u32;
    if flags & RI_KEY_E0 != 0 {
        sc |= 0xE000;
    }
    if flags & RI_KEY_E1 != 0 {
        sc |= 0xE100;
    }
    let vk = match kb.VKey {
        v @ (VK_SHIFT | VK_CONTROL | VK_MENU) => unsafe {
            match MapVirtualKeyW(sc, MAPVK_VSC_TO_VK_EX) {
                0 => v,
                mapped => mapped as u16,
            }
        },
        v => v,
    };
    if let Some(key) = vk_to_imgui(vk) {
        if flags == RI_KEY_MAKE {
            let _ = tx.send(InputEvent::Key(key, true));
        } else if flags & RI_KEY_BREAK != 0 {
            let _ = tx.send(InputEvent::Key(key, false));
        }
    }
}

fn push_raw_input(tx: &Sender<InputEvent>, wparam: WPARAM, lparam: LPARAM) {
    if (wparam as u32 & 0xFF) != RIM_INPUT {
        return;
    }
    let mut raw: RAWINPUT = unsafe { std::mem::zeroed() };
    let mut size = size_of::<RAWINPUT>() as u32;
    let r = unsafe { GetRawInputData(lparam as HRAWINPUT, RID_INPUT, (&raw mut raw).cast(), &mut size, size_of::<RAWINPUTHEADER>() as u32) };
    if r == u32::MAX {
        return;
    }
    match raw.header.dwType {
        RIM_TYPEMOUSE => push_raw_mouse(tx, unsafe { &raw.data.mouse }),
        RIM_TYPEKEYBOARD => push_raw_keyboard(tx, unsafe { &raw.data.keyboard }),
        _ => {}
    }
}

fn push_message(tx: &Sender<InputEvent>, msg: u32, wparam: WPARAM, lparam: LPARAM) {
    match msg {
        WM_INPUT => push_raw_input(tx, wparam, lparam),
        WM_KEYDOWN | WM_SYSKEYDOWN | WM_KEYUP | WM_SYSKEYUP if wparam < 256 => {
            let down = msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
            let vk = map_vkey(wparam as u16, lparam as usize);
            if let Some(key) = vk_to_imgui(vk) {
                let _ = tx.send(InputEvent::Key(key, down));
            }
            let _ = tx.send(InputEvent::Mods {
                ctrl: is_vk_down(VK_CONTROL),
                shift: is_vk_down(VK_SHIFT),
                alt: is_vk_down(VK_MENU),
                super_key: is_vk_down(VK_APPS),
            });
            if vk == VK_SHIFT {
                if is_vk_down(VK_LSHIFT) == down {
                    let _ = tx.send(InputEvent::Key(Key::LeftShift, down));
                }
                if is_vk_down(VK_RSHIFT) == down {
                    let _ = tx.send(InputEvent::Key(Key::RightShift, down));
                }
            } else if vk == VK_CONTROL {
                if is_vk_down(VK_LCONTROL) == down {
                    let _ = tx.send(InputEvent::Key(Key::LeftCtrl, down));
                }
                if is_vk_down(VK_RCONTROL) == down {
                    let _ = tx.send(InputEvent::Key(Key::RightCtrl, down));
                }
            } else if vk == VK_MENU {
                if is_vk_down(VK_LMENU) == down {
                    let _ = tx.send(InputEvent::Key(Key::LeftAlt, down));
                }
                if is_vk_down(VK_RMENU) == down {
                    let _ = tx.send(InputEvent::Key(Key::RightAlt, down));
                }
            }
        }
        WM_LBUTTONDOWN | WM_LBUTTONDBLCLK => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Left, true));
        }
        WM_RBUTTONDOWN | WM_RBUTTONDBLCLK => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Right, true));
        }
        WM_MBUTTONDOWN | WM_MBUTTONDBLCLK => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Middle, true));
        }
        WM_XBUTTONDOWN | WM_XBUTTONDBLCLK => {
            let btn = if hiword(wparam) == XBUTTON1 { MouseButton::Extra1 } else { MouseButton::Extra2 };
            let _ = tx.send(InputEvent::MouseButton(btn, true));
        }
        WM_LBUTTONUP => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Left, false));
        }
        WM_RBUTTONUP => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Right, false));
        }
        WM_MBUTTONUP => {
            let _ = tx.send(InputEvent::MouseButton(MouseButton::Middle, false));
        }
        WM_XBUTTONUP => {
            let btn = if hiword(wparam) == XBUTTON1 { MouseButton::Extra1 } else { MouseButton::Extra2 };
            let _ = tx.send(InputEvent::MouseButton(btn, false));
        }
        WM_MOUSEWHEEL => {
            let delta = (hiword(wparam) as i16) as f32 / WHEEL_DELTA as f32;
            let _ = tx.send(InputEvent::MouseWheel([0.0, delta]));
        }
        WM_MOUSEHWHEEL => {
            let delta = (hiword(wparam) as i16) as f32 / WHEEL_DELTA as f32;
            let _ = tx.send(InputEvent::MouseWheel([delta, 0.0]));
        }
        WM_MOUSEMOVE => {
            let x = (loword(lparam as usize) as i16) as f32;
            let y = (hiword(lparam as usize) as i16) as f32;
            let _ = tx.send(InputEvent::MousePos([x, y]));
        }
        WM_CHAR => {
            if let Some(ch) = char::from_u32(wparam as u32) {
                let _ = tx.send(InputEvent::Char(ch));
            }
        }
        _ => {}
    }
}

fn filter_blocks(filter: InputFilter, msg: u32) -> bool {
    match msg {
        WM_KEYFIRST..=WM_KEYLAST => filter.contains(InputFilter::KEYBOARD),
        WM_MOUSEFIRST..=WM_MOUSELAST => filter.contains(InputFilter::MOUSE),
        WM_INPUT => filter.contains(InputFilter::RAW),
        _ => false,
    }
}

unsafe extern "system" fn subclass_proc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM, _id: usize, ref_data: usize) -> LRESULT {
    if ref_data != 0 {
        let shared = &*(ref_data as *const SharedInput);
        push_message(&shared.tx, msg, wparam, lparam);
        let filter = InputFilter::from_bits(shared.filter.load(Ordering::Acquire));
        if filter_blocks(filter, msg) {
            return 1;
        }
    }
    DefSubclassProc(hwnd, msg, wparam, lparam)
}

fn apply_event(io: &mut Io, event: InputEvent) {
    match event {
        InputEvent::MousePos(p) => io.add_mouse_pos_event(p),
        InputEvent::MouseDelta([dx, dy]) => io.add_mouse_pos_event([io.mouse_pos[0] + dx, io.mouse_pos[1] + dy]),
        InputEvent::MouseButton(b, down) => io.add_mouse_button_event(b, down),
        InputEvent::MouseWheel(w) => io.add_mouse_wheel_event(w),
        InputEvent::Key(k, down) => io.add_key_event(k, down),
        InputEvent::Mods { ctrl, shift, alt, super_key } => {
            io.add_key_event(Key::ModCtrl, ctrl);
            io.add_key_event(Key::ModShift, shift);
            io.add_key_event(Key::ModAlt, alt);
            io.add_key_event(Key::ModSuper, super_key);
        }
        InputEvent::Char(ch) => io.add_input_character(ch),
    }
}

// --- Overlay lifecycle on SWML's on_present callback ---

struct ActiveOverlay {
    hwnd: HWND,
    ctx: Context,
    renderer: Gl3Renderer,
    app: Box<dyn OverlayApp>,
    rx: Receiver<InputEvent>,
    shared: &'static SharedInput,
    last_frame: Instant,
}

// ActiveOverlay is only ever accessed on Stormworks' render thread inside present_cb.
unsafe impl Send for ActiveOverlay {}

enum OverlaySlot {
    Pending(Box<dyn OverlayApp>),
    Active(ActiveOverlay),
    Failed,
}

static OVERLAY: OnceLock<Mutex<OverlaySlot>> = OnceLock::new();

fn client_size(hwnd: HWND) -> Option<(f32, f32)> {
    let mut rc = RECT { left: 0, top: 0, right: 0, bottom: 0 };
    if unsafe { GetClientRect(hwnd, &mut rc) } == 0 {
        return None;
    }
    let (w, h) = (rc.right - rc.left, rc.bottom - rc.top);
    (w > 0 && h > 0).then_some((w as f32, h as f32))
}

unsafe fn activate(hwnd: HWND, size: (f32, f32), mut app: Box<dyn OverlayApp>) -> Result<ActiveOverlay, String> {
    let mut renderer = Gl3Renderer::new()?;
    let mut ctx = Context::create();
    ctx.set_ini_filename(None);
    ctx.io_mut().display_size = [size.0, size.1];
    app.initialize(&mut ctx, &mut renderer);
    let font_tex = {
        let fonts = ctx.fonts();
        let tex = fonts.build_rgba32_texture();
        renderer.load_texture(tex.data, tex.width, tex.height)?
    };
    ctx.fonts().tex_id = font_tex;

    let (tx, rx) = mpsc::channel();
    let shared: &'static SharedInput = Box::leak(Box::new(SharedInput { filter: AtomicU32::new(0), tx }));
    let id = (shared as *const SharedInput) as usize;
    if SetWindowSubclass(hwnd, Some(subclass_proc), id, id) == 0 {
        return Err("SetWindowSubclass failed".into());
    }
    Ok(ActiveOverlay { hwnd, ctx, renderer, app, rx, shared, last_frame: Instant::now() })
}

fn step_present(hdc: HDC) {
    let Some(slot_lock) = OVERLAY.get() else { return };
    let Ok(mut slot) = slot_lock.try_lock() else { return };
    if matches!(*slot, OverlaySlot::Failed) {
        return;
    }
    if matches!(*slot, OverlaySlot::Pending(_)) {
        let hwnd = unsafe { WindowFromDC(hdc) };
        if hwnd.is_null() {
            return;
        }
        let Some(size) = client_size(hwnd) else { return };
        let OverlaySlot::Pending(app) = std::mem::replace(&mut *slot, OverlaySlot::Failed) else { unreachable!() };
        match unsafe { activate(hwnd, size, app) } {
            Ok(active) => *slot = OverlaySlot::Active(active),
            Err(e) => {
                log_line(&format!("SWML overlay init failed: {e}"));
                *slot = OverlaySlot::Failed;
            }
        }
    }
    let OverlaySlot::Active(ov) = &mut *slot else { return };
    for ev in ov.rx.try_iter() {
        apply_event(ov.ctx.io_mut(), ev);
    }
    let Some((w, h)) = client_size(ov.hwnd) else { return };
    let now = Instant::now();
    let dt = now.saturating_duration_since(ov.last_frame).max(Duration::from_micros(1));
    ov.last_frame = now;

    let filter = ov.app.input_filter(ov.ctx.io());
    ov.shared.filter.store(filter.bits(), Ordering::Release);

    {
        let io = ov.ctx.io_mut();
        io.display_size = [w, h];
        io.nav_active = true;
        io.nav_visible = true;
        io.update_delta_time(dt);
    }
    ov.app.before_render(&mut ov.ctx, &mut ov.renderer);
    let ui = ov.ctx.frame();
    ov.app.render(ui);
    let draw_data = ov.ctx.render();
    unsafe { ov.renderer.render(draw_data) };
}

unsafe extern "C" fn present_cb(hdc: *mut c_void, _ctx: *mut c_void) {
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !hdc.is_null() {
            step_present(hdc as HDC);
        }
    }));
}

pub(super) fn install<T: OverlayApp>(app: T) -> Result<(), String> {
    if OVERLAY.set(Mutex::new(OverlaySlot::Pending(Box::new(app)))).is_err() {
        return Err("SWML overlay already registered".into());
    }
    if unsafe { super::swml::register_present(present_cb, ptr::null_mut()) } {
        Ok(())
    } else {
        Err("SWML on_present unavailable".into())
    }
}
