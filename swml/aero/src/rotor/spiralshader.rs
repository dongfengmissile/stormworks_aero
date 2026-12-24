//! The spinner's spiral paint, drawn per pixel. The game's meshes carry no texture coordinates, so
//! the game's `opaque` programs are recompiled in place with a few lines more: in a draw whose
//! paint colour 3 is `SENTINEL` (the spinner's pieces pass it: they have no paint region 3), a
//! vertex whose normal is longer than 3.5 belongs to a paint layer (the fragment shader normalises
//! normals, so the light is unchanged). The sentinel matters: the game's own block geometry has
//! longer normals on stretched blocks. A layer vertex's normal length is `4 + t` for the
//! main colour's layer and `6 + t` for the accent's, t the vertex's place along the spinner (0 at
//! the backplate, 1 at the tip). Each fragment of a layer works out from its mesh-space position
//! whether it lies in the spiral band and drops itself if it belongs to the other layer, so two
//! copies of the spinner in the two colours paint it between them, lit by the game as any part.

use std::sync::atomic::{AtomicBool, Ordering};

/// Every `opaque` program found is patched: a spinner may draw its spiral in two layers.
static LIVE: AtomicBool = AtomicBool::new(false);

pub fn live() -> bool {
    LIVE.load(Ordering::Relaxed)
}

/// A paint layer vertex's normal length (main or accent layer; `t` 0..1 along the spinner).
pub fn normal_len(accent: bool, t: f64) -> f64 {
    (if accent { 6.0 } else { 4.0 }) + t.clamp(0.0, 1.0)
}

/// Turns the band makes from the backplate to the tip (the shader's `aero_t * 2.0`).
pub const TURNS: f64 = 2.0;

/// Whether a point at `turn` (fraction of a turn about the spinner's axis) and `t` lies in the
/// band: half a turn wide (as wide as the gap), `TURNS` turns from the backplate to the tip. The shader's rule.
pub fn in_band(turn: f64, t: f64) -> bool {
    (turn - TURNS * t).rem_euclid(1.0) < 0.5
}

const MARK: &str = "aero_pattern";

/// Paint colour 3 of a spinner layer's draw (RGBA8; every byte the same, so the game's channel
/// order does not matter): the shader's `override_color_3.rgb * 255 == 3`.
pub const SENTINEL: u32 = 0x0303_0303;

const VERTEX_DECL: &str = "out vec4 aero_pattern;\n";
const VERTEX_CODE: &str = "
\t// stormworks_aero spinner paint layer (a draw with paint colour 3 at 3/255): (mesh position,
\t// 1 + t main or 3 + t accent), else w 0.
\tfloat aero_len = length(vertex_normal_in);
\tbool aero_layer = aero_len > 3.5 && all(lessThan(abs(override_color_3.rgb * 255.0 - vec3(3.0)), vec3(0.5)));
\taero_pattern = vec4(vertex_position_in, aero_layer ? aero_len - 3.0 : 0.0);
";
const FRAGMENT_DECL: &str = "in vec4 aero_pattern;\n";
const FRAGMENT_CODE: &str = "
\t// stormworks_aero spinner paint layer: keep the fragments of this layer's colour only.
\tif (aero_pattern.w > 0.5)
\t{
\t\tbool aero_accent = aero_pattern.w > 2.5;
\t\tfloat aero_t = aero_pattern.w - (aero_accent ? 3.0 : 1.0);
\t\tfloat aero_turn = atan(aero_pattern.z, aero_pattern.x) / 6.28318531;
\t\tif ((fract(aero_turn - aero_t * 2.0) < 0.5) != aero_accent)
\t\t{
\t\t\tdiscard;
\t\t}
\t}
";

/// `decl` before `void main()`, `code` first in its body; None if it has no `main` or is patched.
fn insert(src: &str, decl: &str, code: &str) -> Option<String> {
    if src.contains(MARK) {
        return None;
    }
    let at = src.find("void main()")?;
    let body = at + src[at..].find('{')? + 1;
    Some(format!("{}{decl}{}{code}{}", &src[..at], &src[at..body], &src[body..]))
}

/// The `opaque` vertex shader (its paint marker rule names it) with the layer code.
pub fn patch_vertex(src: &str) -> Option<String> {
    let opaque = src.contains("override_color_4_difference") && src.contains("in vec3 vertex_normal_in;") && src.contains("in vec3 vertex_position_in;") && src.contains("uniform vec4 override_color_3;");
    opaque.then(|| insert(src, VERTEX_DECL, VERTEX_CODE)).flatten()
}

/// The `opaque` fragment shader (vertex colour into `gcolor_out`) with the layer code.
pub fn patch_fragment(src: &str) -> Option<String> {
    let opaque = src.contains("gcolor_out = vec4(vertex_color_out, 1);") && src.contains("out vec4 gcolor_out;");
    opaque.then(|| insert(src, FRAGMENT_DECL, FRAGMENT_CODE)).flatten()
}

#[cfg(windows)]
pub(crate) use gl::scan;

#[cfg(windows)]
mod gl {
    use super::*;
    use crate::logging::log_line;
    use std::collections::HashMap;
    use std::ffi::CString;
    use std::sync::Mutex;
    use std::time::Instant;

    macro_rules! gl_fns {
        ($($f:ident = $name:literal: fn($($a:ty),*) $(-> $r:ty)?;)*) => {
            #[allow(non_snake_case)]
            struct Gl { $($f: unsafe extern "system" fn($($a),*) $(-> $r)?,)* }
            unsafe fn load_gl() -> Option<Gl> {
                Some(Gl { $($f: std::mem::transmute::<usize, unsafe extern "system" fn($($a),*) $(-> $r)?>(crate::paint::gl_proc($name)?),)* })
            }
        };
    }
    gl_fns! {
        IsProgram = c"glIsProgram": fn(u32) -> u8;
        GetAttachedShaders = c"glGetAttachedShaders": fn(u32, i32, *mut i32, *mut u32);
        GetShaderiv = c"glGetShaderiv": fn(u32, u32, *mut i32);
        GetShaderSource = c"glGetShaderSource": fn(u32, i32, *mut i32, *mut u8);
        GetShaderInfoLog = c"glGetShaderInfoLog": fn(u32, i32, *mut i32, *mut u8);
        ShaderSource = c"glShaderSource": fn(u32, i32, *const *const i8, *const i32);
        CompileShader = c"glCompileShader": fn(u32);
        LinkProgram = c"glLinkProgram": fn(u32);
        GetProgramiv = c"glGetProgramiv": fn(u32, u32, *mut i32);
        GetProgramInfoLog = c"glGetProgramInfoLog": fn(u32, i32, *mut i32, *mut u8);
        GetActiveUniform = c"glGetActiveUniform": fn(u32, u32, i32, *mut i32, *mut i32, *mut u32, *mut u8);
        GetActiveAttrib = c"glGetActiveAttrib": fn(u32, u32, i32, *mut i32, *mut i32, *mut u32, *mut u8);
        GetUniformLocation = c"glGetUniformLocation": fn(u32, *const i8) -> i32;
        GetAttribLocation = c"glGetAttribLocation": fn(u32, *const i8) -> i32;
        BindAttribLocation = c"glBindAttribLocation": fn(u32, u32, *const i8);
        GetFragDataLocation = c"glGetFragDataLocation": fn(u32, *const i8) -> i32;
        GetActiveUniformBlockiv = c"glGetActiveUniformBlockiv": fn(u32, u32, u32, *mut i32);
        GetActiveUniformBlockName = c"glGetActiveUniformBlockName": fn(u32, u32, i32, *mut i32, *mut u8);
        GetUniformBlockIndex = c"glGetUniformBlockIndex": fn(u32, *const i8) -> u32;
        UniformBlockBinding = c"glUniformBlockBinding": fn(u32, u32, u32);
        GetUniformfv = c"glGetUniformfv": fn(u32, i32, *mut f32);
        GetUniformiv = c"glGetUniformiv": fn(u32, i32, *mut i32);
        GetIntegerv = c"glGetIntegerv": fn(u32, *mut i32);
        UseProgram = c"glUseProgram": fn(u32);
        Uniform1fv = c"glUniform1fv": fn(i32, i32, *const f32);
        Uniform2fv = c"glUniform2fv": fn(i32, i32, *const f32);
        Uniform3fv = c"glUniform3fv": fn(i32, i32, *const f32);
        Uniform4fv = c"glUniform4fv": fn(i32, i32, *const f32);
        UniformMatrix2fv = c"glUniformMatrix2fv": fn(i32, i32, u8, *const f32);
        UniformMatrix3fv = c"glUniformMatrix3fv": fn(i32, i32, u8, *const f32);
        UniformMatrix4fv = c"glUniformMatrix4fv": fn(i32, i32, u8, *const f32);
        Uniform1iv = c"glUniform1iv": fn(i32, i32, *const i32);
        Uniform2iv = c"glUniform2iv": fn(i32, i32, *const i32);
        Uniform3iv = c"glUniform3iv": fn(i32, i32, *const i32);
        Uniform4iv = c"glUniform4iv": fn(i32, i32, *const i32);
    }

    const GL_VERTEX_SHADER: i32 = 0x8B31;
    const GL_FRAGMENT_SHADER: i32 = 0x8B30;
    const GL_SHADER_TYPE: u32 = 0x8B4F;
    const GL_SHADER_SOURCE_LENGTH: u32 = 0x8B88;
    const GL_COMPILE_STATUS: u32 = 0x8B81;
    const GL_LINK_STATUS: u32 = 0x8B82;
    const GL_ACTIVE_UNIFORMS: u32 = 0x8B86;
    const GL_ACTIVE_ATTRIBUTES: u32 = 0x8B89;
    const GL_ACTIVE_UNIFORM_BLOCKS: u32 = 0x8A36;
    const GL_UNIFORM_BLOCK_BINDING: u32 = 0x8A3F;
    const GL_CURRENT_PROGRAM: u32 = 0x8B8D;
    /// Program names tried: GL hands out small integers, so up to this many past the highest
    /// seen (and at least `MIN_IDS`).
    const ID_SLACK: u32 = 512;
    const MIN_IDS: u32 = 1024;
    /// The game's G-buffer outputs (knowledge of `opaque.glslf`): their locations must not move.
    const OUTPUTS: [&std::ffi::CStr; 3] = [c"gnormal_light_factor_out", c"gcolor_out", c"gvelocity_out"];

    /// A uniform's value: floats (and float matrices, kept as bits so NaN compares equal) or
    /// integers (ints, bools, samplers).
    #[derive(PartialEq)]
    enum Val {
        F(u32, Vec<u32>),
        I(u32, Vec<i32>),
    }

    /// Everything a relink may lose or move, to put back and to check.
    #[derive(PartialEq)]
    struct Iface {
        uniforms: Vec<(CString, i32, Val)>,
        attribs: Vec<(CString, i32)>,
        blocks: Vec<(CString, u32, i32)>,
        outputs: Vec<i32>,
    }

    struct Patched {
        prog: u32,
        /// The original sources; None if it was already patched when found (a hot reload).
        shaders: Option<[(u32, String); 2]>,
        /// Its signature once patched: anything else means the game deleted it and the names
        /// went to other programs, which must not be touched.
        sig: Vec<(u32, i32)>,
    }

    struct State {
        gl: Gl,
        /// Programs looked at, by their attached shaders and those shaders' source lengths: the
        /// game rebuilds its programs on some settings changes and GL hands the freed names out
        /// again, so a rebuilt (unpatched) program can come back under the same names.
        seen: HashMap<u32, Vec<(u32, i32)>>,
        patched: Vec<Patched>,
        next: Instant,
    }
    unsafe impl Send for State {}

    static STATE: Mutex<Option<State>> = Mutex::new(None);
    /// No GL entry points, or a patch failed and everything was put back: never again.
    static GAVE_UP: AtomicBool = AtomicBool::new(false);

    /// On the render thread (the only GL thread), every frame: once a second, patch the `opaque`
    /// programs not yet patched (new ones, and ones the game rebuilt). On any failure everything
    /// is put back as it was.
    pub(crate) unsafe fn scan() {
        if GAVE_UP.load(Ordering::Relaxed) {
            return;
        }
        let mut guard = STATE.lock().unwrap_or_else(|p| p.into_inner());
        if guard.is_none() {
            let Some(gl) = load_gl() else {
                log_line("spinner paint: GL entry points missing; spirals painted per face");
                GAVE_UP.store(true, Ordering::Relaxed);
                return;
            };
            *guard = Some(State { gl, seen: HashMap::new(), patched: Vec::new(), next: Instant::now() });
        }
        let Some(st) = guard.as_mut() else { return };
        if Instant::now() < st.next {
            return;
        }
        st.next = Instant::now() + std::time::Duration::from_secs(1);
        let gl = &st.gl;
        let mut cur = 0;
        (gl.GetIntegerv)(GL_CURRENT_PROGRAM, &mut cur);
        // Programs the game deleted (or whose names it reused).
        st.patched.retain(|p| (gl.IsProgram)(p.prog) != 0 && signature(gl, p.prog) == p.sig);
        st.seen.retain(|&p, _| (gl.IsProgram)(p) != 0);
        let mut found = 0;
        let top = st.seen.keys().max().copied().unwrap_or(0).max(MIN_IDS) + ID_SLACK;
        for prog in 1..top {
            if (gl.IsProgram)(prog) == 0 {
                continue;
            }
            let sig = signature(gl, prog);
            if st.seen.get(&prog) == Some(&sig) {
                continue;
            }
            let shaders: Vec<u32> = sig.iter().map(|s| s.0).collect();
            match patch_program(gl, prog, &shaders) {
                Ok(Some(mut p)) => {
                    p.sig = signature(gl, prog);
                    st.seen.insert(prog, p.sig.clone());
                    st.patched.retain(|q| q.prog != prog);
                    st.patched.push(p);
                    found += 1;
                }
                Ok(None) => {
                    st.seen.insert(prog, sig);
                }
                Err(e) => {
                    log_line(&format!("spinner paint: program {prog}: {e}; all put back, spirals painted per face"));
                    for p in std::mem::take(&mut st.patched) {
                        if (gl.IsProgram)(p.prog) == 0 || signature(gl, p.prog) != p.sig {
                            continue;
                        }
                        let Some(shaders) = &p.shaders else { continue };
                        if let Err(e) = restore(gl, p.prog, shaders) {
                            log_line(&format!("spinner paint: program {}: putting back failed: {e}", p.prog));
                        }
                    }
                    GAVE_UP.store(true, Ordering::Relaxed);
                    LIVE.store(false, Ordering::Relaxed);
                    (gl.UseProgram)(cur as u32);
                    return;
                }
            }
        }
        (gl.UseProgram)(cur as u32);
        if found > 0 {
            log_line(&format!("spinner paint: {found} opaque programs patched ({} in all)", st.patched.len()));
        }
        // shortcut: a spinner built before the first patch keeps its per-face spiral until the
        // part's head is rebuilt; fine while the menu draws (and patches) before any vehicle.
        LIVE.store(!st.patched.is_empty(), Ordering::Relaxed);
    }

    /// The program's attached shaders with their source lengths.
    unsafe fn signature(gl: &Gl, prog: u32) -> Vec<(u32, i32)> {
        let mut ids = [0u32; 8];
        let mut n = 0;
        (gl.GetAttachedShaders)(prog, ids.len() as i32, &mut n, ids.as_mut_ptr());
        ids[..n.clamp(0, 8) as usize]
            .iter()
            .map(|&s| {
                let mut len = 0;
                (gl.GetShaderiv)(s, GL_SHADER_SOURCE_LENGTH, &mut len);
                (s, len)
            })
            .collect()
    }

    unsafe fn source(gl: &Gl, sh: u32) -> String {
        let mut len = 0;
        (gl.GetShaderiv)(sh, GL_SHADER_SOURCE_LENGTH, &mut len);
        let mut buf = vec![0u8; len.max(1) as usize];
        let mut n = 0;
        (gl.GetShaderSource)(sh, buf.len() as i32, &mut n, buf.as_mut_ptr());
        buf.truncate(n.clamp(0, len.max(0)) as usize);
        String::from_utf8_lossy(&buf).into_owned()
    }

    /// Patch one program if it is an `opaque` one: Some(what to put back), None if not opaque.
    unsafe fn patch_program(gl: &Gl, prog: u32, shaders: &[u32]) -> Result<Option<Patched>, String> {
        let kind = |s: u32| {
            let mut k = 0;
            (gl.GetShaderiv)(s, GL_SHADER_TYPE, &mut k);
            k
        };
        let (Some(&vs), Some(&fs)) = (shaders.iter().find(|&&s| kind(s) == GL_VERTEX_SHADER), shaders.iter().find(|&&s| kind(s) == GL_FRAGMENT_SHADER)) else { return Ok(None) };
        let (vs_src, fs_src) = (source(gl, vs), source(gl, fs));
        if vs_src.contains(MARK) && fs_src.contains(MARK) {
            return Ok(Some(Patched { prog, shaders: None, sig: Vec::new() }));
        }
        let (Some(vs_new), Some(fs_new)) = (patch_vertex(&vs_src), patch_fragment(&fs_src)) else { return Ok(None) };
        let before = iface(gl, prog)?;
        let orig = [(vs, vs_src), (fs, fs_src)];
        let applied = compile(gl, vs, &vs_new).and_then(|_| compile(gl, fs, &fs_new)).and_then(|_| relink(gl, prog, &before));
        if let Err(e) = applied {
            restore(gl, prog, &orig).map_err(|r| format!("{e}; putting back: {r}"))?;
            return Err(e);
        }
        Ok(Some(Patched { prog, shaders: Some(orig), sig: Vec::new() }))
    }

    /// The original sources back, relinked with the interface as it was.
    unsafe fn restore(gl: &Gl, prog: u32, shaders: &[(u32, String); 2]) -> Result<(), String> {
        let before = iface(gl, prog)?;
        for (s, src) in shaders {
            compile(gl, *s, src)?;
        }
        relink(gl, prog, &before)
    }

    unsafe fn compile(gl: &Gl, sh: u32, src: &str) -> Result<(), String> {
        let c = CString::new(src).map_err(|e| e.to_string())?;
        (gl.ShaderSource)(sh, 1, &c.as_ptr(), std::ptr::null());
        (gl.CompileShader)(sh);
        let mut ok = 0;
        (gl.GetShaderiv)(sh, GL_COMPILE_STATUS, &mut ok);
        if ok == 0 {
            let mut buf = [0u8; 1024];
            let mut n = 0;
            (gl.GetShaderInfoLog)(sh, buf.len() as i32, &mut n, buf.as_mut_ptr());
            return Err(format!("compile: {}", String::from_utf8_lossy(&buf[..n.clamp(0, 1024) as usize]).trim()));
        }
        Ok(())
    }

    /// Link with every attribute where it was, then put the uniform values and block bindings
    /// back and check that nothing the game looked up moved.
    unsafe fn relink(gl: &Gl, prog: u32, before: &Iface) -> Result<(), String> {
        for (name, loc) in &before.attribs {
            if *loc >= 0 {
                (gl.BindAttribLocation)(prog, *loc as u32, name.as_ptr());
            }
        }
        (gl.LinkProgram)(prog);
        let mut ok = 0;
        (gl.GetProgramiv)(prog, GL_LINK_STATUS, &mut ok);
        if ok == 0 {
            let mut buf = [0u8; 1024];
            let mut n = 0;
            (gl.GetProgramInfoLog)(prog, buf.len() as i32, &mut n, buf.as_mut_ptr());
            return Err(format!("link: {}", String::from_utf8_lossy(&buf[..n.clamp(0, 1024) as usize]).trim()));
        }
        (gl.UseProgram)(prog);
        for (name, loc, val) in &before.uniforms {
            if (gl.GetUniformLocation)(prog, name.as_ptr()) != *loc {
                return Err(format!("uniform {name:?} moved"));
            }
            set_uniform(gl, *loc, val);
        }
        for (name, _, binding) in &before.blocks {
            let i = (gl.GetUniformBlockIndex)(prog, name.as_ptr());
            if i == u32::MAX {
                return Err(format!("uniform block {name:?} lost"));
            }
            (gl.UniformBlockBinding)(prog, i, *binding as u32);
        }
        let after = iface(gl, prog)?;
        let same_blocks = before.blocks.iter().all(|(n, _, b)| after.blocks.iter().any(|(m, _, c)| m == n && c == b));
        if after.uniforms != before.uniforms || after.attribs != before.attribs || after.outputs != before.outputs || !same_blocks {
            return Err("interface changed after relinking".into());
        }
        Ok(())
    }

    unsafe fn iface(gl: &Gl, prog: u32) -> Result<Iface, String> {
        let count = |pname: u32| {
            let mut n = 0;
            (gl.GetProgramiv)(prog, pname, &mut n);
            n.max(0) as u32
        };
        let mut buf = [0u8; 256];
        let mut uniforms = Vec::new();
        for i in 0..count(GL_ACTIVE_UNIFORMS) {
            let (mut n, mut size, mut ty) = (0, 0, 0);
            (gl.GetActiveUniform)(prog, i, buf.len() as i32, &mut n, &mut size, &mut ty, buf.as_mut_ptr());
            let full = String::from_utf8_lossy(&buf[..n.clamp(0, 256) as usize]).into_owned();
            let base = full.strip_suffix("[0]").unwrap_or(&full).to_string();
            for k in 0..size.max(1) {
                let name = if size > 1 { format!("{base}[{k}]") } else { full.clone() };
                let c = CString::new(name).map_err(|e| e.to_string())?;
                let loc = (gl.GetUniformLocation)(prog, c.as_ptr());
                if loc < 0 {
                    continue; // in a uniform block: kept in its buffer
                }
                uniforms.push((c, loc, get_uniform(gl, prog, loc, ty)?));
            }
        }
        let mut attribs = Vec::new();
        for i in 0..count(GL_ACTIVE_ATTRIBUTES) {
            let (mut n, mut size, mut ty) = (0, 0, 0);
            (gl.GetActiveAttrib)(prog, i, buf.len() as i32, &mut n, &mut size, &mut ty, buf.as_mut_ptr());
            let c = CString::new(&buf[..n.clamp(0, 256) as usize]).map_err(|e| e.to_string())?;
            let loc = (gl.GetAttribLocation)(prog, c.as_ptr());
            attribs.push((c, loc));
        }
        // By name: a relink may list them in another order.
        uniforms.sort_by(|a, b| a.0.cmp(&b.0));
        attribs.sort_by(|a, b| a.0.cmp(&b.0));
        let mut blocks = Vec::new();
        for i in 0..count(GL_ACTIVE_UNIFORM_BLOCKS) {
            let mut n = 0;
            (gl.GetActiveUniformBlockName)(prog, i, buf.len() as i32, &mut n, buf.as_mut_ptr());
            let c = CString::new(&buf[..n.clamp(0, 256) as usize]).map_err(|e| e.to_string())?;
            let mut binding = 0;
            (gl.GetActiveUniformBlockiv)(prog, i, GL_UNIFORM_BLOCK_BINDING, &mut binding);
            blocks.push((c, i, binding));
        }
        let outputs = OUTPUTS.iter().map(|o| (gl.GetFragDataLocation)(prog, o.as_ptr())).collect();
        Ok(Iface { uniforms, attribs, blocks, outputs })
    }

    /// Floats per value of a float type, or None for an integer type.
    fn float_len(ty: u32) -> Option<usize> {
        Some(match ty {
            0x1406 => 1,
            0x8B50 => 2,
            0x8B51 => 3,
            0x8B52 | 0x8B5A => 4,
            0x8B5B => 9,
            0x8B5C => 16,
            _ => return None,
        })
    }

    fn int_len(ty: u32) -> Option<usize> {
        Some(match ty {
            0x1404 | 0x8B56 => 1,
            0x8B53 | 0x8B57 => 2,
            0x8B54 | 0x8B58 => 3,
            0x8B55 | 0x8B59 => 4,
            // Samplers (1D..cube, shadow, array, buffer, rect, integer): one texture unit each.
            0x8B5D..=0x8B64 | 0x8DC0..=0x8DC5 | 0x8DC9..=0x8DD8 => 1,
            _ => return None,
        })
    }

    unsafe fn get_uniform(gl: &Gl, prog: u32, loc: i32, ty: u32) -> Result<Val, String> {
        if let Some(n) = float_len(ty) {
            let mut v = vec![0f32; 16];
            (gl.GetUniformfv)(prog, loc, v.as_mut_ptr());
            Ok(Val::F(ty, v[..n].iter().map(|f| f.to_bits()).collect()))
        } else if let Some(n) = int_len(ty) {
            let mut v = vec![0i32; 4];
            (gl.GetUniformiv)(prog, loc, v.as_mut_ptr());
            v.truncate(n);
            Ok(Val::I(ty, v))
        } else {
            Err(format!("uniform type {ty:#x} not handled"))
        }
    }

    unsafe fn set_uniform(gl: &Gl, loc: i32, val: &Val) {
        match val {
            Val::F(ty, bits) => {
                let v: Vec<f32> = bits.iter().map(|&b| f32::from_bits(b)).collect();
                match ty {
                0x8B5A => (gl.UniformMatrix2fv)(loc, 1, 0, v.as_ptr()),
                0x8B5B => (gl.UniformMatrix3fv)(loc, 1, 0, v.as_ptr()),
                0x8B5C => (gl.UniformMatrix4fv)(loc, 1, 0, v.as_ptr()),
                _ => match v.len() {
                    1 => (gl.Uniform1fv)(loc, 1, v.as_ptr()),
                    2 => (gl.Uniform2fv)(loc, 1, v.as_ptr()),
                    3 => (gl.Uniform3fv)(loc, 1, v.as_ptr()),
                    _ => (gl.Uniform4fv)(loc, 1, v.as_ptr()),
                },
                }
            }
            Val::I(_, v) => match v.len() {
                1 => (gl.Uniform1iv)(loc, 1, v.as_ptr()),
                2 => (gl.Uniform2iv)(loc, 1, v.as_ptr()),
                3 => (gl.Uniform3iv)(loc, 1, v.as_ptr()),
                _ => (gl.Uniform4iv)(loc, 1, v.as_ptr()),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const VS: &str = "#version 330\nin vec3 vertex_position_in;\nin vec3 vertex_color_in;\nin vec3 vertex_normal_in;\nuniform vec4 override_color_3;\nout vec3 c;\nvoid main()\n{\n\tvec3 override_color_4_difference = vertex_color_in;\n\tc = override_color_4_difference;\n\tgl_Position = vec4(vertex_position_in, 1.0);\n}\n";
    const FS: &str = "#version 330\nin vec3 vertex_color_out;\nout vec4 gcolor_out;\nvoid main()\n{\n\tgcolor_out = vec4(vertex_color_out, 1);\n}\n";

    #[test]
    fn patches_opaque_once_and_nothing_else() {
        let v = patch_vertex(VS).unwrap();
        assert!(v.find("out vec4 aero_pattern;").unwrap() < v.find("void main()").unwrap());
        assert!(v.find("aero_len").unwrap() > v.find("void main()").unwrap());
        assert!(patch_vertex(&v).is_none(), "patched twice");
        let f = patch_fragment(FS).unwrap();
        assert!(f.find("discard").unwrap() < f.find("gcolor_out = vec4").unwrap());
        assert!(patch_fragment(VS).is_none() && patch_vertex(FS).is_none());
        assert!(patch_vertex("#version 330\nvoid main() {}\n").is_none());
    }

    /// The shader's decoding (w = len − 3, accent above 2.5) gives back the layer and t.
    #[test]
    fn normal_length_round_trips_through_the_shader_rule() {
        for accent in [false, true] {
            for t in [0.0, 0.3, 1.0] {
                let w = normal_len(accent, t) - 3.0;
                assert!(w > 0.5 && (w > 2.5) == accent);
                assert!((w - if accent { 3.0 } else { 1.0 } - t).abs() < 1e-12);
            }
        }
        assert!(in_band(0.1, 0.0) && !in_band(0.6, 0.0) && in_band(0.6, 0.1) && !in_band(0.1, 0.3));
        assert!(FRAGMENT_CODE.contains(&format!("aero_t * {TURNS:.1}")), "the shader's turns are TURNS");
    }
}
