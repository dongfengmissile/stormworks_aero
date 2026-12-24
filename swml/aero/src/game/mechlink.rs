//! The mechanisms plugin's workbench joint settings and pose toggle.
//! - Under `standalone`: discovers the sibling DLL by exports (`stormworks_mech_*`) and pins it
//!   while calling so SWPML cannot free it mid-call.
//! - Under `swml`: subscribes to `"mechanisms.marks"` and emits `"show_pose"` / `"mech_hello"`
//!   over SWML events (zero module scanning or `GetProcAddress`).

type GenFn = unsafe extern "C" fn() -> u64;
type JointsFn = unsafe extern "C" fn(*const usize, usize, *mut f64);
type ShowPoseFn = unsafe extern "C" fn(u8);

#[cfg(feature = "standalone")]
mod imp {
    use std::sync::Mutex;
    use std::time::{Duration, Instant};

    use windows_sys::Win32::Foundation::{FreeLibrary, HMODULE};
    use windows_sys::Win32::System::LibraryLoader::{GetModuleHandleExW, GetProcAddress, GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS};
    use windows_sys::Win32::System::ProcessStatus::K32EnumProcessModules;
    use windows_sys::Win32::System::Threading::GetCurrentProcess;

    use super::{GenFn, JointsFn, ShowPoseFn};

    type Exports = (usize, usize, usize, Option<usize>);
    static FOUND: Mutex<(Option<Exports>, Option<Instant>)> = Mutex::new((None, None));
    const RESCAN: Duration = Duration::from_secs(2);

    fn search() -> Option<Exports> {
        let mut mods = vec![std::ptr::null_mut(); 1024];
        let mut need = 0u32;
        unsafe {
            let size = (mods.len() * std::mem::size_of::<HMODULE>()) as u32;
            if K32EnumProcessModules(GetCurrentProcess(), mods.as_mut_ptr(), size, &mut need) == 0 {
                return None;
            }
            mods.truncate((need as usize / std::mem::size_of::<HMODULE>()).min(mods.len()));
            mods.iter().find_map(|&m| {
                let g = GetProcAddress(m, c"stormworks_mech_gen".as_ptr().cast())? as usize;
                let j = GetProcAddress(m, c"stormworks_mech_joints".as_ptr().cast())? as usize;
                let p = GetProcAddress(m, c"stormworks_mech_show_pose".as_ptr().cast()).map(|p| p as usize);
                Some((m as usize, g, j, p))
            })
        }
    }

    pub(super) fn with<R>(f: impl FnOnce(GenFn, JointsFn, Option<ShowPoseFn>) -> R) -> Option<R> {
        let mut found = FOUND.lock().unwrap_or_else(|p| p.into_inner());
        for _ in 0..2 {
            if found.0.is_none() {
                if found.1.is_some_and(|t| t.elapsed() < RESCAN) {
                    return None;
                }
                found.0 = search();
                found.1 = found.0.is_none().then(Instant::now);
                if found.0.is_some() {
                    crate::logging::log_line("mechanisms plugin found: the analysis uses its workbench joint settings");
                }
            }
            let (m, g, j, p) = found.0?;
            let mut pinned: HMODULE = std::ptr::null_mut();
            let ok = unsafe { GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, g as *const u16, &mut pinned) } != 0;
            if ok && pinned as usize == m {
                let r = unsafe { f(std::mem::transmute::<usize, GenFn>(g), std::mem::transmute::<usize, JointsFn>(j), p.map(|p| std::mem::transmute::<usize, ShowPoseFn>(p))) };
                unsafe { FreeLibrary(pinned) };
                return Some(r);
            }
            if ok {
                unsafe { FreeLibrary(pinned) };
            }
            found.0 = None;
            found.1 = None;
        }
        None
    }
}

#[cfg(not(feature = "standalone"))]
pub(crate) fn install() {
    imp::install();
}

#[cfg(not(feature = "standalone"))]
mod imp {
    use std::collections::HashMap;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{LazyLock, Mutex};

    use super::{GenFn, JointsFn, ShowPoseFn};

    struct State {
        seen: bool,
        gen: u64,
        entries: HashMap<usize, (f64, f64, bool)>,
    }

    static STATE: LazyLock<Mutex<State>> = LazyLock::new(|| {
        Mutex::new(State { seen: false, gen: 0, entries: HashMap::new() })
    });
    static LAST_POSE: AtomicBool = AtomicBool::new(false);

    fn on_marks(ev: &swml::events::Event<'_>) {
        let d = ev.data;
        if d.len() < 8 {
            return;
        }
        let gen = u64::from_le_bytes(d[0..8].try_into().unwrap());
        let mut entries = HashMap::new();
        for chunk in d[8..].chunks_exact(25) {
            let ptr = u64::from_le_bytes(chunk[0..8].try_into().unwrap()) as usize;
            let angle = f64::from_le_bytes(chunk[8..16].try_into().unwrap());
            let offset = f64::from_le_bytes(chunk[16..24].try_into().unwrap());
            let fixed = chunk[24] != 0;
            entries.insert(ptr, (angle, offset, fixed));
        }
        let mut st = STATE.lock().unwrap_or_else(|p| p.into_inner());
        if !st.seen {
            crate::logging::log_line("mechanisms SWML events found: the analysis uses its workbench joint settings");
        }
        st.seen = true;
        st.gen = gen;
        st.entries = entries;
    }

    pub(super) fn install() {
        let _ = swml::events::on("mechanisms.marks", on_marks);
        let _ = swml::events::emit("mech_hello", &[]);
    }

    extern "C" fn ev_gen() -> u64 {
        STATE.lock().unwrap_or_else(|p| p.into_inner()).gen
    }

    unsafe extern "C" fn ev_joints(ptrs: *const usize, n: usize, out: *mut f64) {
        let (ptrs, out) = (std::slice::from_raw_parts(ptrs, n), std::slice::from_raw_parts_mut(out, 3 * n));
        let st = STATE.lock().unwrap_or_else(|p| p.into_inner());
        for (p, o) in ptrs.iter().zip(out.chunks_exact_mut(3)) {
            if let Some(&(a, off, fixed)) = st.entries.get(p) {
                o[0] = a;
                o[1] = off;
                o[2] = if fixed { 1.0 } else { 0.0 };
            } else {
                o[0] = f64::NAN;
                o[1] = f64::NAN;
                o[2] = 0.0;
            }
        }
    }

    extern "C" fn ev_show_pose(on: u8) {
        let on = on != 0;
        if LAST_POSE.swap(on, Ordering::Relaxed) != on {
            let _ = swml::events::emit("show_pose", &[on as u8]);
        }
    }

    pub(super) fn with<R>(f: impl FnOnce(GenFn, JointsFn, Option<ShowPoseFn>) -> R) -> Option<R> {
        if !STATE.lock().unwrap_or_else(|p| p.into_inner()).seen {
            return None;
        }
        Some(f(ev_gen, ev_joints, Some(ev_show_pose)))
    }
}

/// The mechanisms plugin's marks generation (None: not loaded).
pub fn gen() -> Option<u64> {
    imp::with(|g, _, _| unsafe { g() })
}

/// Ask the mechanisms plugin to show (or stop showing) its workbench pose in the game's view.
/// False: not loaded, or a build without the request.
pub fn show_pose(on: bool) -> bool {
    imp::with(|_, _, p| p.map(|p| unsafe { p(on as u8) }).is_some()).unwrap_or(false)
}

/// The workbench joint settings and the sub-grids that stay put, for the components at `ptrs`
/// (parallel to `comps`). None: the mechanisms plugin is not loaded.
pub fn joints(comps: &[crate::vehicle::Comp], ptrs: &[usize]) -> Option<crate::physics::model::JointSettings> {
    let n = ptrs.len().min(comps.len());
    let mut out = vec![f64::NAN; 3 * n];
    imp::with(|_, j, _| unsafe { j(ptrs.as_ptr(), n, out.as_mut_ptr()) })?;
    let mut js = crate::physics::model::JointSettings::default();
    for (c, o) in comps.iter().zip(out.chunks_exact(3)) {
        if o[0].is_finite() {
            js.angles.insert(c.pos, o[0]);
        }
        if o[1].is_finite() {
            js.offsets.insert(c.pos, o[1]);
        }
        if o[2] == 1.0 {
            js.fixed.insert(c.pos);
        }
    }
    Some(js)
}
