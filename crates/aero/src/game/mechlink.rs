//! The mechanisms plugin's workbench joint settings, read through its exports
//! (`stormworks_mech_gen`, `stormworks_mech_joints`), and its pose shown in the game's view on
//! request (`stormworks_mech_show_pose`, newer builds only). Each plugin DLL has its own marks table, so
//! the aero analysis poses swing wings and other jointed parts only through these. The DLL is found
//! by its exports, not its file name, and pinned while called so the mod loader cannot free it
//! mid-call (it may unload and reload a new build at any time).

use std::sync::Mutex;
use std::time::{Duration, Instant};

use windows_sys::Win32::Foundation::{FreeLibrary, HMODULE};
use windows_sys::Win32::System::LibraryLoader::{GetModuleHandleExW, GetProcAddress, GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS};
use windows_sys::Win32::System::ProcessStatus::K32EnumProcessModules;
use windows_sys::Win32::System::Threading::GetCurrentProcess;

type GenFn = unsafe extern "C" fn() -> u64;
type JointsFn = unsafe extern "C" fn(*const usize, usize, *mut f64);
type ShowPoseFn = unsafe extern "C" fn(u8);

/// A DLL with the exports: (module, gen, joints, show pose if it has it).
type Exports = (usize, usize, usize, Option<usize>);
/// The DLL found last, and when the last search for it failed.
static FOUND: Mutex<(Option<Exports>, Option<Instant>)> = Mutex::new((None, None));
/// Time between searches while the plugin is not loaded.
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

/// Runs `f` with the plugin's exports, its DLL pinned meanwhile. None: not loaded.
fn with<R>(f: impl FnOnce(GenFn, JointsFn, Option<ShowPoseFn>) -> R) -> Option<R> {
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
        // The export still in the module found (not freed, or another DLL in its place)?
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

/// The mechanisms plugin's marks generation (None: not loaded).
pub fn gen() -> Option<u64> {
    with(|g, _, _| unsafe { g() })
}

/// Ask the mechanisms plugin to show (or stop showing) its workbench pose in the game's view.
/// False: not loaded, or a build without the request.
pub fn show_pose(on: bool) -> bool {
    with(|_, _, p| p.map(|p| unsafe { p(on as u8) }).is_some()).unwrap_or(false)
}

/// The workbench joint settings and the sub-grids that stay put, for the components at `ptrs`
/// (parallel to `comps`). None: the mechanisms plugin is not loaded.
pub fn joints(comps: &[crate::vehicle::Comp], ptrs: &[usize]) -> Option<crate::physics::model::JointSettings> {
    let n = ptrs.len().min(comps.len());
    let mut out = vec![f64::NAN; 3 * n];
    with(|_, j, _| unsafe { j(ptrs.as_ptr(), n, out.as_mut_ptr()) })?;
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
