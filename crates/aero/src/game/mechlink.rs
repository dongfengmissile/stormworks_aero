//! The mechanisms plugin's workbench joint settings and pose toggle.
//! - Under `standalone`: discovers the sibling DLL by exports (`stormworks_mech_*`) and pins it
//!   while calling so SWPML cannot free it mid-call.
//! - Under `swml`: queries the SWML v2 service `"stormworks_mechanisms.api"` (zero module scanning
//!   or `GetProcAddress`).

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

#[cfg(feature = "swml")]
mod imp {
    use std::mem::size_of;
    use std::sync::Mutex;
    use std::time::{Duration, Instant};

    use stormworks_core::host::swml::{service_query, ServiceHeader};

    use super::{GenFn, JointsFn, ShowPoseFn};

    #[repr(C)]
    struct MechService {
        header: ServiceHeader,
        gen: GenFn,
        joints: JointsFn,
        show_pose: ShowPoseFn,
    }

    const SERVICE_NAME: &str = "stormworks_mechanisms.api";
    const SERVICE_VERSION: u32 = 1;
    static FOUND: Mutex<(Option<usize>, Option<Instant>)> = Mutex::new((None, None));
    const RESCAN: Duration = Duration::from_secs(2);

    pub(super) fn with<R>(f: impl FnOnce(GenFn, JointsFn, Option<ShowPoseFn>) -> R) -> Option<R> {
        let ptr = {
            let mut found = FOUND.lock().unwrap_or_else(|p| p.into_inner());
            if found.0.is_none() {
                if found.1.is_some_and(|t| t.elapsed() < RESCAN) {
                    return None;
                }
                let queried = unsafe { service_query(SERVICE_NAME, SERVICE_VERSION, size_of::<MechService>() as u32) }.map(|p| p as usize);
                found.0 = queried;
                found.1 = queried.is_none().then(Instant::now);
                if queried.is_some() {
                    crate::logging::log_line("mechanisms SWML service found: the analysis uses its workbench joint settings");
                }
            }
            found.0?
        };
        let svc = unsafe { &*(ptr as *const MechService) };
        Some(f(svc.gen, svc.joints, Some(svc.show_pose)))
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
