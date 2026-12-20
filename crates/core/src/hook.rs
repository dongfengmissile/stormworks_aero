//! Native SWML mods share the loader's chain. Under the proxy loader, plugins install hooks one
//! at a time (`Exclusive`) and share verified prologues so that MinHook can chain a sibling's jump.

use std::ffi::c_void;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicPtr, AtomicUsize, Ordering};

use windows_sys::Win32::Foundation::{CloseHandle, HANDLE, INVALID_HANDLE_VALUE};
use windows_sys::Win32::System::Memory::{CreateFileMappingW, MapViewOfFile, FILE_MAP_ALL_ACCESS, PAGE_READWRITE};
use windows_sys::Win32::System::Threading::{CreateMutexW, GetCurrentProcessId, ReleaseMutex, WaitForSingleObject, INFINITE};

use crate::memory::bytes_match;

const SLOTS: usize = 511;

/// The shared table: count, then the verified function addresses.
#[repr(C)]
struct Table {
    count: u64,
    addrs: [u64; SLOTS],
}

static TABLE: AtomicUsize = AtomicUsize::new(0);

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain([0]).collect()
}

fn name(what: &str) -> Vec<u16> {
    wide(&format!("Local\\StormworksPluginHooks.{what}.{}", unsafe { GetCurrentProcessId() }))
}

/// Held while a plugin installs its hooks; the other plugins wait.
pub struct Exclusive(HANDLE);

impl Exclusive {
    pub fn take() -> Exclusive {
        unsafe {
            let m = CreateMutexW(std::ptr::null(), 0, name("lock").as_ptr());
            if !m.is_null() {
                WaitForSingleObject(m, INFINITE); // an abandoned lock is still ours
            }
            Exclusive(m)
        }
    }
}

impl Drop for Exclusive {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe {
                ReleaseMutex(self.0);
                CloseHandle(self.0);
            }
        }
    }
}

fn table() -> Option<&'static mut Table> {
    let mut t = TABLE.load(Ordering::Acquire);
    if t == 0 {
        unsafe {
            let size = std::mem::size_of::<Table>() as u32;
            let h = CreateFileMappingW(INVALID_HANDLE_VALUE, std::ptr::null(), PAGE_READWRITE, 0, size, name("table").as_ptr());
            if h.is_null() {
                return None;
            }
            // The handle stays open for the process's life: the table must outlive this plugin's view.
            t = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, size as usize).Value as usize;
        }
        if t == 0 {
            return None;
        }
        TABLE.store(t, Ordering::Release);
    }
    // Only touched under `Exclusive`.
    Some(unsafe { &mut *(t as *mut Table) })
}

/// Whether the function at `addr` may be hooked: its prologue is the recorded one (then listed for
/// the plugins after this one), or a sibling plugin verified it and replaced it with its jump. Call
/// under `Exclusive`.
pub fn verify(addr: usize, prologue: &[u8]) -> bool {
    let Some(t) = table() else { return bytes_match(addr, prologue) };
    let n = (t.count as usize).min(SLOTS);
    let listed = t.addrs[..n].contains(&(addr as u64));
    if bytes_match(addr, prologue) {
        if !listed && n < SLOTS {
            t.addrs[n] = addr as u64;
            t.count += 1;
        }
        return true;
    }
    listed && bytes_match(addr, &[0xE9])
}

/// The next function in a detour chain. SWML can update the pointer when a lower link is removed.
pub struct Original<T>(AtomicPtr<c_void>, PhantomData<T>);

impl<T: Copy> Original<T> {
    pub const fn new() -> Self {
        Self(AtomicPtr::new(std::ptr::null_mut()), PhantomData)
    }

    pub fn get(&self) -> Option<T> {
        const { assert!(std::mem::size_of::<T>() == std::mem::size_of::<*mut c_void>()) };
        let next = self.0.load(Ordering::Acquire);
        (!next.is_null()).then(|| unsafe { std::mem::transmute_copy(&next) })
    }

    /// # Safety
    /// Only write pointers to functions with the signature `T`.
    pub const unsafe fn slot(&'static self) -> &'static AtomicPtr<c_void> {
        &self.0
    }
}

unsafe fn create(name: &str, at: usize, detour: *mut c_void, slot: &'static AtomicPtr<c_void>) -> Result<(), String> {
    #[cfg(feature = "swml")]
    if let Some(hooks) = crate::swml::native::hooks() {
        return hooks.create(name, at as *mut c_void, detour, slot);
    }
    let o = minhook::MinHook::create_hook(at as *mut c_void, detour).map_err(|e| format!("create {name} hook: {e:?}"))?;
    slot.store(o, Ordering::Release);
    Ok(())
}

unsafe fn enable(name: &str, at: usize) -> Result<(), String> {
    #[cfg(feature = "swml")]
    if crate::swml::native::hooks().is_some() {
        return Ok(()); // SWML enables its hooks together after every mod has initialized.
    }
    minhook::MinHook::enable_hook(at as *mut c_void).map_err(|e| format!("enable {name} hook: {e:?}"))
}

unsafe fn remove(at: usize) {
    #[cfg(feature = "swml")]
    if let Some(hooks) = crate::swml::native::hooks() {
        hooks.remove(at as *mut c_void);
        return;
    }
    let _ = minhook::MinHook::remove_hook(at as *mut c_void);
}

/// Hooks `at` after `verify`, storing the original in `slot` (a fn pointer type).
pub unsafe fn install<T: Copy>(
    name: &str, at: usize, prologue: &[u8], detour: *mut c_void, slot: &'static Original<T>,
) -> Result<(), String> {
    if !verify(at, prologue) {
        return Err(format!("{name} prologue mismatch at {at:#x}"));
    }
    create(name, at, detour, slot.slot())?;
    enable(name, at).inspect_err(|_| remove(at))
}

pub type Target<'a> = (&'a str, Option<usize>, *mut c_void, &'static AtomicPtr<c_void>);

/// Installs a group of dependent detours, rolling back the whole group on failure.
pub unsafe fn install_group(base: usize, targets: &[Target<'_>]) -> Result<(), String> {
    let mut resolved = Vec::with_capacity(targets.len());
    for &(name, rva, detour, slot) in targets {
        let at = base + rva.ok_or_else(|| format!("{name}: address not resolved"))?;
        if !verify(at, &[]) {
            return Err(format!("{name}: invalid address {at:#x}"));
        }
        resolved.push((name, at, detour, slot));
    }
    let rollback = |count| {
        for &(_, at, _, _) in resolved[..count].iter().rev() {
            remove(at);
        }
    };
    for (i, &(name, at, detour, slot)) in resolved.iter().enumerate() {
        create(name, at, detour, slot).inspect_err(|_| rollback(i))?;
    }
    #[cfg(feature = "swml")]
    if crate::swml::native::hooks().is_some() {
        return Ok(());
    }
    for &(name, at, _, _) in &resolved {
        minhook::MinHook::queue_enable_hook(at as *mut c_void)
            .map_err(|e| format!("queue {name} hook: {e:?}"))
            .inspect_err(|_| rollback(resolved.len()))?;
    }
    minhook::MinHook::apply_queued()
        .map_err(|e| format!("enable hook group: {e:?}"))
        .inspect_err(|_| rollback(resolved.len()))
}

/// Hooks `base + rva` (from `crate::addrs::get()`), storing the original in `slot`. Returns the
/// hooked virtual address on success.
pub unsafe fn install_rva<T: Copy>(
    name: &str,
    base: usize,
    rva: Option<usize>,
    detour: *mut c_void,
    slot: &'static Original<T>,
) -> Result<usize, String> {
    let Some(rva) = rva else {
        return Err(format!("{name}: address not resolved"));
    };
    let at = base + rva;
    install(name, at, &[], detour, slot)?;
    Ok(at)
}
