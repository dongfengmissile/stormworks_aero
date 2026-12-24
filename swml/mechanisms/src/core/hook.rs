//! Shared hook helpers. Under `standalone`, sibling DLLs install hooks one at a time (`Exclusive`)
//! and share verified prologues so MinHook can chain a sibling's jump. Under `swml`, SWML handles
//! hook chaining and enables hooks together after every mod initializes.

#[cfg(feature = "standalone")]
use std::ffi::c_void;
#[cfg(feature = "standalone")]
use std::marker::PhantomData;
#[cfg(feature = "standalone")]
use std::sync::atomic::{AtomicPtr, Ordering};

#[cfg(not(feature = "standalone"))]
use crate::core::memory::bytes_match;

#[cfg(feature = "standalone")]
mod standalone_lock {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use windows_sys::Win32::Foundation::{CloseHandle, HANDLE, INVALID_HANDLE_VALUE};
    use windows_sys::Win32::System::Memory::{CreateFileMappingW, MapViewOfFile, FILE_MAP_ALL_ACCESS, PAGE_READWRITE};
    use windows_sys::Win32::System::Threading::{CreateMutexW, GetCurrentProcessId, ReleaseMutex, WaitForSingleObject, INFINITE};

    use crate::core::memory::bytes_match;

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
}

#[cfg(feature = "standalone")]
pub use standalone_lock::Exclusive;

#[cfg(not(feature = "standalone"))]
pub struct Exclusive;

#[cfg(not(feature = "standalone"))]
impl Exclusive {
    pub fn take() -> Exclusive {
        Exclusive
    }
}

/// Whether the function at `addr` may be hooked.
pub fn verify(addr: usize, prologue: &[u8]) -> bool {
    #[cfg(feature = "standalone")]
    {
        standalone_lock::verify(addr, prologue)
    }
    #[cfg(not(feature = "standalone"))]
    {
        bytes_match(addr, prologue)
    }
}

/// The next function in a detour chain. SWML can update the pointer when a lower link is removed.
#[cfg(feature = "standalone")]
pub struct Original<T>(AtomicPtr<c_void>, PhantomData<T>);

#[cfg(feature = "standalone")]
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

#[cfg(feature = "standalone")]
#[inline]
pub fn get_orig<T: Copy>(o: &Original<T>) -> Option<T> {
    o.get()
}

#[cfg(not(feature = "standalone"))]
pub use swml::hooks::Original;

#[cfg(not(feature = "standalone"))]
#[inline]
pub fn get_orig<F: swml::hooks::Function>(o: &Original<F>) -> Option<F> {
    Some(o.get())
}

/// Hooks `at` after `verify`, storing the original pointer in `slot`.
#[cfg(feature = "standalone")]
pub unsafe fn install_raw(
    name: &str, at: usize, prologue: &[u8], detour: *mut c_void, slot: &'static AtomicPtr<c_void>,
) -> Result<(), String> {
    if !verify(at, prologue) {
        return Err(format!("{name} prologue mismatch at {at:#x}"));
    }
    crate::core::host::hook_create(name, at, detour, slot)?;
    crate::core::host::hook_enable(name, at).inspect_err(|_| crate::core::host::hook_remove(at))
}

/// Hooks `at` after `verify`, storing the original in `slot` (a fn pointer type).
#[cfg(feature = "standalone")]
pub unsafe fn install<T: Copy>(
    name: &str, at: usize, prologue: &[u8], detour: *mut c_void, slot: &'static Original<T>,
) -> Result<(), String> {
    install_raw(name, at, prologue, detour, slot.slot())
}

#[cfg(feature = "standalone")]
pub type Target<'a> = (&'a str, Option<usize>, *mut c_void, &'static AtomicPtr<c_void>);

/// Installs a group of dependent detours, rolling back the whole group on failure.
#[cfg(feature = "standalone")]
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
            crate::core::host::hook_remove(at);
        }
    };
    for (i, &(name, at, detour, slot)) in resolved.iter().enumerate() {
        crate::core::host::hook_create(name, at, detour, slot).inspect_err(|_| rollback(i))?;
    }
    let enable_list: Vec<(&str, usize)> = resolved.iter().map(|&(name, at, _, _)| (name, at)).collect();
    crate::core::host::hook_enable_group(&enable_list).inspect_err(|_| rollback(resolved.len()))
}

/// Hooks `base + rva` (from `crate::core::addrs::get()`), storing the original in `slot`. Returns the
/// hooked virtual address on success.
#[cfg(feature = "standalone")]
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
