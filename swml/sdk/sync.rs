//! Locks and values made once, for data several game threads use. When a part or a callback panics, the locks its thread
//! holds are released, so the rest of the mod doesn't wait for them forever; what it was changing stays as it was.
use crate::raw;
use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::marker::PhantomData;
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, Ordering};

struct Lock(UnsafeCell<*mut c_void>);
impl Lock {
    const fn new() -> Self { Lock(UnsafeCell::new(core::ptr::null_mut())) }
    #[track_caller]
    fn take(&self, shared: bool) {
        assert!(unsafe { raw::swml_rs_lock(self.0.get(), shared) }, "this thread already holds this lock (or 64 others): waiting would never end");
    }
    fn try_take(&self, shared: bool) -> bool { unsafe { raw::swml_rs_try_lock(self.0.get(), shared) } }
    fn give(&self, shared: bool) { unsafe { raw::swml_rs_unlock(self.0.get(), shared) } }
}

/// `lock()` waits for other threads. Locking it twice on one thread panics.
pub struct Mutex<T: ?Sized> { lock: Lock, value: UnsafeCell<T> }
unsafe impl<T: ?Sized + Send> Send for Mutex<T> {}
unsafe impl<T: ?Sized + Send> Sync for Mutex<T> {}
impl<T> Mutex<T> {
    pub const fn new(value: T) -> Self { Mutex { lock: Lock::new(), value: UnsafeCell::new(value) } }
}
impl<T: ?Sized> Mutex<T> {
    #[track_caller]
    pub fn lock(&self) -> Guard<'_, T> {
        self.lock.take(false);
        Guard { of: self, here: PhantomData }
    }
    /// None while it is locked, on this thread or another.
    pub fn try_lock(&self) -> Option<Guard<'_, T>> { if self.lock.try_take(false) { Some(Guard { of: self, here: PhantomData }) } else { None } }
}
impl<T: Default> Default for Mutex<T> { fn default() -> Self { Self::new(T::default()) } }
/// Unlocks when dropped. Stays on its thread: Windows wants the same thread to unlock.
pub struct Guard<'a, T: ?Sized> { of: &'a Mutex<T>, here: PhantomData<*mut ()> }
unsafe impl<T: ?Sized + Sync> Sync for Guard<'_, T> {}
impl<T: ?Sized> Deref for Guard<'_, T> { type Target = T; fn deref(&self) -> &T { unsafe { &*self.of.value.get() } } }
impl<T: ?Sized> DerefMut for Guard<'_, T> { fn deref_mut(&mut self) -> &mut T { unsafe { &mut *self.of.value.get() } } }
impl<T: ?Sized> Drop for Guard<'_, T> { fn drop(&mut self) { self.of.lock.give(false) } }

/// Many readers or one writer. Taking it again on a thread that holds it panics, also for reading.
pub struct RwLock<T: ?Sized> { lock: Lock, value: UnsafeCell<T> }
unsafe impl<T: ?Sized + Send> Send for RwLock<T> {}
unsafe impl<T: ?Sized + Send + Sync> Sync for RwLock<T> {}
impl<T> RwLock<T> {
    pub const fn new(value: T) -> Self { RwLock { lock: Lock::new(), value: UnsafeCell::new(value) } }
}
impl<T: ?Sized> RwLock<T> {
    #[track_caller]
    pub fn read(&self) -> ReadGuard<'_, T> {
        self.lock.take(true);
        ReadGuard { of: self, here: PhantomData }
    }
    #[track_caller]
    pub fn write(&self) -> WriteGuard<'_, T> {
        self.lock.take(false);
        WriteGuard { of: self, here: PhantomData }
    }
}
impl<T: Default> Default for RwLock<T> { fn default() -> Self { Self::new(T::default()) } }
pub struct ReadGuard<'a, T: ?Sized> { of: &'a RwLock<T>, here: PhantomData<*mut ()> }
pub struct WriteGuard<'a, T: ?Sized> { of: &'a RwLock<T>, here: PhantomData<*mut ()> }
unsafe impl<T: ?Sized + Sync> Sync for ReadGuard<'_, T> {}
unsafe impl<T: ?Sized + Sync> Sync for WriteGuard<'_, T> {}
impl<T: ?Sized> Deref for ReadGuard<'_, T> { type Target = T; fn deref(&self) -> &T { unsafe { &*self.of.value.get() } } }
impl<T: ?Sized> Deref for WriteGuard<'_, T> { type Target = T; fn deref(&self) -> &T { unsafe { &*self.of.value.get() } } }
impl<T: ?Sized> DerefMut for WriteGuard<'_, T> { fn deref_mut(&mut self) -> &mut T { unsafe { &mut *self.of.value.get() } } }
impl<T: ?Sized> Drop for ReadGuard<'_, T> { fn drop(&mut self) { self.of.lock.give(true) } }
impl<T: ?Sized> Drop for WriteGuard<'_, T> { fn drop(&mut self) { self.of.lock.give(false) } }

/// A value set at most once, readable from any thread.
pub struct OnceLock<T> { ready: AtomicBool, setting: Mutex<()>, value: UnsafeCell<Option<T>> }
unsafe impl<T: Send> Send for OnceLock<T> {}
unsafe impl<T: Send + Sync> Sync for OnceLock<T> {}
impl<T> OnceLock<T> {
    pub const fn new() -> Self { OnceLock { ready: AtomicBool::new(false), setting: Mutex::new(()), value: UnsafeCell::new(None) } }
    pub fn get(&self) -> Option<&T> {
        if self.ready.load(Ordering::Acquire) { unsafe { (*self.value.get()).as_ref() } } else { None }
    }
    /// Gives the value back when one is already there.
    pub fn set(&self, value: T) -> Result<(), T> {
        let _one = self.setting.lock();
        if self.ready.load(Ordering::Relaxed) { return Err(value); }
        unsafe { *self.value.get() = Some(value) }
        self.ready.store(true, Ordering::Release);
        Ok(())
    }
    /// `make` runs once. Using this same OnceLock inside it panics.
    pub fn get_or_init(&self, make: impl FnOnce() -> T) -> &T {
        if self.get().is_none() {
            let _one = self.setting.lock();
            if !self.ready.load(Ordering::Relaxed) {
                let value = make();
                unsafe { *self.value.get() = Some(value) }
                self.ready.store(true, Ordering::Release);
            }
        }
        self.get().unwrap()
    }
}
impl<T> Default for OnceLock<T> { fn default() -> Self { Self::new() } }

/// A value made the first time it is used: `static NAMES: LazyLock<Vec<String>> = LazyLock::new(|| ...);`
pub struct LazyLock<T> { value: OnceLock<T>, make: fn() -> T }
impl<T> LazyLock<T> { pub const fn new(make: fn() -> T) -> Self { LazyLock { value: OnceLock::new(), make } } }
impl<T> Deref for LazyLock<T> { type Target = T; fn deref(&self) -> &T { self.value.get_or_init(self.make) } }
