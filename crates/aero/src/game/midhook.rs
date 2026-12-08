//! Mid-function hooks: a site's first bytes become a jump to a cave that saves the flags, the
//! volatile registers and xmm0-5, aligns the stack, asks a predicate
//! `extern "system" fn(usize, usize) -> bool` with two of the game's registers, then either runs
//! the stolen instructions and jumps back, or jumps to the site's `skip` address. The caves live in
//! one page allocated within ±2 GB of the exe, so the site's jump is a `jmp rel32`.

#![cfg_attr(not(windows), allow(dead_code))]

#[cfg(windows)]
use std::sync::Mutex;

#[cfg(windows)]
use windows_sys::Win32::System::Diagnostics::Debug::FlushInstructionCache;
#[cfg(windows)]
use windows_sys::Win32::System::Memory::{VirtualAlloc, VirtualProtect, MEM_COMMIT, MEM_RESERVE, PAGE_EXECUTE_READWRITE};
#[cfg(windows)]
use windows_sys::Win32::System::Threading::GetCurrentProcess;

/// Machine code under construction.
#[derive(Default)]
pub(crate) struct Asm(pub Vec<u8>);

impl Asm {
    pub fn b(&mut self, x: &[u8]) -> &mut Self {
        self.0.extend_from_slice(x);
        self
    }
    /// `jmp [rip+0]; dq a` (14 bytes).
    pub fn jmp_abs(&mut self, a: usize) -> &mut Self {
        self.b(&[0xFF, 0x25, 0, 0, 0, 0]).b(&(a as u64).to_le_bytes())
    }
    /// Jump to `a` when condition `cc` holds (`cc` as in `0x70 | cc`: 4 = e/z, 5 = ne/nz).
    pub fn jcc_abs(&mut self, cc: u8, a: usize) -> &mut Self {
        self.b(&[0x70 | (cc ^ 1), 14]).jmp_abs(a)
    }
}

/// One site: `expect` (the stolen bytes, at least 5) is replaced; `pre` runs in the cave before
/// the predicate (stolen instructions the arguments need), `args` loads rcx and rdx, `orig` re-runs
/// the rest of the stolen instructions and jumps back; a true predicate jumps to `skip`.
pub(crate) struct Site {
    pub name: &'static str,
    pub at: usize,
    pub expect: &'static [u8],
    pub pre: &'static [u8],
    pub args: &'static [u8],
    pub orig: Asm,
    pub skip: usize,
    pub pred: unsafe extern "system" fn(usize, usize) -> bool,
}

#[cfg(windows)]
struct Cave {
    next: usize,
    end: usize,
}

#[cfg(windows)]
static CAVE: Mutex<Option<Cave>> = Mutex::new(None);
/// Patched sites and their original bytes, for unloading.
#[cfg(windows)]
static PATCHED: Mutex<Vec<(usize, Vec<u8>)>> = Mutex::new(Vec::new());

#[cfg(windows)]
/// Executable memory within ±2 GB of `near`.
unsafe fn alloc_near(near: usize, size: usize) -> Option<usize> {
    let step = 0x10000;
    for k in 1..0x7000usize {
        for a in [near.checked_sub(k * step), near.checked_add(k * step)].into_iter().flatten() {
            let a = a & !(step - 1);
            let p = VirtualAlloc(a as *const _, size, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE) as usize;
            if p != 0 {
                if p.abs_diff(near) < 0x7FF0_0000 {
                    return Some(p);
                }
                windows_sys::Win32::System::Memory::VirtualFree(p as *mut _, 0, windows_sys::Win32::System::Memory::MEM_RELEASE);
            }
        }
    }
    None
}

#[cfg(windows)]
unsafe fn write_code(at: usize, bytes: &[u8]) -> bool {
    let mut old = 0u32;
    if VirtualProtect(at as *const _, bytes.len(), PAGE_EXECUTE_READWRITE, &mut old) == 0 {
        return false;
    }
    std::ptr::copy_nonoverlapping(bytes.as_ptr(), at as *mut u8, bytes.len());
    VirtualProtect(at as *const _, bytes.len(), old, &mut old);
    FlushInstructionCache(GetCurrentProcess(), at as *const _, bytes.len());
    true
}

/// The cave for `s`.
pub(crate) fn cave_code(s: &Site) -> Vec<u8> {
    let mut a = Asm::default();
    a.b(s.pre);
    // pushfq; rax rcx rdx r8 r9 r10 r11; rbp frame; 16-align; room for xmm0-5 and the shadow space.
    a.b(&[0x9C, 0x50, 0x51, 0x52, 0x41, 0x50, 0x41, 0x51, 0x41, 0x52, 0x41, 0x53]);
    a.b(&[0x55, 0x48, 0x89, 0xE5, 0x48, 0x83, 0xE4, 0xF0, 0x48, 0x81, 0xEC, 0x80, 0x00, 0x00, 0x00]);
    for (k, m) in [0x44u8, 0x4C, 0x54, 0x5C, 0x64, 0x6C].iter().enumerate() {
        a.b(&[0xF3, 0x0F, 0x7F, *m, 0x24, 0x20 + 0x10 * k as u8]);
    }
    a.b(s.args);
    a.b(&[0x48, 0xB8]).b(&(s.pred as usize as u64).to_le_bytes()).b(&[0xFF, 0xD0]);
    for (k, m) in [0x44u8, 0x4C, 0x54, 0x5C, 0x64, 0x6C].iter().enumerate() {
        a.b(&[0xF3, 0x0F, 0x6F, *m, 0x24, 0x20 + 0x10 * k as u8]);
    }
    // test al, al; mov rsp, rbp; pop rbp; pop r11 r10 r9 r8 rdx rcx rax (flags kept); jnz skip.
    a.b(&[0x84, 0xC0, 0x48, 0x89, 0xEC, 0x5D, 0x41, 0x5B, 0x41, 0x5A, 0x41, 0x59, 0x41, 0x58, 0x5A, 0x59, 0x58]);
    let jnz = a.0.len();
    a.b(&[0x0F, 0x85, 0, 0, 0, 0]);
    a.b(&[0x9D]).b(&s.orig.0);
    let skip = a.0.len();
    a.b(&[0x9D]).jmp_abs(s.skip);
    let rel = (skip - (jnz + 6)) as i32;
    a.0[jnz + 2..jnz + 6].copy_from_slice(&rel.to_le_bytes());
    a.0
}

#[cfg(windows)]
/// Install `s` (under `hook::Exclusive`, before the game runs the site).
pub(crate) unsafe fn install(s: Site) -> Result<(), String> {
    if s.expect.len() < 5 || !crate::memory::bytes_match(s.at, s.expect) {
        return Err(format!("{}: bytes at {:#x} are not the known ones", s.name, s.at));
    }
    let mut cave = CAVE.lock().unwrap_or_else(|p| p.into_inner());
    if cave.is_none() {
        let p = alloc_near(s.at, 0x1000).ok_or(format!("{}: no memory near the exe for the cave", s.name))?;
        *cave = Some(Cave { next: p, end: p + 0x1000 });
    }
    let c = cave.as_mut().unwrap();
    let code = cave_code(&s);
    if c.next + code.len() > c.end {
        return Err(format!("{}: cave page full", s.name));
    }
    let at = c.next;
    std::ptr::copy_nonoverlapping(code.as_ptr(), at as *mut u8, code.len());
    FlushInstructionCache(GetCurrentProcess(), at as *const _, code.len());
    c.next = (at + code.len() + 15) & !15;
    let rel = at as i64 - (s.at as i64 + 5);
    if rel.abs() > i32::MAX as i64 {
        return Err(format!("{}: cave out of jump range", s.name));
    }
    let mut jump = vec![0xE9];
    jump.extend_from_slice(&(rel as i32).to_le_bytes());
    jump.resize(s.expect.len(), 0x90);
    if !write_code(s.at, &jump) {
        return Err(format!("{}: cannot write at {:#x}", s.name, s.at));
    }
    PATCHED.lock().unwrap_or_else(|p| p.into_inner()).push((s.at, s.expect.to_vec()));
    Ok(())
}

#[cfg(windows)]
/// Put every patched site back (plugin unload).
pub(crate) unsafe fn restore_all() {
    for (at, bytes) in PATCHED.lock().unwrap_or_else(|p| p.into_inner()).drain(..) {
        write_code(at, &bytes);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    unsafe extern "system" fn never(_: usize, _: usize) -> bool {
        false
    }

    #[test]
    fn cave_branches_to_skip_and_back() {
        let mut orig = Asm::default();
        orig.b(&[0x83, 0x7E, 0x38, 0x00]).jcc_abs(4, 0x1111).jmp_abs(0x2222);
        let s = Site { name: "t", at: 0, expect: &[0; 10], pre: &[], args: &[0x4C, 0x89, 0xF9, 0x48, 0x89, 0xF2], orig, skip: 0x3333, pred: never };
        let c = cave_code(&s);
        std::fs::write(concat!(env!("CARGO_MANIFEST_DIR"), "/../../target/cave_test.bin"), &c).unwrap();
        // The jnz lands on the skip path's popfq, followed by the jump to skip.
        let jnz = c.windows(2).position(|w| w == [0x0F, 0x85]).unwrap();
        let rel = i32::from_le_bytes(c[jnz + 2..jnz + 6].try_into().unwrap()) as usize;
        let skip = jnz + 6 + rel;
        assert_eq!(c[skip], 0x9D);
        assert_eq!(&c[skip + 1..skip + 3], &[0xFF, 0x25]);
        assert_eq!(u64::from_le_bytes(c[skip + 7..skip + 15].try_into().unwrap()), 0x3333);
        assert_eq!(c.len(), skip + 15);
        // The original path: popfq, then the stolen compare.
        assert_eq!(&c[jnz + 6..jnz + 11], &[0x9D, 0x83, 0x7E, 0x38, 0x00]);
    }
}
