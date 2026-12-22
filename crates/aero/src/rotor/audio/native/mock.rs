use super::*;
use std::cell::RefCell;

#[derive(Clone, Copy, Default)]
pub(crate) struct Counts {
    pub registered: usize,
    pub started: usize,
    pub stopped: usize,
    pub released: usize,
    pub invalid: bool,
    updates: usize,
}

thread_local! {
    static COUNTS: RefCell<Counts> = RefCell::default();
}

pub(crate) fn counts() -> Counts {
    COUNTS.with_borrow(|c| *c)
}

pub(crate) static API: Api = Api {
    #[cfg(windows)]
    channels: 0,
    add, resize, play, spatial, update, stop, release,
};

unsafe extern "system" fn resize(buf: *mut Buffer, size: u32) {
    let b = &mut *buf;
    if !b.ptr.is_null() {
        drop(Box::from_raw(ptr::slice_from_raw_parts_mut(b.ptr, b.size as usize)));
    }
    b.ptr = if size == 0 { ptr::null_mut() } else { Box::into_raw(vec![0u8; size as usize].into_boxed_slice()).cast() };
    b.size = size;
}

unsafe extern "system" fn add(template: *const DescriptorTemplate, buf: *mut Buffer) -> Handle {
    let desc = COUNTS.with_borrow_mut(|c| {
        let source = BANKS[c.registered / 2].layers[c.registered % 2];
        let data = std::slice::from_raw_parts((*buf).ptr, (*buf).size as usize);
        c.invalid |= data.as_ptr() == source.as_ptr() || data != source || (*template).class != 2;
        c.registered += 1;
        c.registered as Handle
    });
    resize(buf, 0);
    desc
}

unsafe extern "system" fn play(slot: Slot, desc: Handle, _: usize, _: *const Point, _: *const Point, _: f32, _: f32) -> Slot {
    *slot = desc;
    COUNTS.with_borrow_mut(|c| c.started += 1);
    slot
}

unsafe extern "system" fn spatial(slot: Slot, inner: f32, spread: f32, outer: f32, bypass: u8) {
    COUNTS.with_borrow_mut(|c| c.invalid |= (*slot).is_null() || (inner, spread, outer, bypass) != (18.0, 65.0, 360.0, 0));
}

unsafe extern "system" fn update(_: Slot, _: *const Point, _: *const Point, _: f32, _: f32) {
    COUNTS.with_borrow_mut(|c| c.updates += 1);
}

unsafe extern "system" fn stop(slot: Slot) {
    COUNTS.with_borrow_mut(|c| {
        c.invalid |= (*slot).is_null() || c.stopped != c.released;
        c.stopped += 1;
    });
}

unsafe extern "system" fn release(slot: Slot) {
    COUNTS.with_borrow_mut(|c| {
        c.invalid |= (*slot).is_null() || c.stopped != c.released + 1;
        c.released += 1;
    });
    *slot = ptr::null_mut();
}

#[test]
fn deltas_accumulate_against_last_sent_values() {
    let mut voice = Voice::start(&API, 1, [0.0; 3], 1.0).unwrap();
    voice.update([0.009, 0.0, 0.0], 0.0004, 1.0004);
    assert_eq!(counts().updates, 0);
    voice.update([0.011, 0.0, 0.0], 0.0004, 1.0004);
    voice.update([0.011, 0.0, 0.0], 0.001, 1.0004);
    voice.update([0.011, 0.0, 0.0], 0.001, 1.001);
    assert_eq!(counts().updates, 3);
}
