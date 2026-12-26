//! mm_audio copies the template but takes ownership of the encoded buffer.

use super::{Point, BANKS};
use std::ffi::c_void;
use std::ptr;

const INNER: f32 = 18.0;
const SPREAD: f32 = 65.0;
const OUTER: f32 = 360.0;

#[repr(C)]
#[derive(Default)]
struct GString {
    ptr: *const u8,
    len: u32,
    capacity: u32,
}

#[repr(C)]
#[derive(Default)]
struct Buffer {
    ptr: *mut u8,
    size: u32,
    pad: u32,
}

#[repr(C)]
struct DescriptorTemplate {
    name: GString,
    class: u32,
    pad: u32,
    lists: [[u64; 3]; 3],
    inner: f32,
    spread: f32,
    outer: f32,
    scale: f32,
    cutoff: u32,
    group: u32,
    bypass: u8,
    reserved: [u8; 31],
}

impl DescriptorTemplate {
    fn new(name: &mut [u8]) -> Self {
        Self {
            name: GString { ptr: name.as_ptr(), len: name.len() as u32 - 1, capacity: name.len() as u32 },
            class: 2,
            pad: 0,
            lists: Default::default(),
            inner: INNER,
            spread: SPREAD,
            outer: OUTER,
            scale: 1024.0,
            cutoff: 20000,
            group: 0,
            bypass: 0,
            reserved: [0; 31],
        }
    }
}

type Handle = *mut c_void;
type Slot = *mut Handle;

pub(crate) struct Api {
    #[cfg(windows)]
    channels: usize,
    add: unsafe extern "system" fn(*const DescriptorTemplate, *mut Buffer) -> Handle,
    resize: unsafe extern "system" fn(*mut Buffer, u32),
    play: unsafe extern "system" fn(Slot, Handle, usize, *const Point, *const Point, f32, f32) -> Slot,
    spatial: unsafe extern "system" fn(Slot, f32, f32, f32, u8),
    update: unsafe extern "system" fn(Slot, *const Point, *const Point, f32, f32),
    stop: unsafe extern "system" fn(Slot),
    release: unsafe extern "system" fn(Slot),
}

impl Api {
    #[cfg(windows)]
    pub(crate) unsafe fn resolve(base: usize) -> Option<Self> {
        let a = stormworks_core::addrs::get();
        Some(Self {
            channels: base + a.mm_audio_engine? + 0x19e0,
            add: std::mem::transmute(base + a.mm_audio_add_descriptor_b?),
            resize: std::mem::transmute(base + a.mm_audio_buffer_resize?),
            play: std::mem::transmute(base + a.mm_audio_play_3d?),
            spatial: std::mem::transmute(base + a.mm_audio_set_spatial_3d?),
            update: std::mem::transmute(base + a.mm_audio_update_3d?),
            stop: std::mem::transmute(base + a.mm_audio_stop_3d?),
            release: std::mem::transmute(base + a.sound_handle_release?),
        })
    }

    #[cfg(windows)]
    pub(crate) fn initialized(&self) -> bool {
        // The channel count is zero until the audio engine has been constructed.
        unsafe { crate::memory::read_u32_at(self.channels) != 0 }
    }

    pub(crate) fn register_ogg(&self, name_nul: &mut [u8], data: &[u8]) -> Option<usize> {
        let template = DescriptorTemplate::new(name_nul);
        let mut buf = Buffer::default();
        unsafe {
            (self.resize)(&mut buf, data.len() as u32);
            if buf.ptr.is_null() || buf.size as usize != data.len() {
                (self.resize)(&mut buf, 0);
                return None;
            }
            ptr::copy_nonoverlapping(data.as_ptr(), buf.ptr, data.len());
            let desc = (self.add)(&template, &mut buf);
            if !buf.ptr.is_null() {
                (self.resize)(&mut buf, 0);
            }
            if desc.is_null() {
                return None;
            }
            Some(desc as usize)
        }
    }

    pub(super) fn register(&self) -> Option<[[usize; 2]; 4]> {
        let mut descriptors = [[0; 2]; 4];
        for (i, bank) in BANKS.iter().enumerate() {
            for j in 0..2 {
                #[cfg(feature = "standalone")]
                let data: &[u8] = bank.layers[j];
                #[cfg(not(feature = "standalone"))]
                let owned = swml::assets::read(&format!("audio/{}_{}.ogg", bank.name, if j == 0 { "base" } else { "slap" }))?;
                #[cfg(not(feature = "standalone"))]
                let data: &[u8] = &owned;
                let mut name = *b"aero_rotor_0.ogg\0";
                name[11] += (2 * i + j) as u8;
                descriptors[i][j] = self.register_ogg(&mut name, data)?;
            }
        }
        Some(descriptors)
    }
}

pub(crate) struct Voice {
    api: &'static Api,
    handle: Handle,
    pos: Point,
    volume: f32,
    pitch: f32,
}

// The engine owns the instance. Its single external reference is moved only under the mixer lock.
unsafe impl Send for Voice {}

impl Voice {
    pub(super) fn start(api: &'static Api, desc: usize, pos: Point, pitch: f32) -> Option<Self> {
        Self::start_spatial(api, desc, pos, pitch, INNER, SPREAD, OUTER)
    }

    pub(crate) fn start_spatial(api: &'static Api, desc: usize, pos: Point, pitch: f32, inner: f32, spread: f32, outer: f32) -> Option<Self> {
        let mut handle = ptr::null_mut();
        unsafe {
            (api.play)(&mut handle, desc as Handle, 0, &pos, &[0.0; 3], 0.0, pitch);
            if handle.is_null() {
                return None;
            }
            (api.spatial)(&mut handle, inner, spread, outer, 0);
        }
        Some(Self { api, handle, pos, volume: 0.0, pitch })
    }

    pub(crate) fn update(&mut self, pos: Point, volume: f32, pitch: f32) {
        if (self.volume - volume).abs() <= 0.0005 && (self.pitch - pitch).abs() <= 0.0005 && super::distance_sq(self.pos, pos) <= 0.0001 {
            return;
        }
        unsafe { (self.api.update)(&mut self.handle, &pos, &[0.0; 3], volume, pitch) };
        self.pos = pos;
        self.volume = volume;
        self.pitch = pitch;
    }
}

impl Drop for Voice {
    fn drop(&mut self) {
        unsafe {
            (self.api.stop)(&mut self.handle);
            (self.api.release)(&mut self.handle);
        }
    }
}

#[cfg(test)]
pub(super) mod mock;

#[cfg(test)]
#[test]
fn layout() {
    use std::mem::{offset_of, size_of};
    assert_eq!(size_of::<GString>(), 16);
    assert_eq!(offset_of!(GString, len), 8);
    assert_eq!(offset_of!(GString, capacity), 12);
    assert_eq!(size_of::<Buffer>(), 16);
    assert_eq!(offset_of!(Buffer, size), 8);
    assert_eq!(offset_of!(Buffer, pad), 12);
    assert_eq!(size_of::<DescriptorTemplate>(), 0x98);
    assert_eq!(offset_of!(DescriptorTemplate, name), 0);
    assert_eq!(offset_of!(DescriptorTemplate, class), 0x10);
    assert_eq!(offset_of!(DescriptorTemplate, lists), 0x18);
    assert_eq!(offset_of!(DescriptorTemplate, inner), 0x60);
    assert_eq!(offset_of!(DescriptorTemplate, spread), 0x64);
    assert_eq!(offset_of!(DescriptorTemplate, outer), 0x68);
    assert_eq!(offset_of!(DescriptorTemplate, scale), 0x6c);
    assert_eq!(offset_of!(DescriptorTemplate, cutoff), 0x70);
    assert_eq!(offset_of!(DescriptorTemplate, group), 0x74);
    assert_eq!(offset_of!(DescriptorTemplate, bypass), 0x78);
    let mut name = *b"loop.ogg\0";
    let t = DescriptorTemplate::new(&mut name);
    assert_eq!((t.class, t.scale, t.cutoff, t.group, t.bypass), (2, 1024.0, 20000, 0, 0));
}
