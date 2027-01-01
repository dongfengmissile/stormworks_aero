//! Compact multiplayer sync for modular jet exhaust plumes and 3D audio.
//!
//! Host broadcasts active locally simulated [`NozzleVisual`] and
//! [`EngineAudioSnap`] entries at ~20 Hz on dedicated channel `0x5357_414A`
//! (`"SWAJ"`, SWML topic `"modjet"`) to clients advertising capability `b'J'`.
//! Clients decode incoming frames and push them into `modjet::snap::push_remote_visuals`.

use crate::marks::{JetIntakeType, JetNozzleMode};
use crate::math::{v3, V3};
use crate::modjet::catalog::SizeClass;
use crate::modjet::snap::{EngineAudioSnap, NozzleVisual};

/// Dedicated unreliable channel ID ("SWAJ"; SWML topic "modjet").
pub const MODJET_CHANNEL: i32 = 0x5357_414A;

/// HostSync capability byte advertised by clients that support modular jet VFX/audio sync.
pub const CAP_MODJET: u8 = b'J';
pub const CAP_MODJET_V2: u8 = b'K';
pub const CAP_MODJET_V3: u8 = b'L';

// V3 adds four normalized particle intensities per nozzle, retaining V2 audio.
const MAGIC_V3: [u8; 4] = [b'S', b'W', 3, b'J'];

const MAGIC_V2: [u8; 4] = [b'S', b'W', 2, b'J'];
const EXTENSION_BYTES: usize = 28;

const MAGIC: [u8; 4] = [b'S', b'W', 1, b'J'];
const MAX_NET_NOZZLES: usize = 48;
const MAX_NET_ENGINES: usize = 32;
const NOZZLE_WIRE_BYTES: usize = 50;
const ENGINE_WIRE_BYTES: usize = 62;

fn put_u16(out: &mut Vec<u8>, v: u16) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn put_i16(out: &mut Vec<u8>, v: i16) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn put_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn put_u64(out: &mut Vec<u8>, v: u64) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn put_f32(out: &mut Vec<u8>, v: f32) {
    out.extend_from_slice(&v.to_le_bytes());
}
fn put_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn quant_u8(v: f32, max: f32) -> u8 {
    let x = if v.is_finite() { v } else { 0.0 };
    ((x / max).clamp(0.0, 1.0) * 255.0).round() as u8
}

fn dequant_u8(b: u8, max: f32) -> f32 {
    (b as f32 / 255.0) * max
}

fn put_dir(out: &mut Vec<u8>, d: V3) {
    let l = d.len();
    let u = if l.is_finite() && l > 1e-6 { d * (1.0 / l) } else { v3(0.0, 0.0, 1.0) };
    for c in [u.x, u.y, u.z] {
        put_i16(out, (c.clamp(-1.0, 1.0) * 32767.0).round() as i16);
    }
}

struct Reader<'a> {
    buf: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, at: 0 }
    }
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let end = self.at.checked_add(N)?;
        let slice = self.buf.get(self.at..end)?;
        self.at = end;
        slice.try_into().ok()
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.take::<1>()?[0])
    }
    fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take::<2>()?))
    }
    fn i16(&mut self) -> Option<i16> {
        Some(i16::from_le_bytes(self.take::<2>()?))
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take::<4>()?))
    }
    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take::<8>()?))
    }
    fn f32(&mut self) -> Option<f32> {
        let v = f32::from_le_bytes(self.take::<4>()?);
        v.is_finite().then_some(v)
    }
    fn f64(&mut self) -> Option<f64> {
        let v = f64::from_le_bytes(self.take::<8>()?);
        v.is_finite().then_some(v)
    }
    fn dir(&mut self) -> Option<V3> {
        let x = self.i16()? as f64 / 32767.0;
        let y = self.i16()? as f64 / 32767.0;
        let z = self.i16()? as f64 / 32767.0;
        let d = v3(x, y, z);
        let l = d.len();
        Some(if l > 1e-4 { d * (1.0 / l) } else { v3(0.0, 0.0, 1.0) })
    }
}

// V2 retains the v1 visual block. Each audio record adds 28 bytes; N1/N2
// use the original bytes as the upper eight bits of two 12-bit fractions.
fn spool(x: f32) -> u16 {
    if x.is_finite() {
        (x.clamp(0.0, 1.5) * 2730.0).round() as u16
    } else {
        0
    }
}

/// Size classes by 3-bit wire index: two low bits in the config byte, the high bit in `size_hi`.
/// Existing indices are fixed by the protocol, so new sizes go at the end.
const WIRE_SIZES: [SizeClass; 8] = [
    SizeClass::Small,
    SizeClass::Medium,
    SizeClass::Large,
    SizeClass::Huge,
    SizeClass::Wide,
    SizeClass::Jumbo,
    SizeClass::Mega,
    SizeClass::Compact,
];

const fn wire_size(size: SizeClass) -> u8 {
    match size {
        SizeClass::Small => 0,
        SizeClass::Medium => 1,
        SizeClass::Large => 2,
        SizeClass::Huge => 3,
        SizeClass::Wide => 4,
        SizeClass::Jumbo => 5,
        SizeClass::Mega => 6,
        SizeClass::Compact => 7,
    }
}

fn put_extension(out: &mut Vec<u8>, a: &EngineAudioSnap) {
    let size = |s: SizeClass| wire_size(s) & 3;
    // Keep existing wire IDs independent of the order of the menu choices.
    let mode = match a.nozzle_mode {
        JetNozzleMode::VariableCd => 0,
        JetNozzleMode::Convergent => 1,
        JetNozzleMode::Turboshaft => 3,
    };
    out.push(
        size(a.intake_size)
            | size(a.fan_size) << 2
            | (a.intake_type.index() as u8 & 3) << 4
            | mode << 6,
    );
    for (lo, hi) in
        [(a.hp_comp_stages, a.lp_comp_stages), (a.hp_high_pr, a.lp_high_pr), (a.hp_turb_stages, a.lp_turb_stages)]
    {
        out.push((lo.min(15) | hi.min(15) << 4) as u8);
    }
    out.extend_from_slice(&[
        a.nozzle_count.min(255) as u8,
        quant_u8(a.duct_loss, 0.25),
        quant_u8(a.ab_boost - 1.3, 0.7),
        quant_u8(a.fuel_valve, 1.35),
        quant_u8(a.ab_prime, 1.0),
        quant_u8(a.egt_c, 2000.0),
        quant_u8(a.nozzle_open, 1.0),
        quant_u8(a.mach, 5.0),
        quant_u8(a.surge_state, 1.0),
        quant_u8(a.pto_power, 1.0),
        quant_u8(a.pto_speed, 1.5),
        quant_u8(a.airflow_norm, 1.5),
    ]);
    put_u16(out, a.light_event);
    put_u16(out, a.ab_light_event);
    put_dir(out, a.exhaust_dir);
    out.push((spool(a.n1) & 15 | spool(a.n2) << 4) as u8);
    out.push((quant_u8(a.distortion, 0.6) >> 1) | (a.has_fan as u8) << 7);
}

fn read_extension(r: &mut Reader<'_>, a: &mut EngineAudioSnap, flags: u8, size_hi: u8, n1: u8, n2: u8) -> Option<()> {
    a.lit = flags & 4 != 0;
    a.starter_active = flags & 8 != 0;
    a.has_pto = flags & 16 != 0;
    a.has_ab = flags & 32 != 0;
    a.is_tvc = flags & 128 != 0;
    let config = r.u8()? as usize;
    let hi = size_hi as usize;
    a.intake_size = *WIRE_SIZES.get((config & 3) | ((hi & 1) << 2))?;
    a.fan_size = *WIRE_SIZES.get(((config >> 2) & 3) | ((hi & 2) << 1))?;
    let intake = ((config >> 4) & 3) | ((flags as usize & 64) >> 4);
    a.intake_type = *JetIntakeType::ALL.get(intake)?;
    a.nozzle_mode = match config >> 6 {
        0 => JetNozzleMode::VariableCd,
        3 => JetNozzleMode::Turboshaft,
        _ => JetNozzleMode::Convergent,
    };
    let [comp, pr, turb] = r.take::<3>()?.map(u32::from);
    (a.hp_comp_stages, a.lp_comp_stages) = (comp & 15, comp >> 4);
    (a.hp_high_pr, a.lp_high_pr) = (pr & 15, pr >> 4);
    (a.hp_turb_stages, a.lp_turb_stages) = (turb & 15, turb >> 4);
    a.nozzle_count = r.u8()? as u32;
    a.duct_loss = dequant_u8(r.u8()?, 0.25);
    a.ab_boost = 1.3 + dequant_u8(r.u8()?, 0.7);
    a.fuel_valve = dequant_u8(r.u8()?, 1.35);
    a.ab_prime = dequant_u8(r.u8()?, 1.0);
    a.egt_c = dequant_u8(r.u8()?, 2000.0);
    a.nozzle_open = dequant_u8(r.u8()?, 1.0);
    a.mach = dequant_u8(r.u8()?, 5.0);
    a.surge_state = dequant_u8(r.u8()?, 1.0);
    a.pto_power = dequant_u8(r.u8()?, 1.0);
    a.pto_speed = dequant_u8(r.u8()?, 1.5);
    a.airflow_norm = dequant_u8(r.u8()?, 1.5);
    a.light_event = r.u16()?;
    a.ab_light_event = r.u16()?;
    a.exhaust_dir = r.dir()?;
    let low = r.u8()?;
    a.n1 = ((n1 as u16) << 4 | (low & 15) as u16) as f32 / 2730.0;
    a.n2 = ((n2 as u16) << 4 | (low >> 4) as u16) as f32 / 2730.0;
    let inlet = r.u8()?;
    a.has_fan = inlet & 128 != 0;
    a.distortion = (inlet & 127) as f32 * (0.6 / 127.0);
    Some(())
}

fn frame_size(n_vis: usize, n_aud: usize, magic: [u8; 4]) -> usize {
    let nozzle = NOZZLE_WIRE_BYTES + if magic == MAGIC_V3 { 4 } else { 0 };
    6 + n_vis * nozzle + n_aud * ENGINE_WIRE_BYTES + if magic != MAGIC { 2 + n_aud * EXTENSION_BYTES } else { 0 }
}

/// Encode a legacy frame without changing its layout.
pub fn encode_frame(visuals: &[NozzleVisual], audio: &[EngineAudioSnap]) -> Vec<u8> {
    encode(visuals, audio, MAGIC, 0)
}

pub fn encode_frame_v2(visuals: &[NozzleVisual], audio: &[EngineAudioSnap], sequence: u16) -> Vec<u8> {
    encode(visuals, audio, MAGIC_V2, sequence)
}

fn encode(visuals: &[NozzleVisual], audio: &[EngineAudioSnap], magic: [u8; 4], sequence: u16) -> Vec<u8> {
    let vis_slice = &visuals[..visuals.len().min(MAX_NET_NOZZLES)];
    let aud_slice = &audio[..audio.len().min(MAX_NET_ENGINES)];
    let v2 = magic != MAGIC;
    let mut out = Vec::with_capacity(frame_size(vis_slice.len(), aud_slice.len(), magic));
    out.extend_from_slice(&magic);
    out.push(vis_slice.len() as u8);
    out.push(aud_slice.len() as u8);
    if v2 {
        put_u16(&mut out, sequence);
    }

    for v in vis_slice {
        put_u32(&mut out, (v.comp as u32) ^ (v.vehicle_key as u32));
        put_f64(&mut out, if v.world_pos.x.is_finite() { v.world_pos.x } else { 0.0 });
        put_f64(&mut out, if v.world_pos.y.is_finite() { v.world_pos.y } else { 0.0 });
        put_f64(&mut out, if v.world_pos.z.is_finite() { v.world_pos.z } else { 0.0 });
        put_dir(&mut out, v.exhaust_dir);
        let r_mm = (if v.radius_m.is_finite() { v.radius_m } else { 0.35 }).clamp(0.05, 60.0) * 1000.0;
        put_u16(&mut out, r_mm.round() as u16);
        out.push(quant_u8(v.dry_frac, 2.0));
        out.push(quant_u8(v.ab_frac, 1.5));
        out.push(quant_u8(v.surge_flash, 1.5));
        out.push(0); // Reserved in the fixed-size nozzle record.
        out.push(quant_u8(v.nozzle_open, 1.0));
        // Legacy v2 frames have zero in the upper six bits. Leave default flames byte-identical.
        let scale = if v2 && v.plume_scale.is_finite() && v.plume_scale != 1.0 {
            (v.plume_scale.clamp(0.5, 1.75) * 20.0).round() as u8 - 9
        } else {
            0
        };
        out.push(v.plume_style.min(3) | (scale << 2));
        let egt = (if v.egt_c.is_finite() { v.egt_c } else { 20.0 }).clamp(0.0, 6500.0) * 10.0;
        put_u16(&mut out, egt.round() as u16);
        let mach = (if v.mach.is_finite() { v.mach } else { 0.0 }).clamp(0.0, 65.0) * 1000.0;
        put_u16(&mut out, mach.round() as u16);
        out.push(quant_u8(v.n1, 1.5));
        out.push(quant_u8(v.n2, 1.5));
        let thr = (if v.thrust_n.is_finite() { v.thrust_n } else { 0.0 }).clamp(0.0, 655_350.0) * 0.1;
        put_u16(&mut out, thr.round() as u16);
        if magic == MAGIC_V3 {
            out.extend([v.smoke_soot, v.smoke_white, v.contrail, v.fire_intensity].map(|x| quant_u8(x, 1.0)));
        }
    }

    for a in aud_slice {
        put_u64(&mut out, a.engine_key);
        let ix = if a.intake_pos.x.is_finite() { a.intake_pos.x } else { 0.0 };
        let iy = if a.intake_pos.y.is_finite() { a.intake_pos.y } else { 0.0 };
        let iz = if a.intake_pos.z.is_finite() { a.intake_pos.z } else { 0.0 };
        put_f64(&mut out, ix);
        put_f64(&mut out, iy);
        put_f64(&mut out, iz);
        let dx = if a.exhaust_pos.x.is_finite() { (a.exhaust_pos.x - ix) as f32 } else { 0.0 };
        let dy = if a.exhaust_pos.y.is_finite() { (a.exhaust_pos.y - iy) as f32 } else { 0.0 };
        let dz = if a.exhaust_pos.z.is_finite() { (a.exhaust_pos.z - iz) as f32 } else { 0.0 };
        put_f32(&mut out, dx);
        put_f32(&mut out, dy);
        put_f32(&mut out, dz);
        put_dir(&mut out, a.forward_dir);
        out.push(quant_u8(a.size_scale, 4.0));
        out.push(quant_u8(a.bpr, 18.0));
        for speed in [a.n1, a.n2] {
            out.push(if v2 { (spool(speed) >> 4) as u8 } else { quant_u8(speed, 1.5) });
        }
        out.push(quant_u8(a.thrust_frac, 2.0));
        out.push(quant_u8(a.ab_frac, 1.5));
        let size_hi = if v2 {
            (wire_size(a.intake_size) >> 2) | ((wire_size(a.fan_size) >> 2) << 1)
        } else {
            0
        };
        out.push(size_hi);
        let mut flags = u8::from(a.running) | (u8::from(a.igniter) << 1);
        if v2 {
            flags |= (a.lit as u8) << 2
                | (a.starter_active as u8) << 3
                | (a.has_pto as u8) << 4
                | (a.has_ab as u8) << 5
                | (a.intake_type.index() as u8 & 4) << 4 // Third intake bit, outside the two-bit config field.
                | (a.is_tvc as u8) << 7;
        }
        out.push(flags);
        put_u32(&mut out, a.surge_event);
        if v2 {
            put_extension(&mut out, a);
        }
    }

    out
}

/// Decode a modular jet VFX/audio packet from the host.
pub fn decode_frame(data: &[u8]) -> Option<(Vec<NozzleVisual>, Vec<EngineAudioSnap>)> {
    let (_, visuals, audio) = decode(data)?;
    Some((visuals, audio))
}

fn decode(data: &[u8]) -> Option<(Option<u16>, Vec<NozzleVisual>, Vec<EngineAudioSnap>)> {
    let mut r = Reader::new(data);
    let magic = r.take::<4>()?;
    let v2 = match magic {
        MAGIC => false,
        MAGIC_V2 | MAGIC_V3 => true,
        _ => return None,
    };
    let n_vis = r.u8()? as usize;
    let n_aud = r.u8()? as usize;
    if n_vis > MAX_NET_NOZZLES || n_aud > MAX_NET_ENGINES {
        return None;
    }
    let sequence = if v2 { Some(r.u16()?) } else { None };
    let expected = frame_size(n_vis, n_aud, magic);
    if data.len() != expected {
        return None;
    }

    let mut visuals = Vec::with_capacity(n_vis);
    for _ in 0..n_vis {
        let comp = r.u32()? as usize;
        let world_pos = v3(r.f64()?, r.f64()?, r.f64()?);
        let exhaust_dir = r.dir()?;
        let radius_m = r.u16()? as f32 * 0.001;
        let dry_frac = dequant_u8(r.u8()?, 2.0);
        let ab_frac = dequant_u8(r.u8()?, 1.5);
        let surge_flash = dequant_u8(r.u8()?, 1.5);
        r.u8()?; // Reserved.
        let nozzle_open = dequant_u8(r.u8()?, 1.0);
        let flame = r.u8()?;
        let plume_style = flame & 3;
        let plume_scale = match flame >> 2 {
            step @ 1..=26 if v2 => (step + 9) as f32 / 20.0,
            _ => 1.0,
        };
        let egt_c = r.u16()? as f32 * 0.1;
        let mach = r.u16()? as f32 * 0.001;
        let n1 = dequant_u8(r.u8()?, 1.5);
        let n2 = dequant_u8(r.u8()?, 1.5);
        let thrust_n = r.u16()? as f32 * 10.0;
        let [smoke_soot, smoke_white, contrail, fire_intensity] = if magic == MAGIC_V3 {
            r.take::<4>()?.map(|x| dequant_u8(x, 1.0))
        } else {
            [0.0; 4]
        };
        visuals.push(NozzleVisual {
            comp,
            world_pos,
            exhaust_dir,
            radius_m,
            n1,
            n2,
            thrust_n,
            dry_frac,
            ab_frac,
            egt_c,
            surge_flash,
            nozzle_open,
            plume_style,
            plume_scale,
            mach,
            smoke_soot,
            smoke_white,
            contrail,
            fire_intensity,
            ..Default::default()
        });
    }

    let mut audio = Vec::with_capacity(n_aud);
    for _ in 0..n_aud {
        let engine_key = r.u64()?;
        let intake_pos = v3(r.f64()?, r.f64()?, r.f64()?);
        let dx = r.f32()? as f64;
        let dy = r.f32()? as f64;
        let dz = r.f32()? as f64;
        let exhaust_pos = v3(intake_pos.x + dx, intake_pos.y + dy, intake_pos.z + dz);
        let forward_dir = r.dir()?;
        let size_scale = dequant_u8(r.u8()?, 4.0);
        let bpr = dequant_u8(r.u8()?, 18.0);
        let [n1_hi, n2_hi] = r.take::<2>()?;
        let n1 = dequant_u8(n1_hi, 1.5);
        let n2 = dequant_u8(n2_hi, 1.5);
        let thrust_frac = dequant_u8(r.u8()?, 2.0);
        let ab_frac = dequant_u8(r.u8()?, 1.5);
        let size_hi = r.u8()?;
        let flags = r.u8()?;
        let running = (flags & 1) != 0;
        let igniter = (flags & 2) != 0;
        let surge_event = r.u32()?;
        let mut a = EngineAudioSnap {
            engine_key,
            rb: 0,
            intake_pos,
            exhaust_pos,
            forward_dir,
            size_scale,
            bpr,
            n1,
            n2,
            thrust_frac,
            ab_frac,
            surge_event,
            running,
            igniter,
            ..Default::default()
        };
        if v2 {
            read_extension(&mut r, &mut a, flags, size_hi, n1_hi, n2_hi)?;
        } else {
            a.exhaust_dir = -forward_dir;
            a.has_fan = bpr > 0.0;
            a.has_ab = ab_frac > 0.0;
            a.lit = running && (thrust_frac > 0.0 || ab_frac > 0.0);
            a.airflow_norm = n1.max(0.6 * n2);
            a.fuel_valve = thrust_frac;
            a.nozzle_open = super::sim::ideal_nozzle_area(n2 as f64, ab_frac as f64) as f32;
            a.fan_size = if size_scale < 0.665 {
                SizeClass::Small
            } else if size_scale < 0.89 {
                SizeClass::Compact
            } else if size_scale > 3.05 {
                SizeClass::Mega
            } else if size_scale > 2.65 {
                SizeClass::Jumbo
            } else if size_scale > 2.25 {
                SizeClass::Wide
            } else if size_scale > 1.8 {
                SizeClass::Huge
            } else if size_scale > 1.25 {
                SizeClass::Large
            } else {
                SizeClass::Medium
            };
            a.intake_size = a.fan_size;
        }
        audio.push(a);
    }

    Some((sequence, visuals, audio))
}

#[derive(Default)]
struct Sequence {
    last: Option<(u64, u16, u64)>,
}

impl Sequence {
    fn accept(&mut self, host: u64, seq: Option<u16>, now: u64) -> bool {
        if let Some((peer, previous, ms)) = self.last {
            if peer == host
                && now.saturating_sub(ms) <= super::snap::STALE_MS
                && !seq.is_some_and(|s| (1..0x8000).contains(&s.wrapping_sub(previous)))
            {
                return false;
            }
        }
        self.last = seq.map(|s| (host, s, now));
        true
    }
}

#[cfg(windows)]
mod runtime {
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::Mutex;

    use stormworks_core::hostsync::{Role, Transport};

    use super::{decode, encode, Sequence, MAGIC, MAGIC_V2, MAGIC_V3, MODJET_CHANNEL};
    use crate::modjet::snap;

    /// Host broadcast cadence (~20 Hz).
    const BROADCAST_MS: u64 = 50;

    /// Disjoint recipient groups in wire version order, updated atomically by the host link.
    pub(crate) static SEND_TO: Mutex<[Vec<u64>; 3]> = Mutex::new([Vec::new(), Vec::new(), Vec::new()]);
    static NEXT: std::sync::atomic::AtomicU16 = std::sync::atomic::AtomicU16::new(0);
    static RECEIVED: Mutex<Sequence> = Mutex::new(Sequence { last: None });

    static LAST_SEND_MS: AtomicU64 = AtomicU64::new(0);
    static HAD_ACTIVE: AtomicBool = AtomicBool::new(false);

    /// Reset remote snapshots and broadcast state on role change or world unload.
    pub(crate) fn clear_remote() {
        RECEIVED.lock().unwrap_or_else(|p| p.into_inner()).last = None;
        snap::push_remote_visuals(Vec::new(), Vec::new());
    }

    /// Host: broadcast active local modular jet visuals + audio at ~20 Hz.
    /// Client: drain incoming host packets and push the latest snapshot into `modjet::snap`.
    pub(crate) fn tick() {
        match stormworks_core::steamnet::role() {
            Role::Off => {
                HAD_ACTIVE.store(false, Ordering::Relaxed);
            }
            Role::Host => {
                let now = crate::game::editor::now_ms();
                let last = LAST_SEND_MS.load(Ordering::Relaxed);
                if now.saturating_sub(last) < BROADCAST_MS {
                    return;
                }
                let recipients = SEND_TO.lock().unwrap_or_else(|p| p.into_inner()).clone();
                if recipients.iter().all(Vec::is_empty) {
                    return;
                }
                let visuals = snap::snapshot_local_visuals();
                let audio = snap::snapshot_local_audio();
                let has_any = !visuals.is_empty() || !audio.is_empty();
                let was_active = HAD_ACTIVE.swap(has_any, Ordering::Relaxed);
                if !has_any && !was_active {
                    return;
                }
                LAST_SEND_MS.store(now, Ordering::Relaxed);
                let ch = stormworks_core::steamnet::Channel(MODJET_CHANNEL);
                let sequence = NEXT.fetch_add(1, Ordering::Relaxed);
                for (clients, magic) in recipients.into_iter().zip([MAGIC, MAGIC_V2, MAGIC_V3]) {
                    if clients.is_empty() {
                        continue;
                    }
                    let pkt = encode(&visuals, &audio, magic, sequence);
                    for c in clients {
                        if stormworks_core::steamnet::connected(c) {
                            let _ = ch.send_unreliable(c, &pkt);
                        }
                    }
                }
            }
            Role::Client(host) => {
                let mut ch = stormworks_core::steamnet::Channel(MODJET_CHANNEL);
                let mut latest = None;
                let now = crate::game::editor::now_ms();
                let mut received = RECEIVED.lock().unwrap_or_else(|p| p.into_inner());
                for (from, bytes) in ch.receive() {
                    if from != host {
                        continue;
                    }
                    if let Some((seq, visuals, audio)) = decode(&bytes) {
                        if received.accept(host, seq, now) {
                            latest = Some((visuals, audio));
                        }
                    }
                }
                if let Some((visuals, audio)) = latest {
                    snap::push_remote_visuals(visuals, audio);
                }
            }
        }
    }
}

#[cfg(windows)]
pub(crate) use runtime::{clear_remote, tick, SEND_TO};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v2_flame_steps_share_the_legacy_style_byte() {
        for step in 10..=35 {
            let plume_scale = step as f32 / 20.0;
            let v = NozzleVisual { plume_style: 3, plume_scale, ..Default::default() };
            let bytes = encode_frame_v2(&[v], &[], 0);
            if plume_scale == 1.0 {
                assert_eq!(&bytes[8..], &encode_frame(&[v], &[])[6..]);
            }
            let (_, visuals, _) = decode(&bytes).unwrap();
            assert_eq!((visuals[0].plume_style, visuals[0].plume_scale), (3, plume_scale));
        }
    }

    #[test]
    fn v3_particles_are_negotiated_per_nozzle() {
        let v = NozzleVisual {
            smoke_soot: 0.6, smoke_white: 0.2, contrail: 0.8, fire_intensity: 1.0,
            ..Default::default()
        };
        let audio = [EngineAudioSnap { engine_key: 12, ..Default::default() }];
        let bytes = encode(&[v, NozzleVisual::default()], &audio, MAGIC_V3, 5);
        let (seq, vis, decoded) = decode(&bytes).unwrap();
        assert_eq!(seq, Some(5));
        assert_eq!(decoded[0].engine_key, 12);
        assert_eq!([vis[0].smoke_soot, vis[0].smoke_white, vis[0].contrail, vis[0].fire_intensity], [0.6, 0.2, 0.8, 1.0]);
        assert_eq!(vis[1].fire_intensity, 0.0);
        assert!(decode(&bytes[..bytes.len() - 1]).is_none());
        for magic in [MAGIC, MAGIC_V2] {
            let (_, vis, _) = decode(&encode(&[v], &audio, magic, 5)).unwrap();
            assert_eq!(vis[0].smoke_soot, 0.0);
        }
    }

    #[test]
    fn packet_round_trips_visuals_and_audio_accurately() {
        let vis = vec![NozzleVisual {
            comp: 0x1234,
            vehicle_key: 0x5678,
            rb: 99,
            world_pos: v3(12345.678, 2500.25, -48912.125),
            exhaust_dir: v3(0.0, -0.2, -0.9797959),
            radius_m: 0.625,
            n1: 0.94,
            n2: 0.99,
            thrust_n: 142_500.0,
            dry_frac: 1.0,
            ab_frac: 0.88,
            egt_c: 1050.5,
            surge_flash: 0.45,
            nozzle_open: 0.85,
            plume_style: 1,
            plume_scale: 1.25,
            mach: 1.62,
            seen_ms: 42,
            ..Default::default()
        }];
        let aud = vec![EngineAudioSnap {
            engine_key: 0xDEAD_BEEF_CAFE_0001,
            rb: 99,
            intake_pos: v3(12345.678, 2500.25, -48905.125),
            exhaust_pos: v3(12345.678, 2500.25, -48912.125),
            forward_dir: v3(0.0, 0.2, 0.9797959),
            size_scale: 1.5,
            bpr: 4.5,
            n1: 0.94,
            n2: 0.99,
            thrust_frac: 1.35,
            ab_frac: 0.88,
            surge_event: 7,
            running: true,
            igniter: true,
            seen_ms: 42,
            ..Default::default()
        }];

        let bytes = encode_frame(&vis, &aud);
        assert_eq!(bytes.len(), 6 + NOZZLE_WIRE_BYTES + ENGINE_WIRE_BYTES);
        let (dv, da) = decode_frame(&bytes).unwrap();
        assert_eq!(dv.len(), 1);
        assert_eq!(da.len(), 1);

        assert!((dv[0].world_pos.x - vis[0].world_pos.x).abs() < 1e-9);
        assert!((dv[0].world_pos.z - vis[0].world_pos.z).abs() < 1e-9);
        assert!((dv[0].exhaust_dir.z - vis[0].exhaust_dir.z).abs() < 1e-3);
        assert!((dv[0].radius_m - vis[0].radius_m).abs() < 0.002);
        assert!((dv[0].ab_frac - vis[0].ab_frac).abs() < 0.01);
        assert!((dv[0].surge_flash - vis[0].surge_flash).abs() < 0.01);
        assert!((dv[0].egt_c - vis[0].egt_c).abs() < 0.2);
        assert!((dv[0].mach - vis[0].mach).abs() < 0.002);
        assert_eq!(dv[0].plume_style, 1);
        assert_eq!(dv[0].plume_scale, 1.0);

        assert_eq!(da[0].engine_key, aud[0].engine_key);
        assert!((da[0].intake_pos.z - aud[0].intake_pos.z).abs() < 1e-9);
        assert!((da[0].exhaust_pos.z - aud[0].exhaust_pos.z).abs() < 1e-3);
        assert!((da[0].bpr - aud[0].bpr).abs() < 0.06);
        assert!((da[0].size_scale - aud[0].size_scale).abs() < 0.02);
        assert_eq!(da[0].surge_event, 7);
        assert!(da[0].running);
        assert!(da[0].igniter && da[0].lit && da[0].has_ab && da[0].has_fan);
        assert_eq!(da[0].exhaust_dir, -da[0].forward_dir);
        assert_eq!(&bytes[..4], b"SW\x01J");

        let jet = EngineAudioSnap {
            intake_size: SizeClass::Small,
            fan_size: SizeClass::Large,
            intake_type: JetIntakeType::Industrial,
            nozzle_mode: JetNozzleMode::Turboshaft,
            bpr: 18.0,
            hp_comp_stages: 16,
            lp_comp_stages: 3,
            hp_high_pr: 9,
            lp_high_pr: 2,
            hp_turb_stages: 6,
            lp_turb_stages: 4,
            nozzle_count: 2,
            has_fan: true,
            has_ab: true,
            has_pto: true,
            lit: true,
            starter_active: true,
            is_tvc: true,
            distortion: 0.4,
            exhaust_dir: v3(0.6, 0.0, -0.8),
            light_event: 65535,
            ab_light_event: 345,
            fuel_valve: 1.22,
            ab_prime: 0.8,
            pto_speed: 1.32,
            pto_power: 0.5,
            airflow_norm: 1.2,
            egt_c: 1150.0,
            mach: 1.2,
            ..aud[0]
        };
        let bytes = encode_frame_v2(&vis, &[jet], 1234);
        assert_eq!(&bytes[..4], b"SW\x02J");
        assert_eq!(bytes.len(), 8 + 50 + 90);
        let (seq, vis2, audio) = decode(&bytes).unwrap();
        assert_eq!(seq, Some(1234));
        assert_eq!(vis2[0].world_pos, vis[0].world_pos);
        assert_eq!((vis2[0].plume_style, vis2[0].plume_scale), (1, 1.25));
        let a = audio[0];
        assert_eq!((a.intake_size, a.fan_size), (jet.intake_size, jet.fan_size));
        assert_eq!((a.intake_type, a.nozzle_mode), (jet.intake_type, jet.nozzle_mode));
        assert_eq!(a.bpr, 18.0);
        // Peers without the compact class rely on the first seven indices.
        assert_eq!([1, 3, 5, 7, 9, 11, 13, 2], WIRE_SIZES.map(|s| s.width_voxels()));
        for (i, &intake_size) in WIRE_SIZES.iter().enumerate() {
            assert_eq!(wire_size(intake_size) as usize, i);
            for fan_size in WIRE_SIZES {
                let sized = EngineAudioSnap { intake_size, fan_size, ..jet };
                let (_, _, decoded) = decode(&encode_frame_v2(&[], &[sized], 0)).unwrap();
                assert_eq!((decoded[0].intake_size, decoded[0].fan_size), (intake_size, fan_size));
            }
            let legacy = EngineAudioSnap { size_scale: intake_size.audio_scale(), ..jet };
            let (_, decoded) = decode_frame(&encode_frame(&[], &[legacy])).unwrap();
            assert_eq!(decoded[0].fan_size, intake_size);
        }
        for &intake_type in JetIntakeType::ALL {
            for nozzle_mode in [JetNozzleMode::VariableCd, JetNozzleMode::Convergent, JetNozzleMode::Turboshaft] {
                let audio = EngineAudioSnap { intake_type, nozzle_mode, ..jet };
                let bytes = encode_frame_v2(&[], &[audio], 0);
                let (_, _, decoded) = decode(&bytes).unwrap();
                assert_eq!((decoded[0].intake_type, decoded[0].nozzle_mode), (intake_type, nozzle_mode));
            }
        }
        assert_eq!((a.hp_comp_stages, a.lp_comp_stages, a.hp_high_pr, a.lp_high_pr), (15, 3, 9, 2));
        assert_eq!((a.hp_turb_stages, a.lp_turb_stages, a.nozzle_count), (6, 4, 2));
        assert_eq!((a.light_event, a.ab_light_event, a.surge_event), (65535, 345, 7));
        assert!(a.has_ab && a.is_tvc && a.has_pto && a.has_fan && a.starter_active && a.lit);
        assert!((a.exhaust_dir - jet.exhaust_dir).len() < 0.0001);
        assert!((a.n1 - jet.n1).abs() < 0.0002 && (a.n2 - jet.n2).abs() < 0.0002);
        assert!((a.pto_speed - jet.pto_speed).abs() < 0.004 && (a.distortion - jet.distortion).abs() < 0.006);
        assert!(decode(&bytes[0..bytes.len() - 1]).is_none());
        assert_eq!(encode_frame_v2(&[vis[0]; 49], &[jet; 33], 0).len(), 5288);
    }

    #[test]
    fn sequence_wrap_reorder_reconnect_and_legacy() {
        let mut seq = Sequence::default();
        for n in [65534, 65535, 0, 2] {
            assert!(seq.accept(10, Some(n), 100));
        }
        for n in [2, 1, 65535, 32770] {
            assert!(!seq.accept(10, Some(n), 110));
        }
        assert!(!seq.accept(10, None, 111));
        assert!(seq.accept(10, Some(1), 1200));
        assert!(seq.accept(11, None, 1201));
        assert!(seq.accept(11, None, 1202));
    }

    #[test]
    fn malformed_and_empty_packets_handled_cleanly() {
        let empty = encode_frame(&[], &[]);
        let (dv, da) = decode_frame(&empty).unwrap();
        assert!(dv.is_empty() && da.is_empty());

        assert!(decode_frame(b"BAD!").is_none());
        assert!(decode_frame(&empty[..5]).is_none());
        let mut trunc = encode_frame(&[NozzleVisual::default()], &[]);
        trunc.pop();
        assert!(decode_frame(&trunc).is_none());
    }
}
