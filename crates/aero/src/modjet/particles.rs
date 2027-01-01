//! Native emitters owned by the post-step simulation thread, one set per nozzle.

use std::collections::HashMap;
use std::sync::{LazyLock, Mutex, OnceLock};

use super::catalog::SizeClass;
use super::snap::NozzleVisual;
use crate::math::{v3, V3};

static EXPLOSIONS: Mutex<Vec<([f64; 3], f32)>> = Mutex::new(Vec::new());

pub(super) fn queue_explosion(pos: V3, size: SizeClass) {
    if !pos.len().is_finite() {
        return;
    }
    let magnitude = match size {
        SizeClass::Small => 0.25,
        SizeClass::Compact => 0.35,
        SizeClass::Medium => 0.45,
        SizeClass::Large => 0.65,
        SizeClass::Huge => 0.85,
        SizeClass::Wide => 1.00,
        SizeClass::Jumbo => 1.15,
        SizeClass::Mega => 1.30,
    };
    EXPLOSIONS.lock().unwrap_or_else(|p| p.into_inner()).push(([pos.x, pos.y, pos.z], magnitude));
}

pub fn drain_explosions() -> Vec<([f64; 3], f32)> {
    std::mem::take(&mut *EXPLOSIONS.lock().unwrap_or_else(|p| p.into_inner()))
}

type EmitterCreate = unsafe extern "system" fn(usize, *mut usize, i32) -> *mut usize;
type EmitterUpdate = unsafe extern "system" fn(
    usize, *const [f64; 3], *const [f32; 3], *const [f32; 3], *const f32, *const f32,
    *const [f32; 3], *const [f32; 3], *const [f32; 3], i32, i32,
) -> f32;
type EmitterRelease = unsafe extern "system" fn(*mut usize);

struct Registry {
    addr: usize,
    create: EmitterCreate,
    update: EmitterUpdate,
    release: EmitterRelease,
    ptr_ok: fn(usize, usize) -> bool,
}

const EXHAUST: i32 = 2;
const DAMAGE: i32 = 3;
const STRIP: i32 = 4;
const DAMAGE_STRIP: i32 = 5;
const FIRE: i32 = 25;
const STEAM: i32 = 29;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ParticleDef {
    name: [usize; 2],
    idx: i32,
    spawn_magnitude: f32,
    damping: f32,
    wind_factor: f32,
    velocity: [f32; 3],
    variation: [f32; 3],
    acceleration: [f32; 3],
    scale_start: f32,
    scale_end: f32,
    color_start: u32,
    color_end: u32,
    color_variation: u32,
    lifetime: f32,
    lifetime_variation: f32,
    dissolve: u8,
    is_strip: u8,
    is_fire: u8,
    is_rocket: u8,
    strip_threshold: f32,
}

const _: () = assert!(size_of::<ParticleDef>() == 0x68);

fn contrail_def(source: &ParticleDef) -> Option<&'static ParticleDef> {
    if !(source.is_strip == 1 && (source.scale_end - 4.0).abs() < 0.01
        && (source.lifetime - 3.0).abs() < 0.01 && (source.strip_threshold - 5.0).abs() < 0.01)
    {
        return None;
    }
    // The registry can outlive our handles. Never reclaim a definition while particles fade.
    static DEF: OnceLock<&ParticleDef> = OnceLock::new();
    Some(DEF.get_or_init(|| Box::leak(Box::new(ParticleDef {
        idx: STEAM,
        damping: 0.97,
        wind_factor: 0.005,
        velocity: [0.0, 0.3, 0.0],
        scale_start: 0.35,
        scale_end: 4.5,
        color_start: 0xffebebeb,
        color_end: 0xffd2d2d2,
        lifetime: 14.0,
        strip_threshold: 4.0,
        ..*source
    }))))
}

struct Emission {
    idx: i32,
    rate: f32,
    speed: f32,
    start: f32,
    end: f32,
}

fn channels(nozzle: &mut Nozzle, v: &NozzleVisual, smoke: bool, speed: f64, strip_valid: bool) -> [Option<Emission>; 6] {
    let r = v.radius_m;
    let soot = v.smoke_soot;
    nozzle.heavy = soot >= if nozzle.heavy { 0.48 } else { 0.58 };
    nozzle.moving = if nozzle.moving { speed >= 20.0 } else { speed > 28.0 };
    let heavy = nozzle.heavy;
    let strip = smoke && nozzle.moving && soot > 0.10;
    let puff_rate = if strip && speed > 25.0 { 0.5 } else { 1.0 };
    let fire = v.fire_intensity > if smoke { 0.04 } else { 0.05 };
    let puff = |idx, amount: f32| Emission {
        idx,
        rate: (0.025 + 0.095 * amount).clamp(0.02, 0.12) * puff_rate,
        speed: 0.04 + 0.14 * v.n2.min(1.2),
        start: (r * 1.1).clamp(0.20, 1.2),
        end: (r * (0.70 + 0.55 * amount)).clamp(0.25, 1.15),
    };
    // Native steam spawns at 10x the input rate, compared with 1.5x for exhaust.
    let steam = |amount: f32, speed| Emission {
        idx: STEAM,
        rate: (0.004 + 0.014 * amount).clamp(0.003, 0.018),
        speed,
        start: r.clamp(0.20, 1.0),
        end: (r * 0.55).clamp(0.20, 0.90),
    };
    [
        (smoke && soot > 0.03).then(|| puff(if heavy { DAMAGE } else { EXHAUST }, soot)),
        strip.then(|| Emission {
            idx: if heavy { DAMAGE_STRIP } else { STRIP },
            rate: 0.5,
            speed: 0.02,
            start: (r * 1.5).clamp(0.25, 2.0),
            end: (r * (1.8 + 1.2 * soot)).clamp(0.5, 3.2),
        }),
        (smoke && v.smoke_white > 0.04).then(|| steam(v.smoke_white, 0.03 + 0.06 * v.n2)),
        fire.then(|| Emission {
            idx: FIRE,
            rate: (0.04 + 0.10 * v.fire_intensity).clamp(0.03, 0.14),
            speed: 0.04,
            start: (r * 0.14).clamp(0.04, 0.30),
            end: (r * 0.09).clamp(0.03, 0.20),
        }),
        (fire && !(smoke && heavy)).then(|| puff(DAMAGE, v.fire_intensity)),
        (smoke && v.contrail > 0.04).then(|| {
            if !strip_valid {
                return steam(v.contrail, 0.01);
            }
            Emission {
                idx: STRIP,
                rate: 1.0,
                speed: 0.01,
                start: (r * 1.4 * (0.5 + 0.5 * v.contrail)).clamp(0.25, 2.0),
                end: (r * 2.2 * (0.6 + 0.4 * v.contrail)).clamp(0.5, 3.5),
            }
        }),
    ]
}

struct Frame {
    pos: [f64; 3],
    vel: [f32; 3],
    axes: [[f32; 3]; 3],
}

impl Frame {
    fn new(v: &NozzleVisual, velocity: V3) -> Option<Self> {
        let y = v.exhaust_dir.norm();
        if y == V3::ZERO || !y.len().is_finite() || !v.world_pos.len().is_finite()
            || ![v.radius_m, v.n2, v.smoke_soot, v.smoke_white, v.contrail, v.fire_intensity].iter().all(|x| x.is_finite())
        {
            return None;
        }
        let reference = if y.z.abs() < 0.9 { v3(0., 0., 1.) } else { v3(1., 0., 0.) };
        let x = y.cross(reference).norm();
        let as_float = |a: V3| [a.x as f32, a.y as f32, a.z as f32];
        let vel = as_float(velocity);
        if !vel.iter().all(|x| x.is_finite()) {
            return None;
        }
        // The native emitter advances the supplied origin by one tick before spawning.
        let pos = std::array::from_fn(|i| v.world_pos.get(i) - vel[i] as f64 / 60.0);
        Some(Self { pos, vel, axes: [x, y, x.cross(y)].map(as_float) })
    }
}

#[derive(Default)]
struct Handle {
    slot: usize,
    idx: i32,
}

impl Handle {
    unsafe fn release(&mut self, reg: &Registry) {
        if self.slot != 0 && (reg.ptr_ok)(self.slot, 0x10) {
            (reg.release)(&mut self.slot);
        }
        self.slot = 0;
    }

    unsafe fn emitter(&self, reg: &Registry) -> Option<usize> {
        if self.slot == 0 || !(reg.ptr_ok)(self.slot, 0x10) {
            return None;
        }
        let emitter = *(self.slot as *const usize);
        (reg.ptr_ok)(emitter, 0x90).then_some(emitter)
    }

    unsafe fn drive(&mut self, reg: &Registry, frame: &Frame, effect: Option<Emission>, def: Option<&'static ParticleDef>) {
        if self.slot == 0 && effect.is_none() {
            return;
        }
        let [x, y, z] = &frame.axes;
        let update = |emitter, rate, speed, start: f32, end: f32| {
            (reg.update)(emitter, &frame.pos, &frame.vel, &[0.0; 3], &rate, &speed, y, x, z,
                start.to_bits() as i32, end.to_bits() as i32);
        };
        // Empty emitters have fallen out of the registry even if we still own a reference.
        let live = self.emitter(reg).filter(|e| *((e + 0x48) as *const u32) != 0);
        if let Some(emitter) = live {
            if let Some(e) = effect.as_ref().filter(|e| e.idx == self.idx) {
                update(emitter, e.rate, e.speed, e.start, e.end);
                return;
            }
            if matches!(self.idx, STRIP | DAMAGE_STRIP) {
                update(emitter, 0.0, 0.0, 1.0, 1.0);
            }
        }
        self.release(reg);
        let Some(e) = effect else { return };
        self.idx = e.idx;
        (reg.create)(reg.addr, &mut self.slot, e.idx);
        let Some(emitter) = self.emitter(reg) else {
            self.release(reg);
            return;
        };
        if let Some(custom) = def {
            *(emitter as *mut *const ParticleDef) = custom;
        }
        *((emitter + 0x78) as *mut [f64; 3]) = frame.pos;
        update(emitter, e.rate, e.speed, e.start, e.end);
    }
}

#[derive(Default)]
struct Nozzle {
    handles: [Handle; 6],
    heavy: bool,
    moving: bool,
    absent: u8,
}

static NOZZLES: LazyLock<Mutex<HashMap<usize, Nozzle>>> = LazyLock::new(Default::default);

pub(crate) fn on_world_reset() {
    // The old scene may already be gone. Deliberately abandon its slots without releasing them.
    NOZZLES.lock().unwrap_or_else(|p| p.into_inner()).clear();
}

unsafe fn advance(reg: &Registry, visuals: &[NozzleVisual], smoke: bool, skip: bool, velocity: impl Fn(usize) -> V3) {
    let mut nozzles = NOZZLES.lock().unwrap_or_else(|p| p.into_inner());
    for nozzle in nozzles.values_mut() {
        nozzle.absent += 1;
    }
    for v in visuals {
        let nozzle = nozzles.entry(v.comp).or_default();
        nozzle.absent = 0;
        if skip {
            continue;
        }
        let vel = velocity(v.rb);
        let Some(mut frame) = Frame::new(v, vel) else { continue };
        let custom = if smoke && v.contrail > 0.04 {
            contrail_def(&*(reg.addr as *const ParticleDef).add(STRIP as usize))
        } else {
            None
        };
        let [at_lip @ .., trail] = channels(nozzle, v, smoke, vel.len(), custom.is_some());
        let [handles @ .., trail_handle] = &mut nozzle.handles;
        for (handle, effect) in handles.iter_mut().zip(at_lip) {
            handle.drive(reg, &frame, effect, None);
        }
        // Contrails form just downstream of the visible exhaust cone.
        for (p, y) in frame.pos.iter_mut().zip(frame.axes[1]) {
            *p += (y * v.radius_m * 4.5) as f64;
        }
        trail_handle.drive(reg, &frame, trail, custom);
    }
    nozzles.retain(|_, nozzle| {
        if nozzle.absent <= 20 {
            return true;
        }
        for handle in &mut nozzle.handles {
            handle.release(reg);
        }
        false
    });
}

#[cfg(windows)]
pub(crate) unsafe fn tick(scene: usize) {
    use std::sync::atomic::Ordering;
    use crate::game::editor::ptr_ok;
    use crate::offsets::{OFF_PARTICLE_SKIP_GATE, OFF_RB_LIN_VEL, OFF_SCENE_PARTICLES};
    use crate::state::MODULE_BASE;

    let addr = scene + OFF_SCENE_PARTICLES;
    if !ptr_ok(addr, OFF_PARTICLE_SKIP_GATE + 1) {
        return;
    }
    let a = stormworks_core::addrs::get();
    let (Some(create), Some(update), Some(release)) =
        (a.particle_emitter_create, a.particle_emitter_update, a.particle_emitter_handle_release)
    else { return };
    let base = MODULE_BASE.load(Ordering::Relaxed);
    let reg = Registry {
        addr,
        create: std::mem::transmute(base + create),
        update: std::mem::transmute(base + update),
        release: std::mem::transmute(base + release),
        ptr_ok,
    };
    let smoke = crate::game::hooks::JET_SMOKE.load(Ordering::Relaxed);
    let skip = *((addr + OFF_PARTICLE_SKIP_GATE) as *const u8) != 0 || !super::snap::sim_active();
    advance(&reg, &super::snap::snapshot_visuals(), smoke, skip, |rb| {
        if rb != 0 && ptr_ok(rb, OFF_RB_LIN_VEL + 24) {
            let [x, y, z] = *((rb + OFF_RB_LIN_VEL) as *const [f64; 3]);
            v3(x, y, z)
        } else {
            V3::ZERO
        }
    });
}

#[cfg(test)]
mod tests;
