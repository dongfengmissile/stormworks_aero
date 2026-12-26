//! Two spatial loops per turning main rotor. The slap tracks blade loading and wake encounters.

use crate::physics::prop::Hub;
use std::f64::consts::{PI, TAU};

mod native;
mod mixer;
#[cfg(windows)]
pub(crate) use native::{Api, Voice};
#[cfg(windows)]
pub(crate) use mixer::{enabled, install, replaces, reset, sweep, watchdog};

thread_local! {
    static ROTOR_POS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) struct RotorScope(usize);

impl RotorScope {
    pub(crate) fn enter(main: Option<usize>) -> Self {
        Self(ROTOR_POS.replace(main.map_or(0, |comp| comp + 0x3a0)))
    }
}

impl Drop for RotorScope {
    fn drop(&mut self) {
        ROTOR_POS.set(self.0);
    }
}

pub(crate) fn emitter_volume(pos: usize, volume: f32) -> f32 {
    if pos != 0 && ROTOR_POS.get() == pos { 0.0 } else { volume }
}

struct Bank {
    bpf: f64,
    #[cfg(feature = "standalone")]
    layers: [&'static [u8]; 2],
    #[cfg(not(feature = "standalone"))]
    name: &'static str,
}

#[cfg(feature = "standalone")]
macro_rules! bank {
    ($name:literal, $bpf:literal) => {
        Bank {
            bpf: $bpf,
            layers: [
                include_bytes!(concat!("../../assets/audio/", $name, "_base.ogg")),
                include_bytes!(concat!("../../assets/audio/", $name, "_slap.ogg")),
            ],
        }
    };
}

#[cfg(not(feature = "standalone"))]
macro_rules! bank {
    ($name:literal, $bpf:literal) => {
        Bank { bpf: $bpf, name: $name }
    };
}

static BANKS: [Bank; 4] = [bank!("teeter", 10.8), bank!("coax", 12.75), bank!("hinged", 17.25), bank!("hingeless", 28.25)];

fn bank(hub: Hub) -> usize {
    match hub {
        Hub::Teetering => 0,
        Hub::CoaxialLower | Hub::CoaxialUpper => 1,
        Hub::Hinged => 2,
        Hub::Hingeless => 3,
    }
}

#[derive(Clone, Copy, Default)]
struct Mix {
    volume: [f32; 2],
    pitch: f32,
}

impl Mix {
    fn smooth(&mut self, to: Self, dt: f64) {
        let approach = |v: &mut f32, target, tau: f64| *v += (target - *v) * (1.0 - (-dt / tau).exp()) as f32;
        approach(&mut self.pitch, to.pitch, 0.075);
        approach(&mut self.volume[0], to.volume[0], 0.12);
        approach(&mut self.volume[1], to.volume[1], 0.085);
    }
}

#[derive(Default)]
struct Disc {
    omega: f64,
    blades: u32,
    radius: f64,
    collective: f64,
    cyclic: f64,
    flap: f64,
    thrust: f64,
    forward: f64,
    descent: f64,
    vrs: f64,
    sound_speed: f64,
}

impl Disc {
    fn mix(&self, hub: Hub) -> Option<Mix> {
        let rps = self.omega.abs() / TAU;
        if !rps.is_finite() || rps <= 0.15 || self.blades == 0 || self.radius <= 0.0 {
            return None;
        }
        let ratio = rps * self.blades as f64 / BANKS[bank(hub)].bpf;
        let pitch = ratio.powf(0.78).clamp(0.25, 2.2);
        let ramp = |v: f64, lo: f64, hi: f64| {
            let t = ((v - lo) / (hi - lo)).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let speed = ramp(rps, 0.15, 2.5);
        let tip = self.omega.abs() * self.radius;
        let pressure = self.thrust.abs() / (PI * self.radius.powi(2));
        let load = 0.55 * ramp(self.collective.abs(), 0.3, 1.0) + 0.45 * ramp(pressure, 180.0, 850.0);
        let maneuver = ramp(self.cyclic, 0.05, 0.9).max(ramp(self.flap, 0.03, 0.18));
        let advance = self.forward / tip;
        let bvi = ramp(advance, 0.05, 0.25) * (1.0 - ramp(advance, 0.35, 0.65))
            * (0.32 + 0.68 * ramp(self.descent, 0.0, 3.0) * (1.0 - ramp(self.descent, 6.0, 15.0)));
        let mach = ramp((tip + self.forward) / self.sound_speed, 0.72, 0.98);
        let slap = 0.12 + 0.57 * load + 0.32 * maneuver + 0.5 * bvi + 0.35 * mach + 0.78 * self.vrs;
        let base = speed * (0.81 + 0.17 * load);
        (pitch.is_finite() && base.is_finite() && slap.is_finite()).then_some(Mix {
            volume: [base as f32, (speed * slap.clamp(0.0, 1.0)) as f32],
            pitch: pitch as f32,
        })
    }
}

type Point = [f64; 3];

fn distance_sq(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)
}

pub(crate) struct Rotor {
    comp: usize,
    vehicle: u32,
    hub: Hub,
    pos: Point,
    mix: Mix,
    partner: Option<usize>,
}

pub(crate) fn main_rotor(flags: u32, airscrew: bool, tail_rotor: bool) -> bool {
    flags & 6 == 0 && !airscrew && !tail_rotor
}

#[cfg(windows)]
impl Rotor {
    pub(crate) fn sample(
        comp: usize, vehicle: u32, u: &crate::physics::model::PropUnit,
        lb: &crate::physics::model::LiveBody, s: &crate::physics::model::PropLive, out: &crate::physics::model::PropOut,
    ) -> Option<Self> {
        let hub = Hub::of(u.hub_type);
        let radius = u.def.radius * crate::defs::PropDef::scale(s.length);
        let p = out.at;
        let air = lb.wind - lb.vel - lb.omega.cross(p - lb.com);
        let disc = Disc {
            omega: out.omega, blades: s.blades, radius, collective: s.pitch,
            cyclic: s.cyclic[0].hypot(s.cyclic[1]), flap: out.flap.len(), thrust: out.thrust,
            forward: air.reject(out.disc).len(), descent: air.dot(out.disc) * out.thrust.signum(),
            vrs: out.vrs, sound_speed: crate::physics::model::atmosphere(p.y).a,
        };
        let pos = [p.x, p.y, p.z];
        let mix = disc.mix(hub)?;
        pos.iter().all(|v| v.is_finite()).then_some(Self { comp, vehicle, hub, pos, mix, partner: None })
    }
}

/// Match one spinning upper to each lower. The lower owns the pair's loops regardless of tick order.
fn pair(rotors: &mut [Rotor]) {
    for r in rotors.iter_mut() {
        r.partner = None;
    }
    for i in 0..rotors.len() {
        if rotors[i].hub != Hub::CoaxialLower {
            continue;
        }
        let lower = &rotors[i];
        let nearest = rotors.iter().enumerate()
            .filter(|(_, u)| u.vehicle == lower.vehicle && u.hub == Hub::CoaxialUpper && u.partner.is_none())
            .map(|(j, u)| (j, distance_sq(lower.pos, u.pos)))
            .filter(|(_, d)| *d <= 36.0)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((j, _)) = nearest {
            rotors[i].partner = Some(rotors[j].comp);
            rotors[j].partner = Some(rotors[i].comp);
            let upper = rotors[j].mix;
            let mix = &mut rotors[i].mix;
            mix.pitch = mix.pitch.max(upper.pitch);
            for (v, u) in mix.volume.iter_mut().zip(upper.volume) {
                *v = v.max(u);
            }
        }
    }
}

#[cfg(test)]
mod tests;
