//! Rotor wash dust and spray. A rotor's downwash hits the ground and turns into a radial wall jet
//! that rolls up into a ring vortex round the rotor: it lifts loose ground (or spray off water)
//! into soft puffs that run outward, swirl with the rotor, climb as the jet slows and linger over
//! the ground, drifting with the wind, for a few seconds after the rotor has moved on. Over water
//! it raises thin mist and flat foam that spreads out across the surface.
//! Visual only. Each puff is a camera-facing quad (foam: flat on the water) (`fx::draw`, `fx::glsl`); the shader reads the
//! ground's colour under the puff's origin to pick its material (sand, dirt, snow, grass) and
//! tint, so a wash over tarmac raises nothing.

use crate::math::{v3, V3};

/// Puffs per vehicle; a full vehicle raises no more until some have settled.
const MAX_PUFFS: usize = 200;
/// Puffs raised per second by a wash at full intensity.
const MAX_RATE: f64 = 52.0;
/// A puff's horizontal speed relaxes towards the wind with this time constant, s.
const DRAG_TAU: f64 = 1.1;
/// Its climb eases towards the roll-up's with this time constant, s.
const LIFT_TAU: f64 = 0.5;
/// Foam slows on the water with this time constant, s.
const FOAM_DRAG_TAU: f64 = 0.7;
/// Below these a wash raises nothing.
const MIN_INTENSITY: f64 = 0.01;

/// Where a rotor's wash meets the ground or water this step.
#[derive(Clone, Copy, Debug)]
pub struct WashImpact {
    /// Ground point under the rotor (world).
    pub pos: V3,
    /// Rotor radius, m.
    pub radius: f64,
    /// Downwash speed reaching the ground, m/s.
    pub speed: f64,
    /// Rotor height over the ground, in rotor diameters (`dist / (2 * radius)`).
    pub height_ratio: f64,
    /// Over water: spray instead of dust.
    pub water: bool,
    /// The game's rain, 0..1 (wet ground raises less dust).
    pub rain: f64,
    /// Rotor spin direction about world up (`omega.signum()`, 0 if unknown): swirls the wall jet.
    pub spin: f64,
    /// The vehicle's horizontal ground velocity, m/s: part carries into new puffs, so in a
    /// landing flare the dust ring rolls forward round the nose as the rotor decelerates.
    pub drift: V3,
}

/// One puff of dust or spray (world frame).
#[derive(Clone, Copy, Debug)]
pub struct DustPuff {
    /// Its centre this step, m, and its velocity, m/s (the drawn frame backs up along it).
    pub pos: V3,
    pub vel: V3,
    /// The ground point it was raised from: where the shader reads the ground's material.
    pub origin: V3,
    /// Seconds since it was raised, and how long it lasts.
    pub age: f32,
    pub life: f32,
    /// Its radius when raised and when it has spread out, m.
    pub size0: f32,
    pub size1: f32,
    /// How dense, 0..1: the wash's intensity when it was raised.
    pub strength: f32,
    /// 1 for spray off water, 0 for dust.
    pub water: f32,
    /// Its own noise for as long as it lasts, 0..1 (foam: its turn about world up).
    pub seed: f32,
    /// Foam lying flat on the water, not a cloud.
    pub foam: bool,
}

/// The puffs of one vehicle's rotor wash, advanced each physics step.
#[derive(Clone, Debug, Default)]
pub struct DustState {
    particles: Vec<DustPuff>,
    rng: u64,
    /// Puffs owed but not yet raised (the fraction carried to the next step).
    accum: f64,
}

/// How strongly a wash raises dust, 0..1: from a 4 m/s downwash, full at 17; strongest up to
/// 1.5 radii over the ground, none from 3.5; wet ground in rain raises less.
pub fn intensity(i: &WashImpact) -> f64 {
    let speed = ((i.speed - 4.0) / 13.0).clamp(0.0, 1.0);
    let h = 1.0 - ((i.height_ratio - 1.5) / 2.0).clamp(0.0, 1.0);
    let wet = if i.water { 1.0 } else { 1.0 - 0.55 * i.rain.clamp(0.0, 1.0) };
    let k = speed * h * h * wet;
    if k > 0.0 { k } else { 0.0 }
}

impl DustState {
    pub fn is_empty(&self) -> bool {
        self.particles.is_empty()
    }

    pub fn clear(&mut self) {
        self.particles.clear();
        self.accum = 0.0;
    }

    /// Uniform in 0..1 (splitmix64: fine from a zero state).
    fn rng(&mut self) -> f64 {
        self.rng = self.rng.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.rng;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// One physics step of `dt` seconds: the puffs age, slow to the `wind`, roll up and settle;
    /// each wash raises new ones round its rotor. The puffs now.
    pub fn step(&mut self, impacts: &[WashImpact], wind: V3, dt: f64) -> Vec<DustPuff> {
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let drag = (-dt / DRAG_TAU).exp();
        let lift = 1.0 - (-dt / LIFT_TAU).exp();
        let foam_drag = (-dt / FOAM_DRAG_TAU).exp();
        for p in &mut self.particles {
            p.age += dt as f32;
            if p.foam {
                // Spreading out on the surface: no lift, no fall.
                p.vel = v3(p.vel.x * foam_drag, 0.0, p.vel.z * foam_drag);
                p.pos += p.vel * dt;
                continue;
            }
            let (hx, hz) = (wind.x + (p.vel.x - wind.x) * drag, wind.z + (p.vel.z - wind.z) * drag);
            // The wall jet rolls up as it slows (0.4 m/s at 10 m/s over the wind, 1.5 at rest
            // in it), then, through the second half of its life, the cloud settles to a fifth
            // of that and hangs over the ground.
            let slow = smoothstep(1.0 - (hx - wind.x).hypot(hz - wind.z) / 10.0);
            let t = (p.age / p.life) as f64;
            let vy = (0.4 + 1.1 * slow) * (1.0 - 0.8 * smoothstep(2.0 * t - 1.0));
            p.vel = v3(hx, p.vel.y + (vy - p.vel.y) * lift, hz);
            p.pos += p.vel * dt;
        }
        self.particles.retain(|p| p.age < p.life);
        for i in impacts {
            let k = intensity(i);
            if !(k > MIN_INTENSITY) || !(i.radius > 0.0) || !i.pos.x.is_finite() || !i.pos.y.is_finite() || !i.pos.z.is_finite() {
                continue;
            }
            self.accum += MAX_RATE * k * dt;
            while self.accum >= 1.0 {
                self.accum -= 1.0;
                if self.particles.len() >= MAX_PUFFS {
                    continue;
                }
                let a = std::f64::consts::TAU * self.rng();
                let dir = v3(a.cos(), 0.0, a.sin());
                // Turning with the rotor about world up (`spin` > 0: counter-clockwise from above).
                let tang = v3(dir.z, 0.0, -dir.x);
                let r = (0.40 + 0.70 * self.rng()) * i.radius;
                let y = i.pos.y + (0.10 + 0.15 * self.rng()) * i.radius;
                let out = (0.42 + 0.30 * self.rng()) * i.speed;
                let swirl = i.spin * (0.18 + 0.18 * self.rng()) * i.speed;
                let up = 0.15 + 0.40 * self.rng();
                let size0 = (0.45 * i.radius).clamp(0.75, 2.5) as f32;
                let size1 = size0 * (2.6 + 1.1 * self.rng()) as f32;
                let life = (2.4 + 1.8 * self.rng()) as f32;
                let seed = self.rng() as f32;
                self.particles.push(DustPuff {
                    pos: v3(i.pos.x + dir.x * r, y, i.pos.z + dir.z * r),
                    vel: dir * out + tang * swirl + v3(0.0, up, 0.0) + wind * 0.3 + v3(i.drift.x, 0.0, i.drift.z) * 0.35,
                    origin: i.pos + dir * (r * 1.10),
                    age: 0.0,
                    life,
                    size0,
                    size1,
                    strength: k as f32,
                    water: if i.water { 1.0 } else { 0.0 },
                    seed,
                    foam: false,
                });
                if !i.water || self.particles.len() >= MAX_PUFFS {
                    continue;
                }
                // Foam on the water, pushed straight out by the wall jet.
                let a = std::f64::consts::TAU * self.rng();
                let dir = v3(a.cos(), 0.0, a.sin());
                let r = (0.30 + 0.60 * self.rng()) * i.radius;
                let at = v3(i.pos.x + dir.x * r, i.pos.y, i.pos.z + dir.z * r);
                let size0 = (0.42 * i.radius).clamp(0.6, 2.8) as f32;
                let size1 = size0 * (2.4 + 1.1 * self.rng()) as f32;
                let out = (0.25 + 0.25 * self.rng()) * i.speed;
                let life = (1.8 + 1.2 * self.rng()) as f32;
                let seed = self.rng() as f32;
                self.particles.push(DustPuff {
                    pos: at + v3(0.0, 0.08, 0.0),
                    vel: dir * out,
                    origin: at,
                    age: 0.0,
                    life,
                    size0,
                    size1,
                    strength: k as f32,
                    water: 1.0,
                    seed,
                    foam: true,
                });
            }
        }
        self.particles.clone()
    }
}

/// 0 below 0, 1 above 1, smooth between.
fn smoothstep(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// A puff's radius `t` (0..1) through its life, m: spreads fast, then slower.
fn puff_size(p: &DustPuff, t: f32) -> f32 {
    p.size0 + (p.size1 - p.size0) * (1.0 - (1.0 - t) * (1.0 - t))
}

/// Wraps a world coordinate into -512..512 m so the shader's noise keeps its f32 precision
/// anywhere on the map (the noise tiles every 1024 m).
fn wrap(v: f64) -> f32 {
    (v.rem_euclid(1024.0) - 512.0) as f32
}

/// The puffs as camera-facing quads, back to front, as triangles: those at least
/// `split_dist_sq` (m²) from the eye, then those nearer (all far without a split). Vertex:
/// position relative to the camera; the puff's ground origin (camera-relative); the quad corner
/// u, v (-1..1); age through its life (0..1); strength; radius, m; water; seed; the vehicle's
/// slot in the ground material cache (`dust_cache_probes`; -1 for mist off water, -2 for foam);
/// the corner's world position wrapped into -512..512 m, for the noise. Foam lies flat on the
/// water, turned by its seed, and is always far: drawn before the glass, so the cockpit, rotor
/// blur and fuselage cover it. Puffs over 350 m away are left out. `alpha`: how far the drawn
/// frame is from the previous physics step to the last.
pub fn dust_mesh_split(snaps: &[crate::fx::Snapshot], eye: V3, alpha: f64, split_dist_sq: Option<f64>) -> (Vec<[f32; 17]>, Vec<[f32; 17]>) {
    let a = alpha.clamp(0.0, 1.0);
    let total: usize = snaps.iter().map(|s| s.dust.len()).sum();
    let mut quads: Vec<(f64, bool, [[f32; 17]; 6])> = Vec::with_capacity(total);
    for s in snaps {
        let slot = cache_slot(s);
        for p in &s.dust {
            let at = p.pos - p.vel * ((1.0 - a) * s.dt);
            let d = at - eye;
            let dist_sq = d.dot(d);
            let fwd = d.norm();
            if !dist_sq.is_finite() || dist_sq > 350.0 * 350.0 || !(p.life > 0.0) {
                continue;
            }
            let (right, up) = if p.foam {
                let rot = std::f64::consts::TAU * p.seed as f64;
                (v3(rot.cos(), 0.0, rot.sin()), v3(-rot.sin(), 0.0, rot.cos()))
            } else {
                // Straight above or below a puff: any horizontal right will do.
                let right = match fwd.cross(v3(0.0, 1.0, 0.0)).norm() {
                    r if r.len() > 0.5 => r,
                    _ => v3(1.0, 0.0, 0.0),
                };
                (right, right.cross(fwd).norm())
            };
            let mat_slot = match (p.foam, p.water > 0.5) {
                (true, _) => -2.0,
                (false, true) => -1.0,
                _ => slot,
            };
            let t = ((p.age as f64 + (a - 1.0) * s.dt) / p.life as f64).clamp(0.0, 1.0) as f32;
            let size = puff_size(p, t);
            let o = p.origin - eye;
            let vert = |(u, v): (f32, f32)| {
                let off = right * (u * size) as f64 + up * (v * size) as f64;
                let (c, wp) = (d + off, at + off);
                [c.x as f32, c.y as f32, c.z as f32, o.x as f32, o.y as f32, o.z as f32, u, v, t, p.strength, size, p.water, p.seed, mat_slot, wrap(wp.x), wrap(wp.y), wrap(wp.z)]
            };
            quads.push((dist_sq, p.foam, [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(vert)));
        }
    }
    // Foam on the water first, so the mist over it draws on top; each back to front.
    quads.sort_by(|x, y| y.1.cmp(&x.1).then(y.0.total_cmp(&x.0)));
    let (mut far, mut near) = (Vec::with_capacity(total * 6), Vec::with_capacity(total * 6));
    for (dist_sq, foam, q) in quads {
        if !foam && split_dist_sq.is_some_and(|s| dist_sq < s) { &mut near } else { &mut far }.extend(q);
    }
    (far, near)
}

/// All the puffs as one back-to-front mesh (`dust_mesh_split` without a split).
pub fn dust_mesh(snaps: &[crate::fx::Snapshot], eye: V3, alpha: f64) -> Vec<[f32; 17]> {
    dust_mesh_split(snaps, eye, alpha, None).0
}

/// A vehicle's texel in the 16x1 ground material cache (`fx::glsl::DUST_CACHE_VERTEX`).
fn cache_slot(s: &crate::fx::Snapshot) -> f32 {
    (s.id as usize & 15) as f32
}

/// One point per vehicle raising dust (`fx::glsl::DUST_CACHE_ATTRS`): the mean ground origin of
/// its dust puffs, camera-relative, and its cache slot. The cache keeps the last material seen
/// there, for when that ground is off screen (the camera under the dust, looking up).
pub fn dust_cache_probes(snaps: &[crate::fx::Snapshot], eye: V3) -> Vec<[f32; 4]> {
    snaps
        .iter()
        .filter_map(|s| {
            let (sum, n) = s.dust.iter().filter(|p| p.water < 0.5).fold((V3::ZERO, 0usize), |(sum, n), p| (sum + p.origin, n + 1));
            let o = (n > 0).then(|| sum * (1.0 / n as f64) - eye)?;
            Some([o.x as f32, o.y as f32, o.z as f32, cache_slot(s)])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wash(speed: f64, height_ratio: f64) -> WashImpact {
        WashImpact { pos: V3::ZERO, radius: 5.0, speed, height_ratio, water: false, rain: 0.0, spin: 1.0, drift: V3::ZERO }
    }

    fn snap(id: u32, dust: Vec<DustPuff>) -> crate::fx::Snapshot {
        crate::fx::Snapshot { id, now: 0.0, dt: 1.0 / 60.0, trails: Vec::new(), clouds: Vec::new(), lerx: Vec::new(), cones: Vec::new(), dust, pace: None }
    }

    fn puff(pos: V3) -> DustPuff {
        DustPuff { pos, vel: V3::ZERO, origin: v3(pos.x, 0.0, pos.z), age: 1.0, life: 2.0, size0: 1.0, size1: 3.0, strength: 0.8, water: 0.0, seed: 0.25, foam: false }
    }

    #[test]
    fn weak_wash_raises_nothing() {
        assert_eq!(intensity(&wash(4.0, 1.0)), 0.0);
        assert!((intensity(&wash(17.0, 1.0)) - 1.0).abs() < 1e-12);
        assert_eq!(intensity(&wash(f64::NAN, 1.0)), 0.0);
        let mut d = DustState::default();
        for _ in 0..60 {
            assert!(d.step(&[wash(4.0, 1.0)], V3::ZERO, 1.0 / 60.0).is_empty());
        }
        assert!(d.is_empty());
    }

    #[test]
    fn high_rotor_raises_less_and_none_from_three_and_a_half_radii() {
        let k = |h| intensity(&wash(26.0, h));
        assert_eq!(k(0.5), k(1.5));
        assert!(k(1.5) > k(2.5) && k(2.5) > 0.0);
        assert_eq!(k(3.5), 0.0);
        assert_eq!(k(10.0), 0.0);
    }

    #[test]
    fn rain_damps_dust_but_not_spray() {
        let dry = intensity(&wash(26.0, 1.0));
        let wet = intensity(&WashImpact { rain: 1.0, ..wash(26.0, 1.0) });
        assert!((wet - 0.45 * dry).abs() < 1e-12);
        let sea = intensity(&WashImpact { rain: 1.0, water: true, ..wash(26.0, 1.0) });
        assert_eq!(sea, dry);
    }

    #[test]
    fn wash_raises_soft_puffs_round_the_rotor_running_out_and_swirling() {
        let mut d = DustState::default();
        // A second at full intensity: 52 puffs.
        let mut ps = Vec::new();
        for _ in 0..60 {
            ps = d.step(&[wash(26.0, 1.0)], V3::ZERO, 1.0 / 60.0);
        }
        assert!((51..=53).contains(&ps.len()), "{}", ps.len());
        let fresh = DustState::default().step(&[wash(26.0, 1.0)], V3::ZERO, 0.1);
        assert_eq!(fresh.len(), 5);
        for p in &fresh {
            let r = p.pos.x.hypot(p.pos.z);
            assert!((2.0 - 1e-9..=5.5 + 1e-9).contains(&r) && (0.5..=1.25).contains(&p.pos.y), "{p:?}");
            assert!((p.origin.x.hypot(p.origin.z) - 1.1 * r).abs() < 1e-9 && p.origin.y == 0.0, "{p:?}");
            assert!(p.size0 == 2.25 && p.size1 >= 2.6 * 2.25 - 1e-4 && p.size1 <= 3.7 * 2.25 + 1e-4, "{p:?}");
            assert!((2.4..=4.2).contains(&p.life) && p.age == 0.0 && p.strength == 1.0 && p.water == 0.0, "{p:?}");
            let dir = v3(p.pos.x, 0.0, p.pos.z).norm();
            let out = p.vel.dot(dir);
            // Out at 0.42..0.72 of the downwash, round the axis at 0.18..0.36 of it (counter-clockwise).
            let swirl = p.vel.dot(v3(dir.z, 0.0, -dir.x));
            assert!((0.42 * 26.0 - 1e-9..=0.72 * 26.0 + 1e-9).contains(&out) && (0.18 * 26.0 - 1e-9..=0.36 * 26.0 + 1e-9).contains(&swirl), "{p:?}");
            assert!((0.15..=0.55).contains(&p.vel.y), "{p:?}");
        }
        assert!(fresh.windows(2).all(|w| w[0].seed != w[1].seed));
        let ccw = DustState::default().step(&[WashImpact { spin: -1.0, water: true, ..wash(26.0, 1.0) }], V3::ZERO, 0.1);
        assert!(ccw.iter().filter(|p| !p.foam).all(|p| p.water == 1.0 && p.vel.dot(v3(p.pos.z, 0.0, -p.pos.x)) < 0.0), "{ccw:?}");
        d.clear();
        assert!(d.is_empty());
    }

    #[test]
    fn puffs_linger_slow_to_the_wind_roll_up_and_settle() {
        let mut d = DustState::default();
        let raised = d.step(&[wash(26.0, 1.0)], V3::ZERO, 0.1);
        let wind = v3(3.0, 0.0, 0.0);
        let mut last = raised.clone();
        let mut peak = 0.0f64;
        for n in 1..=140 {
            let ps = d.step(&[], wind, 1.0 / 60.0);
            if n < 140 {
                // Still all there 2.3 s after the rotor left.
                assert_eq!(ps.len(), raised.len());
            }
            for (p, q) in ps.iter().zip(&last) {
                assert!(p.age > q.age && (p.vel - wind).dot(p.vel - wind) * 0.9999 <= (q.vel - wind).dot(q.vel - wind) + 1e-9, "{q:?} -> {p:?}");
            }
            peak = ps.iter().fold(peak, |m, p| m.max(p.vel.y));
            last = ps;
        }
        // Rolled up to near 1.5 m/s, then settling: hanging over the ground, not rising off.
        assert!(peak > 1.0 && peak <= 1.5, "{peak}");
        // Raised at up to 21 m/s, down to under 3 relative to the wind after two drag times.
        assert!(last.iter().all(|p| (p.vel.x - 3.0).hypot(p.vel.z) < 3.0), "{last:?}");
        // Late in life they settle, hanging a few metres up; gone by 4.2 s.
        let mut left = last.len();
        for _ in 0..120 {
            let ps = d.step(&[], wind, 1.0 / 60.0);
            assert!(ps.iter().all(|p| (p.age < 0.9 * p.life || p.vel.y < 0.8) && p.pos.y < 6.0), "{ps:?}");
            left = ps.len();
        }
        assert_eq!(left, 0);
    }

    #[test]
    fn forward_drift_carries_puffs_forward() {
        let still = DustState::default().step(&[wash(26.0, 1.0)], V3::ZERO, 0.1);
        let flare = DustState::default().step(&[WashImpact { drift: v3(10.0, -4.0, 0.0), ..wash(26.0, 1.0) }], V3::ZERO, 0.1);
        assert_eq!(still.len(), flare.len());
        // Same seeds, so each puff differs only by 0.35 of the horizontal drift.
        for (a, b) in still.iter().zip(&flare) {
            assert!((b.vel.x - a.vel.x - 3.5).abs() < 1e-9 && b.vel.y == a.vel.y && b.vel.z == a.vel.z, "{a:?} {b:?}");
        }
    }

    #[test]
    fn water_raises_mist_and_flat_foam_spreading_out_on_the_surface() {
        let sea = WashImpact { pos: v3(0.0, 0.5, 0.0), water: true, ..wash(26.0, 1.0) };
        let mut d = DustState::default();
        let ps = d.step(&[sea], V3::ZERO, 0.1);
        let (foam, mist): (Vec<&DustPuff>, Vec<&DustPuff>) = ps.iter().partition(|p| p.foam);
        assert_eq!((foam.len(), mist.len()), (5, 5));
        assert!(mist.iter().all(|p| p.water == 1.0 && p.pos.y > 0.5 + 0.08));
        for p in &foam {
            let r = p.pos.x.hypot(p.pos.z);
            assert!(p.water == 1.0 && p.vel.y == 0.0 && (p.pos.y - 0.58).abs() < 1e-9 && p.origin.y == 0.5, "{p:?}");
            assert!((1.5 - 1e-9..=4.5 + 1e-9).contains(&r) && p.vel.dot(v3(p.pos.x, 0.0, p.pos.z) * (1.0 / r)) > 0.24 * 26.0, "{p:?}");
            assert!(p.size0 == 2.1 && p.size1 >= 2.4 * 2.1 - 1e-4 && p.size1 <= 3.5 * 2.1 + 1e-4 && (1.8..=3.0).contains(&p.life), "{p:?}");
        }
        // A second later: slower, further out, still on the surface.
        let mut later = Vec::new();
        for _ in 0..60 {
            later = d.step(&[], V3::ZERO, 1.0 / 60.0);
        }
        for (a, b) in foam.iter().zip(later.iter().filter(|p| p.foam)) {
            assert!(b.pos.y == a.pos.y && b.vel.y == 0.0 && b.vel.len() < 0.3 * a.vel.len() && b.pos.x.hypot(b.pos.z) > a.pos.x.hypot(a.pos.z) + 1.0, "{a:?} {b:?}");
        }
        // Flat quads on the water, material slot -2, always drawn before the glass and before
        // the mist (-1), even a farther mist puff.
        let eye = v3(0.0, 3.0, 0.0);
        let f = DustPuff { water: 1.0, foam: true, ..puff(v3(2.0, 0.08, 0.0)) };
        let m = DustPuff { water: 1.0, ..puff(v3(30.0, 2.0, 0.0)) };
        let (far, near) = dust_mesh_split(&[snap(1, vec![f, m])], eye, 1.0, Some(20.0 * 20.0));
        assert_eq!((far.len(), near.len()), (12, 0));
        assert!(far[..6].iter().all(|v| v[13] == -2.0) && far[6..].iter().all(|v| v[13] == -1.0));
        for v in &far[..6] {
            assert!((v[1] - (0.08 - 3.0)).abs() < 1e-6, "{v:?}");
            assert!(((v[0] - 2.0).hypot(v[2]) - v[10] * std::f32::consts::SQRT_2).abs() < 1e-4, "{v:?}");
        }
    }

    #[test]
    fn full_vehicle_raises_no_more() {
        let mut d = DustState::default();
        for _ in 0..40 {
            assert!(d.step(&[wash(26.0, 1.0), wash(26.0, 1.0)], V3::ZERO, 0.1).len() <= MAX_PUFFS);
        }
        assert_eq!(d.particles.len(), MAX_PUFFS);
    }

    #[test]
    fn mesh_faces_the_camera_back_to_front_and_splits_near_from_far() {
        let near_p = DustPuff { vel: v3(6.0, 0.0, 0.0), ..puff(v3(10.0, 2.0, 0.0)) };
        let far_p = DustPuff { water: 1.0, ..puff(v3(40.0, 2.0, 0.0)) };
        let snaps = [snap(17, vec![near_p, far_p])];
        let eye = v3(0.0, 2.0, 0.0);
        let all = dust_mesh(&snaps, eye, 0.5);
        assert_eq!(all.len(), 12);
        // Far puff first; halfway between steps, the near one backed up half a step (0.05 m).
        assert!(all[..6].iter().all(|v| v[11] == 1.0) && all[6..].iter().all(|v| v[11] == 0.0));
        let v = all[6];
        let (t, size) = (v[8], v[10]);
        assert!((t - (1.0 - 0.5 / 60.0) / 2.0).abs() < 1e-5 && (size - (1.0 + 2.0 * (1.0 - (1.0 - t) * (1.0 - t)))).abs() < 1e-5, "{v:?}");
        // Looking along +x: the quad is in the y-z plane round the puff, at the same distance.
        for v in &all[6..] {
            assert!((v[0] - (10.0 - 0.05)).abs() < 1e-4 && (v[1].abs() - size).abs() < 1e-4 && (v[2].abs() - size).abs() < 1e-4, "{v:?}");
            assert!(v[3] == 10.0 && v[4] == -2.0 && v[5] == 0.0 && v[9] == 0.8 && v[12] == 0.25 && v[13] == 1.0, "{v:?}");
            assert!(v[6].abs() == 1.0 && v[7].abs() == 1.0 && v[1] * v[7] > 0.0);
            // The noise coordinate is the corner's world position, wrapped.
            assert!(v[14] == wrap(v[0] as f64) && (v[15] - wrap(v[1] as f64 + 2.0)).abs() < 1e-4 && v[16] == wrap(v[2] as f64), "{v:?}");
        }
        let (far, near) = dust_mesh_split(&snaps, eye, 0.5, Some(20.0 * 20.0));
        assert_eq!((far.len(), near.len()), (6, 6));
        assert!(far.iter().all(|v| v[11] == 1.0) && near.iter().all(|v| v[11] == 0.0));
        assert_eq!(dust_mesh_split(&snaps, eye, 0.5, Some(1.0)).1.len(), 0);
        // Past 350 m: left out.
        assert!(dust_mesh(&[snap(1, vec![puff(v3(351.0, 2.0, 0.0))])], eye, 1.0).is_empty());
        // At alpha 0 it is where it was the step before; far off on the map the noise stays in range.
        assert!((dust_mesh(&[snap(1, vec![near_p])], eye, 0.0)[0][0] - (10.0 - 0.1)).abs() < 1e-4);
        let away = dust_mesh(&[snap(1, vec![puff(v3(1.0e6 + 3.0, 2.0, -7.5e5))])], v3(1.0e6, 2.0, -7.5e5), 1.0);
        assert!(away.iter().all(|v| v[14..].iter().all(|w| (-512.0..=512.0).contains(w))));
        assert!((away[0][14] - (wrap(1.0e6 + 3.0) + away[0][0] - 3.0)).abs() < 1e-3, "{:?}", away[0]);
    }

    #[test]
    fn cache_probes_average_dry_puffs_per_vehicle() {
        let a = puff(v3(10.0, 5.0, 0.0));
        let b = DustPuff { origin: v3(20.0, 2.0, 0.0), ..puff(v3(20.0, 3.0, 0.0)) };
        let spray = DustPuff { water: 1.0, ..puff(v3(500.0, 0.0, 0.0)) };
        let probes = dust_cache_probes(&[snap(17, vec![a, b, spray]), snap(3, vec![spray]), snap(4, Vec::new())], v3(0.0, 1.0, 5.0));
        assert_eq!(probes, vec![[15.0, 0.0, -5.0, 1.0]]);
    }
}
