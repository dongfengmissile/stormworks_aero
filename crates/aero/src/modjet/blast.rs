//! Momentum and heat transferred by the free jet downstream of each nozzle.

use std::f64::consts::PI;

use super::snap::NozzleVisual;
use crate::math::{v3, V3};

struct Jet {
    vehicle: u32,
    rb: usize,
    exit: V3,
    dir: V3,
    r0: f64,
    thrust: f64,
    max_dist: f64,
    excess_temp: f64,
    z_hot: f64,
}

impl Jet {
    fn new(n: NozzleVisual, vehicle: u32) -> Option<Self> {
        if !(n.thrust_n > 200.0 || n.egt_c > 120.0)
            || ![n.thrust_n, n.egt_c, n.radius_m, n.ab_frac].iter().all(|v| v.is_finite())
            || !n.world_pos.len().is_finite()
            || !n.exhaust_dir.len().is_finite()
        {
            return None;
        }
        let dir = n.exhaust_dir.norm();
        if dir == V3::ZERO {
            return None;
        }
        let r0 = (n.radius_m as f64).clamp(0.10, 2.0);
        let thrust = (n.thrust_n as f64).max(0.0);
        Some(Self {
            vehicle,
            rb: n.rb,
            exit: n.world_pos,
            dir,
            r0,
            thrust,
            max_dist: (12.0 + 38.0 * (thrust / 80_000.0).sqrt()).clamp(12.0, 65.0),
            excess_temp: (n.egt_c as f64 - 20.0).max(0.0),
            z_hot: (6.5 + 9.0 * (n.ab_frac as f64).clamp(0.0, 1.0)) * r0,
        })
    }

    /// Offset toward the axis, local momentum flux (Pa), and plume temperature (°C).
    fn sample(&self, pos: V3) -> Option<(V3, f64, f64)> {
        let rel = pos - self.exit;
        let z = rel.dot(self.dir);
        if !(z > 0.15 && z < self.max_dist) {
            return None;
        }
        let to_axis = self.dir * z - rel;
        let radius = self.r0 + 0.14 * z;
        let rho = to_axis.len() / radius;
        if rho >= 1.35 {
            return None;
        }
        let rad = (1.0 - smoothstep(rho / 1.35)).powi(2);
        let z_past = (z - 4.5 * self.r0).max(0.0);
        let axial = 1.0 / (1.0 + (z_past / (5.5 * self.r0)).powi(2));
        let tail_fade = 1.0 - smoothstep((z / self.max_dist - 0.75) * 4.0);
        let q = self.thrust / (PI * radius * radius) * axial * rad * tail_fade;
        let temp = 20.0 + self.excess_temp / (1.0 + z / self.z_hot) * rad * tail_fade;
        Some((to_axis, q, temp))
    }
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn limited(v: V3, max: f64) -> V3 {
    let len = v.len();
    // Leave room for roundoff in the rescaled length at a hard force limit.
    if len > max { v * ((max / len) * (1.0 - 4.0 * f64::EPSILON)) } else { v }
}

fn damage_hps(temp: f64, q: f64) -> f64 {
    ((temp - 80.0) / 9.0).clamp(0.0, 120.0) + ((q - 1200.0) / 180.0).clamp(0.0, 35.0)
}

#[derive(Clone, Copy)]
enum Target {
    Body { vehicle: u32, mass: f64 },
    Seated(u32),
    OnFoot,
}

#[derive(Default)]
struct Exposure {
    force: V3,
    lever: V3,
    damage: f64,
}

fn exposure(jets: &[Jet], pos: V3, rb: usize, target: Target) -> Exposure {
    let (owner, area) = match target {
        Target::Body { vehicle, mass } => (Some(vehicle), (mass / 90.0).powf(2.0 / 3.0).clamp(0.8, 22.0)),
        Target::Seated(vehicle) => (Some(vehicle), 0.95),
        Target::OnFoot => (None, 0.95),
    };
    let mut out = Exposure::default();
    let mut weight = 0.0;
    for jet in jets {
        if owner == Some(jet.vehicle) || rb == jet.rb {
            continue;
        }
        let Some((to_axis, q, temp)) = jet.sample(pos) else { continue };
        let mag = (q * area * 1.15).min(jet.thrust);
        if !matches!(target, Target::Body { .. }) {
            out.damage += damage_hps(temp, q);
        }
        match target {
            Target::Body { .. } => {
                out.force += limited(jet.dir * mag, jet.thrust);
                out.lever += to_axis * mag;
                weight += mag;
            }
            Target::OnFoot => {
                let push = jet.dir * mag + v3(0.0, 0.25 * mag, 0.0);
                out.force += limited(push, jet.thrust);
            }
            Target::Seated(_) => {}
        }
    }
    // One application point for the net force, weighted toward the strongest jet.
    if weight > 0.0 {
        out.lever = limited(out.lever * (1.0 / weight), 1.5);
    }
    out
}

#[cfg(windows)]
pub(crate) use runtime::apply_world;

#[cfg(windows)]
mod runtime {
    use std::collections::HashMap;

    use super::*;
    use crate::game::editor::{ptr_ok, ring};
    use crate::game::flight::{f32_at, v3_f64};
    use crate::memory::{read_u32_at, read_usize_at};
    use crate::modjet::{bridge::wake_if_sleeping, snap};
    use crate::offsets::*;
    use crate::pilot::gload::{self, PlayerLocation};

    type ApplyForce = unsafe extern "system" fn(usize, *const f64, *const f64);

    struct Body {
        obj: usize,
        rb: usize,
        mass: f64,
    }

    impl Body {
        unsafe fn read(obj: usize) -> Option<Self> {
            if !ptr_ok(obj, OFF_OBJ_RIGID_BODY + 8) {
                return None;
            }
            let mass = f32_at(obj + OFF_OBJ_MASS) as f64;
            let rb = read_usize_at(obj + OFF_OBJ_RIGID_BODY);
            if !mass.is_finite() || mass <= 1.0 || !ptr_ok(rb, OFF_RB_ANGULAR_FACTOR + 24) {
                return None;
            }
            Some(Self { obj, rb, mass })
        }

        unsafe fn capsule_pos(&self) -> Option<V3> {
            // Character capsule physics mass is 12.5 in Bullet units.
            if !(5.0..=300.0).contains(&self.mass) {
                return None;
            }
            let m = self.obj + OFF_OBJ_WORLD;
            let axes = [v3_f64(m), v3_f64(m + 32), v3_f64(m + 64)];
            for (i, axis) in axes.iter().enumerate() {
                if !(0.9..=1.1).contains(&axis.len()) || axes[..i].iter().any(|&a| a.dot(*axis).abs() > 0.1) {
                    return None;
                }
            }
            let pos = v3_f64(m + 96);
            pos.len().is_finite().then_some(pos)
        }

        unsafe fn push(&self, hit: &Exposure, max_accel: f64, physics_scene: usize, apply_force: ApplyForce) {
            let mag = hit.force.len();
            if !mag.is_finite() || mag <= 25.0 || !hit.lever.len().is_finite() || read_u32_at(self.rb + OFF_RB_FLAGS) & 0x800 != 0 {
                return;
            }
            let f = limited(hit.force, self.mass * max_accel);
            let r = hit.lever;
            wake_if_sleeping(physics_scene, self.obj, self.rb);
            apply_force(self.rb, [f.x, f.y, f.z, 0.0].as_ptr(), [r.x, r.y, r.z, 0.0].as_ptr());
        }
    }

    /// Host/SP post-step only. Flight already indexed every loaded body, including sleepers.
    pub(crate) unsafe fn apply_world(body_to_vehicle: &HashMap<usize, u32>, scene: usize, physics_scene: usize, apply_force: ApplyForce) {
        let jets: Vec<_> = snap::snapshot_local_visuals().into_iter().filter_map(|n| {
            Jet::new(n, *body_to_vehicle.get(&(n.vehicle_key as usize))?)
        }).collect();
        let mut damage = HashMap::new();
        if jets.is_empty() {
            gload::set_exhaust_damage(damage);
            return;
        }

        for (&body, &vehicle) in body_to_vehicle {
            if !ptr_ok(body, OFF_BODY_PHYS_OBJ + 8) {
                continue;
            }
            let Some(b) = Body::read(read_usize_at(body + OFF_BODY_PHYS_OBJ)) else { continue };
            let com = v3_f64(b.rb + OFF_RB_COM);
            let hit = exposure(&jets, com, b.rb, Target::Body { vehicle, mass: b.mass });
            b.push(&hit, 35.0, physics_scene, apply_force);
        }

        for d in ring(scene + gload::OFF_SCENE_CHARACTERS, 1 << 16).unwrap_or_default() {
            let Some((id, player)) = gload::player_data(d) else { continue };
            let Some(location) = gload::player_location(player) else { continue };
            let hit = match location {
                PlayerLocation::Seated { body, rb, at } => {
                    let Some(&vehicle) = body_to_vehicle.get(&body) else { continue };
                    exposure(&jets, at, rb, Target::Seated(vehicle))
                }
                PlayerLocation::OnFoot { capsule } => {
                    let Some(b) = Body::read(capsule) else { continue };
                    let Some(pos) = b.capsule_pos() else { continue };
                    let hit = exposure(&jets, pos, b.rb, Target::OnFoot);
                    b.push(&hit, 85.0, physics_scene, apply_force);
                    hit
                }
            };
            if hit.damage > 0.5 {
                damage.insert(id, hit.damage as f32);
            }
        }
        gload::set_exhaust_damage(damage);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modjet::catalog::SizeClass;

    fn nozzle() -> NozzleVisual {
        NozzleVisual {
            rb: 17,
            world_pos: v3(10.0, -5.0, 3.0),
            exhaust_dir: v3(0.0, 0.0, 2.0),
            thrust_n: 80_000.0,
            radius_m: 0.5,
            egt_c: 700.0,
            ..Default::default()
        }
    }

    fn body(mass: f64) -> Target {
        Target::Body { vehicle: 2, mass }
    }

    #[test]
    fn rated_core_rps() {
        assert_eq!(SizeClass::Small.max_core_rps(), 220.0);
        assert_eq!(SizeClass::Compact.max_core_rps(), 185.0);
        assert_eq!(SizeClass::Medium.max_core_rps(), 150.0);
        assert_eq!(SizeClass::Large.max_core_rps(), 100.0);
        assert_eq!(SizeClass::Huge.max_core_rps(), 75.0);
        assert_eq!(SizeClass::Wide.max_core_rps(), 60.0);
        assert_eq!(SizeClass::Jumbo.max_core_rps(), 50.0);
        assert_eq!(SizeClass::Mega.max_core_rps(), 42.0);
    }

    #[test]
    fn thrust_budget_includes_player_lift() {
        for dir in [v3(0.0, 0.0, 2.0), v3(0.0, 1.0, 0.0), v3(1.0, 1.0, 1.0)] {
            let n = NozzleVisual { exhaust_dir: dir, ..nozzle() };
            let jets = [Jet::new(n, 1).unwrap()];
            let pos = n.world_pos + dir.norm() * 0.2;
            for target in [body(1e6), Target::OnFoot] {
                let f = exposure(&jets, pos, 23, target).force;
                assert!(f.len() <= n.thrust_n as f64);
                assert!(f.dot(dir.norm()) > 0.95 * n.thrust_n as f64);
            }
        }
        let n = nozzle();
        let jets = [Jet::new(n, 1).unwrap()];
        let pos = n.world_pos + v3(0.0, 0.0, 0.2);
        let hit = exposure(&jets, pos, 23, Target::OnFoot);
        assert!((hit.force.y / hit.force.z - 0.25).abs() < 1e-10);
        assert_eq!(hit.lever, V3::ZERO);
        assert_eq!(exposure(&jets, pos, 23, body(500.0)).force.y, 0.0);
    }

    #[test]
    fn finite_cone_and_decay() {
        let n = nozzle();
        let jets = [Jet::new(n, 1).unwrap()];
        let at = |x, z| exposure(&jets, n.world_pos + v3(x, 0.0, z), 23, Target::OnFoot);
        for (x, z) in [(0.0, -1.0), (0.0, 0.0), (0.0, 0.15), (1.1, 2.0), (0.0, 50.0), (0.0, 100.0)] {
            let hit = at(x, z);
            assert_eq!(hit.force, V3::ZERO);
            assert_eq!(hit.damage, 0.0);
        }
        let near = at(0.0, 2.0);
        let far = at(0.0, 8.0);
        let edge = at(0.6, 2.0);
        assert!(near.force.len() > far.force.len() && far.force.len() > 0.0);
        assert!(near.force.len() > edge.force.len() && edge.force.len() > 0.0);
        assert!(near.damage > far.damage && near.damage > edge.damage);
        assert!(at(0.0, 49.0).force.len() < 0.05 * at(0.0, 37.5).force.len());
        let center = jets[0].sample(n.world_pos + v3(0.0, 0.0, 2.0)).unwrap();
        let half = jets[0].sample(n.world_pos + v3(0.78 * 1.35 / 2.0, 0.0, 2.0)).unwrap();
        assert!((center.1 - 80_000.0 / (PI * 0.78_f64.powi(2))).abs() < 1e-8);
        assert!((half.1 / center.1 - 0.25).abs() < 1e-10);
    }

    #[test]
    fn inactive_and_invalid_nozzles_do_not_blast() {
        for n in [
            NozzleVisual { thrust_n: 200.0, egt_c: 120.0, ..nozzle() },
            NozzleVisual { thrust_n: f32::NAN, ..nozzle() },
            NozzleVisual { world_pos: v3(f64::INFINITY, 0.0, 0.0), ..nozzle() },
            NozzleVisual { exhaust_dir: V3::ZERO, ..nozzle() },
            NozzleVisual { exhaust_dir: v3(0.0, f64::NAN, 1.0), ..nozzle() },
        ] {
            assert!(Jet::new(n, 1).is_none());
        }
    }

    #[test]
    fn heat_and_pressure_thresholds_and_caps() {
        assert_eq!(damage_hps(80.0, 1200.0), 0.0);
        assert_eq!(damage_hps(89.0, 1200.0), 1.0);
        assert_eq!(damage_hps(20.0, 1380.0), 1.0);
        assert_eq!(damage_hps(2000.0, 0.0), 120.0);
        assert_eq!(damage_hps(20.0, 100_000.0), 35.0);
        assert_eq!(damage_hps(2000.0, 100_000.0), 155.0);
        let hit = |thrust_n, egt_c, ab_frac, z| {
            let n = NozzleVisual { thrust_n, egt_c, ab_frac, ..nozzle() };
            exposure(&[Jet::new(n, 1).unwrap()], n.world_pos + v3(0.0, 0.0, z), 23, Target::OnFoot)
        };
        let idle = hit(500.0, 300.0, 0.0, 0.5);
        let mil = hit(50_000.0, 700.0, 0.0, 0.5);
        let ab = hit(80_000.0, 1200.0, 1.0, 0.5);
        assert!((15.0..25.0).contains(&idle.damage));
        assert!((55.0..65.0).contains(&(mil.damage - 35.0)));
        assert!((100.0..=120.0).contains(&(ab.damage - 35.0)));
        assert!(hit(80_000.0, 1200.0, 1.0, 6.0).damage > hit(80_000.0, 1200.0, 0.0, 6.0).damage);
        let hot = hit(0.0, 300.0, 0.0, 0.5);
        assert_eq!(hot.force, V3::ZERO);
        assert_eq!(hot.damage, idle.damage);
    }

    #[test]
    fn self_exclusion_seated_protection_and_multiple_jets() {
        let n = nozzle();
        let jets = [Jet::new(n, 1).unwrap(), Jet::new(n, 3).unwrap()];
        let pos = n.world_pos + v3(0.0, 0.0, 1.0);
        assert_eq!(exposure(&jets[..1], pos, 23, Target::Body { vehicle: 1, mass: 100.0 }).force, V3::ZERO);
        assert_eq!(exposure(&jets, pos, n.rb, body(100.0)).force, V3::ZERO);
        assert_eq!(exposure(&jets[..1], pos, 23, Target::Seated(1)).damage, 0.0);
        let seated = exposure(&jets, pos, 23, Target::Seated(1));
        assert_eq!(seated.force, V3::ZERO);
        assert!(seated.damage > 0.0);
        let free = exposure(&jets, pos, 23, Target::OnFoot);
        assert_eq!(free.damage, 2.0 * seated.damage);
        assert_eq!(free.force, exposure(&jets[..1], pos, 23, Target::OnFoot).force * 2.0);
    }

    #[test]
    fn vehicle_lever_points_to_axis_and_is_bounded() {
        let n = nozzle();
        let jets = [Jet::new(n, 1).unwrap()];
        let hit = exposure(&jets, n.world_pos + v3(2.0, 0.0, 15.0), 23, body(500.0));
        assert!(hit.force.z > 0.0);
        assert!((hit.lever - v3(-1.5, 0.0, 0.0)).len() < 1e-10);
        let capped = limited(v3(0.0, 0.0, 10_000.0), 10.0 * 35.0);
        assert!((349.99..=350.0).contains(&capped.len()));
    }
}
