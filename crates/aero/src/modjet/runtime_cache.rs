use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};

use super::sim::EngineState;

/// Cached topology for one live vehicle, including all its sub-bodies.
#[derive(Default)]
pub(super) struct VehicleCache {
    pub marks_gen: u64,
    pub vehicle_id: u32,
    /// All three vectors use the body indices in the engine assemblies.
    pub body_ptrs: Vec<usize>,
    pub body_counts: Vec<u32>,
    pub body_rbs: Vec<usize>,
    /// Discovery also sees parts that don't belong to any assembled engine.
    pub known_comps: HashSet<usize>,
    pub comp_to_engine: HashMap<usize, u64>,
    pub seen_ms: u64,
}

impl VehicleCache {
    pub fn recently_seen(&self, now: u64) -> bool {
        now.saturating_sub(self.seen_ms) <= 5000
    }

    /// Return the expected rigid body only if the cached topology still applies.
    pub fn cached_rb(&self, body: usize, count: u32, comp: usize, marks_gen: u64, live_vid: u32) -> Option<usize> {
        if self.marks_gen != marks_gen || !self.known_comps.contains(&comp)
            || (live_vid != 0 && self.vehicle_id != 0 && self.vehicle_id != live_vid)
        {
            return None;
        }
        let i = self.body_ptrs.iter().position(|&b| b == body)?;
        if self.body_counts.get(i) != Some(&count) {
            return None;
        }
        self.body_rbs.get(i).copied()
    }
}

static ANY_ON_FIRE: AtomicBool = AtomicBool::new(false);
static ANY_DAMAGED: AtomicBool = AtomicBool::new(false);

pub fn any_engine_on_fire() -> bool {
    ANY_ON_FIRE.load(Ordering::Relaxed)
}

pub fn any_engine_damaged() -> bool {
    ANY_DAMAGED.load(Ordering::Relaxed)
}

/// Writers hold the runtime lock. Readers only use these hints to skip irrelevant events.
pub(super) fn refresh_damage_flags<'a>(states: impl Iterator<Item = &'a EngineState>) {
    let mut burning = false;
    let mut repairable = false;
    for state in states {
        burning |= state.burning();
        repairable |= state.repairable();
        if burning && repairable {
            break;
        }
    }
    ANY_ON_FIRE.store(burning, Ordering::Relaxed);
    ANY_DAMAGED.store(repairable, Ordering::Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_disconnected_parts_do_not_trigger_rediscovery() {
        let vc = VehicleCache {
            vehicle_id: 7, marks_gen: 12, body_ptrs: vec![10, 20], body_counts: vec![4, 1],
            body_rbs: vec![30, 40], known_comps: HashSet::from([1, 2]),
            comp_to_engine: HashMap::from([(1, 5)]), seen_ms: 0,
        };
        assert!(vc.recently_seen(5000));
        assert!(!vc.recently_seen(5001));
        assert!(!vc.comp_to_engine.contains_key(&2));
        assert_eq!(vc.cached_rb(20, 1, 2, 12, 7), Some(40));
        assert_eq!(vc.cached_rb(20, 1, 3, 12, 7), None);
        assert_eq!(vc.cached_rb(20, 2, 2, 12, 7), None);
        assert_eq!(vc.cached_rb(20, 1, 2, 13, 7), None);
        assert_eq!(vc.cached_rb(20, 1, 2, 12, 8), None);
    }

    #[test]
    fn any_engine_on_fire_and_any_engine_damaged_track_live_engines() {
        let mut a = EngineState::default();
        let mut b = EngineState::default();
        refresh_damage_flags([&a, &b].into_iter());
        assert!(!any_engine_on_fire() && !any_engine_damaged());
        a.health = 0.95; // Weldable even before the cockpit damage warning.
        b.on_fire = true;
        b.fire_intensity = 0.3;
        refresh_damage_flags([&a, &b].into_iter());
        assert!(any_engine_on_fire() && any_engine_damaged());
        b.apply_extinguish(0.35);
        refresh_damage_flags([&a, &b].into_iter());
        assert!(!any_engine_on_fire() && any_engine_damaged());
        a.apply_repair(0.1);
        b.fire_intensity = 0.1;
        refresh_damage_flags([&a, &b].into_iter());
        assert!(any_engine_on_fire() && !any_engine_damaged());
        refresh_damage_flags(std::iter::empty());
        assert!(!any_engine_on_fire() && !any_engine_damaged());
    }
}
