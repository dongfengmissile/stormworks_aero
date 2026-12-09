//! Weather sampling, surface raycasts, and ground effect.

use std::collections::HashSet;
#[cfg(feature = "logging")]
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;

#[cfg(feature = "logging")]
use crate::logging::log_line;
use crate::math::{v3, V3};
use crate::memory::{read_u32_at, read_usize_at};
use crate::offsets::*;
use crate::physics::model::{LiveBody, Model};

pub(crate) type Raycast = unsafe extern "system" fn(usize, *const f64, *mut f64, *mut usize, i32, i32) -> u8;
pub(crate) type WaterHeight = unsafe extern "system" fn(usize, *const f64) -> f32;
pub(crate) static RAYCAST: OnceLock<Raycast> = OnceLock::new();
pub(crate) static WATER_HEIGHT: OnceLock<WaterHeight> = OnceLock::new();
pub(crate) type WeatherSample = unsafe extern "system" fn(usize, *mut f32, *const f64, u8);
pub(crate) static WEATHER_SAMPLE: OnceLock<WeatherSample> = OnceLock::new();

/// Fog and rain (0..1) at `p`, as the game's humidity and rain sensors read them.
pub(super) unsafe fn weather_at(c_scene: usize, p: V3) -> (f64, f64) {
    let grid = c_scene + OFF_SCENE_WEATHER;
    let Some(sample) = WEATHER_SAMPLE.get() else { return (0.0, 0.0) };
    if read_u32_at(grid + 4) >> 16 < 2 {
        return (0.0, 0.0); // grid not built yet
    }
    let mut out = [0f32; 8];
    sample(grid, out.as_mut_ptr(), [p.x, p.y, p.z].as_ptr(), 1);
    let ok = |v: f32| if v.is_finite() { v as f64 } else { 0.0 };
    (ok(out[2]), ok(out[1]))
}

/// Height of world point `p` above whatever is below it (ground, buildings, water) within `max` metres,
/// ignoring the vehicle's own bodies (`own` physics objects). None = nothing that close.
unsafe fn height_above_surface(physics_scene: usize, c_scene: usize, p: V3, max: f64, own: &dyn Fn(usize, V3) -> bool) -> Option<f64> {
    let mut top: Option<f64> = None;
    if let Some(ray) = RAYCAST.get() {
        let mut from = p;
        for _ in 0..8 {
            let r = [from.x, from.y, from.z, from.x, p.y - max, from.z];
            let (mut hit, mut obj) = ([0f64; 3], 0usize);
            if from.y <= p.y - max || ray(physics_scene, r.as_ptr(), hit.as_mut_ptr(), &mut obj, 0x7F, 0xFF) == 0 {
                break;
            }
            if own(obj, v3(hit[0], hit[1], hit[2])) {
                from = v3(hit[0], hit[1] - 0.05, hit[2]); // our own landing gear or fuselage: look past it
                continue;
            }
            top = Some(hit[1]);
            break;
        }
    }
    if let Some(water) = WATER_HEIGHT.get() {
        let w = water(c_scene + OFF_SCENE_WATER_FIELD, [p.x, p.y, p.z].as_ptr()) as f64;
        if w.is_finite() && p.y - w < max {
            top = Some(top.map_or(w, |t| t.max(w)));
        }
    }
    top.map(|t| (p.y - t).max(0.0))
}

/// Ground-effect factor φ per panel (vertical surfaces get none); empty when the vehicle is well clear.
pub(super) unsafe fn ground_factors(physics_scene: usize, c_scene: usize, m: &Model, lbs: &[LiveBody], main: usize, bodies: &[usize]) -> (Vec<f64>, Option<f64>) {
    let span = m.b_ref;
    if span <= 0.0 || RAYCAST.get().is_none() {
        return (Vec::new(), None);
    }
    // Our own bodies, and anything inside our voxel box (wheels and other parts with their own colliders).
    let objs: HashSet<usize> = bodies.iter().map(|&b| read_usize_at(b + OFF_BODY_PHYS_OBJ)).collect();
    // Box in grid metres (cell c spans c ± 0.5; one empty padding cell all round). Its floor is the bottom
    // face of the lowest block, so a runway touching the wheels is ground, not us.
    let (lo, hi) = (
        v3(m.grid.min[0] as f64, (m.grid.min[1] + 1) as f64 - 0.5, m.grid.min[2] as f64) * 0.25 + v3(0.0, 0.02, 0.0),
        v3((m.grid.min[0] + m.grid.dims[0] as i32) as f64, (m.grid.min[1] + m.grid.dims[1] as i32) as f64, (m.grid.min[2] + m.grid.dims[2] as i32) as f64)
            * 0.25,
    );
    let mb = &lbs[main];
    let own = |obj: usize, hit: V3| {
        let g = mb.world_to_grid(hit);
        objs.contains(&obj) || (g.x > lo.x && g.x < hi.x && g.y > lo.y && g.y < hi.y && g.z > lo.z && g.z < hi.z)
    };
    let max = 1.5 * span; // φ > 0.99 above
    if height_above_surface(physics_scene, c_scene, lbs[main].to_world(m.com), max + 5.0, &own).is_none() {
        return (Vec::new(), None);
    }
    let mut lowest: Option<f64> = None;
    let phis: Vec<f64> = m
        .panels
        .iter()
        .map(|p| {
            let lb = &lbs[m.panel_body(p).min(lbs.len() - 1)];
            let Some(h) = height_above_surface(physics_scene, c_scene, lb.to_world(p.centroid), max, &own) else {
                return 1.0;
            };
            let level = lb.dir_to_world(p.n).y.abs(); // a fin standing upright feels none
            if level > 0.7 {
                lowest = Some(lowest.map_or(h, |l: f64| l.min(h)));
            }
            1.0 - (1.0 - crate::physics::model::ground_effect(h, span)) * level
        })
        .collect();
    #[cfg(feature = "logging")]
    {
        static LAST: AtomicU64 = AtomicU64::new(0);
        let now = crate::game::editor::now_ms();
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) > 10_000 {
            LAST.store(now, Ordering::Relaxed);
            let min_phi = phis.iter().copied().fold(1.0, f64::min);
            log_line(&format!(
                "ground effect: lowest level panel {:?} m above the surface (span {span:.1} m), strongest induced-drag factor {min_phi:.2}",
                lowest.map(|h| (h * 100.0).round() / 100.0)
            ));
        }
    }
    (phis, lowest)
}
