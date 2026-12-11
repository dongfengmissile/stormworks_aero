use super::*;

/// A rotor like the game's large one (blade height 0.5, grips end at 0.42).
fn fit(blades: usize) -> Fit {
    Fit { height: 0.5, floor: 0.13, ceiling: 0.64, cut: 0.42, chord: 0.07, thick: 0.02, radius: 4.1, root: 0.045, blades, scale: 1.0, mounts: None, width: 1.0, pivot: 0.13, mast: 0.0, port: None }
}

/// The game's small coaxial rotor, its dummy swashplate stripped: 0.185 m between its gearbox and
/// the blades, actuators on the base's feet.
fn cramped(blades: usize) -> Fit {
    Fit { mounts: Some(Mounts { r: 0.138, y: -0.067, n: 4, phase: 0.0 }), ..cramped_rig(blades) }
}

fn cramped_rig(blades: usize) -> Fit {
    Fit { height: 0.25, floor: 0.065, ceiling: 0.375, cut: 0.4, chord: 0.07, thick: 0.021, radius: 4.17, root: 0.062, blades, scale: 1.0, mounts: None, width: 1.0, pivot: 0.13, mast: 0.0, port: None }
}

/// A part with no room at all under the hub and no mounts (the large coaxial before its dummy
/// swashplate was stripped).
fn no_room(blades: usize) -> Fit {
    Fit { height: 0.25, floor: 0.165, ceiling: 0.375, cut: 0.42, chord: 0.07, thick: 0.021, radius: 8.44, root: 0.082, blades, scale: 1.0, mounts: None, width: 1.0, pivot: 0.13, mast: 0.0, port: None }
}

/// The large coaxial rotor with its dummy swashplate stripped: actuators on the base's feet.
fn on_mounts(blades: usize) -> Fit {
    Fit { floor: 0.065, mounts: Some(Mounts { r: 0.123, y: -0.067, n: 4, phase: 0.0 }), ..no_room(blades) }
}

/// The large rotor's room with its mast tilted 20°.
fn tilted(blades: usize) -> Fit {
    Fit { mast: 0.35, pivot: 0.3, ..fit(blades) }
}

/// Links hold their length, and no joint opens, over the controls (the whole collective range,
/// full cyclic) and the disc's travel, every head, roomy or cramped.
#[test]
fn links_keep_their_length() {
    let fits: [fn(usize) -> Fit; 5] = [fit, cramped, no_room, on_mounts, tilted];
    let mut bad = Vec::new();
    for (look, f) in Look::ALL.into_iter().flat_map(|l| fits.map(|f| (l, f))) {
        let blades = if look == Look::Teetering { vec![2] } else { vec![2, 3, 4, 5, 8] };
        for n in blades {
            let kit = build(look, f(n));
            for (name, m) in &kit.meshes {
                assert!(m.tris() > 0 || *name == "swash_spider", "{look:?}: {name} has no triangles");
            }
            let mut worst: f64 = 0.0;
            for step in 0..200 {
                let s = step as f64;
                let inp = Input {
                    azimuth: 0.37 * s,
                    // The whole collective range, full cyclic; every other step a shaft turning
                    // backwards (its stops mirrored).
                    collective: crate::physics::model::drawn_pitch((0.13 * s).sin(), false, step % 2 == 1),
                    cyclic: [0.14 * (0.21 * s).cos(), 0.14 * (0.29 * s).sin()],
                    disc: unit_or([0.12 * (0.17 * s).sin(), 1.0, 0.12 * (0.23 * s).cos()], Y),
                    cone: 0.05,
                    bend: 0.01,
                    lag: 0.05,
                    lag_cyc: [0.02 * (0.31 * s).cos(), 0.0, 0.02 * (0.31 * s).sin()],
                    bar: unit_or([0.05 * (0.1 * s).cos(), 1.0, 0.05 * (0.1 * s).sin()], Y),
                };
                let (placed, check) = pose(&kit, &inp);
                assert!(placed.iter().all(|p| p.xf.t.iter().all(|x| x.is_finite())));
                worst = worst.max(check.link_error).max(check.scissors);
            }
            println!("{look:?} {n} blades, floor {}, mast {}: worst link error {:.1} mm", kit.fit.floor, kit.fit.mast, worst * 1000.0);
            // A part with no room at all (none in the game since the coaxial bases are stripped)
            // stretches its teetering head's links a little at full collective and cyclic.
            let tol = if kit.fit.floor > kit.fit.height - 0.25 * kit.fit.unit() && kit.fit.mounts.is_none() { 0.015 } else { 0.01 };
            if worst >= tol * kit.fit.unit() {
                bad.push(format!("{look:?} {n} floor {} mast {}: {:.1} mm", kit.fit.floor, kit.fit.mast, worst * 1000.0));
            }
        }
    }
    assert!(bad.is_empty(), "links apart: {bad:#?}");
}

#[test]
fn no_setting_draws_the_default_hub() {
    use crate::physics::prop::Hub;
    assert_eq!(Look::of(None, 2), Look::Hingeless);
    assert_eq!(Look::of(None, 4), Look::Hingeless);
    assert_eq!(Look::of(Some(Hub::Teetering), 2), Look::Teetering);
    assert_eq!(Look::of(Some(Hub::Teetering), 4), Look::Hinged);
    assert_eq!(Look::of(Some(Hub::Hingeless), 2), Look::Hingeless);
}

/// The game's blades: the grip boundary where the aerofoil starts is detected consistently.
#[test]
fn game_blades_find_their_aerofoil() {
    let rom = std::path::PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".local/share/Steam/steamapps/common/Stormworks/rom/meshes");
    for (name, want) in [("component_large_rotor_blade", 0.42), ("component_coaxial_rotor_small_blades", 0.40), ("component_huge_rotor_blade", 0.45), ("component_coaxial_rotor_light_blade", 0.32)] {
        let Ok(b) = std::fs::read(rom.join(format!("{name}.mesh"))) else { return };
        let m = bladebend::parse(&b).unwrap();
        let (cut, c, t) = aerofoil_start(&m).unwrap();
        println!("{name}: cut {cut:.3} chord {c:.3} thick {t:.3}");
        assert!((cut - want).abs() < 0.04, "{name}: {cut}");
    }
}


/// The modelled blades: faces wound outward, the flight model's chord and twist at 0.75 R, the
/// root inside its grip, and neighbouring roots apart.
#[test]
fn blades_fit_their_grips_and_fly_the_models_twist() {
    let sub0 = bladebend::Sub { first: 0, count: 0, flags: [0, 0], aabb: [0.0; 6], tail: Vec::new() };
    let mut bad = Vec::new();
    let rigs: [(&str, fn(usize) -> Fit); 3] = [("roomy", fit), ("cramped", cramped), ("no room", no_room)];
    for (rig, f) in rigs {
        for look in [Look::Teetering, Look::Hinged, Look::Hingeless] {
            for n in [2, 4, 8] {
                if look == Look::Teetering && n != 2 {
                    continue;
                }
                for w in [0.5, 1.0, 2.0] {
                    let chord = 0.22;
                    let kit = build(look, f(n).widened(w));
                    let (fit, g) = (kit.fit, kit.grip);
                    let m = blade::make(&kit, chord, &sub0).unwrap();
                    let s = fit.blade_scale();
                    let (sx, sw) = (fit.scale, fit.scale * fit.width);
                    let pts: Vec<V3> = m.verts.iter().map(|v| s.p(v.pos.map(|c| c as f64))).collect();
                    let nrm: Vec<V3> = m.verts.iter().map(|v| unit_or([v.normal[0] as f64 / sx, v.normal[1] as f64 / sw, v.normal[2] as f64 / sw], Y)).collect();
                    let tag = format!("{rig} {look:?} {n} w{w}");
                    let flipped = m
                        .indices
                        .chunks_exact(3)
                        .filter(|t| {
                            let p: [V3; 3] = std::array::from_fn(|k| pts[t[k] as usize]);
                            let f = cross(sub(p[1], p[0]), sub(p[2], p[0]));
                            len(f) > 1e-12 && t.iter().any(|&i| dot(f, nrm[i as usize]) <= 0.0)
                        })
                        .count();
                    if flipped > 0 {
                        bad.push(format!("{tag}: {flipped} faces wound against their normals"));
                    }
                    // The section at 0.75 R: the chord's length and angle to the grip.
                    let r75 = 0.75 * fit.radius;
                    let ring: Vec<V3> = pts.iter().copied().filter(|p| (-p[0] - r75).abs() < 1e-5).collect();
                    let (mut best, mut pair) = (0.0, (Y, Y));
                    for a in &ring {
                        for b in &ring {
                            if len(sub(*a, *b)) > best {
                                best = len(sub(*a, *b));
                                pair = if a[2] > b[2] { (*a, *b) } else { (*b, *a) };
                            }
                        }
                    }
                    // The chord runs between the middles of the blunt leading and trailing edges.
                    let c = chord * fit.scale * fit.width;
                    let u = unit_or(sub(pair.0, pair.1), Z);
                    let (hi, lo) = (dot(pair.0, u), dot(pair.1, u));
                    let mid = |near: &dyn Fn(f64) -> bool| {
                        let e: Vec<&V3> = ring.iter().filter(|p| near(dot(**p, u))).collect();
                        e.iter().fold([0.0; 3], |s, p| add(s, mul(**p, 1.0 / e.len() as f64)))
                    };
                    let (le, te) = (mid(&|t| t > hi - 0.1 * c), mid(&|t| t < lo + 0.1 * c));
                    let best = len(sub(le, te));
                    let angle = (le[1] - te[1]).atan2(le[2] - te[2]);
                    if (best - c).abs() > 0.01 * c || (angle + fit.grip_pitch()).abs() > 0.2f64.to_radians() {
                        bad.push(format!("{tag}: 0.75 R chord {best:.4} (want {c:.4}), angle {:.2}° (want {:.2}°)", angle.to_degrees(), -fit.grip_pitch().to_degrees()));
                    }
                    // In the grip: no thicker than its gap, no wider than its fork (the UH-1's
                    // blade runs on ahead of its jaws).
                    let tol = 0.002 * fit.unit();
                    for p in pts.iter().filter(|p| -p[0] <= g.x1) {
                        if p[1].abs() > g.half_t + tol || p[2] < -g.half_w - tol || (look != Look::Teetering && p[2] > g.half_w + tol) {
                            bad.push(format!("{tag}: root outside its grip at {p:?}"));
                            break;
                        }
                    }
                    // Neighbouring roots: the section narrower than the blades are apart.
                    let mut by_r: Vec<(f64, f64, f64)> = Vec::new();
                    for p in &pts {
                        let r = -p[0];
                        match by_r.iter_mut().find(|e| (e.0 - r).abs() < 1e-6) {
                            Some(e) => (e.1, e.2) = (e.1.min(p[2]), e.2.max(p[2])),
                            None => by_r.push((r, p[2], p[2])),
                        }
                    }
                    if let Some(e) = by_r.iter().find(|e| e.2 - e.1 > 0.95 * std::f64::consts::TAU * e.0 / n as f64) {
                        bad.push(format!("{tag}: {:.3} wide at r {:.3}, blades {:.3} apart", e.2 - e.1, e.0, std::f64::consts::TAU * e.0 / n as f64));
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
