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
fn custom_head_width_does_not_scale_the_bent_tip() {
    let sub0 = bladebend::Sub { first: 0, count: 0, flags: [0; 2], aabb: [0.0; 6], tail: Vec::new() };
    for look in [Look::Teetering, Look::Hinged, Look::Hingeless] {
        let fit = Fit { scale: 1.4, ..fit(2) };
        for width in [0.25, 0.5, 1.0, 1.5, 2.0] {
            let kit = build(look, fit.widened(width));
            let blade = blade::make(&kit, 0.2, &sub0).unwrap();
            let span = bladebend::span_of(&blade).unwrap();
            for bend in [-0.06, 0.1] {
                let curve = bladebend::Bend::new(span, bladebend::lift_for(span, bend));
                let (x, y, _) = curve.centre(span.root + span.len);
                let tip = kit.fit.blade_scale().p([x, y, 0.0]);
                assert!((tip[1].atan2(-tip[0]) - bend).abs() < 1e-9, "{look:?} width {width}");
            }
        }
    }
}

#[test]
fn teetering_blades_sag_from_the_grips_at_rest() {
    use crate::physics::prop::{Hub, Prop};
    let rotor = Prop { radius: 4.1, hub: 0.3, chord: 0.25, blades: 2, foil: 4, propeller: false, tail_rotor: false, delta3: 0.0, hub_type: Some(Hub::Teetering), stiffness: 1.0 };
    let cone = rotor.coning(0.0, 0.0, 9.81);
    let bend = rotor.bend_of(cone);
    let kit = build(Look::Teetering, fit(2));
    let (placed, _) = pose(&kit, &Input { cone, bend, ..Input::default() });
    assert!((cone.to_degrees() - 1.0).abs() < 1e-9);
    for p in placed.iter().filter(|p| matches!(p.piece, Piece::Blade(_))) {
        let grip = p.xf.d([-1.0, 0.0, 0.0])[1].asin();
        assert!((p.bend.to_degrees() + 1.5).abs() < 1e-9 && (p.bend - bend).abs() < 1e-9);
        assert!((grip + p.bend - cone).abs() < 1e-9);
    }
}

#[test]
fn hingeless_cyclic_flexes_the_root_not_the_whole_span() {
    let fit = fit(4);
    let kit = build(Look::Hingeless, fit);
    for tilt in [-0.29_f64, 0.29] {
        let inp = Input { disc: [tilt.sin(), tilt.cos(), 0.0], cone: 0.04, bend: 0.04, ..Input::default() };
        let (placed, _) = pose(&kit, &inp);
        let b = placed.iter().find(|p| p.piece == Piece::Blade(0)).unwrap();
        assert_eq!(b.bend, inp.cone);
        let tip = b.xf.p([-fit.radius, 0.0, 0.0]);
        assert!(((tip[1] - fit.height).atan2(-tip[0]) - tilt).abs() < 1e-9);
    }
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
                    let pts: Vec<V3> = m.verts.iter().map(|v| s.p(v.pos.map(|c| c as f64))).collect();
                    let nrm: Vec<V3> = m.verts.iter().map(|v| v.normal.map(f64::from)).collect();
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

/// The vanilla Aircraft Propeller: blade height 0.22, hub mesh from 0.132, blades from 0.13 to
/// 1.552 at scale 1.
fn prop_fit(blades: usize) -> Fit {
    Fit { height: 0.22, floor: 0.132, ceiling: 0.382, cut: 0.13, chord: 0.3, thick: 0.05, radius: 1.552, root: 0.13, blades, scale: 1.0, mounts: None, width: 1.0, pivot: 0.132, mast: 0.0, port: None }
}

/// With the shader patched a spiral spinner is two whole layers, one per colour, whose normals
/// carry the layer and the place along the spinner; the band rule splits every point between them.
#[test]
fn layered_spiral_spinner_carries_layer_and_place() {
    use crate::marks::{PropStyle, SpinnerPaint};
    use crate::rotor::spiralshader::{in_band, normal_len};
    let style = PropStyle { paint: SpinnerPaint::Spiral, ..Default::default() };
    let fit = prop_fit(3);
    let mut meshes = Vec::new();
    propeller::build_with(&fit, style, true, &mut meshes);
    let get = |n: &str| &meshes.iter().find(|m| m.0 == n).unwrap().1;
    let (main, accent) = (get("prop_spinner"), get("prop_spinner_accent"));
    assert_eq!(main.pos, accent.pos, "the same surface twice");
    let top = main.pos.iter().map(|p| p[1]).fold(f32::MIN, f32::max) as f64;
    let y0 = main.pos.iter().map(|p| p[1]).fold(f32::MAX, f32::min) as f64;
    for (m, acc, col) in [(main, false, propeller::PAINT_1), (accent, true, propeller::PAINT_2)] {
        assert!(m.col.iter().all(|&c| c == col));
        for (p, n) in m.pos.iter().zip(&m.nrm) {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() as f64;
            let t = (p[1] as f64 - y0) / (top - y0);
            assert!((len - normal_len(acc, t)).abs() < 1e-4, "{len} at t {t}");
        }
    }
    // Unpatched: one per-face painted spinner and an empty accent layer.
    let mut meshes = Vec::new();
    propeller::build_with(&fit, style, false, &mut meshes);
    assert!(meshes.iter().find(|m| m.0 == "prop_spinner_accent").unwrap().1.pos.is_empty());
    assert!(in_band(0.0, 0.0) != in_band(0.5, 0.0));
}

/// Every propeller style builds; the blades keep the game blade's chord at 0.75 R; the spinner's
/// paint shows only where a pattern puts it.
#[test]
fn propeller_kits_build_every_style() {
    use crate::marks::{BladeShape, PropStyle, SpinnerPaint, SpinnerShape};
    let sub0 = bladebend::Sub { first: 0, count: 0, flags: [0; 2], aabb: [0.0; 6], tail: Vec::new() };
    for &blade in BladeShape::ALL {
        for &spinner in SpinnerShape::ALL {
            for &paint in SpinnerPaint::ALL {
                let style = PropStyle { blade, spinner, paint, ..Default::default() };
                let kit = build(Look::Propeller(style), prop_fit(3));
                let b = blade::make(&kit, 0.3, &sub0).unwrap_or_else(|| panic!("{style:?}: no blade"));
                let (c, _) = section(&b, 0.75 * 1.552).unwrap();
                assert!((c - 0.3).abs() < 0.01, "{blade:?}: chord {c} at 0.75 R");
                let spin = &kit.meshes.iter().find(|m| m.0 == "prop_spinner").unwrap().1;
                let accent = propeller::PAINT_2;
                let painted = spin.col.iter().filter(|&&c| c == accent).count();
                assert_eq!(painted == 0, paint == SpinnerPaint::Plain, "{style:?}: {painted} accent vertices");
                let (lo, hi) = spin.bounds();
                // Compact (the default): the nose from the hub's base, the head moved back.
                assert!((lo[1] - 0.132).abs() < 1e-6 || spinner == SpinnerShape::PassThrough, "spinner starts at the hub's base");
                // An octagon, its flats facing x and z, the default 1 block across them.
                assert!((hi[0] - lo[0] - 0.25).abs() < 1e-6 && (hi[2] - lo[2] - 0.25).abs() < 1e-6, "{style:?}: {lo:?} {hi:?}");
                let mut corners: Vec<i64> = spin.pos.iter().filter(|p| (p[1] as f64 - lo[1] as f64).abs() < 1e-6 && p[0].hypot(p[2]) > 1e-3).map(|p| (p[2].atan2(p[0]).to_degrees() * 10.0).round() as i64).collect();
                corners.sort();
                corners.dedup();
                assert_eq!(corners.len(), 8, "{style:?}: {corners:?}");
                if spinner == SpinnerShape::PassThrough {
                    assert!(hi[1] < 0.375 && hi[1] > 0.37, "flat top just under the front connection: {}", hi[1]);
                }
                let (placed, _) = pose(&kit, &Input { collective: 0.4, ..Input::default() });
                assert_eq!(placed.iter().filter(|p| matches!(p.piece, Piece::Blade(_))).count(), 3);
            }
        }
    }
}

#[test]
fn spinner_fits_a_chamfered_fuselage() {
    use crate::marks::PropStyle;
    // 3 blocks: flats on the block sides, corners cut by one block at 45° (|x| + |z| <= 2 blocks).
    let kit = build(Look::Propeller(PropStyle { spinner_size: 3, ..Default::default() }), prop_fit(3));
    let spin = &kit.meshes.iter().find(|m| m.0 == "prop_spinner").unwrap().1;
    let (lo, hi) = spin.bounds();
    assert!((hi[0] - lo[0] - 0.75).abs() < 1e-6 && (hi[2] - lo[2] - 0.75).abs() < 1e-6, "{lo:?} {hi:?}");
    assert!(spin.pos.iter().all(|p| p[0].abs() + p[2].abs() <= 0.5 + 1e-6), "corners past the chamfer");
    assert!(spin.pos.iter().any(|p| (p[0].abs() + p[2].abs() - 0.5).abs() < 1e-6), "corners short of the chamfer");
}

#[test]
fn compact_moves_the_head_back_a_block() {
    use crate::marks::{PropStyle, SpinnerMount};
    let fit = prop_fit(3);
    let info = |mount, spinner_size| {
        let kit = build(Look::Propeller(PropStyle { mount, spinner_size, ..Default::default() }), fit.clone());
        let (pose, _) = pose(&kit, &Input::default());
        let spinner = kit.meshes.iter().position(|m| m.0 == "prop_spinner").unwrap();
        let p = pose.iter().find(|p| matches!(p.piece, Piece::Mesh(i) if i == spinner)).unwrap();
        let blade = pose.iter().find(|p| matches!(p.piece, Piece::Blade(0))).unwrap();
        let (lo, hi) = kit.meshes[spinner].1.bounds();
        (lo[1] as f64 + p.xf.t[1], hi[1] as f64 + p.xf.t[1], blade.xf.t[1])
    };
    let ((full_lo, _, full_blade), (compact_lo, compact_hi, compact_blade)) =
        (info(SpinnerMount::Full, 1), info(SpinnerMount::Compact, 1));
    assert!((full_lo + 0.125).abs() < 1e-6 && (compact_lo + 0.125).abs() < 1e-6, "both from the back face: {full_lo} {compact_lo}");
    assert!((full_blade - fit.height).abs() < 1e-9, "{full_blade}");
    assert!(compact_blade > fit.height - 0.257 && compact_blade > compact_lo && compact_blade < compact_hi,
        "compact blade centered inside spinner: lo={compact_lo} blade={compact_blade} hi={compact_hi}");
    let (_, _, c2) = info(SpinnerMount::Compact, 2);
    let (_, _, c3) = info(SpinnerMount::Compact, 3);
    assert!(c3 > c2 && c2 > compact_blade, "larger spinner moves blades outward: {compact_blade} {c2} {c3}");
}

#[test]
fn rays_meet_triangles_from_either_side() {
    let t = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
    let (d, u, v) = m::ray_triangle([0.25, 0.5, 2.0], [0.0, 0.0, -1.0], t).unwrap();
    assert!((d - 2.0).abs() < 1e-12 && (u - 0.25).abs() < 1e-12 && (v - 0.5).abs() < 1e-12);
    assert!(m::ray_triangle([0.25, 0.5, -2.0], [0.0, 0.0, 1.0], t).is_some(), "back side");
    assert!(m::ray_triangle([0.75, 0.75, 2.0], [0.0, 0.0, -1.0], t).is_none(), "outside");
    assert!(m::ray_triangle([0.25, 0.5, 2.0], [0.0, 0.0, 1.0], t).is_none(), "behind the origin");
}

/// A tail rotor on a one-block base.
fn tail_fit(blades: usize) -> Fit {
    Fit { height: 0.32, floor: 0.125, ceiling: 0.5, cut: 0.15, chord: 0.06, thick: 0.012, radius: 1.2, root: 0.05, blades, scale: 1.0, mounts: None, width: 1.0, pivot: 0.125, mast: 0.0, port: None }
}

/// Every tail head builds and poses over its collective range, flapping and on a canted mast:
/// its links hold their length, the unflapped blades sit at the collective, its blades build.
#[test]
fn tail_heads_build_and_hold_their_links() {
    use crate::marks::TailStyle;
    let sub0 = bladebend::Sub { first: 0, count: 0, flags: [0; 2], aabb: [0.0; 6], tail: Vec::new() };
    for &style in TailStyle::ALL {
        for n in [2, 3, 4, 6] {
            for mast in [0.0, 25f64.to_radians()] {
                let kit = build(Look::Tail(style), Fit { mast, ..tail_fit(n) });
                for (name, m) in &kit.meshes {
                    assert!(m.tris() > 0, "{style:?}: {name} has no triangles");
                    assert!(m.pos.iter().flatten().all(|x| x.is_finite()), "{style:?}: {name} not finite");
                }
                let b = blade::make(&kit, 0.06, &sub0).unwrap_or_else(|| panic!("{style:?}: no blade"));
                assert!(!b.indices.is_empty() && b.verts.iter().all(|v| v.pos.iter().all(|x| x.is_finite())));
                let want = style.locked_blades().map_or(n, |b| b as usize);
                let up = kit.fit.lean(mast).d(Y);
                for deg in [-25.0, 0.0, 25.0] {
                    let collective = f64::to_radians(deg);
                    for disc in [Y, unit_or([0.1, 1.0, -0.06], Y)] {
                        for step in 0..12 {
                            let inp = Input { azimuth: 0.53 * step as f64, collective, disc, cone: if disc == Y { 0.0 } else { 0.03 }, ..Input::default() };
                            let (placed, check) = pose(&kit, &inp);
                            let tag = format!("{style:?} {n} blades, mast {mast:.2}, collective {deg}°");
                            assert!(placed.iter().all(|p| p.xf.t.iter().all(|x| x.is_finite())), "{tag}");
                            assert!(check.link_error < 0.015, "{tag}: link error {}", check.link_error);
                            let blades: Vec<_> = placed.iter().filter(|p| matches!(p.piece, Piece::Blade(_))).collect();
                            assert_eq!(blades.len(), want, "{tag}");
                            assert!(blades.iter().all(|p| p.turns));
                            if disc == Y {
                                for p in blades {
                                    let pitch = dot(unit_or(p.xf.d(Z), Z), up).asin();
                                    // The scissor's lower tier hangs on longer links from the same spider: a
                                    // little off at full pitch.
                                    let tol = if style == TailStyle::Scissor { 0.5f64.to_radians() } else { 1e-4 };
                                    assert!((pitch - collective).abs() < tol, "{tag}: blade at {:.3}°", pitch.to_degrees());
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// At full cant either way, every tail head's shaft foot sinks well into the base, its raised
/// edge too, on a base whose top is level with the lean's pivot or above it.
#[test]
fn tail_shaft_reaches_into_the_base_at_full_cant() {
    use crate::marks::TailStyle;
    let (lo, hi) = crate::marks::TAIL_CANT_RANGE;
    for &style in TailStyle::ALL {
        for base in [tail_fit(2), Fit { floor: 0.236, pivot: 0.211, ..tail_fit(2) }] {
            for deg in [lo as f64, hi as f64] {
                let fit = Fit { mast: deg.to_radians(), ..base };
                let kit = build(Look::Tail(style), fit);
                let shaft = kit.meshes.iter().position(|m| m.0 == "tail_shaft").unwrap();
                let m = &kit.meshes[shaft].1;
                let foot = m.bounds().0[1];
                let (placed, _) = pose(&kit, &Input::default());
                let xf = placed.iter().find(|p| matches!(p.piece, Piece::Mesh(i) if i == shaft)).unwrap().xf;
                let raised = m.pos.iter().filter(|p| (p[1] as f64 - foot).abs() < 1e-6).map(|p| xf.p(p.map(|c| c as f64))[1]).fold(f64::MIN, f64::max);
                assert!(raised < fit.floor - 0.25 * fit.unit(), "{style:?} at {deg}°, floor {}: foot's raised edge at {raised:.4}", fit.floor);
            }
        }
    }
}
