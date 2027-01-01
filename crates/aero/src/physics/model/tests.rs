use super::*;

#[test]
fn turboshaft_flow_falls_with_altitude_and_gains_with_speed() {
    let sl = turboshaft_flow_lapse(0.0, 0.0);
    assert!((sl - 1.0).abs() < 1e-9, "{sl}");
    let (km3, km5) = (turboshaft_flow_lapse(0.0, 3000.0), turboshaft_flow_lapse(0.0, 5000.0));
    assert!(km3 > 0.6 && km3 < 0.8 && km5 > 0.45 && km5 < km3, "{km3} {km5}");
    let fast = turboshaft_flow_lapse(0.2, 0.0);
    assert!(fast > 1.0 && fast < 1.05, "{fast}");
    assert!(jet_thrust_lapse(0.2, 0.0) < 1.0);
}

#[test]
fn a_joint_turned_round_keeps_the_relative_pose() {
    use crate::pose::body_poses;
    let l = JointLink { comp: 0, half: 1, parent: 0, child: 1, point: v3(1.0, 2.0, 0.5), axis: v3(0.0, 0.6, 0.8), sign: 1.0, slide: false, travel: (-3.0, 3.0), free: false, settle: v3(0.0, 0.1, 0.0) };
    for slide in [false, true] {
        let l = JointLink { slide, ..l.clone() };
        let r = turned_round(&l);
        let a = body_poses(&[l.clone()], 2, &|_, _| 0.7);
        let b = body_poses(&[r], 2, &|_, _| -0.7);
        // Turned round, body 0 moves by the inverse of body 1's move.
        let p = v3(0.3, -0.2, 1.1);
        assert!((a[1].apply(b[0].apply(p)) - p).len() < 1e-9, "{slide}");
    }
}

/// Unknown definitions use a unit voxel, so this fixture also runs without an installation.
fn test_airframe(mut des: Designations) -> Model {
    let (mut lib, _) = crate::defs::test_library();
    let wing = (-12..12).flat_map(|x| (0..8).map(move |z| [x, 0, z]));
    let tail = (-4..4).flat_map(|x| (-12..-9).map(move |z| [x, 0, z]));
    let fin = (2..7).flat_map(|y| (-12..-9).map(move |z| [0, y, z]));
    let comps: Vec<_> = wing.chain(tail).chain(fin).map(|pos| Comp {
        def: "test_unit_voxel".into(), pos, rot: crate::vehicle::IDENTITY, body: 0, mirror: 0, prop: None, size: None, wheel_size: None, power: None,
    }).collect();
    des.wings.extend(comps.iter().map(|c| c.pos));
    Model::build(comps, &mut lib, &des)
}

#[test]
fn wing_wake_reduces_tail_incidence_and_pitch_stiffness() {
    let mut m = test_airframe(Designations::default());
    m.com.x = 1.4;
    let tail: Vec<_> = m.panels.iter().enumerate().filter(|(_, p)| p.centroid.x < 0.0 && p.n.z.abs() > 0.9).map(|(i, _)| i).collect();
    assert_eq!(tail.len(), 2);
    let response = |m: &Model| {
        let c = Cond { mach: 0.2, alpha: 0.05, ..Default::default() };
        let flow = WingFlow { mach: c.mach, rho: 1.225, re_per_m: 4.6e6 };
        let v = v3(c.alpha.cos(), 0.0, c.alpha.sin()) * 68.0;
        let f = panel_forces(&m.panels, &flow, &|_, _| v, &m.fresh_stall(), &mut m.fresh_stall());
        assert!((f[tail[0]].cl.abs() - f[tail[1]].cl.abs()).abs() < 1e-8);
        let cm = |alpha| m.eval(&Cond { alpha, ..c }, &mut m.fresh_stall()).cm;
        (f[tail[0]].cl.abs(), (cm(c.alpha) - cm(-c.alpha)) / (2.0 * c.alpha))
    };
    let (wake_cl, wake_cm) = response(&m);
    for p in &mut m.panels {
        p.wake.clear();
    }
    let (free_cl, free_cm) = response(&m);
    let gradient = 1.0 - wake_cl / free_cl;
    assert!((0.2..0.65).contains(&gradient), "downwash gradient {gradient}");
    assert!(free_cm < wake_cm && wake_cm < 0.0, "Cmα {free_cm} → {wake_cm}");
}

#[test]
fn spinning_in_still_air_has_opposing_roll_torque() {
    let m = test_airframe(Designations::default());
    let mut lb = LiveBody {
        origin: aero_to_grid(m.com), rot: [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)],
        trans: V3::ZERO, com: V3::ZERO, vel: V3::ZERO, omega: V3::ZERO, wind: V3::ZERO,
    };
    lb.omega = lb.axial_to_world(v3(2.0, 0.0, 0.0));
    let loads = m.live_forces(&[lb], 0, &mut m.fresh_stall(), &[], &[], &[]);
    let torque = loads.iter().fold(V3::ZERO, |t, f| t + f.at.cross(f.force) + f.torque);
    assert!(torque.dot(lb.omega) < -1.0, "spin torque {torque:?}");
}

#[test]
fn longitudinal_trim_balances_lift_and_pitch_or_flags_fallback() {
    let mut m = test_airframe(Designations { default_foil: 2, ..Default::default() });
    m.com.x = 1.2;
    let mach = 0.22;
    let at = atmosphere(0.0);
    m.mass = 0.3 * 0.5 * at.rho * (mach * at.a).powi(2) * m.s_ref / G;
    let fallback = m.stability(mach, 0.0, 0.0);
    assert!(!fallback.trim_note.is_empty() && fallback.pitch == 0.0);
    for p in m.panels.iter_mut().filter(|p| p.centroid.x < 0.0 && p.n.z.abs() > 0.9) {
        p.role = Role::Pitch;
        p.ctrl_sign = p.camber_sign;
    }
    let s = m.stability(mach, 0.0, 0.0);
    assert!(s.trim_note.is_empty() && s.pitch.abs() > 1e-3, "trim {s:?}");
    let c = m.eval(&Cond { mach, alpha: s.alpha, pitch: s.pitch, ..Default::default() }, &mut m.fresh_stall());
    assert!((c.cl - s.cl_req).abs() < 1e-6 && c.cm.abs() < 1e-6);
}

#[test]
fn lateral_inertia_uses_the_stored_tensor_sign() {
    let s = Stability { u0: 100.0, lb: 1.0, inertia: [2.0, 1.0, 3.0, 0.0, 0.0, 0.5], ..Default::default() };
    let (_, samples) = s.simulate(true, [0.1, 0.0, 0.0, 0.0], 0.002, 0.001);
    let [_, roll, yaw, _] = samples[1];
    assert!(roll > 0.0 && (yaw / roll + 0.5 / 3.0).abs() < 1e-9);
}

#[test]
fn cambered_live_forces_match_analysis_at_every_attitude() {
    let m = test_airframe(Designations { default_foil: 1, ..Default::default() });
    let c = Cond { alpha: 0.06, beta: 0.04, rates: [0.07, -0.02, 0.03], mach: 0.3, alt: 2000.0, ..Default::default() };
    let at = atmosphere(c.alt);
    let speed = c.mach * at.a;
    let (sa, ca) = c.alpha.sin_cos();
    let (sb, cb) = c.beta.sin_cos();
    let (xw, yw, zw) = (v3(ca * cb, sb, sa * cb), v3(-ca * sb, cb, -sa * sb), v3(-sa, 0.0, ca));
    let expected = m.eval(&c, &mut m.fresh_stall());
    assert!(expected.cl > 0.2 && expected.cd > 0.0 && expected.cm.abs() > 1e-4);
    let qs = 0.5 * at.rho * speed.powi(2) * m.s_ref;
    let force = (yw * expected.cy - xw * expected.cd - zw * expected.cl) * qs;
    let moment = v3(expected.croll * m.b_ref, expected.cm * m.mac_ref, expected.cn * m.b_ref) * qs;
    let [x, y, z] = [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)];
    for (pitch, roll) in [(0.0_f64, 0.0_f64), (45.0, 0.0), (0.0, 45.0), (0.0, 180.0), (-37.0, 69.0)] {
        for heading in 0..360 {
            let rot = [x, y, z].map(|v| {
                let v = game_axis_angle(v, z, roll.to_radians());
                let v = game_axis_angle(v, x, pitch.to_radians());
                game_axis_angle(v, y, (heading as f64).to_radians())
            });
            let com = v3(10.0, c.alt, -20.0);
            let mut lb = LiveBody { origin: aero_to_grid(m.com), rot, trans: com, com, vel: V3::ZERO, omega: V3::ZERO, wind: V3::ZERO };
            lb.vel = lb.dir_to_world(xw * speed);
            lb.omega = lb.axial_to_world(v3(c.rates[0], c.rates[1], c.rates[2]));
            let (mut f, mut t) = (V3::ZERO, V3::ZERO);
            for load in m.live_forces(&[lb], 0, &mut m.fresh_stall(), &[], &[], &[]) {
                f += load.force;
                t += load.torque + (load.at - com).cross(load.force);
            }
            assert!((lb.dir_to_aero(f) - force).len() < 1e-8 * qs, "force at {pitch}/{roll}/{heading}");
            assert!((lb.axial_to_aero(t) - moment).len() < 1e-8 * qs, "moment at {pitch}/{roll}/{heading}");
        }
    }
}

#[test]
fn fin_sections_are_not_wing_sections() {
    let mark = crate::marks::Mark::decode("w f:fin_dogfight fd:fin_diamond3 ff:naca4415");
    assert_eq!((mark.default_foil, mark.default_fin), (None, None));
    let fin = mark.foil.unwrap();
    let mut des = Designations { default_foil: 2, default_fin: Some(1), ..Default::default() };
    assert_eq!(des.default_section(FoilKind::Fin), FIN_DEFAULT);
    des.foils.insert([0, 0, 0], fin);
    let m = test_airframe(des);
    assert!(!m.panels.is_empty() && m.panels.iter().all(|p| p.foil == 2));
    let m = test_airframe(Designations { default_foil: fin, ..Default::default() });
    assert!(m.panels.iter().all(|p| p.foil == 0));
}

#[test]
fn main_area_excludes_tail_and_fin_and_vacuum_has_no_loads() {
    let m = test_airframe(Designations::default());
    assert_eq!(m.main_wing_area, 24.0 * 8.0 * VOXEL_M.powi(2));
    assert_eq!(m.lifting_area, m.main_wing_area + (8.0 + 5.0) * 3.0 * VOXEL_M.powi(2));
    let c = m.eval(&Cond { mach: 0.7, alt: 40_001.0, alpha: 0.1, ..Default::default() }, &mut m.fresh_stall());
    assert_eq!([c.cl, c.cd, c.cy, c.cm, c.cn, c.croll, c.wing_cl, c.wing_cd, c.body_cl, c.body_cd], [0.0; 10]);
}

#[test]
fn grid_fins_lift_across_their_face() {
    // A modded grid fin rocket (lattice faces across the flow): four live planar-equivalent
    // panels of the face's area, normal across the rocket axis, with the default fin section.
    let (mut lib, _) = crate::defs::test_library();
    let name = "solid_rocket_grid_fin_small";
    if lib.get(name).is_none() {
        return;
    }
    // Rocket axis (part y) pointing forward: grid z, aero x.
    let comp = Comp { def: name.into(), pos: [0, 0, 0], rot: [1, 0, 0, 0, 0, 1, 0, -1, 0], body: 0, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    let m = Model::build(vec![comp], &mut lib, &Designations::default());
    let axis = v3(1.0, 0.0, 0.0);
    let fins: Vec<(&Panel, &FinLive)> = m.panels.iter().zip(&m.fin_live).filter_map(|(p, f)| Some((p, f.as_ref()?))).collect();
    assert_eq!(fins.len(), 4);
    // The rocket body is no wing: fin panels stay out of the cell map, the fins are their own solids.
    assert!(m.panel_of.iter().all(|&p| p == usize::MAX || m.fin_comp[p].is_none()));
    assert_eq!(m.fin_of.get(&0).map(|f| f.1), Some(true));
    for (p, f) in fins {
        assert_eq!(p.foil, crate::physics::wing::FIN_DEFAULT);
        assert!(p.n.dot(axis).abs() < 0.05 && p.u.dot(axis).abs() > 0.95, "normal {:?} chord {:?}", p.n, p.u);
        assert!((0.02..0.035).contains(&p.area), "face area {}", p.area);
        assert!(f.sign != 0.0);
    }
}

#[test]
fn joints_link_parent_and_child_bodies_parents_first() {
    let (mut lib, appdata) = crate::defs::test_library();
    for name in ["mig 27", "f4e aero", "c27j", "beaver", "puma"] {
        let Ok(text) = std::fs::read_to_string(appdata.join(format!("data/vehicles/{name}.xml"))) else {
            continue;
        };
        let comps = crate::vehicle::parse_vehicle_xml(&text);
        let links = joint_links(&comps, &mut lib);
        let bodies: HashSet<u32> = comps.iter().map(|c| c.body).collect();
        let mut placed: HashSet<usize> = (0..bodies.len()).filter(|b| !links.iter().any(|l| l.child == *b)).collect();
        for l in &links {
            assert_ne!(l.parent, l.child, "{name}");
            assert!(placed.contains(&l.parent), "{name}: body {} placed before its parent {}", l.child, l.parent);
            placed.insert(l.child);
            let c = &comps[l.comp];
            assert!((l.point - c.part_to_aero(V3::ZERO)).len() < 1.5, "{name}: joint point far from its part");
            assert!((l.axis.len() - 1.0).abs() < 1e-9);
        }
        if name == "f4e aero" {
            let half: Vec<f64> = links.iter().filter(|l| comps[l.comp].def == "m_th_half_block_offset_base").map(|l| l.settle.len()).collect();
            assert!(!half.is_empty() && half.iter().all(|s| (s - 0.125).abs() < 1e-9), "half block offsets pull half a block: {half:?}");
            assert!(links.iter().filter(|l| comps[l.comp].def != "m_th_half_block_offset_base").all(|l| l.settle.len() < 0.02), "stock joints sit as built");
        }
        if name == "mig 27" {
            // Mirrored pairs set to the same angle move mirrored: the swing wings turn opposite
            // ways about one vertical axis, the stabilators the same way about one spanwise axis.
            let turn = |b: usize| links.iter().find(|l| l.child == b).map(|l| l.axis * l.sign).unwrap();
            assert!((turn(2) + turn(3)).len() < 1e-9 && turn(2).z.abs() > 0.99, "swing wings");
            assert!((turn(4) - turn(5)).len() < 1e-9 && turn(4).y.abs() > 0.99, "stabilators");
        }
        let free = bodies.len() - links.len();
        eprintln!("{name}: {} joints, {} bodies, {free} not carried by a joint", links.len(), bodies.len());
        assert!(!links.is_empty(), "{name}: no joints found");
    }
}

#[test]
fn pistons_and_linear_tracks_slide_within_their_travel() {
    let (mut lib, _) = crate::defs::test_library();
    if lib.get("linear_base").is_none() {
        return; // no game install
    }
    let part = |def: &str, pos: [i32; 3], body: u32| Comp { def: def.into(), pos, rot: [1, 0, 0, 0, 1, 0, 0, 0, 1], body, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    // A track base with two extensions on its +z side and one on −z, and a pneumatic piston.
    let comps = vec![
        part("linear_base", [0, 0, 0], 0),
        part("linear_module", [0, 0, 1], 0),
        Comp { rot: [-1, 0, 0, 0, 1, 0, 0, 0, -1], ..part("linear_module", [0, 0, 2], 0) },
        part("linear_module", [0, 0, -1], 0),
        part("linear_module", [0, 0, 4], 0),
        part("linear_head", [0, 2, 0], 1),
        part("linear_matic_a", [10, 0, 0], 0),
        part("linear_matic_b", [10, 6, 0], 2),
    ];
    let links = joint_links(&comps, &mut lib);
    let track = links.iter().find(|l| l.child == 1).unwrap();
    assert!(track.slide && track.sign == 1.0 && (track.axis - v3(-1.0, 0.0, 0.0)).len() < 1e-9, "along part −z: {track:?}");
    assert_eq!(track.travel, (-0.5, 0.25), "the gap at z 3 ends the run");
    let piston = links.iter().find(|l| l.child == 2).unwrap();
    assert!(piston.slide && (piston.axis - v3(0.0, 0.0, -1.0)).len() < 1e-9 && piston.travel == (-0.5, 0.5), "{piston:?}");
    let offsets = HashMap::from([([0, 0, 0], 3.0), ([10, 0, 0], -0.2)]);
    let m = Model::build(comps, &mut lib, &Designations::default()).posed(&JointSettings { offsets, ..Default::default() }, &mut lib);
    assert!((m.poses[1].trans - v3(-0.25, 0.0, 0.0)).len() < 1e-9, "clamped to the track's end: {:?}", m.poses[1]);
    assert!((m.poses[2].trans - v3(0.0, 0.0, 0.2)).len() < 1e-9, "piston pulled in 0.2 m: {:?}", m.poses[2]);
}

#[test]
fn posed_swing_wings_stay_symmetric_and_move_the_centre_of_mass() {
    let (mut lib, appdata) = crate::defs::test_library();
    let Ok(text) = std::fs::read_to_string(appdata.join("data/vehicles/mig 27.xml")) else { return };
    let comps = crate::vehicle::parse_vehicle_xml(&text);
    let build = |lib: &mut Library| Model::build(comps.clone(), lib, &Designations::default());
    let flat = build(&mut lib);
    let swing: Vec<&JointLink> = flat.joints.iter().filter(|l| l.axis.z.abs() > 0.99 && flat.comps.iter().filter(|c| c.body as usize == l.child).count() > 50).collect();
    assert_eq!(swing.len(), 2, "two swing-wing pivots");
    let cond = Cond { alpha: 5f64.to_radians(), beta: 0.0, rates: [0.0; 3], mach: 0.5, alt: 1000.0, pitch: 0.0, roll: 0.0, yaw: 0.0, flap: 0.0 };
    let c0 = flat.eval(&cond, &mut flat.fresh_stall());
    for deg in [-30.0, 30.0] {
        let angles: HashMap<[i32; 3], f64> = swing.iter().map(|l| (flat.comps[l.comp].pos, deg)).collect();
        let m = build(&mut lib).posed(&JointSettings { angles, ..Default::default() }, &mut lib);
        let c = m.eval(&cond, &mut m.fresh_stall());
        eprintln!("{deg:+}°: com {:.3?} (was {:.3?}), CL {:.4} (was {:.4}), Cm {:.4} (was {:.4}), Croll {:.5} (was {:.5})", m.com, flat.com, c.cl, c0.cl, c.cm, c0.cm, c.croll, c0.croll);
        assert!((m.com.y - flat.com.y).abs() < 1e-6 && (m.com.x - flat.com.x).abs() > 1e-3, "CoM moves along, not across");
        assert!((c.cl - c0.cl).abs() > 1e-4 && (c.croll - c0.croll).abs() < 2e-4, "the lift changes, the roll does not");
    }
    assert_eq!(build(&mut lib).posed(&JointSettings::default(), &mut lib).poses.len(), 0, "unposed stays as built");
}

#[test]
fn the_sub_grid_chosen_fixed_stays_put() {
    let (mut lib, appdata) = crate::defs::test_library();
    let Ok(text) = std::fs::read_to_string(appdata.join("data/vehicles/swing wing mechanism.xml")) else { return };
    let comps = crate::vehicle::parse_vehicle_xml(&text);
    let m = Model::build(comps.clone(), &mut lib, &Designations::default());
    let link = m.joints.iter().find(|l| l.slide).expect("a sliding joint").clone();
    let offsets = HashMap::from([(m.comps[link.comp].pos, 0.25)]);
    let moved = |m: &Model| (0..m.poses.len()).filter(|&b| m.poses[b] != crate::pose::Pose::IDENTITY).collect::<Vec<_>>();
    let free = Model::build(comps.clone(), &mut lib, &Designations::default()).posed(&JointSettings { offsets: offsets.clone(), ..Default::default() }, &mut lib);
    let lowest = (0..free.poses.len()).find(|b| !moved(&free).contains(b)).unwrap();
    // Fix a part on a sub-grid that moved without a choice: that one stays, the rest move.
    let pick = moved(&free)[0];
    let fixed = std::collections::HashSet::from([m.comps.iter().find(|c| c.body as usize == pick).unwrap().pos]);
    let held = Model::build(comps, &mut lib, &Designations::default()).posed(&JointSettings { offsets, fixed, ..Default::default() }, &mut lib);
    eprintln!("moved without a choice {:?}, with body {pick} fixed {:?}", moved(&free), moved(&held));
    assert!(!moved(&held).contains(&pick) && moved(&held).contains(&lowest), "the fixed sub-grid stays, the other moves");
}

#[test]
fn vanilla_control_surfaces_deflect_live() {
    // Every vanilla control-surface panel of the saved planes reads its live angle, and the
    // mirror handling holds: mirroring along the hinge keeps the turn, across it reverses it
    // (F·R(a,θ)·F = R(F·a, det F·θ)).
    let (mut lib, appdata) = crate::defs::test_library();
    let mut checked = 0;
    for name in ["f4e", "beaver", "bf109", "ar234b2", "c27j"] {
        let Ok(text) = std::fs::read_to_string(appdata.join(format!("data/vehicles/{name}.xml"))) else {
            continue;
        };
        let m = Model::build(crate::vehicle::parse_vehicle_xml(&text), &mut lib, &Designations::default());
        for (p, f) in m.panels.iter().zip(&m.fin_live) {
            let o = m.grid.owner[p.cells[0]] as usize;
            let d = lib.get(&m.comps[o].def).unwrap();
            if !d.is_control_surface() {
                assert!(!matches!(f, Some(FinLive { src: LiveSrc::Rudder, .. })), "{name}: live non-control panel");
                continue;
            }
            let f = f.unwrap_or_else(|| panic!("{name}: control surface {} has no live angle", m.comps[o].def));
            let h = [d.hinge.x, d.hinge.y, d.hinge.z];
            let along = (0..3).find(|&k| h[k] != 0.0).unwrap();
            let c = &m.comps[o];
            let with = |bit: i32| live_sign(&Comp { mirror: c.mirror ^ bit, ..c.clone() }, p, d.hinge, true);
            assert_eq!(with(0), f.sign);
            assert_eq!(with(1 << along), f.sign, "{name}: mirror along the hinge");
            assert_eq!(with(1 << ((along + 1) % 3)), -f.sign, "{name}: mirror across the hinge");
            checked += 1;
        }
    }
    if checked > 0 {
        eprintln!("{checked} live control-surface panels");
    }
}

#[test]
fn rocket_fin_deflection_matches_the_game_rotation() {
    // Saved AIM-9: each live rocket-fin panel, deflected by sign·α, must face where the game's
    // own rotation of the fin mesh (p·M about its axis, in the part frame) puts it.
    let (mut lib, appdata) = crate::defs::test_library();
    let Ok(text) = std::fs::read_to_string(appdata.join("data/vehicles/aim9.xml")) else {
        return;
    };
    let m = Model::build(crate::vehicle::parse_vehicle_xml(&text), &mut lib, &Designations::default());
    let mut checked = 0;
    for (p, f) in m.panels.iter().zip(&m.fin_live) {
        let Some(f) = f else { continue };
        let c = &m.comps[f.comp];
        let d = lib.get(&c.def).unwrap();
        let alpha = 0.2;
        // The fin piece whose rest panel is this one (same normal and centroid).
        let fit = |rot: f64, ctrl: crate::defs::FinCtrl, piece: &[crate::defs::Tri]| {
            let tris: Vec<[V3; 3]> = piece.iter().map(|t| t.0.map(|q| c.part_to_aero(game_axis_angle(q, ctrl.axis, rot)))).collect();
            let pts: Vec<V3> = tris.iter().flatten().copied().collect();
            crate::physics::wing::plate_panel(&pts, &tris, vec![0], Role::None, m.com).unwrap()
        };
        let (piece, ctrl) = d
            .plates
            .iter()
            .filter_map(|(t, k)| Some((t, (*k)?)))
            .find(|(t, k)| f.src == LiveSrc::Rocket { a: k.a } && (fit(0.0, *k, t).centroid - p.centroid).len() < 1e-6)
            .unwrap();
        let truth = fit(alpha, ctrl, piece).n;
        let ours = |t: f64| (p.n * t.cos() + p.u * t.sin()).norm();
        let (good, bad) = (ours(f.sign * alpha).dot(truth).abs(), ours(-f.sign * alpha).dot(truth).abs());
        assert!(good > 0.999 && good > bad, "fin {checked}: ours {good} vs flipped {bad}");
        checked += 1;
    }
    assert_eq!(checked, 4, "the AIM-9's one finned rocket has 4 live fins");
}

#[test]
fn numbered_separate_wings_stay_apart_and_share_their_aerofoil() {
    // A flat slab: wing 1 across the middle (split into left and right panels at the
    // symmetry plane), wing 2 touching its tip, plain wing beyond. One aerofoil mark on
    // wing 1's left half sets its right half too.
    let (mut lib, _) = crate::defs::test_library();
    if lib.get("01_block").is_none() {
        return;
    }
    let block = |x: i32, z: i32| Comp { def: "01_block".into(), pos: [x, 0, z], rot: crate::vehicle::IDENTITY, body: 0, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    let comps: Vec<Comp> = (-12..=12).flat_map(|x| (0..8).map(move |z| block(x, z))).collect();
    let mut des = Designations::default();
    des.wings.extend(comps.iter().map(|c| c.pos));
    for c in &comps {
        match c.pos[0] {
            -8..=8 => des.splits.insert(c.pos, 1),
            9..=10 => des.splits.insert(c.pos, 2),
            _ => None,
        };
    }
    des.foils.insert([-5, 0, 3], 3);
    let m = Model::build(comps, &mut lib, &des);
    let wing_no = |j: usize| m.separate[j];
    let of = |n: u32| (0..m.panels.len()).filter(|&j| wing_no(j) == n).collect::<Vec<_>>();
    let (one, two) = (of(1), of(2));
    assert_eq!(one.len(), 2, "wing 1 split at the symmetry plane");
    assert!(one.iter().all(|&j| m.panels[j].foil == 3 && m.wing_of[j] == m.wing_of[one[0]]));
    assert!(!two.is_empty() && two.iter().all(|&j| m.wing_of[j] != m.wing_of[one[0]] && m.panels[j].foil == des.default_foil));
}

#[test]
fn role_only_sub_grid_lifts_whole_until_its_blocks_are_marked() {
    // A slab on body 1 given a pitch role on one block and no wing marks (an old vehicle):
    // all of it lifts. Once some of its blocks are marked, only those do; erasing them all
    // drops the role, so nothing of it lifts.
    let (mut lib, _) = crate::defs::test_library();
    if lib.get("01_block").is_none() {
        return;
    }
    let block = |x: i32, z: i32| Comp { def: "01_block".into(), pos: [x, 0, z], rot: crate::vehicle::IDENTITY, body: 1, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    let comps: Vec<Comp> = (0..6).flat_map(|x| (0..4).map(move |z| block(x, z))).collect();
    let mut des = Designations::default();
    des.roles.insert([0, 0, 0], Role::Pitch);
    let cells = |des: &Designations, lib: &mut Library| {
        let m = Model::build(comps.clone(), lib, des);
        assert!(m.panels.iter().all(|p| p.role == Role::Pitch));
        m.panels.iter().map(|p| p.cells.len()).sum::<usize>()
    };
    let whole = cells(&des, &mut lib);
    assert!(whole > 0, "a role-only sub-grid lifts");
    assert_eq!(bare_role_blocks(&comps, &des, &mut |d| part_kind(&mut lib, d)).len(), comps.len());
    des.wings.extend(comps.iter().filter(|c| c.pos[0] < 3).map(|c| c.pos));
    let part = cells(&des, &mut lib);
    assert!(part > 0 && part < whole, "only the marked half lifts: {part} of {whole}");
    assert!(bare_role_blocks(&comps, &des, &mut |d| part_kind(&mut lib, d)).is_empty());
    des.wings.clear();
    drop_bare_roles(&comps, &mut des, &mut |d| part_kind(&mut lib, d));
    assert!(des.roles.is_empty());
    assert_eq!(cells(&des, &mut lib), 0);
}

#[test]
fn touching_wings_get_different_colours() {
    // Two plain slabs on two bodies touching edge to edge (separate wings, as plain wings on
    // different bodies stay apart), then wings 1 and 9 touching (one colour by number alone).
    let (mut lib, _) = crate::defs::test_library();
    if lib.get("01_block").is_none() {
        return;
    }
    let block = |x: i32, z: i32, body: u32| Comp { def: "01_block".into(), pos: [x, 0, z], rot: crate::vehicle::IDENTITY, body, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    let comps: Vec<Comp> = (-12..=12).flat_map(|x| (0..8).map(move |z| block(x, z, (x >= 0) as u32))).collect();
    let mut des = Designations::default();
    des.wings.extend(comps.iter().map(|c| c.pos));
    let hues = |m: &Model| {
        let mut by_wing = std::collections::BTreeMap::new();
        for j in 0..m.panels.len() {
            by_wing.insert(m.wing_of[j], m.wing_hue[j]);
        }
        by_wing
    };
    let m = Model::build(comps.clone(), &mut lib, &des);
    let h = hues(&m);
    assert_eq!(h.len(), 2, "two plain wings, one per body: {h:?}");
    assert_ne!(h.values().next(), h.values().nth(1), "touching plain wings share a colour");
    for c in &comps {
        des.splits.insert(c.pos, if c.pos[0] < 0 { 1 } else { 9 });
    }
    let h = hues(&Model::build(comps, &mut lib, &des));
    assert_eq!(h.len(), 2);
    assert_ne!(h.values().next(), h.values().nth(1), "touching wings 1 and 9 share a colour");
}

#[test]
fn detect_marks_free_slabs_but_no_hull_and_guesses_roles() {
    let (mut lib, _) = crate::defs::test_library();
    if lib.get("01_block").is_none() {
        return;
    }
    let block = |x: i32, y: i32, z: i32| Comp { def: "01_block".into(), pos: [x, y, z], rot: crate::vehicle::IDENTITY, body: 0, mirror: 0, prop: None, size: None, wheel_size: None, power: None };
    let mut comps = Vec::new();
    // A hollow open-ended hull 5 x 5 x 30 (walls one block thick), a thin 2 x 2 tail boom,
    // a wing through the hull, a tailplane on the boom and a fin on top of it.
    for z in 0..30 {
        for (x, y) in (-2..=2).flat_map(|x| (-2..=2).map(move |y| (x, y))).filter(|(x, y): &(i32, i32)| x.abs() == 2 || y.abs() == 2) {
            comps.push(block(x, y, z));
        }
    }
    comps.extend((-20..0).flat_map(|z| [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(x, y)| block(x, y, z))));
    let wing: Vec<[i32; 3]> = (-16..=16).filter(|x: &i32| x.abs() > 2).flat_map(|x| (12..18).map(move |z| [x, 0, z])).collect();
    let tail: Vec<[i32; 3]> = (-6..=7).filter(|x| !(0..=1).contains(x)).flat_map(|x| (-19..-15).map(move |z| [x, 0, z])).collect();
    let fin: Vec<[i32; 3]> = (2..8).flat_map(|y| (-19..-15).map(move |z| [0, y, z])).collect();
    comps.extend(wing.iter().chain(&tail).chain(&fin).map(|p| block(p[0], p[1], p[2])));
    let m = Model::build(comps, &mut lib, &Designations::default());
    let d = m.detect(&Designations::default(), &mut lib);
    let want: HashSet<[i32; 3]> = wing.iter().chain(&tail).chain(&fin).copied().collect();
    let missed: Vec<&[i32; 3]> = want.difference(&d.wings).collect();
    // Nothing else but boom blocks where the tailplane and fin cross it (their centre section).
    let extra: Vec<&[i32; 3]> = d.wings.difference(&want).filter(|p| !(-19..-15).contains(&p[2])).collect();
    assert!(extra.is_empty() && missed.is_empty(), "extra {extra:?} missed {missed:?}");
    // Marks already there stay, and a second pass adds nothing.
    assert_eq!(m.detect(&d, &mut lib), d);
}

#[test]
fn step_from_motion() {
    let v = v3(100.0, -5.0, 20.0);
    let mut dt = 1.0 / 60.0;
    for _ in 0..60 {
        dt = measure_step(dt, v * 0.025, v); // the game slowed to 40 steps per game second
    }
    assert!((dt - 0.025).abs() < 1e-4);
    assert_eq!(measure_step(dt, v3(0.01, 0.0, 0.0), v3(0.5, 0.0, 0.0)), dt);
    // too slow to measure
}

#[test]
fn slipstream_tube_speeds_up_and_narrows_behind_the_disc() {
    let sl = Slipstream { hub: V3::ZERO, axis: v3(1.0, 0.0, 0.0), wake: v3(1.0, 0.0, 0.0), radius: 1.5, v0: 20.0, vi: 10.0, v_in: 0.0 };
    assert!(sl.at(v3(1.0, 0.0, 0.0)).is_none(), "ahead of the disc");
    let (near, _) = sl.at(v3(-0.01, 1.45, 0.0)).unwrap();
    let (far, rv) = sl.at(v3(-30.0, 1.0, 0.0)).unwrap();
    assert!((near - 30.0).abs() < 0.2 && (far - 40.0).abs() < 0.2 && (rv - v3(0.0, 1.0, 0.0)).len() < 1e-9, "{near} {far}");
    // Far behind the tube is R·√(30/40) = 1.30 m.
    assert!(sl.at(v3(-30.0, 1.25, 0.0)).is_some() && sl.at(v3(-30.0, 1.35, 0.0)).is_none());
    // The drawing starts at the disc, fades out by 8 radii, and never leaves the tube.
    let lines = sl.wash_lines(10.0, 0.3);
    assert!(lines.iter().all(|l| l.2 >= 0.0 && l.2 <= 1.0 && l.0.x <= 1e-9 && l.0.x >= -12.0 - 1e-9 && (l.0.y * l.0.y + l.0.z * l.0.z).sqrt() <= 1.5 + 1e-9));
    let far = lines.iter().filter(|l| l.0.x < -11.0).map(|l| l.2).fold(0.0, f32::max);
    let near = lines.iter().filter(|l| l.0.x > -1.0).map(|l| l.2).fold(0.0, f32::max);
    assert!(far < 0.01 && near > 0.2, "near {near} far {far}");
}

#[test]
fn pose_motion_recovers_velocity_and_spin() {
    // 0.02 rad about +y in 0.1 s while moving 3 m along x.
    let (c, sn) = (0.02f64.cos(), 0.02f64.sin());
    let r0 = [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)];
    let r1 = [v3(c, 0.0, -sn), v3(0.0, 1.0, 0.0), v3(sn, 0.0, c)];
    let (v, w) = pose_motion(V3::ZERO, &r0, v3(3.0, 0.0, 0.0), &r1, 0.1);
    assert!((v.x - 30.0).abs() < 1e-9 && (w.y - 0.2).abs() < 1e-3 && w.x.abs() < 1e-9 && w.z.abs() < 1e-9, "{v:?} {w:?}");
}

#[test]
fn touching_panels_form_one_wing() {
    let grid = Grid {
        min: [0, 0, 0],
        dims: [5, 1, 1],
        fill: vec![1.0; 5],
        owner: vec![0; 5],
        solids: Vec::new(),
        moving: Default::default(),
        missing: Vec::new(),
        blades: Default::default(),
    };
    let w = wing_groups(&grid, &[0, 1, usize::MAX, 2, 2], 3, &|_, _| true);
    assert_eq!(w[0], w[1]);
    assert_ne!(w[0], w[2]);
    // Panel 1 on another body (a static wingtip grid): its own wing, unless it is a control surface.
    let body = [0, 1, 0];
    let w = wing_groups(&grid, &[0, 1, usize::MAX, 2, 2], 3, &|a, b| body[a] == body[b]);
    assert_ne!(w[0], w[1]);
    let cs = [false, true, false];
    let w = wing_groups(&grid, &[0, 1, usize::MAX, 2, 2], 3, &|a, b| body[a] == body[b] || cs[a] || cs[b]);
    assert_eq!(w[0], w[1]);
}

#[test]
fn ground_effect_fades_with_height() {
    // A 12 m span at 1.2 m: induced drag about halved; at one span up it is nearly gone.
    let low = ground_effect(1.2, 12.0);
    assert!(low > 0.6 && low < 0.8, "{low}");
    assert!(ground_effect(12.0, 12.0) > 0.99);
    assert_eq!(ground_effect(0.0, 12.0), 0.0);
}

#[test]
fn atmosphere_curve() {
    assert!((atmosphere(0.0).rho - 1.225).abs() < 1e-9);
    assert!((atmosphere(10_000.0).rho - 0.3143).abs() < 0.001, "Stormworks curve at 10 km");
    assert_eq!(atmosphere(41_000.0).rho, 0.0);
    assert!((atmosphere(0.0).a - 340.3).abs() < 0.5);
}

#[test]
#[ignore = "needs a saved vehicle; set AERO_VEHICLE=<name>"]
fn inspect_vehicle_flex() {
    use std::f64::consts::PI;
    let (mut lib, appdata) = crate::defs::test_library();
    let name = std::env::var("AERO_VEHICLE").unwrap_or_default();
    let Ok(text) = std::fs::read_to_string(appdata.join(format!("data/vehicles/{name}.xml"))) else {
        return;
    };
    let (comps, raw_marks) = crate::vehicle::parse_vehicle_xml_marked(&text);
    let marks: Vec<crate::marks::Mark> = raw_marks.iter().map(|s| crate::marks::Mark::decode(s)).collect();
    let des = crate::marks::to_designations(&comps, &marks).unwrap_or_default();
    eprintln!(
        "=== {name} DES === comps={} wings={} roles={} foils={} splits={}",
        comps.len(), des.wings.len(), des.roles.len(), des.foils.len(), des.splits.len()
    );
    let m = Model::build(comps, &mut lib, &des);
    eprintln!(
        "=== {name} MODEL === mass={:.1} kg, s_ref={:.2} m2, b_ref={:.2} m, panels={}, rides={}, followers={}",
        m.mass, m.s_ref, m.b_ref, m.panels.len(), m.flex_rides.len(), m.flex_followers.len()
    );
    for (i, (p, sp)) in m.panels.iter().zip(&m.flex_specs).enumerate() {
        let b = m.panel_body(p);
        let f_h = if sp.active { (sp.k_hh / sp.m_hh).sqrt() / (2.0 * PI) } else { 0.0 };
        let f_a = if sp.active { (sp.k_aa / sp.m_aa).sqrt() / (2.0 * PI) } else { 0.0 };
        let vd = sp.divergence_speed(1.225, 3.5);
        eprintln!(
            "P{i:02} body={b:2} w={:2} role={:?} active={} b={:.2} vspan={:.2} mac={:.2} A={:.2} ar={:.2} sweep={:.2} foil={} | ea_u={:.2} ea_sw={:.2} s_root={:.2} | k_hh={:.0} k_aa={:.0} V_D={:.0} f_h={:.1}Hz f_a={:.1}Hz",
            m.wing_of[i], p.role, sp.active, p.b, sp.visual_span, p.mac, p.area, p.ar, p.tan_sweep, p.foil,
            sp.ea_u, sp.ea_sweep, sp.s_root, sp.k_hh, sp.k_aa, vd, f_h, f_a
        );
    }
}

/// A bare 4 m rotor (shaft up, `airscrew` false) or propeller on an empty 2 t airframe, and its body pose.
fn rotor_model(airscrew: bool) -> (Model, LiveBody) {
    let (mut lib, _) = crate::defs::test_library();
    let mut m = Model::build(Vec::new(), &mut lib, &Designations::default());
    m.mass = 2000.0;
    let def = crate::defs::PropDef { rotation_speed: 1.0, max_force: 8000.0, radius: 4.0, root: 0.3, chord: 0.25, ..Default::default() };
    let axis = v3(0.0, 1.0, 0.0);
    m.props.push(PropUnit { comp: 0, body: 0, hub: V3::ZERO, axis, ex: v3(1.0, 0.0, 0.0), ez: v3(0.0, 0.0, 1.0), spin: 1.0, def, width: 1.0, airscrew, tail_rotor: false, tail_style: None, hub_type: None, stiffness: 1.0, lag_damping: 1.0 });
    let lb = LiveBody { origin: V3::ZERO, rot: [v3(1.0, 0.0, 0.0), axis, v3(0.0, 0.0, 1.0)], trans: v3(0.0, 100.0, 0.0), com: V3::ZERO, vel: V3::ZERO, omega: V3::ZERO, wind: V3::ZERO };
    (m, lb)
}

/// A bare 4 m rotor on an empty 2 t airframe at 5 rev/s with fixed inflow, and its world shaft axis.
fn lone_rotor(s: PropLive) -> (PropOut, V3) {
    let (m, lb) = rotor_model(false);
    (m.prop_live(0, &lb, &s, 5.0, false), lb.dir_to_world(m.props[0].axis))
}

/// The rotor's world shaft and a world direction across it, for flying edgewise.
fn shaft_and_across(m: &Model, lb: &LiveBody) -> (V3, V3) {
    let up = lb.dir_to_world(m.props[0].axis).norm();
    (up, up.cross(if up.y.abs() < 0.9 { v3(0.0, 1.0, 0.0) } else { v3(1.0, 0.0, 0.0) }).norm())
}

#[test]
fn propeller_slipstream_is_the_straight_rankine_froude_tube() {
    let (m, mut lb) = rotor_model(true);
    let (up, fwd) = shaft_and_across(&m, &lb);
    let side = up.cross(fwd);
    lb.vel = fwd * 30.0 + up * 20.0;
    // Propellers ignore the disc tilt and the in-plane flow: the tube runs straight back.
    let sl = m.slipstream(0, &lb, &rotor_state(2, 2, 0b11, 0.0), 10.0, Some(fwd * 0.1)).unwrap();
    assert!(sl.v_in == 0.0 && sl.wake == sl.axis && (sl.axis - up).len() < 1e-12 && (sl.v0 - 20.0).abs() < 1e-9, "{sl:?}");
    // Speed v0 + vi·(1 + x/√(x² + R²)), radius R·√((v0 + vi)/speed), x straight behind the disc.
    for x in [0.0, 0.5, 2.0, 10.0, 100.0] {
        let speed = sl.v0 + sl.vi * (1.0 + x / (x * x + sl.radius * sl.radius).sqrt());
        let tube = sl.radius * ((sl.v0 + sl.vi) / speed).sqrt();
        assert_eq!(sl.section(x), (speed, tube));
        let inside = sl.hub - up * (x + 1e-6) + side * (0.99 * tube);
        let (at_speed, rv) = sl.at(inside).unwrap();
        assert!((at_speed - speed).abs() < 1e-4 && rv.dot(up).abs() < 1e-9 && sl.at(inside + side * (0.02 * tube)).is_none(), "{x}");
    }
}

#[test]
fn hovering_rotor_washes_straight_down() {
    let (m, lb) = rotor_model(false);
    let (up, fwd) = shaft_and_across(&m, &lb);
    let sl = m.slipstream(0, &lb, &rotor_state(2, 2, 0b11, 0.0), 8.0, None).unwrap();
    assert!(sl.v_in < 1e-9 && (sl.wake - up).len() < 1e-9 && (sl.axis - up).len() < 1e-9 && sl.v0 == 0.0, "{sl:?}");
    // A panel half a radius out and a radius below the disc meets the wash; `live_forces` adds its
    // speed along +axis to the panel's motion through the air: the air comes down on it.
    let r = sl.radius;
    let (speed, rv) = sl.at(sl.hub + fwd * (0.5 * r) - up * r).unwrap();
    assert!(speed > sl.vi && speed < 2.0 * sl.vi && (rv - fwd * (0.5 * r)).len() < 1e-9, "{speed}");
    assert!(sl.at(sl.hub + fwd * (0.5 * r) + up * 0.1).is_none(), "above the disc");
    assert!(sl.at(sl.hub + fwd * (1.1 * r) - up * r).is_none(), "outside the contracted tube");
}

#[test]
fn forward_flight_skews_the_rotor_wake_aft_over_the_tail() {
    let (m, mut lb) = rotor_model(false);
    let (up, fwd) = shaft_and_across(&m, &lb);
    let s = rotor_state(2, 2, 0b11, 0.0);
    let r = m.slipstream(0, &lb, &s, 8.0, None).unwrap().radius;
    // A tailplane 1.3 R aft and 0.2 R below the disc.
    let tail = |sl: &Slipstream| sl.at(sl.hub - fwd * (1.3 * r) - up * (0.2 * r));
    // Level flight at `v` m/s with induced speed `vi`, which falls as the rotor speeds up.
    let mut fly = |v: f64, vi: f64| {
        lb.vel = fwd * v;
        m.slipstream(0, &lb, &s, vi, None).unwrap()
    };
    let hover = fly(0.0, 8.0);
    assert!(tail(&hover).is_none(), "hover: the wash falls ahead of the tail");
    let slow = fly(15.0, 6.0);
    let skew = slow.wake.dot(slow.axis).acos();
    assert!((slow.v_in - 15.0).abs() < 1e-9 && (skew - (15.0f64 / 6.0).atan()).abs() < 1e-9, "{skew}");
    // Downstream (−wake) is aft and down.
    assert!(slow.wake.dot(fwd) > 0.0 && slow.wake.dot(up) > 0.0, "{:?}", slow.wake);
    let (speed, _) = tail(&slow).expect("transition: the wake sweeps over the tail");
    assert!(speed > slow.vi, "{speed}");
    assert!(tail(&fly(60.0, 2.0)).is_none(), "cruise: the wake streams back clear of the tail");
    // The disc tilted back (forward flight's flapback) tilts the wash with it.
    lb.vel = V3::ZERO;
    let tilted = m.slipstream(0, &lb, &s, 8.0, Some(fwd * 0.1)).unwrap();
    assert!(tilted.axis.dot(fwd) < 0.0 && (tilted.wake - tilted.axis).len() < 1e-9, "{:?}", tilted.axis);
}

#[test]
fn negative_collective_reverses_the_slipstream_upward_and_skews_aft() {
    let (m, mut lb) = rotor_model(false);
    let (up, fwd) = shaft_and_across(&m, &lb);
    let s = rotor_state(2, 2, 0b11, 0.0);
    // Negative inflow (negative collective): thrust points down (-up), wash blows up (+up).
    let sl = m.slipstream(0, &lb, &s, -8.0, None).unwrap();
    assert!((sl.axis + up).len() < 1e-9 && (sl.wake + up).len() < 1e-9 && (sl.vi - 8.0).abs() < 1e-9, "{sl:?}");
    let r = sl.radius;
    let (speed, _) = sl.at(sl.hub + fwd * (0.5 * r) + up * r).expect("above the disc is now downstream");
    assert!(speed > sl.vi && speed < 2.0 * sl.vi, "{speed}");
    assert!(sl.at(sl.hub + fwd * (0.5 * r) - up * r).is_none(), "below the disc is now upstream");
    // In forward flight, the upward wash skews aft (−wake has +up and −fwd).
    lb.vel = fwd * 15.0;
    let fwd_neg = m.slipstream(0, &lb, &s, -6.0, None).unwrap();
    assert!((-fwd_neg.wake).dot(up) > 0.0 && (-fwd_neg.wake).dot(fwd) < 0.0, "{:?}", fwd_neg.wake);
    // Reverse-pitch propeller: thrust points aft (−up), wash blows forward (+up).
    let (pm, plb) = rotor_model(true);
    let (p_up, _) = shaft_and_across(&pm, &plb);
    let rev = pm.slipstream(0, &plb, &s, -10.0, None).unwrap();
    assert!((rev.axis + p_up).len() < 1e-9 && (rev.wake + p_up).len() < 1e-9 && (rev.vi - 10.0).abs() < 1e-9, "{rev:?}");
    assert!(rev.at(rev.hub + p_up * rev.radius).is_some() && rev.at(rev.hub - p_up * rev.radius).is_none());
}

fn rotor_state(blades: u32, total_blades: u32, active_mask: u32, angle: f64) -> PropLive {
    PropLive { w: 5.0, pitch: 0.5, blades, total_blades, active_mask, angle, length: 0.5, ..Default::default() }
}

#[test]
fn a_lost_blade_halves_thrust_and_whirls_the_hub() {
    let (two, axis) = lone_rotor(rotor_state(2, 2, 0b11, 0.0));
    let (one, _) = lone_rotor(rotor_state(1, 2, 0b01, 0.0));
    let ratio = one.thrust / two.thrust;
    assert!(two.thrust > 0.0 && (0.4..0.6).contains(&ratio), "{} {}", one.thrust, two.thrust);
    // The remaining blade pulls the hub its way and lifts on its side; half a turn on, the other way.
    let (half, _) = lone_rotor(rotor_state(1, 2, 0b01, std::f64::consts::PI));
    let (f0, fpi) = (one.force.reject(axis), half.force.reject(axis));
    let (m0, mpi) = (one.moment.reject(axis), half.moment.reject(axis));
    assert!(f0.len() > 1000.0 && f0.dot(fpi) < -0.9 * f0.len() * fpi.len(), "{f0:?} {fpi:?}");
    assert!(m0.len() > 100.0 && m0.dot(mpi) < -0.9 * m0.len() * mpi.len(), "{m0:?} {mpi:?}");
    // The lifting side's moment is not about the shaft.
    assert!((one.axial - axis * one.axial.dot(axis)).len() < 1e-9);
}

#[test]
fn balanced_rotors_have_no_imbalance() {
    // Intact, and a 4-blade rotor missing two opposite blades: the same as with no imbalance term.
    for (s, plain) in [(rotor_state(2, 2, 0b11, 0.3), rotor_state(2, 0, 0, 0.3)), (rotor_state(2, 4, 0b0101, 0.3), rotor_state(2, 0, 0, 0.3))] {
        let (a, _) = lone_rotor(s);
        let (b, _) = lone_rotor(plain);
        assert!((a.force - b.force).len() < 1e-9 && (a.moment - b.moment).len() < 1e-9, "{:?} {:?}", a.force, a.moment);
    }
}
