use super::*;
use super::hulls::{box_margin, box_solid, cut_at, cut_plane, records, Cell, CORE, MARGIN};
use crate::joints::JointLink;
use crate::math::{v3, V3};
use crate::pose::{body_poses, Pose};
use crate::shape::{voxel_solid, Solid};
use std::f64::consts::FRAC_PI_2;

fn hinge(parent: usize, child: usize, point: V3, axis: V3) -> JointLink {
    JointLink { comp: 0, half: 0, parent, child, point, axis, sign: 1.0, slide: false, travel: (-3.0, 3.0), free: false, settle: V3::ZERO }
}

/// A voxel's collision core (`hulls`) in grid units, centred on aero point `p`.
fn cube(p: V3) -> Solid {
    let o = v3(p.y / 0.25, -p.z / 0.25, p.x / 0.25);
    let k = 1.0 - 2.0 * CORE / 0.25;
    voxel_solid(None).into_iter().map(|f| f.into_iter().map(|q| q * k + o).collect()).collect()
}

#[test]
#[ignore = "needs the user's saved vehicles"]
fn dump_named_vehicle() {
    let (mut lib, appdata) = crate::defs::test_library();
    let name = std::env::var("MECH_VEHICLE").unwrap_or_default();
    let Ok(text) = std::fs::read_to_string(appdata.join(format!("data/vehicles/{name}.xml"))) else { return };
    let comps = crate::vehicle::parse_vehicle_xml(&text);
    let r = Report::new(&comps, &mut lib, &crate::marks::Designations::default(), false);
    for j in &r.tree {
        println!("tree {} {} -> {} free {} slide {} travel {:?}", comps[j.comp].def, j.parent, j.child, j.free, j.slide, j.travel);
    }
    for (a, (j, m)) in r.all.iter().zip(&r.mobility).enumerate() {
        println!("all {a}: {} {} -> {} slide {} free {} travel {:?} axis {:?} point {:?} settle {:?} {m:?}", comps[j.comp].def, j.parent, j.child, j.slide, j.free, j.travel, j.axis, j.point, j.settle);
    }
    println!("mech_of {:?} dof {:?}", r.mech_of, r.dof);
    let mut st = Settler::default();
    let target: Vec<f64> = r.tree.iter().map(|j| if j.free { 0.0 } else { 1.5 }).collect();
    let out = st.frame(&r, &target);
    println!("driven to 86°: {:?} deg, stuck {:?}", out.iter().map(|v| (v.to_degrees() * 10.0).round() / 10.0).collect::<Vec<_>>(), st.stuck);
}

#[test]
#[ignore = "needs the user's saved vehicle"]
fn piston_crankshaft_follows_the_rod() {
    let (mut lib, appdata) = crate::defs::test_library();
    let Ok(text) = std::fs::read_to_string(appdata.join("data/vehicles/piston crankshaft.xml")) else { return };
    let comps = crate::vehicle::parse_vehicle_xml(&text);
    let r = Report::new(&comps, &mut lib, &crate::marks::Designations::default(), false);
    for j in &r.tree {
        println!("{} -> {} free {} sign {}", j.parent, j.child, j.free, j.sign);
    }
    for (a, (j, m)) in r.all.iter().zip(&r.mobility).enumerate() {
        println!("all {a}: {} {} -> {} slide {} free {} travel {:?} axis {:?} point {:?} {m:?}", comps[j.comp].def, j.parent, j.child, j.slide, j.free, j.travel, j.axis, j.point);
    }
    // The rod's top pivot: the piston's parent half, on the piston body.
    let top = r.all.iter().find(|j| r.tree.iter().all(|t| t.comp != j.comp) || r.tree.iter().any(|t| t.comp == j.comp && t.parent != j.parent)).unwrap();
    let mut st = Settler::default();
    let crank: Vec<f64> = r.tree.iter().map(|j| if j.free { 0.0 } else { 1.0 }).collect();
    let s = st.frame(&r, &crank);
    let p = body_poses(&r.tree, r.n_bodies, &|i, _| s[i]);
    let (on_piston, on_rod) = (p[top.parent].apply(top.point), p[top.child].apply(top.point - top.settle));
    println!("pin on piston {on_piston:?}, on rod {on_rod:?}, as built {:?}", top.point);
    assert!((on_piston - on_rod).len() < 1e-6);
    assert!((on_rod - top.point).len() > 0.05, "the rod's top moved with the crank");
}

#[test]
#[ignore]
fn m8a1_collides_as_spawned() {
    let (mut lib, appdata) = crate::defs::test_library();
    let Ok(text) = std::fs::read_to_string(appdata.join("data/vehicles/m8a1.xml")) else { return };
    let comps = crate::vehicle::parse_vehicle_xml(&text);
    let r = Report::new(&comps, &mut lib, &crate::marks::Designations::default(), false);
    // The game's slope table and the one the aero model infers from the stock blocks agree.
    for id in 1..=41 {
        let (g, a) = (cut_plane(id, &crate::vehicle::IDENTITY, &crate::vehicle::IDENTITY).unwrap(), lib.shapes.plane(id).unwrap());
        assert!((g.n.norm() - a.n.norm()).len() < 1e-9 && (g.d / g.n.len() - a.d / a.n.len()).abs() < 1e-9, "id {id}");
    }
    // The mantlet, a one-voxel part stretched in the file (`r="0,2,0,-2,0,0,0,-1,1"`), is one
    // unit cell, whose core is 0.166 m.
    let mantlet = comps.iter().position(|c| c.def == "solid_rocket_small" && c.pos == [-1, -5, -4]).unwrap();
    let (lo, hi) = r.hulls.iter().find(|h| h.comp as usize == mantlet).unwrap().bounds();
    assert!(((hi - lo).len() - 0.166 * 3f64.sqrt()).abs() < 1e-9);
    // The user's "Turret" (turret +360° over 10 s, gun +10° in the first second): the gun's
    // barrel (10 voxels) meets a wedge of the hull's deck at about 4.2 s.
    let value = |t: f64| {
        let mut s = r.settings.clone();
        s[1] = r.tree[1].sign * crate::pose::seq_value(0.0, &[[0.0, 10.0, 360.0]], t, None).to_radians();
        s[2] = r.tree[2].sign * crate::pose::seq_value(0.0, &[[0.0, 1.0, 10.0]], t, None).to_radians();
        s
    };
    let mut st = Settler::default();
    let stop = (1..=300).map(|k| k as f64 / 30.0).find(|&t| {
        st.frame(&r, &value(t));
        st.stop.is_some()
    });
    let (a, b) = st.hit.unwrap();
    println!("turret stops at {stop:?} s: {} hits {}", comps[a as usize].def, comps[b as usize].def);
    assert!(stop.is_some_and(|t| (4.1..4.4).contains(&t)) && comps[a as usize].def == "gun_m" && comps[b as usize].body == 0);
    // The gun down: the mantlet first touches the turret top's 1:2 wedge tips at 60° (where the
    // user sees it stop in game) and is 5 cm in at about 77°.
    let s = sweep(&r.tree, 2, &r.settings, r.n_bodies, &r.hulls);
    let deg = (s.down.to * r.tree[2].sign).to_degrees();
    println!("gun stops at {deg:.1}° on {:?}", s.down.hit.map(|c| (&comps[c.moving as usize].def, &comps[c.other as usize].def)));
    assert!((-78.0..-75.0).contains(&deg));
}

#[test]
fn loops_found_by_joint() {
    // Swing wing: fuselage 0, cylinder 1, rod 2, wing 3, in a loop; a door 4 on the fuselage; two
    // hinges side by side on 5.
    let e = [(0, 1), (1, 2), (2, 3), (3, 0), (0, 4), (0, 5), (5, 0)];
    assert_eq!(on_loops(&e), vec![true, true, true, true, false, true, true]);
}

/// A plain voxel's collision piece centred on aero point `p`, as `hulls` builds a one-cell box
/// record: core and sharp outer box.
fn block(comp: u32, body: usize, p: V3) -> Hull {
    let o = v3(p.y / 0.25, -p.z / 0.25, p.x / 0.25);
    let h = 0.5 - 0.002 / 0.25;
    Hull::from_solid(comp, body, &cube(p)).with_outer(&box_solid(o - v3(h, h, h), o + v3(h, h, h)), box_margin(0.123))
}

#[test]
fn rounded_depth_across_corners() {
    // Two hulls side by side diagonally: their cores' nearest features are parallel edges
    // (x and y apart), then corners (x, y and z), so the depth is the margins less the true
    // distance, not the per-face gap.
    let a = Hull::from_solid(0, 0, &cube(V3::ZERO));
    let gap = 0.2 - 2.0 * (0.125 - CORE);
    for (off, n) in [(v3(0.2, 0.2, 0.0), 2.0f64), (v3(0.2, 0.2, 0.2), 3.0)] {
        let d = a.depth(&Hull::from_solid(1, 1, &cube(off)), -1.0);
        assert!((d - (2.0 * MARGIN - gap * n.sqrt())).abs() < 1e-6, "{n}: {d}");
    }
}

#[test]
fn rubbing_inside_a_loop() {
    // A block turning beside a block on the fixed body, held by two hinges in line (a loop):
    // like a pivot head turning beside a block. The sharp corners go in 4.7 cm at 45°.
    let z = v3(0.0, 0.0, 1.0);
    let tree = vec![JointLink { travel: (-1.6, 1.6), ..hinge(0, 1, V3::ZERO, z) }];
    let links = [tree.clone(), vec![JointLink { comp: 1, free: true, ..tree[0].clone() }]].concat();
    let hulls = vec![block(10, 0, V3::ZERO), block(11, 1, v3(0.25, 0.0, 0.0))];
    let rubs = loop_rubs(&tree, &links, 2, &[0.0], &hulls, &[true, false], 0, &[0, 1]);
    assert_eq!(rubs.len(), 1, "{rubs:?}");
    let r = rubs[0];
    assert!((r.part, r.on) == (11, 10) && !r.hit && (0.045..0.049).contains(&r.depth) && (0.7..0.86).contains(&r.at.abs()), "{r:?}");
    // Two hulls, rounded by 4 cm, go in only 3 cm: under the warning.
    let round = vec![Hull::from_solid(10, 0, &cube(V3::ZERO)), Hull::from_solid(11, 1, &cube(v3(0.25, 0.0, 0.0)))];
    assert!(loop_rubs(&tree, &links, 2, &[0.0], &round, &[true, false], 0, &[0, 1]).is_empty());
    // The pivot's own other half counts the same (the game does not skip it).
    let halves = [tree.clone(), vec![JointLink { comp: 10, half: 11, free: true, ..tree[0].clone() }]].concat();
    assert_eq!(loop_rubs(&tree, &halves, 2, &[0.0], &hulls, &[true, false], 0, &[0, 1]).len(), 1);
    // A block in the way: the loop drives the part 5 cm into it (a hit), and the rub past it is
    // not reached.
    let hulls = [hulls, vec![block(12, 0, v3(0.25, 0.25, 0.0))]].concat();
    let rubs = loop_rubs(&tree, &links, 2, &[0.0], &hulls, &[true, false], 0, &[0, 1]);
    assert!(rubs.iter().any(|r| r.hit && (r.part, r.on) == (11, 12) && r.at > 0.0), "{rubs:?}");
    assert!(rubs.iter().filter(|r| !r.hit).all(|r| r.at < 0.0), "{rubs:?}");
    // Under 4 cm is left out: a block 1.6 cm into a fixed one, slid along it.
    let x = v3(1.0, 0.0, 0.0);
    let tree = vec![JointLink { slide: true, travel: (-0.1, 0.1), ..hinge(0, 1, V3::ZERO, x) }];
    let links = [tree.clone(), vec![JointLink { comp: 1, free: true, ..tree[0].clone() }]].concat();
    let hulls = vec![block(10, 0, V3::ZERO), block(11, 1, v3(0.0, 0.23, 0.0))];
    assert!(loop_rubs(&tree, &links, 2, &[0.0], &hulls, &[true, false], 0, &[0, 1]).is_empty());
}

#[test]
fn records_merge_as_the_game_does() {
    // The cut cells' corners, as many as the game keeps (`0x473D00`, rub RE table).
    let counts = [6, 4, 7, 8, 6, 8, 8, 8, 6, 6, 4, 6, 6, 6, 4, 7, 4, 8, 7, 6, 4, 8, 8, 7, 4, 9, 8, 9, 10, 10, 8, 8, 7, 9, 9, 8, 7, 8, 8, 8, 7];
    for (id, &n) in (1..=41).zip(&counts) {
        let c = Cell::new(0, [0; 3], cut_at(id, &crate::vehicle::IDENTITY, &crate::vehicle::IDENTITY, [0; 3]));
        assert_eq!(c.verts.len(), n, "id {id}");
    }
    // Two cubes then a wedge (id 1) in a row: one 2x1x1 box and the wedge's own hull.
    let w = |x: i32| cut_at(1, &crate::vehicle::IDENTITY, &crate::vehicle::IDENTITY, [x, 0, 0]);
    let cells = [Cell::new(0, [0, 0, 0], None), Cell::new(1, [1, 0, 0], None), Cell::new(2, [2, 0, 0], w(2))];
    let r = records(&cells);
    assert_eq!(r.len(), 2);
    assert!(r[0].planes.is_empty() && (r[0].lo, r[0].hi) == ([0, 0, 0], [1, 0, 0]) && r[0].cells == vec![0, 1]);
    assert!(r[1].planes.len() == 1 && r[1].cells == vec![2]);
    // Wedges of one slope merge into one hull, and the cubes below their flat sides join it; a
    // missing cube under the row stops that face.
    let cells = [Cell::new(0, [0, 0, 0], w(0)), Cell::new(1, [1, 0, 0], w(1)), Cell::new(2, [0, -1, 0], None), Cell::new(3, [1, -1, 0], None)];
    let r = records(&cells);
    assert!(r.len() == 1 && r[0].cells.len() == 4, "{:?}", r.iter().map(|r| (r.lo, r.hi, r.cells.clone())).collect::<Vec<_>>());
    let r = records(&cells[..3]);
    assert_eq!(r.iter().map(|r| r.cells.clone()).collect::<Vec<_>>(), vec![vec![0, 1], vec![2]]);
    // Pieces: a cell inside a box record reaches its neighbour (no gap); the outside is 2 mm in.
    let mut lib = crate::defs::Library::new(std::path::Path::new("/nonexistent"), std::path::Path::new("/nonexistent"));
    let xml = r#"<vehicle><bodies><body><components><c d="none"><o r="1,0,0,0,1,0,0,0,1"><vp/></o></c><c d="none"><o r="1,0,0,0,1,0,0,0,1"><vp z="1"/></o></c></components></body></bodies></vehicle>"#;
    let comps = crate::vehicle::parse_vehicle_xml(xml);
    assert_eq!(comps.iter().map(|c| c.pos).collect::<Vec<_>>(), vec![[0, 0, 0], [0, 0, 1]]);
    let h = hulls(&comps, &mut lib);
    let span = |h: &Hull| h.outer.as_ref().unwrap().iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
    let (a, b) = (span(&h[0]), span(&h[1]));
    assert!((a.0 + 0.123).abs() < 1e-9 && (a.1 - 0.125).abs() < 1e-9 && (b.0 - 0.125).abs() < 1e-9 && (b.1 - 0.373).abs() < 1e-9, "{a:?} {b:?}");
}

#[test]
fn chosen_fixed_body_holds_still() {
    // A swing wing: the wing is body 0, the fuselage body 1 on a driven pivot.
    let z = v3(0.0, 0.0, 1.0);
    let all = vec![hinge(0, 1, v3(1.0, 0.0, 0.0), z)];
    let tree = crate::joints::tree_links(all.clone(), &[], &[1]);
    assert_eq!((tree[0].parent, tree[0].child), (1, 0), "grown from the fuselage");
    // An input of 0.5 (`joint_settings`: its sign times the input) turns the wing −0.5 about the fuselage.
    let p = body_poses(&tree, 2, &|_, l| l.sign * all[0].sign * 0.5);
    assert_eq!(p[1], Pose::IDENTITY);
    let wing = Pose::turn(z, v3(1.0, 0.0, 0.0), -0.5);
    assert!((p[0].apply(v3(3.0, 2.0, 0.0)) - wing.apply(v3(3.0, 2.0, 0.0))).len() < 1e-9, "the same input turns the wing the other way");
    assert!(crate::joints::welds(&tree, &[1]).is_empty());
    let (m, dof) = mobility_near(&tree, &all, 2, &[0.0]);
    assert_eq!((m, dof), (vec![Mobility::Free], vec![1]));
    // Both fixed: the pivot cannot move.
    let tree = crate::joints::tree_links(all.clone(), &[], &[0, 1]);
    let links = [all.clone(), crate::joints::welds(&tree, &[0, 1])].concat();
    assert_eq!(links.len(), 2);
    assert!(fixed_bodies(&tree, &links, 2).iter().all(|&f| f));
    let (m, _) = mobility_near(&tree, &links, 2, &[0.0]);
    assert!(matches!(m[0], Mobility::Locked { .. }), "{m:?}");
    let (s, stuck) = crate::pose::workbench_settings(&tree, &links, 2, &[0.5]);
    assert!(stuck && s[0].abs() < 0.01, "{s:?}");
}

#[test]
fn stretched_linkage_is_rigid() {
    // "2 link mechanism": links of 1 m and 0.75 m between pivots 1.75 m apart, in line.
    let x = v3(1.0, 0.0, 0.0);
    let tree = vec![hinge(0, 1, V3::ZERO, x), JointLink { comp: 1, free: true, ..hinge(0, 2, v3(0.0, 0.0, -1.75), x) }];
    let all = [tree.clone(), vec![JointLink { comp: 2, free: true, ..hinge(1, 2, v3(0.0, 0.0, -1.0), x) }]].concat();
    let (m, dof) = mobility_near(&tree, &all, 3, &[0.0; 2]);
    assert_eq!(dof, vec![0]);
    assert!(m.iter().all(|m| matches!(m, Mobility::Locked { .. })), "{m:?}");
    let (s, stuck) = crate::pose::workbench_settings(&tree, &all, 3, &[0.5, 0.0]);
    assert!(stuck && s[0].abs() < 0.01, "{s:?}");
    let (lo, hi) = crate::pose::reach(&tree, &all, 3, &[0.0; 2], 0);
    assert!(lo.abs() < 0.01 && hi.abs() < 0.01, "reach {lo} {hi}");
}

#[test]
fn piston_travel_limits_the_linkage() {
    // "2 link mechanism works": the second link carries a piston (±0.25 m) whose head is
    // pinned 0.75 m out on the first link. It reaches 1 m + 0.25 m: about 38° each way.
    let x = v3(1.0, 0.0, 0.0);
    let tree = vec![
        JointLink { travel: (-1.57, 1.57), ..hinge(0, 1, V3::ZERO, x) },
        JointLink { comp: 1, free: true, ..hinge(0, 2, v3(0.0, 0.0, -1.75), x) },
        JointLink { comp: 2, free: true, ..hinge(1, 3, v3(0.0, 0.0, -0.75), x) },
    ];
    let slide = JointLink { comp: 3, free: true, slide: true, travel: (-0.25, 0.25), ..hinge(2, 3, v3(0.0, 0.0, -1.75), v3(0.0, 0.0, -1.0)) };
    let all = [tree.clone(), vec![slide]].concat();
    assert_eq!(mobility_near(&tree, &all, 4, &[0.0; 3]).1, vec![1]);
    let reach = (((1.75f64.powi(2) + 0.75f64.powi(2) - 1.25f64.powi(2)) / (2.0 * 1.75 * 0.75)).acos()).to_degrees();
    for to in [1.5, -1.5] {
        let (s, stuck) = crate::pose::workbench_settings(&tree, &all, 4, &[to, 0.0, 0.0]);
        assert!(stuck && (s[0].abs().to_degrees() - reach).abs() < 0.5, "stops at {} not {reach}", s[0].to_degrees());
    }
    let (s, stuck) = crate::pose::workbench_settings(&tree, &all, 4, &[0.3, 0.0, 0.0]);
    assert!(!stuck && (s[0] - 0.3).abs() < 1e-12, "within reach: goes all the way");
    let (lo, hi) = crate::pose::reach(&tree, &all, 4, &[0.0; 3], 0);
    assert!((lo.to_degrees() + reach).abs() < 0.5 && (hi.to_degrees() - reach).abs() < 0.5, "reach {lo} {hi}");
}

#[test]
fn crank_slider_at_dead_centre_moves() {
    // Crank 1 m, rod 2 m, slider along x at 3 m: all in line, as built.
    let z = v3(0.0, 0.0, 1.0);
    let tree = vec![
        JointLink { comp: 1, ..hinge(0, 1, V3::ZERO, z) },
        JointLink { comp: 2, free: true, ..hinge(1, 2, v3(1.0, 0.0, 0.0), z) },
        JointLink { comp: 3, free: true, slide: true, travel: (-2.0, 2.0), ..hinge(0, 3, v3(3.0, 0.0, 0.0), v3(1.0, 0.0, 0.0)) },
    ];
    let all = [tree.clone(), vec![JointLink { comp: 4, free: true, ..hinge(2, 3, v3(3.0, 0.0, 0.0), z) }]].concat();
    let first = mobility(&all, 4, &[]);
    println!("{first:?}");
    let (m, dof) = mobility_near(&tree, &all, 4, &[0.0; 3]);
    assert!(m.iter().all(|m| *m == Mobility::Free), "{m:?}");
    assert_eq!(dof, vec![1], "crank, rod and slider: one mechanism, one degree of freedom");
    // Driven by the slider instead: from dead centre it goes in (to 1 m out), not out.
    let mut by_slide = tree.clone();
    (by_slide[0].free, by_slide[2].free) = (true, false);
    let (lo, hi) = crate::pose::reach(&by_slide, &all, 4, &[0.0; 3], 2);
    assert!((lo + 2.0).abs() < 0.05 && hi.abs() < 1e-3, "reach {lo} {hi}");
    // A triangle stays locked: no step of one joint lets the others close it.
    let tri = vec![hinge(0, 1, V3::ZERO, z), JointLink { comp: 1, ..hinge(1, 2, v3(0.0, 1.0, 0.0), z) }];
    let all = [tri.clone(), vec![JointLink { comp: 2, ..hinge(2, 0, v3(1.0, 0.0, 0.0), z) }]].concat();
    let (m, dof) = mobility_near(&tri, &all, 3, &[0.0; 2]);
    assert!(m.iter().all(|m| matches!(m, Mobility::Locked { .. })));
    assert_eq!(dof, vec![0]);
    // Two doors on the main body: two mechanisms of one each.
    let doors = vec![hinge(0, 1, V3::ZERO, z), JointLink { comp: 1, ..hinge(0, 2, v3(5.0, 0.0, 0.0), z) }];
    assert_eq!(mobility_near(&doors, &doors, 3, &[0.0; 2]).1, vec![1, 1]);
}

#[test]
fn walls_guide_a_piston_on_a_crank() {
    // Crank 0.5 m about z (driven), rod 1.25 m (free), a two-block piston on the rod's far pin
    // (free), sliding between two rows of wall blocks with faces touching.
    let z = v3(0.0, 0.0, 1.0);
    let tree = vec![
        JointLink { comp: 10, ..hinge(0, 1, V3::ZERO, z) },
        JointLink { comp: 11, free: true, ..hinge(1, 2, v3(0.5, 0.0, 0.0), z) },
        JointLink { comp: 12, free: true, ..hinge(2, 3, v3(1.75, 0.0, 0.0), z) },
    ];
    let mut hulls = vec![Hull::from_solid(0, 3, &cube(v3(1.75, 0.0, 0.0))), Hull::from_solid(1, 3, &cube(v3(2.0, 0.0, 0.0)))];
    for k in 0..7 {
        for y in [-0.25, 0.25] {
            hulls.push(Hull::from_solid(2, 0, &cube(v3(1.0 + 0.25 * k as f64, y, 0.0))));
        }
    }
    let r = Report { all: tree.clone(), links: tree.clone(), fixed: vec![true, false, false, false], tree, n_bodies: 4, wanted: vec![0.0; 3], settings: vec![0.0; 3], poses: Vec::new(), mobility: Vec::new(), mech_of: Vec::new(), dof: Vec::new(), hulls, sweeps: None, rubs: Vec::new() };
    let mut st = Settler::default();
    let s = st.frame(&r, &[FRAC_PI_2, 0.0, 0.0]);
    let p = body_poses(&r.tree, 4, &|i, _| s[i]);
    let pin = p[3].apply(v3(1.75, 0.0, 0.0));
    let x = (1.25f64.powi(2) - 0.25).sqrt();
    assert!((s[0] - FRAC_PI_2).abs() < 1e-9);
    assert!(pin.y.abs() < 0.02 && (pin.x - x).abs() < 0.02, "pin at {pin:?}, settings {s:?}");
    assert!(p[3].dir(v3(1.0, 0.0, 0.0)).x > 0.999, "the piston stays in line");
    // And back down to the start.
    let s = st.frame(&r, &[0.0, 0.0, 0.0]);
    assert!(s.iter().all(|v| v.abs() < 0.02), "{s:?}");
}

#[test]
fn swept_arm_stops_at_the_wall() {
    // An arm cube 1 m out on a pivot about aero z (down), a wall cube 1 m to the right.
    let arm = Hull::from_solid(1, 1, &cube(v3(1.0, 0.0, 0.0)));
    let wall = Hull::from_solid(0, 0, &cube(v3(0.0, 1.0, 0.0)));
    let touching = Hull::from_solid(2, 0, &cube(v3(1.0, 0.0, -0.25)));
    let tree = [JointLink { travel: (-1.5, 1.5), ..hinge(0, 1, V3::ZERO, v3(0.0, 0.0, 1.0)) }];
    let s = sweep(&tree, 0, &[0.0], 2, &[arm, wall, touching]);
    assert!(s.now.is_empty(), "face to face is not a contact: {:?}", s.now);
    assert_eq!(s.up.hit, Some(Contact { moving: 1, other: 0 }));
    // The cubes' corners meet first, about 90° less two half widths, then sink 5 cm (~3°).
    assert!((1.1..1.4).contains(&s.up.to), "{}", s.up.to.to_degrees());
    assert_eq!(s.down, Reach { to: -1.5, hit: None }, "free the other way to the end of travel");
    assert!(!s.all_round);
}

#[test]
fn picks_the_nearest_part_under_the_mouse() {
    // Camera on the aero x axis 10 m behind, looking forward (+x); clip = view·projection
    // with view mapping aero (x fwd, y right, z down) to GL (x right, y up, −z fwd).
    let view = [0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -10.0, 1.0];
    let (n, f) = (0.1, 100.0);
    let proj = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -(f + n) / (f - n), -1.0, 0.0, 0.0, -2.0 * f * n / (f - n), 0.0];
    let clip: [f64; 16] = std::array::from_fn(|k| (0..4).map(|j| view[k / 4 * 4 + j] * proj[j * 4 + k % 4]).sum());
    let near = Hull::from_solid(1, 0, &cube(v3(-2.0, 0.0, 0.0)));
    let far = Hull::from_solid(2, 0, &cube(v3(2.0, 0.0, 0.0)));
    let right = Hull::from_solid(3, 0, &cube(v3(0.0, 1.0, 0.0)));
    let hs = [far, near, right];
    assert_eq!(pick(&hs, &[], &clip, [0.0, 0.0]), Some(1), "the nearer of two in line");
    // 1 m right at 10 m: x = 0.1 in NDC (90° view).
    assert_eq!(pick(&hs, &[], &clip, [0.1, 0.0]), Some(3));
    assert_eq!(pick(&hs, &[], &clip, [0.1, 0.5]), None);
}

#[test]
fn one_pivot_moves() {
    assert_eq!(mobility(&[hinge(0, 1, V3::ZERO, v3(0.0, 0.0, 1.0))], 2, &[]), vec![Mobility::Free]);
}

#[test]
fn two_pivots_on_one_axis_move_together() {
    let z = v3(0.0, 0.0, 1.0);
    let j = [hinge(0, 1, v3(1.0, 2.0, 0.0), z), hinge(0, 1, v3(1.0, 2.0, 3.0), -z)];
    assert_eq!(mobility(&j, 2, &[]), vec![Mobility::Free; 2]);
}

#[test]
fn two_pivots_off_axis_lock_each_other() {
    let j = [hinge(0, 1, V3::ZERO, v3(0.0, 0.0, 1.0)), hinge(0, 1, V3::ZERO, v3(1.0, 0.0, 0.0)), hinge(1, 2, V3::ZERO, v3(0.0, 1.0, 0.0))];
    let m = mobility(&j, 3, &[]);
    assert_eq!(m[0], Mobility::Locked { by: vec![1] });
    assert_eq!(m[1], Mobility::Locked { by: vec![0] });
    assert_eq!(m[2], Mobility::Free, "a pivot on the locked sub-grid still turns");
    // Parallel but apart: also locked.
    let j = [hinge(0, 1, V3::ZERO, v3(0.0, 0.0, 1.0)), hinge(0, 1, v3(1.0, 0.0, 0.0), v3(0.0, 0.0, 1.0))];
    assert!(mobility(&j, 2, &[]).iter().all(|m| matches!(m, Mobility::Locked { .. })));
}

#[test]
fn four_bar_linkage_moves() {
    // Ground 0, crank 1, coupler 2, rocker 3, all pivots on parallel axes: one way to move.
    let z = v3(0.0, 0.0, 1.0);
    let j = [hinge(0, 1, v3(0.0, 0.0, 0.0), z), hinge(1, 2, v3(0.0, 1.0, 0.0), z), hinge(2, 3, v3(2.0, 1.5, 0.0), z), hinge(3, 0, v3(2.5, 0.0, 0.0), z)];
    assert_eq!(mobility(&j, 4, &[]), vec![Mobility::Free; 4]);
    // A triangle cannot move.
    let j = [hinge(0, 1, v3(0.0, 0.0, 0.0), z), hinge(1, 2, v3(0.0, 1.0, 0.0), z), hinge(2, 0, v3(1.0, 0.0, 0.0), z)];
    assert!(mobility(&j, 3, &[]).iter().all(|m| matches!(m, Mobility::Locked { by } if by.len() == 2)));
}

#[test]
#[ignore = "survey of the saved vehicles"]
fn saved_vehicles() {
    let (mut lib, appdata) = crate::defs::test_library();
    let mut files: Vec<_> = std::fs::read_dir(appdata.join("data/vehicles")).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "xml")).collect();
    files.sort();
    let only = std::env::var("MECH_ONLY").ok();
    for f in files {
        let name = f.file_stem().unwrap().to_string_lossy().to_string();
        if only.as_ref().is_some_and(|o| !name.contains(o.as_str())) {
            continue;
        }
        let comps = crate::vehicle::parse_vehicle_xml(&std::fs::read_to_string(&f).unwrap_or_default());
        let joints = crate::joints::all_joint_links(&comps, &mut lib);
        if joints.is_empty() {
            continue;
        }
        let n = crate::pose::body_count(&comps);
        {
            // Loops close at the build pose already: closing them must not move anything.
            let tree = crate::joints::joint_links(&comps, &mut lib);
            let mut s = vec![0.0; tree.len()];
            let t = std::time::Instant::now();
            crate::pose::close_loops(&tree, &joints, n, &mut s);
            let moved = s.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            let free = tree.iter().filter(|j| j.free).count();
            println!("loops {name}: {} loop joints, {free} free, moved {moved:.2e} in {} us", joints.len() - tree.len(), t.elapsed().as_micros());
            assert!(moved < 1e-6, "{name}: closing its loops moved the build pose");
            // Every joint gets its label.
            let r = Report::new(&comps, &mut lib, &crate::marks::Designations::default(), false);
            let lost: Vec<&str> = r.all.iter().filter(|j| r.joint_anchor(j).is_none()).map(|j| comps[j.comp].def.as_str()).collect();
            assert!(lost.is_empty(), "{name}: no label place for {lost:?}");
            let t = std::time::Instant::now();
            let reach: Vec<_> = (0..r.tree.len()).map(|i| crate::pose::reach(&r.tree, &r.all, n, &r.settings, i)).collect();
            let short = reach.iter().zip(&r.tree).filter(|(a, j)| **a != j.travel).count();
            println!("reach {name}: {short} of {} joints held short by loops, {} ms", r.tree.len(), t.elapsed().as_millis());
            if free > 0 {
                let mut st = Settler::default();
                let target: Vec<f64> = r.tree.iter().map(|j| if j.free { 0.0 } else { 0.05 }).collect();
                let t = std::time::Instant::now();
                let out = st.frame(&r, &target);
                let drift = out.iter().zip(&target).filter(|_| true).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
                println!("settle {name}: {} hulls, one frame {} ms, free joints moved up to {drift:.3}", r.hulls.len(), t.elapsed().as_millis());
            }
        }
        let m = mobility(&joints, n, &[]);
        let locked = m.iter().filter(|m| matches!(m, Mobility::Locked { .. })).count();
        let t = std::time::Instant::now();
        let hulls = hulls(&comps, &mut lib);
        let tree = crate::joints::joint_links(&comps, &mut lib);
        let zero = vec![0.0; tree.len()];
        let th = t.elapsed().as_millis();
        let name_of = |c: u32| format!("{}@{:?}", comps[c as usize].def, comps[c as usize].pos);
        let mut lines = Vec::new();
        for j in 0..tree.len() {
            let s = sweep(&tree, j, &zero, n, &hulls);
            let unit = |v: f64| if tree[j].slide { format!("{:.2} m", v * tree[j].sign) } else { format!("{:.0}°", (v * tree[j].sign).to_degrees()) };
            let hit = |r: &Reach| r.hit.map_or("end".to_string(), |c| format!("{} vs {}", name_of(c.moving), name_of(c.other)));
            lines.push(format!("    {} now {:?} | down {} ({}) | up {} ({}){}", name_of(tree[j].comp as u32), s.now.iter().map(|c| format!("{} vs {}", name_of(c.moving), name_of(c.other))).collect::<Vec<_>>(), unit(s.down.to), hit(&s.down), unit(s.up.to), hit(&s.up), if s.all_round { " all round" } else { "" }));
        }
        if only.is_some() {
            let r = Report::new(&comps, &mut lib, &crate::marks::Designations::default(), true);
            let named: Vec<String> = comps.iter().map(|c| lib.get(&c.def).map(|d| d.name.clone()).unwrap_or_default()).collect();
            let names = |c: usize| named[c].clone();
            for j in r.tree.iter().take(3) {
                eprintln!("{:?}", r.describe(&comps, &names, j.half));
            }
        }
        eprintln!("{name}: {} joints, {locked} locked, {} hulls in {th} ms, sweeps {} ms", joints.len(), hulls.len(), t.elapsed().as_millis());
        if only.is_some() {
            lines.iter().for_each(|l| eprintln!("{l}"));
        }
    }
}

#[test]
fn slider_and_fixed_offset() {
    let y = v3(0.0, 1.0, 0.0);
    let slide = JointLink { slide: true, travel: (-0.5, 0.5), ..hinge(0, 1, V3::ZERO, y) };
    let offset = JointLink { slide: true, travel: (0.0, 0.0), ..hinge(0, 2, V3::ZERO, y) };
    assert_eq!(mobility(&[slide.clone(), offset], 3, &[]), vec![Mobility::Free, Mobility::Fixed]);
    // A pivot and a slide along its axis on one sub-grid: neither can move.
    let m = mobility(&[slide, hinge(0, 1, V3::ZERO, y)], 2, &[]);
    assert!(m.iter().all(|m| matches!(m, Mobility::Locked { .. })), "{m:?}");
}

#[test]
fn independent_dual_pivots_on_one_hull_stay_separate_and_share_sweep() {
    // Two independent coaxial dual-pivot flaps (bodies 1 and 2) mounted on the same fuselage (0).
    // Previously `loop_mates` merged both flaps through body 0 into one fake 3-body loop.
    let z = v3(0.0, 0.0, 1.0);
    let p1_l = JointLink { comp: 10, half: 11, travel: (-FRAC_PI_2, FRAC_PI_2), ..hinge(0, 1, v3(0.0, 0.0, 0.0), z) };
    let p1_r = JointLink { comp: 12, half: 13, sign: -1.0, travel: (-FRAC_PI_2, FRAC_PI_2), ..hinge(0, 1, v3(0.0, 0.0, 1.0), -z) };
    let p2_l = JointLink { comp: 20, half: 21, travel: (-FRAC_PI_2, FRAC_PI_2), ..hinge(0, 2, v3(3.0, 0.0, 0.0), z) };
    let p2_r = JointLink { comp: 22, half: 23, sign: -1.0, travel: (-FRAC_PI_2, FRAC_PI_2), ..hinge(0, 2, v3(3.0, 0.0, 1.0), -z) };
    let all = vec![p1_l.clone(), p1_r.clone(), p2_l.clone(), p2_r.clone()];
    let tree = vec![p1_l.clone(), p2_l.clone()];
    // Each dual pivot only lists its own coaxial mate, never the other flap's pivots.
    assert_eq!(super::mobility::loop_mates(&all, 0), vec![1]);
    assert_eq!(super::mobility::loop_mates(&all, 1), vec![0]);
    assert_eq!(super::mobility::loop_mates(&all, 2), vec![3]);
    assert_eq!(super::mobility::loop_mates(&all, 3), vec![2]);

    // Flap 1 has an arm hitting a wall block at +y; flap 2 has an arm passing within 4.7 cm of a
    // fuselage corner (which would wrongly trigger a loop rub if merged into a 3-body loop).
    let hulls = vec![
        Hull::from_solid(1, 1, &cube(v3(1.0, 0.0, 0.0))),
        Hull::from_solid(0, 0, &cube(v3(0.0, 1.0, 0.0))),
        block(2, 0, v3(3.0, 0.0, 0.0)),
        block(3, 2, v3(3.25, 0.0, 0.0)),
    ];
    let fixed = vec![true, false, false];
    let mut r = Report {
        tree: tree.clone(),
        all: all.clone(),
        links: all.clone(),
        fixed,
        n_bodies: 3,
        wanted: vec![0.0; 2],
        settings: vec![0.0; 2],
        poses: vec![Pose::IDENTITY; 3],
        mobility: vec![Mobility::Free; 4],
        mech_of: vec![usize::MAX, 0, 1],
        dof: vec![1, 1],
        hulls,
        sweeps: None,
        rubs: Vec::new(),
    };
    r.run_check();
    assert!(r.rubs.is_empty(), "two-body dual pivots must not produce loop-rub warnings: {:?}", r.rubs);
    // Both coaxial pivots of flap 1 report Hits with the same mirrored sign; both pivots of flap 2 are Free.
    assert_eq!(r.status(0), Status::Hits);
    assert_eq!(r.status(1), Status::Hits);
    assert_eq!(r.status(2), Status::Free);
    assert_eq!(r.status(3), Status::Free);
    let comps: Vec<crate::vehicle::Comp> = (0..25)
        .map(|i| crate::vehicle::Comp {
            def: format!("p{i}"),
            pos: [i as i32, 0, 0],
            rot: crate::vehicle::IDENTITY,
            mirror: 0,
            body: match i {
                1 | 11 | 13 => 1,
                3 | 21 | 23 => 2,
                _ => 0,
            },
            size: None,
            power: None,
            prop: None,
            wheel_size: None,
        })
        .collect();
    let names = |c: usize| format!("part_{c}");
    let (_, text_l, st_l) = r.describe(&comps, &names, 10).unwrap();
    let (_, text_r, st_r) = r.describe(&comps, &names, 12).unwrap();
    assert_eq!((st_l, st_r), (Status::Hits, Status::Hits));
    assert_eq!(text_l, text_r, "mirrored coaxial pivots should report the same hit angle");
    assert!(!text_l.contains("phantom forces"), "dual pivot should report normal sweep hit: {text_l}");
}
