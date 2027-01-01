use super::*;

#[test]
fn explosions_drain_once_in_size_order() {
    for size in [SizeClass::Small, SizeClass::Compact, SizeClass::Medium, SizeClass::Large, SizeClass::Huge] {
        queue_explosion(v3(2., 4., 8.), size);
    }
    queue_explosion(v3(f64::NAN, 1., 0.), SizeClass::Small);
    assert_eq!(drain_explosions(), [0.25, 0.35, 0.45, 0.65, 0.85].map(|m| ([2., 4., 8.], m)));
    assert!(drain_explosions().is_empty());
}

#[test]
fn nozzle_basis_and_spawn_compensation() {
    for exhaust_dir in [v3(0., 0., -1.), v3(0., 1., 0.), v3(1., -2., 3.)] {
        let v = NozzleVisual { world_pos: v3(12., 3., 1.), exhaust_dir, ..Default::default() };
        let frame = Frame::new(&v, v3(600., 120., -60.)).unwrap();
        assert_eq!(frame.pos, [2., 1., 2.]);
        let [x, y, z] = frame.axes.map(|[a, b, c]| v3(a as f64, b as f64, c as f64));
        assert!((y - exhaust_dir.norm()).len() < 1e-6);
        assert!((x.len() - 1.).abs() < 1e-6 && x.dot(y).abs() < 1e-6);
        assert!((x.cross(y) - z).len() < 1e-6);
    }
    assert!(Frame::new(&NozzleVisual::default(), V3::ZERO).is_none());
}

#[test]
fn channels_gate_strips_and_keep_fire_without_double_smoke() {
    let mut nozzle = Nozzle::default();
    let mut v = NozzleVisual {
        smoke_soot: 0.6, smoke_white: 0.5, contrail: 1.0, fire_intensity: 0.8,
        radius_m: 2.0, n2: 1.5, ..Default::default()
    };
    let [Some(puff), Some(strip), Some(steam), Some(fire), None, Some(trail)] = channels(&mut nozzle, &v, true, 30., true)
        else { panic!("expected all particle channels") };
    assert_eq!((puff.idx, strip.idx, steam.idx, fire.idx, trail.idx), (3, 5, 29, 25, 4));
    assert!((puff.rate - 0.041).abs() < 1e-6 && (puff.speed - 0.208).abs() < 1e-6);
    assert_eq!((puff.start, puff.end, fire.start, fire.end), (1.2, 1.15, 0.28, 0.18));
    assert!((steam.rate - 0.011).abs() < 1e-6 && (fire.rate - 0.12).abs() < 1e-6);
    assert_eq!((steam.start, steam.end), (1.0, 0.90));
    assert_eq!(channels(&mut nozzle, &v, false, 30., true).map(|e| e.map(|e| e.idx)),
        [None, None, None, Some(25), Some(3), None]);
    v.smoke_soot = 0.10;
    let effects = channels(&mut nozzle, &v, true, 30., false);
    let puff = effects[0].as_ref().unwrap();
    assert_eq!(puff.idx, EXHAUST);
    assert!((puff.rate - 0.0345).abs() < 1e-6);
    assert!(effects[1].is_none());
    let fallback = effects[5].as_ref().unwrap();
    assert_eq!((fallback.idx, fallback.rate, fallback.end), (STEAM, 0.018, 0.90));
}

#[test]
fn puff_rates_and_scales_stay_within_native_budgets() {
    let mut nozzle = Nozzle::default();
    let mut v = NozzleVisual {
        smoke_soot: 1., smoke_white: 1., fire_intensity: 1., radius_m: 0.5, ..Default::default()
    };
    for amount in [1., 1.5] {
        v.smoke_soot = amount;
        v.smoke_white = amount;
        v.fire_intensity = amount;
        let [Some(puff), None, Some(steam), Some(fire), None, None] = channels(&mut nozzle, &v, true, 0., false)
            else { panic!("expected stationary puffs") };
        assert!((puff.rate - 0.12).abs() < 1e-6);
        assert!((steam.rate - 0.018).abs() < 1e-6 && (fire.rate - 0.14).abs() < 1e-6);
        assert_eq!((puff.start, steam.start, steam.end), (0.55, 0.5, 0.275));
        assert!((puff.end - (0.35 + 0.275 * amount)).abs() < 1e-6);
    }
}

#[test]
fn nozzle_hysteresis_keeps_puff_and_strip_types_stable() {
    let mut nozzle = Nozzle::default();
    let mut types = |soot, speed| {
        let v = NozzleVisual { smoke_soot: soot, ..Default::default() };
        let [puff, strip, ..] = channels(&mut nozzle, &v, true, speed, false);
        (puff.unwrap().idx, strip.map(|e| e.idx))
    };
    assert_eq!(types(0.57, 28.), (EXHAUST, None));
    assert_eq!(types(0.58, 29.), (DAMAGE, Some(DAMAGE_STRIP)));
    assert_eq!(types(0.48, 20.), (DAMAGE, Some(DAMAGE_STRIP)));
    assert_eq!(types(0.47, 26.), (EXHAUST, Some(STRIP)));
    assert_eq!(types(0.55, 19.), (EXHAUST, None));
    assert_eq!(types(0.55, 27.), (EXHAUST, None));
}

fn strip() -> ParticleDef {
    ParticleDef { idx: STRIP, scale_end: 4., lifetime: 3., is_strip: 1, strip_threshold: 5., ..Default::default() }
}

#[test]
fn contrail_requires_matching_strip_layout_even_after_initialization() {
    use std::mem::offset_of;
    assert_eq!(offset_of!(ParticleDef, scale_end), 0x48);
    assert_eq!(offset_of!(ParticleDef, lifetime), 0x58);
    assert_eq!(offset_of!(ParticleDef, is_strip), 0x61);
    assert_eq!(offset_of!(ParticleDef, strip_threshold), 0x64);
    let source = strip();
    let def = contrail_def(&source).unwrap();
    assert_eq!((def.idx, def.velocity, def.lifetime, def.color_start), (STEAM, [0., 0.3, 0.], 14., 0xffebebeb));
    assert_eq!(source.idx, 4);
    for bad in [ParticleDef { scale_end: 3., ..source }, ParticleDef { lifetime: f32::NAN, ..source },
        ParticleDef { is_strip: 0, ..source }, ParticleDef { strip_threshold: 4., ..source }] {
        assert!(contrail_def(&bad).is_none());
    }
}

#[repr(C)]
#[derive(Default)]
struct MockEmitter {
    words: [u64; 18],
    rates: Vec<f32>,
    releases: usize,
    first_pos: [f64; 3],
}

#[repr(C)]
#[derive(Default)]
struct Mock {
    defs: [ParticleDef; 5],
    slot: [usize; 2],
    emitter: MockEmitter,
    creates: Vec<i32>,
}

unsafe extern "system" fn create(addr: usize, slot: *mut usize, idx: i32) -> *mut usize {
    let mock = &mut *(addr as *mut Mock);
    mock.creates.push(idx);
    mock.emitter.words.fill(0);
    mock.slot[0] = std::ptr::addr_of_mut!(mock.emitter) as usize;
    *slot = mock.slot.as_mut_ptr() as usize;
    slot
}

unsafe extern "system" fn update(emitter: usize, _: *const [f64; 3], _: *const [f32; 3], _: *const [f32; 3],
    rate: *const f32, _: *const f32, _: *const [f32; 3], _: *const [f32; 3], _: *const [f32; 3], _: i32, _: i32) -> f32 {
    let mock = &mut *(emitter as *mut MockEmitter);
    if mock.words[9] == 0 {
        mock.first_pos = std::array::from_fn(|i| f64::from_bits(mock.words[15 + i]));
        mock.words[9] = 1;
    }
    mock.rates.push(*rate);
    0.0
}

unsafe extern "system" fn release(slot: *mut usize) {
    let mock = &mut *(*(*slot as *const usize) as *mut MockEmitter);
    mock.releases += 1;
    *slot = 0;
}

#[test]
fn native_slots_recreate_end_expire_and_abandon_on_reset() {
    let mut mock = Mock::default();
    mock.defs[4] = strip();
    let reg = Registry {
        addr: std::ptr::addr_of_mut!(mock) as usize, create, update, release, ptr_ok: |p, _| p != 0,
    };
    let step = |vis: &[NozzleVisual], skip| unsafe { advance(&reg, vis, true, skip, |_| V3::ZERO) };
    let mut v = NozzleVisual { exhaust_dir: v3(0., 1., 0.), world_pos: v3(1., 2., 3.), smoke_soot: 0.2, ..Default::default() };
    step(&[v], true);
    assert!(mock.creates.is_empty());
    step(&[v], false);
    step(&[v], false);
    assert_eq!(mock.emitter.first_pos, [1., 2., 3.]);
    mock.emitter.words[9] = 0;
    step(&[v], false);
    v.smoke_soot = 0.6;
    step(&[v], false);
    assert_eq!(mock.creates, [2, 2, 3]);
    assert_eq!(mock.emitter.releases, 2);
    v.smoke_soot = 0.;
    v.contrail = 1.;
    step(&[v], false);
    assert_eq!(mock.emitter.words[0] as usize, contrail_def(&strip()).unwrap() as *const _ as usize);
    assert!((mock.emitter.first_pos[1] - 3.575).abs() < 1e-5);
    v.contrail = 0.;
    step(&[v], false);
    step(&[v], false);
    assert!(mock.emitter.rates.ends_with(&[1., 0.]));
    v.contrail = 1.;
    step(&[v], false);
    for _ in 0..20 {
        step(&[], false);
    }
    assert_eq!(mock.emitter.releases, 4);
    step(&[], false);
    assert_eq!(mock.emitter.releases, 5);
    step(&[v], false);
    on_world_reset();
    step(&[v], false);
    assert_eq!(mock.emitter.releases, 5);
    assert_eq!(mock.creates.len(), 7);
    on_world_reset();
}
