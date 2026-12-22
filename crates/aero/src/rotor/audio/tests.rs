use super::*;

#[test]
fn only_air_rotors_with_cyclic_and_no_propeller_or_tail_class_qualify() {
    assert!(main_rotor(0x20000001, false, false));
    assert!(main_rotor(0x40000001, false, false));
    assert!(!main_rotor(3, false, false));
    assert!(!main_rotor(5, false, false));
    assert!(!main_rotor(1, false, true));
    assert!(!main_rotor(0x40000001, true, false));
}

#[test]
fn suppression_is_scoped_to_the_exact_rotor_emitter() {
    let pos = 0x103a0;
    assert_eq!(emitter_volume(pos, 0.6), 0.6);
    {
        let _outer = RotorScope::enter(Some(0x10000));
        assert_eq!(emitter_volume(pos, 0.6), 0.0);
        assert_eq!(emitter_volume(0x10460, 0.6), 0.6);
        {
            let _nested = RotorScope::enter(None);
            assert_eq!(emitter_volume(pos, 0.6), 0.6);
            assert_eq!(emitter_volume(0, 0.6), 0.6);
        }
        assert_eq!(emitter_volume(pos, 0.6), 0.0);
        assert_eq!(std::thread::spawn(move || emitter_volume(pos, 0.6)).join().unwrap(), 0.6);
    }
    assert_eq!(emitter_volume(pos, 0.6), 0.6);
}

fn hover() -> Disc {
    Disc { omega: 3.6 * TAU, blades: 3, radius: 6.0, collective: 0.35, thrust: 24000.0, sound_speed: 340.0, ..Default::default() }
}

fn mix(disc: Disc) -> Mix {
    disc.mix(Hub::Teetering).unwrap()
}

#[test]
fn blade_pass_frequency_matches_each_bank() {
    for (hub, hz) in [(Hub::Teetering, 10.8), (Hub::CoaxialLower, 12.75), (Hub::CoaxialUpper, 12.75), (Hub::Hinged, 17.25), (Hub::Hingeless, 28.25)] {
        let disc = Disc { omega: TAU * hz / 4.0, blades: 4, ..hover() };
        assert_eq!(disc.mix(hub).unwrap().pitch, 1.0);
        assert!(Disc { blades: 2, ..disc }.mix(hub).unwrap().pitch < 1.0);
        for bytes in BANKS[bank(hub)].layers {
            assert!(bytes.starts_with(b"OggS"));
            assert!(bytes.windows(6).any(|s| s == b"vorbis"));
        }
    }
    assert_eq!(mix(Disc { omega: 0.2 * TAU, ..hover() }).pitch, 0.25);
    assert_eq!(mix(Disc { omega: 100.0 * TAU, ..hover() }).pitch, 2.2);
    assert_eq!(mix(Disc { omega: -3.6 * TAU, ..hover() }).pitch, 1.0);
}

#[test]
fn spool_load_and_stop() {
    for d in [Disc { blades: 0, ..hover() }, Disc { omega: 0.15 * TAU, ..hover() }, Disc { omega: f64::NAN, ..hover() }] {
        assert!(d.mix(Hub::Teetering).is_none());
    }
    let mut last = 0.0;
    for n in 2..=25 {
        let base = mix(Disc { omega: TAU * n as f64 / 10.0, ..hover() }).volume[0];
        assert!(base > last);
        last = base;
    }
    let [base, slap] = mix(hover()).volume;
    assert!((0.8..=1.0).contains(&base));
    assert!((0.10..=0.20).contains(&slap));
    let heavy = mix(Disc { collective: 1.0, thrust: 120000.0, ..hover() });
    assert!(heavy.volume[0] > base && heavy.volume[1] > 0.6);
}

#[test]
fn slap_responds_to_maneuver_tip_speed_and_wake() {
    let slap = |d| mix(d).volume[1];
    let calm = slap(hover());
    for d in [Disc { cyclic: 0.9, ..hover() }, Disc { flap: 0.2, ..hover() }, Disc { omega: 56.0, ..hover() },
        Disc { collective: 1.0, ..hover() }, Disc { thrust: 110000.0, ..hover() }] {
        assert!(slap(d) > calm + 0.2);
    }
    let cruise = Disc { forward: 36.0, ..hover() };
    let descending = slap(Disc { descent: 4.0, ..cruise });
    let level = slap(cruise);
    assert!(descending > level + 0.3 && level > calm);
    assert!(slap(Disc { vrs: 1.0, ..hover() }) >= 0.9);
    assert_eq!(slap(Disc { vrs: 1.0, cyclic: 1.0, ..hover() }), 1.0);
}

#[test]
fn smoothing_is_exponential() {
    let mut a = Mix::default();
    let mut b = a;
    let target = mix(hover());
    a.smooth(target, 0.1);
    b.smooth(target, 0.05);
    assert!(b.pitch > 0.0 && b.pitch < a.pitch && a.pitch < target.pitch);
    b.smooth(target, 0.05);
    for (x, y) in [(a.pitch, b.pitch), (a.volume[0], b.volume[0]), (a.volume[1], b.volume[1])] {
        assert!((x - y).abs() < 1e-6);
    }
}

pub(super) fn rotor(comp: usize, hub: Hub, vehicle: u32, y: f64) -> Rotor {
    Rotor { comp, vehicle, hub, pos: [0.0, y, 0.0], mix: mix(hover()), partner: None }
}

#[test]
fn nearest_one_to_one_pair_uses_stronger_layers_not_sum() {
    use Hub::*;
    let mut r = [rotor(1, CoaxialUpper, 1, 4.0), rotor(2, CoaxialLower, 1, 1.0), rotor(3, CoaxialUpper, 1, 2.0),
        rotor(4, CoaxialUpper, 2, 1.1), rotor(5, CoaxialLower, 1, 11.0), rotor(6, Hinged, 1, 1.0)];
    r[2].mix = Mix { volume: [0.3, 0.9], pitch: 1.5 };
    pair(&mut r);
    assert_eq!(r.each_ref().map(|r| r.partner), [None, Some(3), Some(2), None, None, None]);
    assert_eq!(r[1].mix.volume, [mix(hover()).volume[0], 0.9]);
    assert_eq!(r[1].mix.pitch, 1.5);
}
