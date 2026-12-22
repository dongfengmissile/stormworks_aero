use super::native::{Api, Voice};
use super::{bank, pair, Hub, Mix, Rotor};
use std::collections::HashMap;
#[cfg(windows)]
use std::sync::{LazyLock, Mutex, OnceLock};

struct Loops {
    vehicle: u32,
    hub: Hub,
    last_seen: u64,
    partner: Option<usize>,
    mix: Mix,
    voices: [Voice; 2],
}

#[derive(Default)]
struct Mixer {
    active: HashMap<usize, Loops>,
    #[cfg(windows)]
    last_ms: u64,
}

impl Mixer {
    fn step(&mut self, step: u64, rotors: &mut [Rotor], repeated: &[usize], api: &'static Api, descriptors: &[[usize; 2]; 4]) {
        pair(rotors);
        for r in rotors {
            if r.hub == Hub::CoaxialUpper && r.partner.is_some() {
                self.active.remove(&r.comp);
                continue;
            }
            if !self.active.get(&r.comp).is_some_and(|l| l.vehicle == r.vehicle && l.hub == r.hub) {
                self.active.remove(&r.comp);
                let [base, slap] = descriptors[bank(r.hub)];
                let start = |desc| Voice::start(api, desc, r.pos, r.mix.pitch);
                let Some(base) = start(base) else { continue };
                let Some(slap) = start(slap) else { continue };
                self.active.insert(r.comp, Loops {
                    vehicle: r.vehicle, hub: r.hub, last_seen: step, partner: None,
                    mix: Mix { pitch: r.mix.pitch, ..Default::default() }, voices: [base, slap],
                });
            }
            let loops = self.active.get_mut(&r.comp).unwrap();
            loops.last_seen = step;
            loops.partner = r.partner;
            loops.mix.smooth(r.mix, 1.0 / 60.0);
            for (voice, volume) in loops.voices.iter_mut().zip(loops.mix.volume) {
                voice.update(r.pos, volume, loops.mix.pitch);
            }
        }
        // A second sync of the same physics pose doesn't produce new force or audio samples.
        self.active.retain(|comp, l| l.last_seen == step || repeated.contains(comp));
    }

    fn replaces(&self, comp: usize) -> bool {
        self.active.contains_key(&comp) || self.active.values().any(|l| l.partner == Some(comp))
    }
}

#[cfg(windows)]
static API: OnceLock<Api> = OnceLock::new();
#[cfg(windows)]
static MIXER: LazyLock<Mutex<Mixer>> = LazyLock::new(Default::default);

#[cfg(windows)]
pub(crate) fn install(api: Api) {
    let _ = API.set(api);
}

#[cfg(windows)]
pub(crate) fn enabled() -> bool {
    API.get().is_some() && !stormworks_core::ui_pass::pause_open() && !crate::game::editor::editor_active()
}

#[cfg(windows)]
pub(crate) fn replaces(comp: usize) -> bool {
    API.get().is_some() && MIXER.lock().unwrap_or_else(|p| p.into_inner()).replaces(comp)
}

#[cfg(windows)]
pub(crate) fn reset() {
    MIXER.lock().unwrap_or_else(|p| p.into_inner()).active.clear();
}

/// The simulation can stop ticking altogether in menus. Only retire voices here, never register or start them.
#[cfg(windows)]
pub(crate) fn watchdog() {
    if API.get().is_none() {
        return;
    }
    let mut mixer = MIXER.lock().unwrap_or_else(|p| p.into_inner());
    if !enabled() || crate::game::editor::now_ms().saturating_sub(mixer.last_ms) > 250 {
        mixer.active.clear();
    }
}

#[cfg(windows)]
pub(crate) fn sweep(step: u64, rotors: &mut [Rotor], repeated: &[usize]) {
    static DESCRIPTORS: OnceLock<Option<[[usize; 2]; 4]>> = OnceLock::new();
    let Some(api) = API.get() else { return };
    if !enabled() {
        reset();
        return;
    }
    // First spinning rotor in a live simulation, on the game thread, after sound startup.
    if DESCRIPTORS.get().is_none() && (rotors.is_empty() || !api.initialized()) {
        return;
    }
    let Some(descriptors) = DESCRIPTORS.get_or_init(|| {
        let descriptors = api.register();
        if descriptors.is_none() {
            crate::logging::log_line("rotor audio: descriptor registration failed; keeping game sounds");
        }
        descriptors
    }) else { return };
    let mut mixer = MIXER.lock().unwrap_or_else(|p| p.into_inner());
    mixer.last_ms = crate::game::editor::now_ms();
    mixer.step(step, rotors, repeated, api, descriptors);
}

#[cfg(test)]
#[test]
fn lifecycle() {
    use super::native::mock::{counts, API};
    use super::tests::rotor;
    use Hub::*;

    let descriptors = API.register().unwrap();
    assert_eq!(counts().registered, 8);
    let mut mixer = Mixer::default();
    let mut pair = [rotor(1, CoaxialLower, 7, 0.0), rotor(2, CoaxialUpper, 7, 3.0)];
    mixer.step(1, &mut pair, &[], &API, &descriptors);
    assert!(mixer.replaces(1) && mixer.replaces(2) && !mixer.replaces(3));
    assert_eq!(counts().started, 2);
    mixer.step(2, &mut [], &[1, 2], &API, &descriptors);
    assert_eq!(counts().released, 0);
    mixer.step(3, &mut [rotor(1, Hinged, 7, 0.0)], &[], &API, &descriptors);
    assert!(!mixer.replaces(2));
    assert_eq!((counts().started, counts().released), (4, 2));
    mixer.step(4, &mut [], &[], &API, &descriptors);
    assert!(!mixer.replaces(1));
    assert_eq!((counts().stopped, counts().released), (4, 4));
    assert!(!counts().invalid);
}
