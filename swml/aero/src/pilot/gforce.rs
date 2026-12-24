//! Pilot g-tolerance model: vision (grey-out, blackout, redout), G-LOC and g damage.
//!
//! Platform independent. The host feeds it the specific force at a seat, in the seat's frame and
//! in g, once per tick; the output drives the vision effects, the control cut and the damage.
//!
//! Sign convention: `gz` is along the occupant's up axis, +1 sitting still (blood pushed toward
//! the feet when positive). `gx` is along the occupant's forward axis, positive when accelerating
//! forward (eyeballs in), negative when braking (eyeballs out). Sideways g is ignored.

/// Tunables. Thresholds are for g that builds quickly; slow build-up raises them by
/// `slow_onset_bonus`.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// +Gz where grey-out starts (tunnel vision, colour loss).
    pub grey: f32,
    /// +Gz where vision is fully black.
    pub black: f32,
    /// +Gz above which the brain's oxygen reserve drains (G-LOC once empty).
    pub gloc: f32,
    /// Seconds just above the G-LOC line before G-LOC: centrifuge data show no G-LOC before 5 s
    /// and a mean near 9 s from rapid onset, up to about 9 to 12 g (Whinnery & Forster 2013,
    /// Extreme Physiology & Medicine 2:19, 888 episodes).
    pub reserve_s: f32,
    /// Seconds at `floor_over` g or more past the line. Beyond the data (a gameplay choice): a
    /// brief spike never knocks out, a sustained extreme pull does sooner.
    pub reserve_floor_s: f32,
    pub floor_over: f32,
    /// Tolerance gained after the body has adjusted to sustained g.
    pub slow_onset_bonus: f32,
    /// Seconds for that adjustment to build.
    pub adapt_tau_s: f32,
    /// Tolerance lost right after negative g (push-pull effect), at full effect.
    pub push_pull_penalty: f32,
    /// -Gz where redout starts / is full / the reserve drains.
    pub red_start: f32,
    pub red_full: f32,
    pub red_gloc: f32,
    /// Gx where vision effects start, accelerating forward and braking.
    pub gx_fwd_grey: f32,
    pub gx_brake_grey: f32,
    /// Seconds out cold, then seconds of recovery.
    pub out_s: f32,
    pub recover_s: f32,
    /// Damage: from `dmg_gz_start` up to `dmg_rate` hp/s at `dmg_gz_full` (|Gz|); same for |Gx|.
    pub dmg_gz_start: f32,
    pub dmg_gz_full: f32,
    pub dmg_gx_start: f32,
    pub dmg_gx_full: f32,
    pub dmg_rate: f32,
    /// Averaging time of the g used for damage, so crash spikes are left to the game.
    pub dmg_avg_s: f32,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            grey: 8.3,
            black: 9.0,
            gloc: 9.8,
            reserve_s: 7.0,
            reserve_floor_s: 2.5,
            floor_over: 10.0,
            slow_onset_bonus: 1.0,
            adapt_tau_s: 30.0,
            push_pull_penalty: 1.5,
            red_start: 2.5,
            red_full: 3.5,
            red_gloc: 4.5,
            gx_fwd_grey: 12.0,
            gx_brake_grey: 8.0,
            out_s: 8.0,
            recover_s: 8.0,
            dmg_gz_start: 12.0,
            dmg_gz_full: 20.0,
            dmg_gx_start: 20.0,
            dmg_gx_full: 35.0,
            dmg_rate: 10.0,
            dmg_avg_s: 0.5,
        }
    }
}

impl Params {
    /// Scale pilot G-force intensity (`1.0` = default, higher = lower G thresholds, shorter
    /// endurance, stronger blackout/damage; lower = more forgiving).
    pub fn scaled(&self, intensity: f32) -> Self {
        let s = intensity.clamp(0.25, 3.0);
        if (s - 1.0).abs() < 1e-4 {
            return *self;
        }
        let inv = 1.0 / s;
        let sqrt_s = s.sqrt();
        // Keep +Gz thresholds safely above 1G standing still, preserving grey < black < gloc order.
        let grey = (self.grey * inv).max(1.5);
        let black = (self.black * inv).max(grey + 0.3);
        let gloc = (self.gloc * inv).max(black + 0.3);
        let red_start = (self.red_start * inv).max(0.5);
        let red_full = (self.red_full * inv).max(red_start + 0.3);
        let red_gloc = (self.red_gloc * inv).max(red_full + 0.3);
        let dmg_gz_start = (self.dmg_gz_start * inv).max(gloc + 0.5);
        let dmg_gz_full = (self.dmg_gz_full * inv).max(dmg_gz_start + 1.0);
        let dmg_gx_start = (self.dmg_gx_start * inv).max(2.0);
        let dmg_gx_full = (self.dmg_gx_full * inv).max(dmg_gx_start + 1.0);
        Self {
            grey,
            black,
            gloc,
            reserve_s: self.reserve_s / sqrt_s,
            reserve_floor_s: self.reserve_floor_s / sqrt_s,
            floor_over: self.floor_over * inv,
            slow_onset_bonus: self.slow_onset_bonus * inv,
            push_pull_penalty: self.push_pull_penalty * inv,
            red_start,
            red_full,
            red_gloc,
            gx_fwd_grey: (self.gx_fwd_grey * inv).max(2.0),
            gx_brake_grey: (self.gx_brake_grey * inv).max(1.5),
            out_s: self.out_s * sqrt_s,
            recover_s: self.recover_s * sqrt_s,
            dmg_gz_start,
            dmg_gz_full,
            dmg_gx_start,
            dmg_gx_full,
            dmg_rate: self.dmg_rate * s,
            ..*self
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Awake,
    /// Unconscious; seconds left (does not count down while the g stays above blackout).
    Out,
    /// Coming back; control and vision return.
    Recovering,
}

/// What the effects need each tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Output {
    /// 0 clear .. 1 fully black (tunnel vision closing).
    pub dark: f32,
    /// 0 .. 1 colour loss.
    pub desat: f32,
    /// 0 .. 1 red tint (negative g).
    pub red: f32,
    /// Unconscious: live input cut, trim frozen, buttons and keys blocked.
    pub out: bool,
    /// 0 .. 1 scale on the pilot's live input (0 while out, ramps up while recovering).
    pub control: f32,
    /// Health loss rate, hp/s.
    pub damage_hps: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Pilot {
    /// Retinal perfusion deficit, 0 .. 1 (lags the g).
    vis: f32,
    red: f32,
    /// Brain oxygen reserve, 1 full .. 0 empty.
    reserve: f32,
    /// Cardiovascular adjustment, 0 .. 1.
    adapt: f32,
    /// Push-pull effect, 0 .. 1.
    push_pull: f32,
    /// Averaged |Gz| and |Gx| for damage.
    avg_gz: f32,
    avg_gx: f32,
    phase: Phase,
    timer: f32,
}

impl Default for Pilot {
    fn default() -> Self {
        Self {
            vis: 0.0,
            red: 0.0,
            reserve: 1.0,
            adapt: 0.0,
            push_pull: 0.0,
            avg_gz: 1.0,
            avg_gx: 0.0,
            phase: Phase::Awake,
            timer: 0.0,
        }
    }
}

fn ramp(x: f32, a: f32, b: f32) -> f32 {
    ((x - a) / (b - a)).clamp(0.0, 1.0)
}

/// First-order lag toward `target`, different time constants up and down.
fn lag(cur: f32, target: f32, tau_up: f32, tau_down: f32, dt: f32) -> f32 {
    let tau = if target > cur { tau_up } else { tau_down };
    cur + (target - cur) * (1.0 - (-dt / tau.max(1e-3)).exp())
}

impl Pilot {
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Advance by `dt` seconds with the seat-frame specific force `gz`, `gx` in g.
    pub fn step(&mut self, p: &Params, gz: f32, gx: f32, dt: f32) -> Output {
        if !(dt > 0.0) || !gz.is_finite() || !gx.is_finite() {
            return self.output(p);
        }
        // Gx as a +Gz equivalent for vision: scaled so its own grey-out start maps to `grey`.
        let sx = if gx >= 0.0 { p.grey / p.gx_fwd_grey } else { p.grey / p.gx_brake_grey };
        let gpos = (gz.max(0.0).powi(2) + (sx * gx).powi(2)).sqrt();
        let gneg = (-gz).max(0.0);

        // Slow adjustment to sustained g (only builds above ~2 g, fades when relieved).
        self.adapt = lag(self.adapt, ramp(gpos, 2.0, 5.0), p.adapt_tau_s, p.adapt_tau_s, dt);
        // Push-pull: builds within a second of negative g, fades over ~10 s.
        self.push_pull = lag(self.push_pull, ramp(gneg, 0.5, 2.0), 1.0, 10.0, dt);
        let off = self.adapt * p.slow_onset_bonus - self.push_pull * p.push_pull_penalty;
        let (grey, black, gloc) = (p.grey + off, p.black + off, p.gloc + off);

        // Vision lags by the retina's oxygen buffer; recovers faster than it fades.
        self.vis = lag(self.vis, ramp(gpos, grey, black), 2.0, 1.0, dt);
        self.red = lag(self.red, ramp(gneg, p.red_start, p.red_full), 1.5, 1.0, dt);

        // Brain reserve: drains above the G-LOC line, over `reserve_s` just past it down to
        // `reserve_floor_s` far past it; refills below blackout.
        let over = if gpos > gloc { Some(gpos - gloc) } else if gneg > p.red_gloc { Some(gneg - p.red_gloc) } else { None };
        if let Some(over) = over {
            let t = p.reserve_s + (p.reserve_floor_s - p.reserve_s) * ramp(over, 0.0, p.floor_over);
            self.reserve -= dt / t;
        } else if gpos < black && gneg < p.red_full {
            self.reserve += dt / p.reserve_s;
        }
        self.reserve = self.reserve.clamp(0.0, 1.0);

        let high = gpos > black || gneg > p.red_full;
        match self.phase {
            Phase::Awake if self.reserve <= 0.0 => {
                self.phase = Phase::Out;
                self.timer = p.out_s;
            }
            Phase::Out => {
                if !high {
                    self.timer -= dt;
                }
                if self.timer <= 0.0 {
                    self.phase = Phase::Recovering;
                    self.timer = p.recover_s;
                }
            }
            Phase::Recovering => {
                if self.reserve <= 0.0 {
                    self.phase = Phase::Out;
                    self.timer = p.out_s;
                } else {
                    self.timer -= dt;
                    if self.timer <= 0.0 {
                        self.phase = Phase::Awake;
                    }
                }
            }
            _ => {}
        }
        if self.phase == Phase::Out {
            // The reserve refills while out cold, so recovery starts with some margin.
            self.reserve = (self.reserve + dt / p.reserve_s).min(1.0);
        }

        let k = 1.0 - (-dt / p.dmg_avg_s.max(1e-3)).exp();
        self.avg_gz += (gz.abs() - self.avg_gz) * k;
        self.avg_gx += (gx.abs() - self.avg_gx) * k;
        self.output(p)
    }

    fn output(&self, p: &Params) -> Output {
        let (dark, control, out) = match self.phase {
            Phase::Awake => (self.vis, 1.0, false),
            Phase::Out => (1.0, 0.0, true),
            Phase::Recovering => {
                let t = 1.0 - (self.timer / p.recover_s.max(1e-3)).clamp(0.0, 1.0);
                // Vision back over the first half, control over the whole recovery.
                (self.vis.max(1.0 - 2.0 * t).clamp(0.0, 1.0), t * t * (3.0 - 2.0 * t), false)
            }
        };
        let damage = p.dmg_rate
            * ramp(self.avg_gz, p.dmg_gz_start, p.dmg_gz_full).max(ramp(self.avg_gx, p.dmg_gx_start, p.dmg_gx_full));
        Output {
            dark,
            desat: (dark * 2.0).min(1.0),
            red: if out { 0.0 } else { self.red },
            out,
            control,
            damage_hps: damage,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    #[test]
    fn intensity_scales_thresholds_and_endurance() {
        let base = Params::default();
        assert_eq!(base.scaled(1.0).grey, base.grey);
        let hard = base.scaled(2.0);
        let easy = base.scaled(0.5);
        assert!(hard.grey < base.grey && base.grey < easy.grey);
        assert!(hard.reserve_s < base.reserve_s && base.reserve_s < easy.reserve_s);
        assert!(hard.dmg_rate > base.dmg_rate && base.dmg_rate > easy.dmg_rate);
        assert!(hard.grey > 1.0 && hard.black > hard.grey && hard.gloc > hard.black);
    }

    fn run(p: &Params, pilot: &mut Pilot, gz: f32, gx: f32, secs: f32) -> Output {
        let mut o = Output::default();
        for _ in 0..(secs / DT).round() as usize {
            o = pilot.step(p, gz, gx, DT);
        }
        o
    }

    #[test]
    fn one_g_is_clear() {
        let p = Params::default();
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 1.0, 0.0, 60.0);
        assert_eq!((o.dark, o.red, o.out, o.control, o.damage_hps), (0.0, 0.0, false, 1.0, 0.0));
    }

    #[test]
    fn grey_out_then_black_without_gloc_below_line() {
        let p = Params::default();
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 8.65, 0.0, 6.0);
        assert!(o.dark > 0.2 && o.dark < 0.6, "{o:?}");
        assert!(!o.out);
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 9.5, 0.0, 6.0);
        assert!(o.dark > 0.9 && !o.out, "{o:?}");
    }

    #[test]
    fn gloc_after_reserve_and_recovery_timing() {
        let p = Params::default();
        let mut s = Pilot::default();
        // Over the line: the reserve lasts 7 s whatever the g.
        run(&p, &mut s, 10.8, 0.0, 6.5);
        assert_eq!(s.phase(), Phase::Awake);
        run(&p, &mut s, 10.8, 0.0, 1.0);
        assert_eq!(s.phase(), Phase::Out);
        // Stays out while the g stays high.
        run(&p, &mut s, 10.8, 0.0, 20.0);
        assert_eq!(s.phase(), Phase::Out);
        // Relieved: 8 s out, then 8 s recovering.
        let o = run(&p, &mut s, 1.0, 0.0, 7.9);
        assert!(o.out && o.control == 0.0 && o.dark == 1.0);
        let o = run(&p, &mut s, 1.0, 0.0, 4.2);
        assert_eq!(s.phase(), Phase::Recovering);
        assert!(o.control > 0.3 && o.control < 0.7 && o.dark < 0.05, "{o:?}");
        let o = run(&p, &mut s, 1.0, 0.0, 4.0);
        assert_eq!(s.phase(), Phase::Awake);
        assert_eq!(o.control, 1.0);
    }

    #[test]
    fn short_spike_does_not_knock_out() {
        let p = Params::default();
        let mut s = Pilot::default();
        run(&p, &mut s, 12.0, 0.0, 1.0);
        let o = run(&p, &mut s, 1.0, 0.0, 5.0);
        assert!(!o.out && s.phase() == Phase::Awake);
        // 15 g for 2 s only darkens the view; 24 g for 1 s does not knock out.
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 15.0, 0.0, 2.0);
        assert!(!o.out && o.dark > 0.3 && o.dark < 0.8, "{o:?}");
        let mut s = Pilot::default();
        run(&p, &mut s, 24.0, 0.0, 1.0);
        let o = run(&p, &mut s, 1.0, 0.0, 3.0);
        assert!(!o.out && s.phase() == Phase::Awake);
    }

    #[test]
    fn harder_pulls_knock_out_sooner() {
        let p = Params::default();
        // Time to G-LOC: about 7 s just past the line, 4.7 s at 15 g, 2.5 s at 20 g and up.
        for (g, before, after) in [(10.5, 6.5, 7.5), (15.0, 4.3, 5.0), (24.0, 2.3, 2.7)] {
            let mut s = Pilot::default();
            run(&p, &mut s, g, 0.0, before);
            assert_eq!(s.phase(), Phase::Awake, "{g} g after {before} s");
            run(&p, &mut s, g, 0.0, after - before);
            assert_eq!(s.phase(), Phase::Out, "{g} g after {after} s");
        }
    }

    #[test]
    fn slow_onset_raises_tolerance() {
        let p = Params::default();
        let mut fast = Pilot::default();
        let f = run(&p, &mut fast, 9.0, 0.0, 4.0);
        let mut slow = Pilot::default();
        run(&p, &mut slow, 5.0, 0.0, 60.0);
        let s = run(&p, &mut slow, 9.0, 0.0, 4.0);
        assert!(s.dark < 0.2 && f.dark > 0.6, "slow {s:?} fast {f:?}");
    }

    #[test]
    fn push_pull_lowers_tolerance() {
        let p = Params::default();
        let mut s = Pilot::default();
        run(&p, &mut s, -2.0, 0.0, 3.0);
        let o = run(&p, &mut s, 8.0, 0.0, 4.0);
        assert!(o.dark > 0.5, "{o:?}");
        let mut c = Pilot::default();
        assert_eq!(run(&p, &mut c, 8.0, 0.0, 4.0).dark, 0.0);
    }

    #[test]
    fn redout_and_negative_gloc() {
        let p = Params::default();
        let mut s = Pilot::default();
        let o = run(&p, &mut s, -3.0, 0.0, 5.0);
        assert!(o.red > 0.4 && o.red < 0.6 && !o.out, "{o:?}");
        let mut s = Pilot::default();
        run(&p, &mut s, -5.5, 0.0, 7.5);
        assert_eq!(s.phase(), Phase::Out);
    }

    #[test]
    fn gx_counts_less_and_braking_more() {
        let p = Params::default();
        let mut s = Pilot::default();
        assert_eq!(run(&p, &mut s, 1.0, 11.0, 6.0).dark, 0.0);
        let mut s = Pilot::default();
        assert!(run(&p, &mut s, 1.0, -9.0, 6.0).dark > 0.3);
    }

    #[test]
    fn damage_ramps_and_ignores_spikes() {
        let p = Params::default();
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 16.0, 0.0, 3.0);
        assert!((o.damage_hps - 5.0).abs() < 0.1, "{o:?}");
        let mut s = Pilot::default();
        assert_eq!(s.step(&p, 300.0, 0.0, DT).damage_hps, 0.0);
        let mut s = Pilot::default();
        let o = run(&p, &mut s, 1.0, 30.0, 3.0);
        assert!(o.damage_hps > 6.0 && o.damage_hps < 7.0, "{o:?}");
    }
}
