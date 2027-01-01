//! AoA/Mach sweeps, neutral point, stability derivatives, and linearised simulation.

use super::{atmosphere, Coeffs, Cond, Model, G};
use crate::math::{v3, V3};

impl Model {
    /// AoA sweep up then back down (stall hysteresis), FAR `AngleOfAttackSweep`.
    /// Returns (alpha deg, up pass, down pass).
    pub fn aoa_sweep(&self, base: Cond, lo: f64, hi: f64, n: usize) -> (Vec<f64>, Vec<Coeffs>, Vec<Coeffs>) {
        let n = n.max(2);
        let mut stall = self.fresh_stall();
        let alphas: Vec<f64> = (0..n).map(|i| lo + (hi - lo) * i as f64 / (n - 1) as f64).collect();
        let run = |a: f64, stall: &mut Vec<f64>| self.eval(&Cond { alpha: a.to_radians(), ..base }, stall);
        let up: Vec<Coeffs> = alphas.iter().map(|&a| run(a, &mut stall)).collect();
        let mut down: Vec<Coeffs> = alphas.iter().rev().map(|&a| run(a, &mut stall)).collect();
        down.reverse();
        (alphas, up, down)
    }

    pub fn mach_sweep(&self, base: Cond, lo: f64, hi: f64, n: usize) -> (Vec<f64>, Vec<Coeffs>) {
        let n = n.max(2);
        let mut stall = self.fresh_stall();
        let machs: Vec<f64> = (0..n).map(|i| lo + (hi - lo) * i as f64 / (n - 1) as f64).collect();
        let out = machs.iter().map(|&m| self.eval(&Cond { mach: m.max(0.001), ..base }, &mut stall)).collect();
        (machs, out)
    }

    /// Aerodynamic centre (neutral point) along the body x axis, from dCm/dCL at small AoA.
    pub fn neutral_point(&self, mach: f64, alt: f64) -> Option<V3> {
        let c = |a: f64| self.eval(&Cond { alpha: a.to_radians(), mach, alt, ..Default::default() }, &mut self.fresh_stall());
        let (a, b) = (c(1.0), c(3.0));
        let dcl = b.cl - a.cl;
        // Only an airframe whose lift rises with angle of attack has one. A helicopter's fuselage and
        // fin barely lift and can lose lift as the nose rises; dividing by that put the point metres
        // ahead and read "unstable" for an airframe that weathervanes (2026-12, the game's preset
        // helicopter: lift slope −0.01 per 2°, moment stable, point 3 m ahead).
        if dcl < 1e-6 {
            return None;
        }
        // Lift increment ΔL at x ahead of the CoM gives ΔM = x·ΔL (Cm nose-up): x = c·dCm/dCL, aft when stable.
        let dx = (b.cm - a.cm) / dcl * self.mac_ref;
        Some(self.com + v3(dx, 0.0, 0.0))
    }

    pub fn stability(&self, mach: f64, alt: f64, flap: f64) -> Stability {
        let at = atmosphere(alt);
        let u0 = at.a * mach.max(0.001);
        let q = 0.5 * at.rho * u0 * u0;
        let (s, c, b, m) = (self.s_ref, self.mac_ref, self.b_ref, self.mass.max(1e-3));
        let [ix, iy, iz, ixy, iyz, ixz] = self.inertia;
        let cl_req = m * G / (q * s).max(1e-9);
        let base = Cond { mach, alt, flap, ..Default::default() };
        let eval = |cond: Cond| self.eval(&cond, &mut self.fresh_stall());
        let (trim, nom, trim_note) = longitudinal_trim(base, cl_req, &eval);
        let alpha = trim.alpha;
        // Central differences.
        let d = |h: f64, set: &dyn Fn(&mut Cond, f64)| {
            let mut plus = trim;
            let mut minus = trim;
            set(&mut plus, h);
            set(&mut minus, -h);
            let (p, n) = (eval(plus), eval(minus));
            let k = 1.0 / (2.0 * h);
            Coeffs {
                cl: (p.cl - n.cl) * k,
                cd: (p.cd - n.cd) * k,
                cm: (p.cm - n.cm) * k,
                cy: (p.cy - n.cy) * k,
                cn: (p.cn - n.cn) * k,
                croll: (p.croll - n.croll) * k,
                ..Default::default()
            }
        };
        let da = d(1f64.to_radians(), &|c, h| c.alpha += h);
        let dm = d(0.02, &|c, h| c.mach += h);
        let dq = d(0.05, &|c, h| c.rates[1] += h);
        let de = d(0.1, &|c, h| c.pitch += h);
        let db = d(1f64.to_radians(), &|c, h| c.beta += h);
        let dp = d(0.05, &|c, h| c.rates[0] += h);
        let dr = d(0.05, &|c, h| c.rates[2] += h);

        let k = q * s / (m * u0);
        Stability {
            u0,
            cl: nom.cl,
            cd: nom.cd,
            cm: nom.cm,
            pitch: trim.pitch,
            cl_req,
            alpha,
            trim_note,
            inertia: [ix, iy, iz, ixy, iyz, ixz],
            // Longitudinal (Etkin, body x fwd z down).
            zw: -k * (da.cl + nom.cd),
            xw: -k * (da.cd - nom.cl),
            mw: q * s * c / (iy * u0) * da.cm,
            zu: -k * (dm.cl * mach + 2.0 * nom.cl),
            xu: -k * (dm.cd * mach + 2.0 * nom.cd),
            mu: q * s * c / (u0 * iy) * dm.cm * mach,
            zq: -q * s / m * dq.cl,
            xq: -q * s / m * dq.cd,
            mq: q * s * c / iy * dq.cm,
            zde: -q * s / m * de.cl,
            xde: -q * s / m * de.cd,
            mde: q * s * c / iy * de.cm,
            // Lateral.
            yb: q * s / m * db.cy,
            lb: q * s * b / ix * db.croll,
            nb: q * s * b / iz * db.cn,
            yp: q * s / m * dp.cy,
            lp: q * s * b / ix * dp.croll,
            np: q * s * b / iz * dp.cn,
            yr: q * s / m * dr.cy,
            lr: q * s * b / ix * dr.croll,
            nr: q * s * b / iz * dr.cn,
        }
    }
}

/// Damped Newton on lift and pitch moment. When elevator authority is absent or
/// exhausted, report the best neutral-elevator lift match instead of claiming trim.
fn longitudinal_trim(base: Cond, cl_req: f64, eval: &dyn Fn(Cond) -> Coeffs) -> (Cond, Coeffs, &'static str) {
    let residual = |c: Coeffs| (c.cl - cl_req).hypot(c.cm);
    let mut at = base;
    let mut c = eval(at);
    for _ in 0..16 {
        if residual(c) < 1e-6 {
            return (at, c, "");
        }
        let da = 1e-4;
        let de = if at.pitch > 0.99 { -1e-3 } else { 1e-3 };
        let a = eval(Cond { alpha: at.alpha + da, ..at });
        let e = eval(Cond { pitch: at.pitch + de, ..at });
        let (la, le) = ((a.cl - c.cl) / da, (e.cl - c.cl) / de);
        let (ma, me) = ((a.cm - c.cm) / da, (e.cm - c.cm) / de);
        let det = la * me - le * ma;
        if det.abs() < 1e-9 || !det.is_finite() {
            break;
        }
        let alpha = ((cl_req - c.cl) * me + c.cm * le) / det;
        let pitch = (-(cl_req - c.cl) * ma - c.cm * la) / det;
        let Some((next, cn)) = (0..7).find_map(|i| {
            let k = 0.5_f64.powi(i);
            let next = Cond { alpha: (at.alpha + alpha * k).clamp(-0.45, 0.65), pitch: (at.pitch + pitch * k).clamp(-1.0, 1.0), ..base };
            let cn = eval(next);
            (residual(cn) < residual(c)).then_some((next, cn))
        }) else { break };
        (at, c) = (next, cn);
    }
    let mut best = (base, eval(base));
    for step in [2.0_f64, 0.2, 0.02, 0.002] {
        let center = best.0.alpha;
        for i in -10..=10 {
            let trial = Cond { alpha: center + (i as f64 * step).to_radians(), ..base };
            let c = eval(trial);
            if (c.cl - cl_req).abs() < (best.1.cl - cl_req).abs() {
                best = (trial, c);
            }
        }
    }
    (best.0, best.1, "Cannot balance lift and pitch. Showing closest lift at neutral elevator.")
}

#[derive(Clone, Debug, Default)]
pub struct Stability {
    pub u0: f64,
    pub cl: f64,
    pub cd: f64,
    pub cl_req: f64,
    pub cm: f64,
    pub pitch: f64,
    pub alpha: f64,
    pub trim_note: &'static str,
    pub inertia: [f64; 6],
    pub zw: f64,
    pub xw: f64,
    pub mw: f64,
    pub zu: f64,
    pub xu: f64,
    pub mu: f64,
    pub zq: f64,
    pub xq: f64,
    pub mq: f64,
    pub zde: f64,
    pub xde: f64,
    pub mde: f64,
    pub yb: f64,
    pub lb: f64,
    pub nb: f64,
    pub yp: f64,
    pub lp: f64,
    pub np: f64,
    pub yr: f64,
    pub lr: f64,
    pub nr: f64,
}

impl Stability {
    /// Linearised free response (FAR `StabilityDerivApproxSim`), RK4.
    /// Longitudinal state (w m/s, u m/s, q rad/s, θ rad); lateral (β, p, r, φ) in rad, rad/s.
    pub fn simulate(&self, lateral: bool, x0: [f64; 4], end: f64, dt: f64) -> (Vec<f64>, Vec<[f64; 4]>) {
        let s = self;
        let a: [[f64; 4]; 4] = if !lateral {
            [[s.zw, s.zu, s.zq + s.u0, 0.0], [s.xw, s.xu, s.xq, -G], [s.mw, s.mu, s.mq, 0.0], [0.0, 0.0, 1.0, 0.0]]
        } else {
            let [ix, _, iz, _, _, ixz] = s.inertia;
            let d = 1.0 - ixz * ixz / (ix * iz);
            let (lb, nb, lp, np, lr, nr) = (s.lb / d, s.nb / d, s.lp / d, s.np / d, s.lr / d, s.nr / d);
            // The stored off-diagonal is already −Σm xz. Inverting I negates it.
            let (ki, kn) = (-ixz / ix, -ixz / iz);
            [
                [s.yb / s.u0, s.yp / s.u0, s.yr / s.u0 - 1.0, G * s.alpha.cos() / s.u0],
                [lb + ki * nb, lp + ki * np, lr + ki * nr, 0.0],
                [nb + kn * lb, np + kn * lp, nr + kn * lr, 0.0],
                [0.0, 1.0, 0.0, 0.0],
            ]
        };
        let f = |x: &[f64; 4]| -> [f64; 4] {
            let mut o = [0.0; 4];
            for (i, row) in a.iter().enumerate() {
                o[i] = row.iter().zip(x).map(|(a, x)| a * x).sum();
            }
            o
        };
        let steps = (end / dt).ceil().max(1.0) as usize;
        let mut t = Vec::with_capacity(steps);
        let mut xs = Vec::with_capacity(steps);
        let mut x = x0;
        let add = |x: &[f64; 4], k: &[f64; 4], h: f64| [0, 1, 2, 3].map(|i| x[i] + k[i] * h);
        for i in 0..steps {
            t.push(i as f64 * dt);
            xs.push(x);
            let k1 = f(&x);
            let k2 = f(&add(&x, &k1, dt / 2.0));
            let k3 = f(&add(&x, &k2, dt / 2.0));
            let k4 = f(&add(&x, &k3, dt));
            x = [0, 1, 2, 3].map(|j| x[j] + dt / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]));
            if x.iter().any(|v| !v.is_finite()) {
                break;
            }
        }
        (t, xs)
    }
}

