//! Where a rotor's mast and blades are drawn and flown: the mast tilt (the part's own setting) and
//! the blades' coning and flapping (from the rotor model). Matrices are the game's: row vectors
//! (`v' = v·M`), translation in `m[12..15]`. `blur` draws with these, `model` flies the same frame.

use crate::math::{v3, V3};

/// A rotor part's frame with its mast tilted `deg` (part frame, spin axis y): the shaft y leans
/// toward the part's +z, the way forward cyclic tilts the disc.
pub fn mast_lean(p: V3, deg: f64) -> V3 {
    let (s, c) = deg.to_radians().sin_cos();
    v3(p.x, p.y * c - p.z * s, p.y * s + p.z * c)
}

/// The blade plane's centre (part frame) on a mast tilted `deg`: the mast leans about the part's x
/// through its base at height `base` (the lowest point of the hub mesh, `defs::PropDef::mast_base`),
/// so the hub at `height` moves with it and the base stays in the part.
pub fn mast_hub(height: f64, base: f64, deg: f64) -> V3 {
    v3(0.0, base, 0.0) + mast_lean(v3(0.0, height - base, 0.0), deg)
}

/// An Aircraft Propeller's thrust line offset (part frame, spinner along +y): turned `down`
/// degrees toward the vehicle's down, then `side` toward its right (`up`, `right`: the vehicle's
/// axes in the part frame, unit). A turn toward a direction along the shaft (a propeller facing up
/// or sideways) has no direction and is left out. The images of the part's x, y and z.
pub fn thrust_turn(up: V3, right: V3, side: f64, down: f64) -> [V3; 3] {
    let y = v3(0.0, 1.0, 0.0);
    let turn = |e: [V3; 3], toward: V3, deg: f64| -> [V3; 3] {
        let t = toward.reject(y);
        if deg == 0.0 || t.len() < 0.3 {
            return e;
        }
        // About y × t: y turns toward t (Rodrigues).
        let k = y.cross(t.norm()).norm();
        let (s, c) = deg.to_radians().sin_cos();
        e.map(|v| v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c)))
    };
    let e = [v3(1.0, 0.0, 0.0), y, v3(0.0, 0.0, 1.0)];
    turn(turn(e, up * -1.0, down), right, side)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// `v` scaled to unit length (None if it has none).
pub fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(v, v).sqrt();
    (n > 1e-12).then(|| v.map(|x| x / n))
}

/// A tilted mast in the world: a turn by `angle` rad in the plane of the unit, perpendicular
/// `plane` = [y, z] (the part's y toward its z), about `pivot` (the mast's base).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lean {
    pub plane: [[f64; 3]; 2],
    pub angle: f64,
    pub pivot: [f64; 3],
}

impl Lean {
    /// The lean of a part drawn with `m` (rows: the part's x, y, z; unmirrored, as the game passes
    /// it to the class draw) whose definition mirrors y and z by `sy`, `sz` (±1) and whose mast
    /// starts `base` up its mesh: the drawn shaft turns as `mast_lean` turns the flown one.
    pub fn of_part(m: &[f64; 16], deg: f64, base: f64, sy: f64, sz: f64) -> Option<Lean> {
        let row = |i: usize| [m[4 * i], m[4 * i + 1], m[4 * i + 2]];
        // The mesh's y and z are the part's times the mirror: a turn toward the mesh's z is one
        // toward the part's z, or away from it when exactly one of them is mirrored.
        let plane = [unit(row(1))?, unit(row(2))?];
        let pivot = std::array::from_fn(|k| m[12 + k] + sy * base * m[4 + k]);
        Some(Lean { plane, angle: deg.to_radians() * sy * sz, pivot })
    }

    /// A direction turned by the lean.
    pub fn dir(&self, v: [f64; 3]) -> [f64; 3] {
        let [uy, uz] = self.plane;
        let (y, z) = (dot(v, uy), dot(v, uz));
        let (s, c) = self.angle.sin_cos();
        let (dy, dz) = (y * c - z * s - y, y * s + z * c - z);
        std::array::from_fn(|k| v[k] + dy * uy[k] + dz * uz[k])
    }

    /// A draw matrix carried with the mast: its frame turned, its origin turned about the pivot.
    pub fn matrix(&self, m: &[f64; 16]) -> [f64; 16] {
        let mut out = *m;
        for i in 0..3 {
            out[4 * i..4 * i + 3].copy_from_slice(&self.dir([m[4 * i], m[4 * i + 1], m[4 * i + 2]]));
        }
        let o = self.dir(std::array::from_fn(|k| m[12 + k] - self.pivot[k]));
        for k in 0..3 {
            out[12 + k] = self.pivot[k] + o[k];
        }
        out
    }
}

/// A flapping rotor's state for the draw, from the rotor model (`model::PropOut`): tip-path plane
/// normal in the part's mesh frame (x, y the shaft, z; y ≥ 0) and coning (rad, + toward mesh +y).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotorPose {
    pub disc: [f64; 3],
    pub cone: f64,
    /// How far each blade lags behind its place (rad; drawn by the heads with lag, `hubdraw`),
    /// and the cyclic lag (`lag::State::z`, part mesh frame): a blade at r̂ lags `lag + lag_cyc · r̂`.
    pub lag: f64,
    pub lag_cyc: [f64; 3],
    /// The part of `cone` the blades bend through (`prop::Prop::bend_of`), drawn by `bentblades`.
    pub bend: f64,
    /// Teetering heads: the stabilizer bar's plane normal (`stabbar`, frame of `disc`); zero when
    /// the flight model has none for it (`hubdraw` then keeps its own).
    pub bar: [f64; 3],
}

/// Where one drawn blade rides: the drawn shaft and the tip-path plane's normal (world, unit, the
/// normal on the shaft's side), and the coning (rad, toward the drawn shaft).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flap {
    pub up: [f64; 3],
    pub disc: [f64; 3],
    pub cone: f64,
}

impl Flap {
    /// A blade's draw matrix flapped to its place on the cone over the tip-path plane: turned about
    /// the hub (its origin) so its tip rises toward the shaft by the coning plus the plane's rise in
    /// the tip's direction. `sx`: the definition's x mirror (±1); the blade spans its mesh −x.
    pub fn blade(&self, m: &[f64; 16], sx: f64) -> [f64; 16] {
        let up = self.up;
        let tip = [0, 1, 2].map(|k| -sx * m[k]);
        let Some(d) = unit(std::array::from_fn(|k| tip[k] - up[k] * dot(tip, up))) else { return *m };
        let across = dot(self.disc, up);
        let rise = if across > 0.1 { -dot(self.disc, d) / across } else { 0.0 };
        let beta = self.cone + rise.atan();
        if beta == 0.0 {
            return *m;
        }
        // About k = d × up: d turns to d·cos β + up·sin β (k × d = up).
        let k = cross(d, up);
        let (s, c) = beta.sin_cos();
        let turn = |v: [f64; 3]| -> [f64; 3] {
            let kv = cross(k, v);
            let kd = dot(k, v) * (1.0 - c);
            std::array::from_fn(|j| v[j] * c + kv[j] * s + k[j] * kd)
        };
        let mut out = *m;
        for i in 0..3 {
            out[4 * i..4 * i + 3].copy_from_slice(&turn([m[4 * i], m[4 * i + 1], m[4 * i + 2]]));
        }
        out
    }
}

/// Centre and section axes at a blur ring, in the sharp blade's drawn frame. The draw matrix
/// already contains the grip angle, cyclic flap and any turn left over from the bend levels.
pub fn blade_ring(curve: Option<&super::bladebend::Bend>, r: f64, axes: [V3; 3]) -> (V3, [V3; 3]) {
    let Some(curve) = curve else { return (axes[0] * -r, axes) };
    let (x, y, angle) = curve.centre(r);
    let (sn, cs) = angle.sin_cos();
    let [a, b, c] = axes;
    (a * x + b * y, [a * cs + b * sn, b * cs - a * sn, c])
}

/// A flown part's pitch inputs while it draws (`pitched`): collective (blade pitch setting plus
/// the live input, unclamped, as the game sums them) and the size of the cyclic input.
#[derive(Clone, Copy)]
#[cfg_attr(not(windows), allow(dead_code))]
pub(crate) struct Pitch {
    pub collective: f64,
    pub cyclic: f64,
    /// Propeller blades (`model::blade_pitch`), else rotor.
    pub airscrew: bool,
    /// The shaft turns backwards: its stops are mirrored (`model::drawn_pitch`).
    pub back: bool,
}

/// The game draws a blade at `φ = −0.75 · v88 · clamp(collective + k, −1, 1)` rad, k its share of
/// the cyclic (`knowledge/vehicle-model.md`, Q4 draw chain); the plugin flies collective at
/// `model::blade_pitch` and cyclic at `model::CYCLIC_RAD` per unit input. Before (2026-12)
/// the whole angle was scaled to the 90° collective, so full cyclic drew the blades at ±90° where
/// the model flies ±11°.
///
/// `game_input`: the game's angle in input units, `u = sign · φ / (−0.75 · v88)` (`sign`: +1 if
/// the angle read back from the matrix, `blur::repitched`, is the game's φ, −1 if it is −φ,
/// `blur::PITCH_SIGN`). Unclamped (|u| < 1), k = u − collective exactly; clamped, the game
/// dropped part of it.
#[cfg_attr(not(windows), allow(dead_code))]
pub(crate) fn game_input(phi: f64, v88: f64, sign: f64) -> f64 {
    sign * phi / (-0.75 * v88)
}

/// Whether the game's angle `u` (input units) holds the whole of collective plus cyclic.
#[cfg_attr(not(windows), allow(dead_code))]
pub(crate) fn unclamped(u: f64) -> bool {
    u.abs() < 0.999
}

/// The plugin's blade angle for collective `p.collective` and cyclic share `k` (input units).
#[cfg_attr(not(windows), allow(dead_code))]
pub(crate) fn plugin_pitch(k: f64, p: Pitch, v88: f64, sign: f64) -> f64 {
    -sign * v88 * (crate::physics::model::drawn_pitch(p.collective, p.airscrew, p.back) + crate::physics::model::CYCLIC_RAD * k)
}

/// A rotor's cyclic share as the swashplate sets it: k = w · r, r the blade's direction in the
/// rotor plane (fixed to the airframe, so w does not turn with the rotor). Fitted per rotor by
/// decaying least squares from the blades the game did not clamp, it gives k for the ones it did
/// (and for blades drawn turned from the game's angle: blur copies, a hinged rotor's lead).
#[derive(Clone, Copy, Default)]
#[cfg_attr(not(windows), allow(dead_code))]
pub(crate) struct CyclicFit {
    /// Σ r rᵀ (xx, xy, yy) and Σ k r, each sample decayed by `CYCLIC_FIT_DECAY` per new one.
    a: [f64; 3],
    b: [f64; 2],
}

/// Weight a sample keeps per newer one: a few frames of memory (2-8 blades per frame).
#[cfg_attr(not(windows), allow(dead_code))]
const CYCLIC_FIT_DECAY: f64 = 0.85;

#[cfg_attr(not(windows), allow(dead_code))]
impl CyclicFit {
    pub(crate) fn add(&mut self, r: [f64; 2], k: f64) {
        let d = CYCLIC_FIT_DECAY;
        self.a = [self.a[0] * d + r[0] * r[0], self.a[1] * d + r[0] * r[1], self.a[2] * d + r[1] * r[1]];
        self.b = [self.b[0] * d + k * r[0], self.b[1] * d + k * r[1]];
    }

    /// The fitted w (k = w · r); None until a few samples are in.
    pub(crate) fn weights(&self) -> Option<[f64; 2]> {
        let tr = self.a[0] + self.a[2];
        if !(tr > 2.0) {
            return None;
        }
        let l = 1e-3 * tr;
        let (xx, xy, yy) = (self.a[0] + l, self.a[1], self.a[2] + l);
        let det = xx * yy - xy * xy;
        let w = [(yy * self.b[0] - xy * self.b[1]) / det, (xx * self.b[1] - xy * self.b[0]) / det];
        w.iter().all(|x| x.is_finite()).then_some(w)
    }

    /// k for a blade along `r`; None until a few samples are in. A direction no blade has been
    /// seen along (a stopped two-blade rotor) gets no cyclic from the fit, which is all its blades
    /// need: they lie along the seen one.
    pub(crate) fn predict(&self, r: [f64; 2]) -> Option<f64> {
        let w = self.weights()?;
        Some(w[0] * r[0] + w[1] * r[1]).filter(|k| k.is_finite())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    type M3 = [[f64; 3]; 3];
    fn mul(a: &M3, b: &M3) -> M3 {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
    }
    fn m4(r: &M3, t: [f64; 3]) -> [f64; 16] {
        let mut x = [0.0; 16];
        for i in 0..3 {
            x[4 * i..4 * i + 3].copy_from_slice(&r[i]);
        }
        x[12..15].copy_from_slice(&t);
        x[15] = 1.0;
        x
    }
    fn close(a: [f64; 3], b: [f64; 3], what: &str) {
        assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-12), "{what}: {a:?} vs {b:?}");
    }
    /// A point through a row-vector matrix.
    fn at(m: &[f64; 16], p: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|j| p[0] * m[j] + p[1] * m[4 + j] + p[2] * m[8 + j] + m[12 + j])
    }

    /// The drawn mast and blades land where the plugin flies them, mirrored or not: the game draws
    /// `v·F·Pre·M` (F the definition's mirror, M the unmirrored part matrix, Pre the blade's pose:
    /// pitch, lift to the blade height, turn about the shaft), the plugin flies the mesh frame
    /// through `F·M` with `mast_lean` and `mast_hub`.
    #[test]
    fn drawn_mast_matches_the_flown_one() {
        let (c, s) = (0.6f64, 0.8f64);
        let part: M3 = [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]].map(|r| r.map(|v| 1.5 * v));
        let pos = [3.0, -2.0, 7.0];
        let (height, base, deg) = (0.5, 0.32, 12.0);
        for (sx, sz) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
            let f = [sx, 1.0, sz];
            let m = m4(&part, pos);
            let lean = Lean::of_part(&m, deg, base, 1.0, sz).unwrap();
            // Flown: the mesh frame through F·M.
            let flown = |p: V3| at(&m, [p.x * f[0], p.y * f[1], p.z * f[2]]);
            let flown_dir = |p: V3| {
                let o = flown(V3::ZERO);
                let q = flown(p);
                unit(std::array::from_fn(|k| q[k] - o[k])).unwrap()
            };
            // Drawn blade: pitch 0.2 rad about x, spun 0.7 rad about y, lifted to the blade height.
            let (cs, ss, cp, sp) = (0.7f64.cos(), 0.7f64.sin(), 0.2f64.cos(), 0.2f64.sin());
            let pre = mul(&[[1.0, 0.0, 0.0], [0.0, cp, sp], [0.0, -sp, cp]], &[[cs, 0.0, -ss], [0.0, 1.0, 0.0], [ss, 0.0, cs]]);
            let blade = m4(&mul(&pre, &part), at(&m, [0.0, height, 0.0]));
            let drawn = lean.matrix(&blade);
            close(at(&drawn, [0.0; 3]), flown(mast_hub(height, base, deg)), "hub");
            // The drawn shaft: the part's y through the lean; it stays square to the blade's span.
            close(lean.dir(unit([m[4], m[5], m[6]]).unwrap()), flown_dir(mast_lean(v3(0.0, 1.0, 0.0), deg)), "shaft");
            let span = unit([drawn[0], drawn[1], drawn[2]]).unwrap();
            assert!(dot(span, lean.dir(unit([m[4], m[5], m[6]]).unwrap())).abs() < 1e-12);
            // The hub mesh (no lift): its base stays put, its top goes where the flown hub is.
            let hub_mesh = lean.matrix(&m4(&part, pos));
            close(at(&hub_mesh, [0.0, base, 0.0]), flown(v3(0.0, base, 0.0)), "mast base");
            close(at(&hub_mesh, [0.0, height, 0.0]), flown(mast_hub(height, base, deg)), "mast top");
            // The cyclic axes (the mesh's x and z) turn with it.
            close(lean.dir(unit([sz * m[8], sz * m[9], sz * m[10]]).unwrap()), flown_dir(mast_lean(v3(0.0, 0.0, 1.0), deg)), "z");
            close(lean.dir(unit([sx * m[0], sx * m[1], sx * m[2]]).unwrap()), flown_dir(mast_lean(v3(1.0, 0.0, 0.0), deg)), "x");
        }
    }

    /// Coning lifts every tip alike; a tilted tip-path plane lifts the tips on its high side and
    /// drops them on its low side; the blade turns rigidly about the hub.
    #[test]
    fn blades_ride_the_cone_over_the_tip_path_plane() {
        let up = [0.0, 1.0, 0.0];
        // A blade spanning its mesh −x, spun so its tip points along world +x (mesh x = world −x).
        let blade = m4(&[[-2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, -2.0]], [1.0, 2.0, 3.0]);
        let tip_dir = |m: &[f64; 16]| unit([-m[0], -m[1], -m[2]]).unwrap();
        let cone = Flap { up, disc: up, cone: 0.1 };
        let t = tip_dir(&cone.blade(&blade, 1.0));
        close(t, [0.1f64.cos(), 0.1f64.sin(), 0.0], "coned tip");
        // Plane tilted 0.2 rad down toward +x: the tip there drops by it, plus the coning.
        let tilt = 0.2f64;
        let disc = [tilt.sin(), tilt.cos(), 0.0];
        let flap = Flap { up, disc, cone: 0.1 };
        let got = flap.blade(&blade, 1.0);
        close(tip_dir(&got), [(0.1 - tilt).cos(), (0.1 - tilt).sin(), 0.0], "tilted plane, low side");
        // The opposite blade (tip along −x) rises on the high side.
        let other = m4(&[[2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 2.0]], [1.0, 2.0, 3.0]);
        close(tip_dir(&flap.blade(&other, 1.0)), [-(0.1 + tilt).cos(), (0.1 + tilt).sin(), 0.0], "high side");
        // Across the tilt, only the coning.
        let side = m4(&[[0.0, 0.0, -2.0], [0.0, 2.0, 0.0], [2.0, 0.0, 0.0]], [1.0, 2.0, 3.0]);
        close(tip_dir(&flap.blade(&side, 1.0)), [0.0, 0.1f64.sin(), 0.1f64.cos()], "across");
        // Rigid about the hub: origin kept, rows keep their lengths and right angles.
        assert_eq!(got[12..16], blade[12..16]);
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| got[4 * i + k] * got[4 * j + k]).sum();
                assert!((d - if i == j { 4.0 } else { 0.0 }).abs() < 1e-12);
            }
        }
        // A mirrored definition (x mirror) spans the mesh +x in the world: same tip, same flap.
        let mirrored = m4(&[[2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, -2.0]], [1.0, 2.0, 3.0]);
        let m = flap.blade(&mirrored, -1.0);
        close(unit([m[0], m[1], m[2]]).unwrap(), [(0.1 - tilt).cos(), (0.1 - tilt).sin(), 0.0], "mirrored");
    }
}

#[cfg(test)]
mod pitch_tests {
    use super::*;

    /// Collective draws at the model's 90° per input, cyclic at its 0.2 rad, whatever the mirror;
    /// a clamped blade takes its cyclic from the fit.
    #[test]
    fn collective_and_cyclic_draw_at_the_models_angles() {
        let (bp, cr) = (crate::physics::model::BLADE_PITCH_RAD, crate::physics::model::CYCLIC_RAD);
        let w = [0.8, -0.6]; // full stick
        let k_at = |psi: f64| w[0] * psi.cos() + w[1] * psi.sin();
        for v88 in [1.0, -1.0] {
            for sign in [1.0, -1.0] {
                let game = |c: f64, k: f64| sign * -0.75 * v88 * (c + k).clamp(-1.0, 1.0);
                let p = Pitch { collective: 0.6, cyclic: 1.0, airscrew: true, back: false };
                let want = |k: f64| sign * -v88 * (bp * 0.6 + cr * k);
                let mut fit = CyclicFit::default();
                // A three-blade rotor turning: unclamped blades read k exactly and feed the fit.
                for step in 0..40 {
                    for i in 0..3 {
                        let psi = 0.37 * step as f64 + i as f64 * 2.0 * std::f64::consts::PI / 3.0;
                        let u = game_input(game(0.6, k_at(psi)), v88, sign);
                        let k = if unclamped(u) {
                            fit.add([psi.cos(), psi.sin()], u - 0.6);
                            u - 0.6
                        } else {
                            fit.predict([psi.cos(), psi.sin()]).unwrap_or(u - 0.6)
                        };
                        if step > 2 {
                            assert!((plugin_pitch(k, p, v88, sign) - want(k_at(psi))).abs() < 1e-3, "psi {psi}: k {k} vs {}", k_at(psi));
                        }
                    }
                }
            }
        }
    }

    /// A stopped two-blade rotor: only one line is ever seen, and that is all it needs.
    #[test]
    fn cyclic_fit_on_a_stopped_two_blade_rotor() {
        let mut fit = CyclicFit::default();
        for _ in 0..10 {
            fit.add([0.6, 0.8], 0.5);
        }
        assert!((fit.predict([-0.6, -0.8]).unwrap() + 0.5).abs() < 1e-2);
    }

    #[test]
    fn thrust_turn_tilts_the_spinner_down_and_right() {
        // Spinner along the part's y, the vehicle's up along the part's z, right along its x.
        let (up, right) = (v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0));
        let [_, y, _] = thrust_turn(up, right, 0.0, 3.0);
        assert!((y.z + 3f64.to_radians().sin()).abs() < 1e-12 && y.x.abs() < 1e-12, "down: {y:?}");
        let [_, y, _] = thrust_turn(up, right, 2.0, 0.0);
        assert!((y.x - 2f64.to_radians().sin()).abs() < 1e-12 && y.z.abs() < 1e-12, "right: {y:?}");
        // Still a rotation; a propeller facing up has no down to tilt toward.
        let e = thrust_turn(up, right, 4.0, -5.0);
        assert!((e[0].cross(e[1]).dot(e[2]) - 1.0).abs() < 1e-12);
        assert_eq!(thrust_turn(v3(0.0, 1.0, 0.0), right, 0.0, 5.0)[1], v3(0.0, 1.0, 0.0));
    }
}
