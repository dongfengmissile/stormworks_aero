//! Ray picking against posed collision hulls.

use super::hulls::Hull;
use crate::math::v3;
use crate::pose::Pose;

/// The part under the mouse: `at` is the view position (x right, y down, −1..1), `clip` the
/// camera's aero frame → clip space matrix (row vectors, `editor::WORLD_CLIP`), the hulls posed
/// by `poses`. Only parts with a collision shape can be picked.
pub fn pick(hulls: &[Hull], poses: &[Pose], clip: &[f64; 16], at: [f64; 2]) -> Option<u32> {
    let inv = invert4(clip)?;
    let un = |z: f64| {
        let v = [at[0], -at[1], z, 1.0];
        let r: [f64; 4] = std::array::from_fn(|k| (0..4).map(|i| v[i] * inv[i * 4 + k]).sum());
        (r[3].abs() > 1e-12).then(|| v3(r[0] / r[3], r[1] / r[3], r[2] / r[3]))
    };
    let (o, far) = (un(-1.0)?, un(1.0)?);
    let d = far - o;
    let mut best: Option<(f64, u32)> = None;
    for h in hulls {
        let h = h.moved(&poses.get(h.body).copied().unwrap_or(Pose::IDENTITY));
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for n in h.normals.iter() {
            let (lo, hi) = h.pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.dot(*n)), hi.max(p.dot(*n))));
            let (on, dn) = (o.dot(*n), d.dot(*n));
            if dn.abs() < 1e-12 {
                if on < lo || on > hi {
                    t1 = -1.0;
                    break;
                }
                continue;
            }
            let (a, b) = ((lo - on) / dn, (hi - on) / dn);
            t0 = t0.max(a.min(b));
            t1 = t1.min(a.max(b));
            if t0 > t1 {
                break;
            }
        }
        if t0 <= t1 && best.is_none_or(|(t, _)| t0 < t) {
            best = Some((t0, h.comp));
        }
    }
    best.map(|b| b.1)
}

fn invert4(m: &[f64; 16]) -> Option<[f64; 16]> {
    let mut a = *m;
    let mut inv = [0.0; 16];
    for i in 0..4 {
        inv[i * 5] = 1.0;
    }
    for c in 0..4 {
        let p = (c..4).max_by(|&x, &y| a[x * 4 + c].abs().total_cmp(&a[y * 4 + c].abs()))?;
        if a[p * 4 + c].abs() < 1e-15 {
            return None;
        }
        for k in 0..4 {
            a.swap(c * 4 + k, p * 4 + k);
            inv.swap(c * 4 + k, p * 4 + k);
        }
        let d = a[c * 4 + c];
        for k in 0..4 {
            a[c * 4 + k] /= d;
            inv[c * 4 + k] /= d;
        }
        for r in (0..4).filter(|&r| r != c) {
            let f = a[r * 4 + c];
            for k in 0..4 {
                a[r * 4 + k] -= f * a[c * 4 + k];
                inv[r * 4 + k] -= f * inv[c * 4 + k];
            }
        }
    }
    Some(inv)
}
