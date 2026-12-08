//! Rotor heads drawn by hub type: the plugin's own hub, grips, swashplate and links in place of
//! the game's hub mesh and blade grips (docs/HUB_MODELS.md). Pure: meshes are built from shapes
//! (`shape`) sized to the rotor (`Fit`), and `pose` places every piece for a rotor state
//! (`Input`), so the game hooks and the preview tool (`tools/hubview`) draw the same thing.
//!
//! Frame: the part's mesh frame, y up the shaft, the hub at the blade height. Blade i points
//! along `dir(ψ_i) = (−cos ψ, 0, sin ψ)` (the game's blades span mesh −x) and moves toward +z
//! (its leading edge, mesh +z) as ψ grows. Pitch θ > 0 is nose up.

pub mod asset;
pub mod blade;
pub mod m;
pub mod part;
pub mod shape;
mod hinged;
mod hingeless;
mod swash;
mod teeter;

use crate::rotor::bladebend;
use m::*;
pub use shape::Mesh;

/// How the head looks and moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Look {
    /// Bell UH-1: two blades on a yoke that rocks on the mast, stabilizer bar.
    Teetering,
    /// Fully articulated: flap and lag hinges per blade.
    Hinged,
    /// Bo 105: rigid hub, the blade roots bend.
    Hingeless,
    /// Kamov Ka-32 coaxial (articulated, `hinged::Style`): the lower rotor's drive shaft runs up
    /// to the part's top power connection; the upper rotor ends in a fairing.
    KamovLower,
    KamovUpper,
}

impl Look {
    pub const ALL: [Look; 5] = [Look::Teetering, Look::Hinged, Look::Hingeless, Look::KamovLower, Look::KamovUpper];

    /// The head family its geometry and blades follow (the Kamov heads are articulated).
    pub fn family(self) -> Look {
        match self {
            Look::KamovLower | Look::KamovUpper => Look::Hinged,
            l => l,
        }
    }

    /// What a part's hub setting draws (`hub`: None = `Hub::DEFAULT`). Teetering needs two
    /// blades; with more it is drawn articulated, the nearest head with flapping hinges.
    pub fn of(hub: Option<crate::physics::prop::Hub>, blades: u32) -> Look {
        use crate::physics::prop::Hub;
        match Hub::of(hub) {
            Hub::Teetering if blades == 2 => Look::Teetering,
            Hub::Teetering | Hub::Hinged => Look::Hinged,
            Hub::Hingeless => Look::Hingeless,
            Hub::CoaxialLower => Look::KamovLower,
            Hub::CoaxialUpper => Look::KamovUpper,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Look::Teetering => "Teetering (UH-1)",
            Look::Hinged => "Articulated (Puma)",
            Look::Hingeless => "Hingeless (Bo 105)",
            Look::KamovLower => "Coaxial lower (Ka-32)",
            Look::KamovUpper => "Coaxial upper (Ka-32)",
        }
    }
}

/// A rotor's size, part frame metres at the part's blade scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    /// Hub centre: the blade height.
    pub height: f64,
    /// Lowest the swashplate and its rods may reach (top of the part's base where it is solid).
    pub floor: f64,
    /// Highest any piece may reach (a stacked part sits above).
    pub ceiling: f64,
    /// Where the aerofoil starts (the grip ends), its chord and thickness there, and the tip.
    pub cut: f64,
    pub chord: f64,
    pub thick: f64,
    pub radius: f64,
    /// Where the flight model's blade starts (`defs::PropDef::root`), for its twist.
    pub root: f64,
    pub blades: usize,
    /// The game's blade scale (`defs::PropDef::scale`): the blade mesh is drawn at it.
    pub scale: f64,
    /// Where the part's base has mounts for the swashplate's actuators (else they stand on the
    /// floor under the plate).
    pub mounts: Option<Mounts>,
    /// Blade width, × the part's own (`marks` `bw:`): the blades' chord and thickness, which
    /// `chord` and `thick` already include.
    pub width: f64,
    /// Height the mast leans about (`defs::PropDef::mast_base`, `bladepose::mast_hub`).
    pub pivot: f64,
    /// Mast tilt, rad (`marks` `mt:`): the head leans about `pivot` toward the part's +z
    /// (`bladepose::mast_lean`); poses are in the leaned shaft's frame. The base does not lean, so
    /// the swashplate keeps clear of it by the lean.
    pub mast: f64,
    /// Height of the part's top power connection (a coaxial part's, for the rotor stacked on
    /// it): the game draws its octagon there, so a drive shaft rises from the head to meet it.
    pub port: Option<f64>,
}

/// Actuator mounts on a part's base: `n` of them at radius `r`, height `y`, the first at
/// azimuth `phase` (`dir`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mounts {
    pub r: f64,
    pub y: f64,
    pub n: usize,
    pub phase: f64,
}

/// What a modelled head changes on the part's base, by the base's mesh file name: the height to
/// strip it down to (part frame, m) and the actuator mounts left on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaseFit {
    pub strip: f64,
    pub mounts: Mounts,
}

/// Blade cross-section at radius `r` (scale 1): chord and thickness, from the triangles' cuts.
fn section(m: &bladebend::Mesh, r: f64) -> Option<(f64, f64)> {
    let (mut zl, mut zh, mut yl, mut yh) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    let x = -r;
    for t in m.indices.chunks_exact(3) {
        let p: [V3; 3] = std::array::from_fn(|k| m.verts[t[k] as usize].pos.map(|c| c as f64));
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (pa, pb) = (p[a], p[b]);
            if (pa[0] - x) * (pb[0] - x) < 0.0 {
                let s = (x - pa[0]) / (pb[0] - pa[0]);
                let q = lerp(pa, pb, s);
                (zl, zh, yl, yh) = (zl.min(q[2]), zh.max(q[2]), yl.min(q[1]), yh.max(q[1]));
            }
        }
    }
    (zl < zh).then_some((zh - zl, yh - yl))
}

/// Where a game blade's grip ends and its aerofoil starts (scale 1): just outboard of the last
/// section, from the root, that is about as thick as it is wide (grip, shank), with the chord and
/// thickness there. None if the blade has no such root (it starts with its aerofoil).
pub fn aerofoil_start(m: &bladebend::Mesh) -> Option<(f64, f64, f64)> {
    let span = bladebend::span_of(m)?;
    let (root, tip) = (span.root, span.root + span.len);
    let step = 0.005;
    let mut last_round = None;
    let mut r = root + step;
    while r < root + 0.5 * (tip - root) {
        if let Some((c, t)) = section(m, r) {
            if t > 0.55 * c {
                last_round = Some(r);
            }
        }
        r += step;
    }
    let cut = last_round? + 0.012;
    let (c, t) = section(m, cut + 0.01)?;
    Some((cut, c, t))
}

impl Fit {
    /// From the definition's blade mesh (scale 1) and placement: `height` the blade height,
    /// `floor`/`ceiling` from the part's base and outline, `scale` the blade scale.
    pub fn of_blade(m: &bladebend::Mesh, height: f64, floor: f64, ceiling: f64, blades: usize, scale: f64) -> Option<Fit> {
        let span = bladebend::span_of(m)?;
        let (cut, chord, thick) = aerofoil_start(m)?;
        // As `PropDef::measure`: the blade's nearest point to the shaft.
        let root = m.verts.iter().map(|v| (v.pos[0] as f64).hypot(v.pos[2] as f64)).fold(f64::MAX, f64::min);
        Some(Fit { height, floor, ceiling, cut: cut * scale, chord: chord * scale, thick: thick * scale, radius: (span.root + span.len) * scale, root: root * scale, blades, scale, mounts: None, width: 1.0, pivot: floor, mast: 0.0, port: None })
    }

    /// The blades `w` × as wide (chord and thickness; the grips hold them).
    pub fn widened(self, w: f64) -> Fit {
        Fit { chord: self.chord * w / self.width, thick: self.thick * w / self.width, width: w, ..self }
    }

    /// The cut blade's scale in its grip: the part's blade scale, widened across the span.
    pub fn blade_scale(&self) -> Xf {
        Xf::scale([self.scale, self.scale * self.width, self.scale * self.width])
    }

    /// A lean of the mast by `mast` (rad) as a map of the part frame.
    pub fn lean(&self, mast: f64) -> Xf {
        Xf::about(X, mast, [0.0, self.pivot, 0.0])
    }

    /// Where a mast of radius `r` starts, in the leaned frame: the floor, or with the mast tilted
    /// low enough that its foot's raised edge still reaches into the base (else a gap shows
    /// under it), plus a little.
    pub fn mast_foot(&self, r: f64) -> f64 {
        if self.mast == 0.0 {
            return self.floor;
        }
        let (s, c) = self.mast.abs().sin_cos();
        self.pivot + (self.floor - self.pivot - r * s) / c - 0.02 * self.unit()
    }

    /// How much more the grips turn than the blade's angle at 0.75 R (the flight model's): the
    /// blade's twist from the grip to there (`blade`).
    pub fn grip_pitch(&self) -> f64 {
        crate::physics::prop::rotor_twist(self.cut, self.radius, self.root)
    }

    /// The size the head is drawn at: its grips reach the cut.
    pub fn unit(&self) -> f64 {
        self.cut
    }

    /// Little room under the hub (the small parts): the heads pack their controls tighter.
    pub fn cramped(&self) -> bool {
        self.height - self.floor < 0.65 * self.cut
    }
}

/// The game's coaxial bases carry a dummy swashplate above their gearbox (four rods from feet on
/// the bottom plate to two plates, none of it moving); a modelled head strips it and stands its
/// own actuators on the feet.
pub fn base_fit(mesh_name: &str) -> Option<BaseFit> {
    let n = mesh_name.rsplit(['/', '\\']).next()?;
    // Gearbox top at 0.065; the rods (r 0.005) run from feet whose tops are at −0.067 to 0.095,
    // the plates to 0.145 / 0.165; the feet sit on the part's x and z axes.
    let r = match n {
        "component_coaxial_rotor_small_static.mesh" => 0.138,
        "component_coaxial_rotor_large_static.mesh" => 0.123,
        _ => return None,
    };
    Some(BaseFit { strip: 0.066, mounts: Mounts { r, y: -0.067, n: 4, phase: 0.0 } })
}

/// What `strip_base` cuts from the base: the triangles reaching above `top`.
pub fn strip_rest(m: &bladebend::Mesh, top: f64) -> Option<bladebend::Mesh> {
    let indices: Vec<u32> = m.indices.chunks_exact(3).filter(|t| t.iter().any(|&i| m.verts[i as usize].pos[1] as f64 > top)).flatten().copied().collect();
    let sub0 = m.subs.first()?;
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for &i in &indices {
        let p = m.verts[i as usize].pos;
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let aabb = [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]];
    (!indices.is_empty()).then(|| bladebend::Mesh { verts: m.verts.clone(), subs: vec![bladebend::Sub { first: 0, count: indices.len() as u32, flags: sub0.flags, aabb, tail: sub0.tail.clone() }], indices })
}

/// The base without what lies above `top`: whole triangles only (the dummy parts stand clear of
/// the gearbox's top face).
pub fn strip_base(m: &bladebend::Mesh, top: f64) -> Option<bladebend::Mesh> {
    let indices: Vec<u32> = m.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| m.verts[i as usize].pos[1] as f64 <= top)).flatten().copied().collect();
    let sub0 = m.subs.first()?;
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for &i in &indices {
        let p = m.verts[i as usize].pos;
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let aabb = [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]];
    (!indices.is_empty()).then(|| bladebend::Mesh { verts: m.verts.clone(), subs: vec![bladebend::Sub { first: 0, count: indices.len() as u32, flags: sub0.flags, aabb, tail: sub0.tail.clone() }], indices })
}

/// The game's blade with its grip cut off at `cut` (scale 1, mesh −x): what the plugin's grips
/// hold. Triangles across the cut are clipped to it.
pub fn cut_blade(m: &bladebend::Mesh, cut: f64) -> Option<bladebend::Mesh> {
    let keep = |v: &bladebend::Vert| -(v.pos[0] as f64) >= cut;
    let mut verts: Vec<bladebend::Vert> = Vec::new();
    let mut indices = Vec::new();
    let mix = |a: &bladebend::Vert, b: &bladebend::Vert| {
        let (xa, xb) = (-(a.pos[0] as f64), -(b.pos[0] as f64));
        let s = ((cut - xa) / (xb - xa)) as f32;
        let l = |p: [f32; 3], q: [f32; 3]| [p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s, p[2] + (q[2] - p[2]) * s];
        bladebend::Vert { pos: l(a.pos, b.pos), rgba: a.rgba, normal: l(a.normal, b.normal) }
    };
    for t in m.indices.chunks_exact(3) {
        let v: [bladebend::Vert; 3] = std::array::from_fn(|k| m.verts[t[k] as usize]);
        let mut poly = Vec::with_capacity(4);
        for k in 0..3 {
            let (a, b) = (&v[k], &v[(k + 1) % 3]);
            if keep(a) {
                poly.push(*a);
            }
            if keep(a) != keep(b) {
                poly.push(mix(a, b));
            }
        }
        for k in 1..poly.len().saturating_sub(1) {
            for p in [poly[0], poly[k], poly[k + 1]] {
                indices.push(verts.len() as u32);
                verts.push(p);
            }
        }
    }
    if indices.is_empty() || verts.len() > 65535 {
        return None;
    }
    let sub0 = m.subs.first()?;
    let mut out = bladebend::Mesh {
        verts,
        indices: indices.clone(),
        subs: vec![bladebend::Sub { first: 0, count: indices.len() as u32, flags: sub0.flags, aabb: sub0.aabb, tail: sub0.tail.clone() }],
    };
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for v in &out.verts {
        for i in 0..3 {
            lo[i] = lo[i].min(v.pos[i]);
            hi[i] = hi[i].max(v.pos[i]);
        }
    }
    out.subs[0].aabb = [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]];
    Some(out)
}

/// A rotor's state for the draw, part frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Input {
    /// Blade 0's azimuth, rad.
    pub azimuth: f64,
    /// Blade pitch θ0 + cyclic·(dir.x, dir.z), rad (the model's angles at 0.75 R).
    pub collective: f64,
    pub cyclic: [f64; 2],
    /// Tip-path-plane normal (unit), the coning (rad, the model's, about the shaft) and the part
    /// of it that is the blades bending.
    pub disc: V3,
    pub cone: f64,
    pub bend: f64,
    /// Lag of each blade behind its place, rad, and the cyclic lag (`lag_at`).
    pub lag: f64,
    pub lag_cyc: V3,
    /// Stabilizer bar's plane normal (unit; teetering heads).
    pub bar: V3,
}

impl Default for Input {
    fn default() -> Self {
        Input { azimuth: 0.0, collective: 0.0, cyclic: [0.0; 2], disc: Y, cone: 0.0, bend: 0.0, lag: 0.0, lag_cyc: [0.0; 3], bar: Y }
    }
}

pub fn dir(psi: f64) -> V3 {
    [-psi.cos(), 0.0, psi.sin()]
}

impl Input {
    /// Blade azimuths.
    pub fn psi(&self, i: usize, n: usize) -> f64 {
        self.azimuth + std::f64::consts::TAU * i as f64 / n as f64
    }
    /// The lag of the blade at azimuth `psi`, rad (+ behind its place).
    pub fn lag_at(&self, psi: f64) -> f64 {
        self.lag + dot(self.lag_cyc, dir(psi))
    }
    pub fn pitch_at(&self, psi: f64) -> f64 {
        let d = dir(psi);
        self.collective + self.cyclic[0] * d[0] + self.cyclic[1] * d[2]
    }
    /// The blade's flap from the hub (rad, tip up): coning plus the tip-path plane's rise.
    pub fn flap_at(&self, psi: f64) -> f64 {
        let d = dir(psi);
        let up = dot(self.disc, Y);
        self.cone + if up > 0.1 { (-dot(self.disc, d) / up).atan() } else { 0.0 }
    }
    /// Tilt of a plane with normal `n` along direction `d`: rise per unit run (as an angle).
    pub fn tilt_along(n: V3, d: V3) -> f64 {
        let up = dot(n, Y);
        if up > 0.1 {
            (-dot(n, d) / up).atan()
        } else {
            0.0
        }
    }
}

/// Which shape a placed piece draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    /// One of the head's meshes (`Kit::meshes`).
    Mesh(usize),
    /// Blade i (the cut blade, `Placed::bend` its bend).
    Blade(usize),
}

/// A piece where it is drawn. `turns`: it turns with the rotor (drawn in blur copies); `blade`:
/// it rides on that blade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub piece: Piece,
    pub xf: Xf,
    pub turns: bool,
    pub blade: Option<usize>,
    /// Blades: the bend (rad, tip angle above the unbent blade seen from its root).
    pub bend: f64,
}

/// A head built for one rotor and look.
#[derive(Clone, Debug)]
pub struct Kit {
    pub look: Look,
    pub fit: Fit,
    pub meshes: Vec<(&'static str, Mesh)>,
    /// The drive shaft up to a top power connection (`Fit::port`).
    shaft: Option<usize>,
    /// Where the grips hold the blade (`blade::make`).
    pub grip: blade::Grip,
    geo: Geo,
}

#[derive(Clone, Debug)]
enum Geo {
    Teeter(teeter::Geo),
    Hinged(hinged::Geo),
    Hingeless(hingeless::Geo),
}

/// Kinematic checks of one pose: how far each link is from its length (m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Check {
    /// Links of fixed length (pitch links, control tubes, damper links): how far from it.
    pub link_error: f64,
    /// Scissors pulled past their reach: how far their knee would open.
    pub scissors: f64,
}

/// The game's coaxial shaft end under the top connection: an open octagon, corners at this radius
/// (`component_coaxial_rotor_small.mesh`, m).
const GAME_SHAFT_END: f64 = 0.0676;

pub fn build(look: Look, fit: Fit) -> Kit {
    let mut meshes = Vec::new();
    let (geo, grip) = match look {
        Look::Teetering => (Geo::Teeter(teeter::build(&fit, &mut meshes)), teeter::grip(&fit)),
        Look::Hinged => (Geo::Hinged(hinged::build(&fit, &mut meshes, hinged::Style::Puma)), hinged::grip(&fit)),
        Look::KamovLower => (Geo::Hinged(hinged::build(&fit, &mut meshes, hinged::Style::KamovLower)), hinged::grip(&fit)),
        Look::KamovUpper => (Geo::Hinged(hinged::build(&fit, &mut meshes, hinged::Style::KamovUpper)), hinged::grip(&fit)),
        Look::Hingeless => (Geo::Hingeless(hingeless::build(&fit, &mut meshes)), hingeless::grip(&fit)),
    };
    // Drive shaft from the hub to the top power connection, open on top where the game's
    // octagon sits (as the game's coaxial hubs end). The lower Kamov head's is a thick column
    // from its drive collar; the upper one ends in its fairing instead.
    let shaft = fit.port.filter(|&y| y > fit.height + 0.02 && look != Look::KamovUpper).map(|y| {
        new_mesh(&mut meshes, "port_shaft", |b| {
            if look == Look::KamovLower {
                let u = fit.unit();
                let from = fit.height + asset::piece("hinged/kamov_collar").mark("drive").map_or(0.13, |p| p[1]) * u;
                let col = asset::piece("hinged/kamov_drive");
                // At least as wide as the game's shaft end, so the connection's marker lies inside.
                let w = u.max(GAME_SHAFT_END / col.mesh.radius().max(1e-6));
                b.put_mesh(&col.stretched((y - from) / u), Xf::tr([0.0, from, 0.0]) * Xf::scale([w, u, w]));
            } else {
                // Metres: its lip is the game's connection ring.
                b.put_mesh(&asset::piece("common/drive_shaft").stretched(y - fit.height), Xf::tr([0.0, fit.height, 0.0]));
            }
        })
    });
    Kit { look, fit, meshes, shaft, grip, geo }
}

pub fn pose(kit: &Kit, inp: &Input) -> (Vec<Placed>, Check) {
    let mut out = Vec::new();
    let check = match &kit.geo {
        Geo::Teeter(g) => teeter::pose(g, &kit.fit, inp, &mut out),
        Geo::Hinged(g) => hinged::pose(g, &kit.fit, inp, &mut out),
        Geo::Hingeless(g) => hingeless::pose(g, &kit.fit, inp, &mut out),
    };
    if let Some(m) = kit.shaft {
        put(&mut out, m, Xf::rot(Y, inp.azimuth), None);
    }
    // The mast's lean carries the whole head; the swashplate's feet were placed so they land on
    // the part's base (`Swash::place`).
    if kit.fit.mast != 0.0 {
        let lean = kit.fit.lean(kit.fit.mast);
        for p in &mut out {
            p.xf = lean * p.xf;
        }
    }
    (out, check)
}

/// Add a mesh built by `f`, returning its index.
fn new_mesh(meshes: &mut Vec<(&'static str, Mesh)>, name: &'static str, f: impl FnOnce(&mut shape::B)) -> usize {
    let mut m = Mesh::default();
    f(&mut shape::B::new(&mut m));
    meshes.push((name, m));
    meshes.len() - 1
}

/// A turning piece.
fn put(out: &mut Vec<Placed>, mesh: usize, xf: Xf, blade: Option<usize>) {
    out.push(Placed { piece: Piece::Mesh(mesh), xf, turns: true, blade, bend: 0.0 });
}

/// A piece fixed to the airframe (stationary swashplate, servos).
fn put_still(out: &mut Vec<Placed>, mesh: usize, xf: Xf) {
    out.push(Placed { piece: Piece::Mesh(mesh), xf, turns: false, blade: None, bend: 0.0 });
}

/// The elbow of a two-link chain from `a` to `c` (lengths `l1`, `l2`), bending toward `side`.
pub fn elbow(a: V3, c: V3, l1: f64, l2: f64, side: V3) -> V3 {
    let ac = sub(c, a);
    let d = len(ac).clamp(1e-6, l1 + l2 - 1e-6);
    let u = unit_or(ac, Y);
    let x = (d * d + l1 * l1 - l2 * l2) / (2.0 * d);
    let h = (l1 * l1 - x * x).max(0.0).sqrt();
    let w = unit_or(sub(side, mul(u, dot(side, u))), unit_or(cross(u, X), Z));
    add(add(a, mul(u, x)), mul(w, h))
}

#[cfg(test)]
mod tests;
