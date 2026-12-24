//! F9 flight data readout, 3D force/CoG/CoL/CoT arrows, propwash, and render matrix smoothing.

use std::sync::atomic::Ordering;
use std::sync::{LazyLock, Mutex};

use imgui::{self, Condition, Ui};

use super::Overlay;
use crate::gui::view;
use crate::gui::widgets::*;
use crate::logging::log_line;
use crate::math::{xf_dir, xf_point, V3};
use stormworks_core::canvas2d::Canvas;

/// F9 is on: the force arrows draw in the in-flight pre-UI pass.
pub(crate) static FLIGHT_DATA_ON: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

impl Overlay {
    /// FAR-style flight data for the vehicles the plugin flies (click-through: never takes keys).
    pub(super) fn draw_flight_data(&mut self, ui: &Ui) {
        let mut data = crate::game::flight::DEBUG.lock().map(|d| d.clone()).unwrap_or_default();
        // Fastest first, but an order once shown holds until one is clearly faster: a missile on its
        // rail and the aircraft carrying it must not trade places each time their speeds cross.
        let order = &mut self.flight_order;
        order.retain(|id| data.iter().any(|v| v.id == *id));
        order.extend(data.iter().map(|v| v.id).filter(|id| !order.contains(id)).collect::<Vec<_>>());
        let speed = |id: u32| data.iter().find(|v| v.id == id).map_or(0.0, |v| v.airspeed);
        for i in 1..order.len() {
            let mut j = i;
            while j > 0 && speed(order[j]) > speed(order[j - 1]) * 1.1 + 5.0 {
                order.swap(j, j - 1);
                j -= 1;
            }
        }
        data.sort_by_key(|v| order.iter().position(|id| *id == v.id));
        let flags =
            imgui::WindowFlags::NO_INPUTS | imgui::WindowFlags::NO_FOCUS_ON_APPEARING | imgui::WindowFlags::ALWAYS_AUTO_RESIZE | imgui::WindowFlags::NO_NAV;
        ui.window("Flight data##flight").position([12.0, 120.0], Condition::FirstUseEver).bg_alpha(0.75).flags(flags).build(|| {
            if data.is_empty() {
                if crate::game::flight::setting(crate::game::flight::S_FLY).load(Ordering::Relaxed) {
                    ui.text_colored(DIM, "No vehicle in flight");
                } else {
                    ui.text_colored(WARN, "Plugin flight model is off (F7, Settings)");
                }
            }
            for (n, v) in data.iter().take(3).enumerate() {
                if n > 0 {
                    ui.dummy([0.0, 6.0]);
                }
                ui.text(format!("Vehicle {}", v.id));
                if !v.designations.is_empty() {
                    ui.same_line_with_spacing(0.0, 10.0);
                    ui.text_colored(DIM, &v.designations);
                }
                flight_vehicle(ui, n, v);
            }
        });
    }
}

/// One vehicle's block in the F9 flight data: label / value pairs in two columns, then its
/// propellers and rotors.
fn flight_vehicle(ui: &Ui, n: usize, v: &crate::game::flight::VehicleDebug) {
    type Cell = (&'static str, String, Option<[f32; 4]>);
    let rows = |id: &str, rows: &[[Cell; 2]]| {
        let cols = [("", 1.0), ("", 1.0), ("", 1.15), ("", 0.85)];
        let Some(_t) = f9_table(ui, &format!("{id}{n}"), &cols) else { return };
        for row in rows {
            ui.table_next_row();
            for (j, (k, val, col)) in row.iter().enumerate() {
                ui.table_set_column_index(2 * j);
                ui.text_colored(DIM, k);
                ui.table_set_column_index(2 * j + 1);
                right(ui, val, *col);
            }
        }
    };
    // kN, and the weight of that many kg.
    let kn = |f: f64| format!("{:.1} kN", f / 1000.0);
    let sea = f64::from_bits(crate::physics::model::SEA_LEVEL_RHO.load(Ordering::Relaxed)).max(1e-6);
    heading(ui, "Air");
    rows(
        "##air",
        &[
            [("Airspeed", format!("{:.1} m/s", v.airspeed), None), ("Mach", format!("{:.2}", v.mach), None)],
            [("", format!("{:.0} km/h", v.airspeed * 3.6), Some(DIM)), ("", format!("{:.0} kt", v.airspeed * 1.943_84), Some(DIM))],
            [("Altitude", format!("{:.0} m", v.alt), None), ("Dyn. pressure", format!("{:.2} kPa", v.q / 1000.0), None)],
            [("Density", format!("{:.3} kg/m³", v.rho), None), ("", format!("{:.0}% sea level", v.rho / sea * 100.0), Some(DIM))],
            [("AoA", format!("{:.1}°", v.aoa.to_degrees()), None), ("Sideslip", format!("{:.1}°", v.beta.to_degrees()), None)],
        ],
    );
    // Coefficients are lift and drag over q·S: meaningless near standstill (hover, taxi).
    let slow = v.airspeed < 5.0;
    let coef = |c: f64, d: usize| if slow { "-".to_string() } else { format!("{c:.d$}") };
    let ld = if v.drag > 1e-6 && !slow { format!("{:.1}", v.lift / v.drag) } else { "-".into() };
    let w = v.weight.max(1e-9);
    let thrust = v.thrust_exact.unwrap_or(v.thrust);
    heading(ui, "Wings and body");
    rows(
        "##aero",
        &[
            [("CL", coef(v.cl, 3), None), ("CD", coef(v.cd, 4), None)],
            [("Lift", kn(v.lift), None), ("L/D", ld, None)],
            [("Drag", kn(v.drag), None), ("Lift / weight", format!("{:.2}", v.lift / w), None)],
        ],
    );
    heading(ui, "Vehicle");
    let mut vehicle = vec![
        [("Mass", format!("{:.2} t", v.mass / 1000.0), None), ("Physics step", format!("{:.1} ms", v.step * 1000.0), Some(DIM))],
        [("Thrust", kn(thrust), None), ("Thrust / weight", format!("{:.2}", thrust / w), None)],
    ];
    if let Some(sm) = v.margin {
        let pct = sm / v.mac.max(1e-6) * 100.0;
        let col = if sm >= 0.0 { GOOD } else { BAD };
        vehicle.push([("Static margin", format!("{pct:.0}% MAC"), Some(col)), ("", if sm >= 0.0 { "stable".into() } else { "unstable".into() }, Some(col))]);
    }
    if let Some((h, phi)) = v.ground.filter(|g| g.1 < 0.99) {
        vehicle.push([("Ground effect", format!("{h:.1} m"), None), ("Induced drag", format!("×{phi:.2}"), None)]);
    }
    if crate::game::flight::WING_FLEX.load(Ordering::Relaxed) {
        let fl_col = if v.flex_flutter >= 1.0 { Some(BAD) } else if v.flex_strain >= 0.75 { Some(WARN) } else { None };
        vehicle.push([
            ("Wing flex", format!("{:+.3} m / {:+.1}°", v.flex_tip_m, v.flex_twist_deg), fl_col),
            ("Strain", format!("{:.0}%", v.flex_strain * 100.0), fl_col),
        ]);
    }
    rows("##veh", &vehicle);
    ui.text_colored(DIM, format!("Thrust from {}", if v.thrust_source.is_empty() { "nothing" } else { &v.thrust_source }));
    if v.flex_flutter >= 1.0 {
        swatch(ui, BAD, &format!("Wing flutter (index {:.1})", v.flex_flutter));
    }
    if v.stalled > 0 {
        swatch(ui, BAD, &format!("Stall: {} of {} panels", v.stalled, v.panels));
    }
    if v.props.is_empty() {
        return;
    }
    heading(ui, "Propellers and rotors");
    let cols = [("", 1.5), ("Shaft RPS", 0.8), ("Blade RPS", 0.8), ("Angle", 0.55), ("Thrust", 0.7), ("Power", 0.7), ("", 0.85)];
    let Some(_t) = f9_table(ui, &format!("##props{n}"), &cols) else { return };
    headers(ui, &cols, 1);
    for p in &v.props {
        ui.table_next_row();
        ui.table_set_column_index(0);
        ui.text(&p.name);
        ui.table_set_column_index(1);
        right(ui, &format!("{:.1}", p.shaft), None);
        ui.table_set_column_index(2);
        right(ui, &format!("{:.1}", p.rps), None);
        ui.table_set_column_index(3);
        right(ui, &format!("{:.1}°", p.blade_deg), if p.stalled > 0.05 { Some(BAD) } else { None });
        ui.table_set_column_index(4);
        right(ui, &kn(p.thrust), None);
        ui.table_set_column_index(5);
        right(ui, &format!("{:.0} kW", p.power / 1000.0), None);
        ui.table_set_column_index(6);
        // A few % is one azimuth step of the outer blade; more is a real stall.
        if p.stalled > 0.05 {
            right(ui, &format!("Stall {:.0}%", p.stalled * 100.0), Some(BAD));
        } else if p.vrs > 0.05 {
            right(ui, &format!("Vortex ring {:.0}%", p.vrs * 100.0), Some(WARN));
        }
    }
}

/// FAR-style lift (green, cyan on the fuselage) and drag (red) arrows, one per surface, totals at the CoM,
/// drawn under the game's HUD.
pub(crate) fn draw_force_arrows_pre_ui(canvas: &mut Canvas, size: [f32; 2]) {
    if !FLIGHT_DATA_ON.load(Ordering::Relaxed) {
        return;
    }
    // The HUD draws inside the frame's render, before its snapshot is taken: camera and alpha are
    // this frame's, read live (the last snapshot as a fallback).
    let frame = match (crate::game::flight::render_frame(), crate::game::flight::main_viewproj()) {
        (Some((alpha, ts)), Some(vp)) => Some(crate::game::flight::FrameSnap { alpha, ts, vp }),
        _ => crate::game::flight::frame_snap(),
    };
    let Some(vp) = frame.map(|f| f.vp).or_else(crate::game::flight::main_viewproj) else {
        return;
    };
    let data = crate::game::flight::DEBUG.lock().map(|d| d.clone()).unwrap_or_default();
    publish_track(&data);
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    let time = START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64();
    let arrow = |dl: &mut Canvas, from: V3, vec: V3, col: [f32; 4], thick: f32| {
        let (Some(a), Some(b)) = (view::project(&vp, from, size), view::project(&vp, from + vec, size)) else {
            return;
        };
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dy * dy).sqrt();
        if len < 2.0 {
            return;
        }
        let (ux, uy, h) = (dx / len, dy / len, (len * 0.3).min(8.0 + 3.0 * thick));
        let l = [b[0] - ux * h - uy * h * 0.5, b[1] - uy * h + ux * h * 0.5];
        let r = [b[0] - ux * h + uy * h * 0.5, b[1] - uy * h - ux * h * 0.5];
        let base = [b[0] - ux * h * 0.8, b[1] - uy * h * 0.8];
        let outline = [0.0, 0.0, 0.0, 0.6];
        dl.line(a, base, outline, thick + 3.0);
        dl.triangle_stroke(b, l, r, outline, 3.0);
        dl.line(a, base, col, thick);
        dl.triangle_filled(b, l, r, col);
        dl.circle_filled(a, thick * 0.9, col);
    };
    for v in &data {
        // Logarithmic length: small loads stay visible, high-g supersonic loads don't fill the screen.
        // A surface arrow is 6.4 m at 1× weight, 10.3 m at 3×, 14.9 m at 10×; totals 1.2× those.
        let w = v.weight.max(1.0);
        let scaled = |f: V3, len: f64| {
            let n = f.len();
            if n < 1e-9 {
                V3::ZERO
            } else {
                f * (len * (1.0 + 4.0 * n / w).ln() / n)
            }
        };
        // Grid-local point on `body`, placed with the matrix the game drew it with (world fallback).
        let place_on = |body: usize, local: V3, world: V3| {
            smoothed_matrix(body, frame).map(|m| xf_point(&m, local)).filter(|p| (*p - world).len() < 100.0).unwrap_or(world)
        };
        // The CoM rides on the main body (the fuselage arrow's), shifted by the same render offset.
        let mut com_shift = V3::ZERO;
        for a in &v.arrows {
            let placed = smoothed_matrix(a.body, frame).map(|m| (xf_point(&m, a.local_at), xf_dir(&m, a.local_lift), xf_dir(&m, a.local_drag)));
            // Fall back to the physics-tick placement if the render matrix disagrees wildly (wrong frame).
            let (at, lift, drag) = match placed {
                Some(p) if (p.0 - a.at).len() < 100.0 => p, // the drawn pose trails physics by up to one tick
                _ => (a.at, a.lift, a.drag),
            };
            if !a.wing {
                com_shift = at - a.at;
                note_render_motion(at, (at - a.at).len());
            }
            arrow(canvas, at, scaled(lift, 4.0), if a.wing { [0.2, 1.0, 0.2, 1.0] } else { [0.2, 0.9, 1.0, 1.0] }, 4.0);
            arrow(canvas, at, scaled(drag, 4.0), [1.0, 0.25, 0.2, 1.0], 4.0);
        }
        // CG (yellow), live centre of lift (blue), centre of thrust (magenta) on the main body; the neutral
        // point (stability reference, hollow ring) too.
        let place = |(world, local): (V3, V3)| place_on(v.main_body, local, world);
        let cot = v.thrust_at.map(|(p, _)| p);
        for (pt, fill, label) in [(v.cg, [1.0, 0.85, 0.1, 1.0], "CG"), (v.lift_at, [0.25, 0.6, 1.0, 1.0], "CoL"), (cot, [1.0, 0.3, 1.0, 1.0], "CoT")] {
            let Some(s) = pt.and_then(|p| view::project(&vp, place(p), size)) else {
                continue;
            };
            canvas.circle_filled(s, 9.0, [0.0, 0.0, 0.0, 0.8]);
            canvas.circle_filled(s, 7.0, fill);
            canvas.text([s[0] + 11.0, s[1] - 8.0], fill, label);
        }
        if let Some(s) = v.col.and_then(|p| view::project(&vp, place(p), size)) {
            canvas.circle_stroke(s, 7.0, [0.0, 0.0, 0.0, 0.8], 4.0);
            canvas.circle_stroke(s, 7.0, [0.5, 0.9, 1.0, 1.0], 2.0);
            canvas.text([s[0] + 11.0, s[1] + 2.0], [0.5, 0.9, 1.0, 1.0], "NP");
        }
        if let Some((p, t)) = v.thrust_at {
            arrow(canvas, place(p), scaled(t, 4.8), [1.0, 0.3, 1.0, 1.0], 6.0);
        }
        for p in &v.props {
            // Point and direction on the propeller's body as the game drew it (world fallback, as above).
            let mat = smoothed_matrix(p.body, frame).filter(|m| (xf_point(m, p.hub.1) - p.hub.0).len() < 100.0);
            let dir = |(world, d): (V3, V3)| mat.map_or(world, |m| xf_dir(&m, d));
            let hub = place_on(p.body, p.hub.1, p.hub.0);
            // Each propeller's own force: red when it drags (windmilling, braking); its thrust only
            // when there are several, since one propeller's is the centre-of-thrust arrow.
            if p.thrust < 0.0 || v.props.len() > 1 {
                arrow(canvas, hub, scaled(dir(p.force), 4.0), if p.thrust < 0.0 { [1.0, 0.25, 0.2, 1.0] } else { [1.0, 0.3, 1.0, 1.0] }, 4.0);
            }
            // The load the drive has to meet: the air's torque and power, the 2 s peak, the stalled share.
            if let Some(sp) = view::project(&vp, hub, size) {
                let mut text = format!("{:.1} kNm  {:.0} kW (peak {:.0})", p.torque / 1000.0, p.power / 1000.0, p.peak_power / 1000.0);
                if p.stalled > 0.05 {
                    text += &format!("  stall {:.0}%", p.stalled * 100.0);
                }
                let at = [sp[0] + 12.0, sp[1] + 6.0];
                canvas.text([at[0] + 1.0, at[1] + 1.0], [0.0, 0.0, 0.0, 0.9], &text);
                canvas.text(at, [1.0, 0.85, 0.6, 1.0], &text);
            }
            if let Some((sl, [axis, wake], circ)) = p.wash {
                let sl = crate::physics::model::Slipstream { hub, axis: dir((sl.axis, axis)).norm(), wake: dir((sl.wake, wake)).norm(), ..sl };
                draw_propwash(canvas, time, &vp, size, sl, circ);
            }
        }
        let lift = v.arrows.iter().fold(V3::ZERO, |s, a| s + a.lift);
        let drag = v.arrows.iter().fold(V3::ZERO, |s, a| s + a.drag);
        arrow(canvas, v.com + com_shift, scaled(lift, 4.8), [1.0, 1.0, 0.2, 1.0], 6.0);
        arrow(canvas, v.com + com_shift, scaled(drag, 4.8), [1.0, 0.6, 0.1, 1.0], 6.0);
    }
}

/// A propeller's or rotor's slipstream (`Slipstream::wash_lines`) through the main camera.
fn draw_propwash(dl: &mut Canvas, time: f64, vp: &[f64; 16], size: [f32; 2], sl: crate::physics::model::Slipstream, circ: f64) {
    let (mut drawn, mut total) = (0u32, 0u32);
    for (a, b, alpha, thick) in sl.wash_lines(circ, time) {
        total += 1;
        if let (Some(a), Some(b)) = (view::project(vp, a, size), view::project(vp, b, size)) {
            drawn += 1;
            // Dark under-stroke: pale lines alone vanish against the sky.
            dl.line(a, b, [0.0, 0.1, 0.2, 0.8 * alpha], thick + 2.0);
            dl.line(a, b, [0.85, 0.97, 1.0, alpha], thick);
        }
    }
    // One line per ~10 s of drawing: tells "not drawn" from "drawn but hard to see".
    static CALLS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if cfg!(feature = "logging") && CALLS.fetch_add(1, Ordering::Relaxed) % 600 == 0 {
        log_line(&format!("propwash: {drawn} of {total} segments in view, radius {:.2} m, speeds {:.1} + {:.1} m/s, in-plane {:.1} m/s", sl.radius, sl.v0, sl.vi, sl.v_in));
    }
}

/// One log line per 600 frames: how often the fuselage arrow's render placement moved between frames
/// (every frame = interpolated, smooth; ~tick rate = the matrix is per physics tick) and its offset from physics.
fn note_render_motion(at: V3, off: f64) {
    static S: Mutex<(V3, u32, u32, f64)> = Mutex::new((V3::ZERO, 0, 0, 0.0));
    let mut s = S.lock().unwrap_or_else(|p| p.into_inner());
    if at != s.0 {
        s.2 += 1;
    }
    s.0 = at;
    s.1 += 1;
    s.3 = s.3.max(off);
    if s.1 >= 600 {
        log_line(&format!("arrows: render placement moved in {} of {} frames, max {:.2} m from tick position", s.2, s.1, s.3));
        *s = (at, 0, 0, 0.0);
    }
}

/// The exact matrix the game drew this body with in the frame `f`: its interpolation between the two
/// builds ending at `f.ts`, by `f.alpha`.
fn smoothed_matrix(body: usize, f: Option<crate::game::flight::FrameSnap>) -> Option<[f64; 16]> {
    // Exact: the matrix the game drew this body with (draw capture), when it was matched; this
    // frame's while its draw is still running (the HUD draws inside it), else the last frame's.
    if let Some(m) = crate::game::drawcap::drawn_now(body).or_else(|| crate::game::drawcap::drawn(body)) {
        diag(|d| d.cases[3] += 1);
        return Some(m);
    }
    let Some(f) = f else {
        return crate::game::flight::body_render_matrix(body);
    };
    let h = crate::game::flight::BUILT_HISTORY.lock().ok()?.get(&body).cloned().unwrap_or_default();
    let (prev, cur, case) = match h.iter().position(|(t, _)| *t == f.ts) {
        Some(i) => (h[i.saturating_sub(1)].1, h[i].1, 0),
        // The game built again after our last record (update thread hasn't reached our hook yet):
        // that build's pose is already in body+0x308.
        None if h.last().is_some_and(|(t, _)| *t < f.ts) => (h.last()?.1, crate::game::flight::body_built_matrix(body)?, 1),
        None => {
            let m = h.first().map(|x| x.1).or_else(|| crate::game::flight::body_built_matrix(body))?;
            (m, m, 2)
        }
    };
    diag(|d| {
        d.frames += 1;
        d.cases[case] += 1;
        d.alpha_min = d.alpha_min.min(f.alpha);
        d.alpha_max = d.alpha_max.max(f.alpha);
    });
    Some(interp(&prev, &cur, f.alpha))
}

#[derive(Default)]
struct Diag {
    frames: u32,
    cases: [u32; 4],
    alpha_min: f32,
    alpha_max: f32,
}

/// Smoothing diagnostics, one log line per 4000 samples.
fn diag(f: impl FnOnce(&mut Diag)) {
    static D: LazyLock<Mutex<Diag>> = LazyLock::new(|| Mutex::new(Diag { alpha_min: 9.0, ..Default::default() }));
    let mut d = D.lock().unwrap_or_else(|p| p.into_inner());
    f(&mut d);
    if d.frames + d.cases[3] >= 4000 {
        log_line(&format!(
            "arrows smoothing: {} exact from the draw, else {} matched a recorded build, {} one build newer, {} no match; alpha {:.2}..{:.2}",
            d.cases[3], d.cases[0], d.cases[1], d.cases[2], d.alpha_min, d.alpha_max
        ));
        *d = Diag { alpha_min: 9.0, ..Default::default() };
    }
}

/// The game's `matrix_interp_prev_cur` on f32 copies, translations taken relative to `cur` (exact: the
/// translation part is a linear lerp), so f32 keeps millimetres far from the origin.
fn interp(prev: &[f64; 16], cur: &[f64; 16], alpha: f32) -> [f64; 16] {
    let t = [cur[12], cur[13], cur[14]];
    let rel = |m: &[f64; 16]| -> [f32; 16] { std::array::from_fn(|k| (if (12..15).contains(&k) { m[k] - t[k - 12] } else { m[k] }) as f32) };
    let (p, c) = (rel(prev), rel(cur));
    let mut out = [0f32; 16];
    match stormworks_core::hook::get_orig(&crate::game::drawcap::ORIGINAL).or_else(|| crate::game::flight::MATRIX_INTERP.get().copied()) {
        Some(f) => unsafe { f(p.as_ptr(), c.as_ptr(), alpha, out.as_mut_ptr()) },
        None => out = std::array::from_fn(|k| p[k] + (c[k] - p[k]) * alpha),
    }
    std::array::from_fn(|k| out[k] as f64 + if (12..15).contains(&k) { t[k - 12] } else { 0.0 })
}

/// Bodies the next frame's draw capture should look for, with their recorded poses [build n-1, build n].
fn publish_track(data: &[crate::game::flight::VehicleDebug]) {
    let mut track: Vec<usize> = Vec::new();
    for a in data.iter().flat_map(|v| v.arrows.iter()) {
        if !track.contains(&a.body) {
            track.push(a.body);
        }
    }
    *crate::game::drawcap::TRACK.lock().unwrap_or_else(|p| p.into_inner()) = track;
}


