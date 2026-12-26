//! Volumetric GL afterburner, standing shock cells, heat haze, reverser jets
//! and compressor-surge bursts for modular jet nozzles.
//!
//! Each active [`NozzleVisual`] emits one camera-relative box per pass (near
//! faces from outside, far faces when the camera is inside). The fragment shader
//! ray-marches the box in the nozzle's local frame up to the scene depth buffer
//! (`gdepth`), combining additive emission with premultiplied soot.

use crate::math::{v3, V3};
use crate::modjet::snap::NozzleVisual;

/// Maximum draw distance from the camera, m.
pub const RANGE: f64 = 4000.0;

/// Distance from the box within which the camera is treated as inside (far faces drawn).
const INSIDE_M: f64 = 0.25;

/// Floats per vertex attribute, in location order (`VERTEX`).
pub const ATTRS: [usize; 8] = [4, 3, 3, 3, 3, 4, 4, 4];

/// One bounding-box vertex (28 floats).
pub type Vertex = [f32; 28];

pub const VERTEX: &str = "#version 330
layout(location = 0) in vec4 pos;
layout(location = 1) in vec3 origin;
layout(location = 2) in vec3 ax_z;
layout(location = 3) in vec3 ax_x;
layout(location = 4) in vec3 ax_y;
layout(location = 5) in vec4 geom;
layout(location = 6) in vec4 state;
layout(location = 7) in vec4 style;
uniform mat4 view_proj;
out vec3 v_rel;
out float v_w;
flat out vec3 f_origin, f_z, f_x, f_y;
flat out vec4 f_geom, f_state, f_style;
uniform sampler2D noise_tex;
flat out vec2 f_pulse;
flat out float f_visibility;
void main() {
    gl_Position = view_proj * vec4(pos.xyz, 1.0);
    v_w = gl_Position.w;
    v_rel = pos.xyz;
    f_origin = origin;
    f_z = ax_z;
    f_x = ax_x;
    f_y = ax_y;
    f_geom = geom;
    f_state = state;
    f_style = style;
    // Fade subpixel nozzles and the last part of the mesh draw range.
    float distance_m = max(length(origin), 1.0);
    f_visibility = smoothstep(0.0, 0.00065, geom.x / distance_m)
                 * (1.0 - smoothstep(2600.0, 4000.0, distance_m));
    // Independent high-frequency pressure and luminosity fluctuations.
    vec2 jitter = textureLod(noise_tex, vec2(style.z * 39.0 / 64.0, 0.71), 0.0).rg;
    f_pulse = 0.55 * sin(6.2831853 * fract(style.z * vec2(19.0, 23.0)))
            + 0.45 * (2.0 * jitter - 1.0);
}
";

// Both passes clip exactly the same camera rays against their own volumes.
macro_rules! volume_glsl {
    () => {
"#version 330
in vec3 v_rel;
in float v_w;
flat in vec3 f_origin, f_z, f_x, f_y;
// geom:  (nozzle radius, box end, box radius, box start), metres
// state: (dry thrust, wet power, surge flash or haze strength, Mach)
// style: (palette, reverser, flow phase, flow length in nozzle radii)
flat in vec4 f_geom, f_state, f_style;
flat in vec2 f_pulse;
flat in float f_visibility;
uniform sampler2D noise_tex;
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
uniform vec3 sun_col, amb_low, amb_high;
out vec4 color_out;

float decode_w(float d) {
    return (exp2(d * log2(202.0)) - 1.0) / 0.01;
}

// The renderer's two-channel 64x64 lattice supplies successive, offset
// slices of value noise. Integer flow rates tile across the clock wrap.
vec2 flow_noise(vec3 p) {
    vec3 a = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    vec2 shift = vec2(17.0, 29.0);
    vec2 uv = (a.xy + f.xy + 0.5 + shift * a.z) / 64.0;
    return mix(textureLod(noise_tex, uv, 0.0).rg,
               textureLod(noise_tex, uv + shift / 64.0, 0.0).rg, f.z) * 2.0 - 1.0;
}

void interval(out vec3 o, out vec3 d, out float t0, out float t1, out float view_step, out float scene_t) {
    float dist = max(length(v_rel), 1e-6);
    vec3 ray = v_rel / dist;
    // March in nozzle radii so a small engine has the same brightness as a
    // large one. Clip to the enclosing cylinder, even on rays from inside it.
    o = -vec3(dot(f_origin, f_x), dot(f_origin, f_y), dot(f_origin, f_z)) / f_geom.x;
    d = vec3(dot(ray, f_x), dot(ray, f_y), dot(ray, f_z));
    float dz = abs(d.z) < 1e-6 ? 1e-6 : d.z;
    vec2 caps = (f_geom.wy / f_geom.x - o.z) / dz;
    t0 = max(min(caps.x, caps.y), 0.0);
    t1 = max(caps.x, caps.y);
    float radius = f_geom.z / f_geom.x;
    float side = dot(d.xy, d.xy);
    if (side > 1e-10) {
        float mid = -dot(o.xy, d.xy) / side;
        vec2 closest = o.xy + d.xy * mid;
        float chord2 = radius * radius - dot(closest, closest);
        if (chord2 <= 0.0) discard;
        float half_len = sqrt(chord2 / side);
        t0 = max(t0, mid - half_len);
        t1 = min(t1, mid + half_len);
    } else if (dot(o.xy, o.xy) >= radius * radius) discard;

    view_step = max(v_w / dist, 1e-6) * f_geom.x;
    scene_t = decode_w(texelFetch(gdepth, ivec2(gl_FragCoord.xy), 0).r) / view_step;
    t1 = min(t1, scene_t);
    if (t1 <= t0) discard;
}
"
    };
}

pub const HAZE_FRAGMENT: &str = concat!(volume_glsl!(), "
uniform mat4 view_proj;
uniform sampler2D scene_copy;

// Guard every bilinear footprint, including both diffusion taps. A single
// depth lookup could accept background while the filter includes foreground.
vec4 refract_tap(vec2 px, float w) {
    px = clamp(px, vec2(0.5), target_size - 0.5);
    ivec2 lo = ivec2(floor(px - 0.5));
    ivec2 hi = min(lo + 1, ivec2(target_size) - 1);
    float near_d = min(min(texelFetch(gdepth, lo, 0).r, texelFetch(gdepth, hi, 0).r),
                       min(texelFetch(gdepth, ivec2(lo.x, hi.y), 0).r, texelFetch(gdepth, ivec2(hi.x, lo.y), 0).r));
    // interval clipped this ray to the scene. The original, unfiltered texel
    // stays behind the column even if an adjacent bilinear tap would not.
    if (decode_w(near_d) < w) return texelFetch(scene_copy, ivec2(gl_FragCoord.xy), 0);
    return textureLod(scene_copy, px / target_size, 0.0);
}

void main() {
    vec3 o, d;
    float t0, t1, view_step, scene_t;
    interval(o, d, t0, t1, view_step, scene_t);

    // Locate the centre of the visible hot column, not the proxy surface:
    // its faces change abruptly as the camera moves around the jet.
    float span = t1 - t0;
    float wet = f_state.y;
    vec3 rise = vec3(f_x.y, f_y.y, f_z.y);
    float weight = 0.0, moment = 0.0;
    for (int i = 0; i < 8; ++i) {
        float t = t0 + span * ((float(i) + 0.5) / 8.0);
        vec3 p = o + t * d;
        float u = p.z / f_style.w;
        float radius = 1.02 + 0.34 * wet + (1.24 + 0.70 * wet) * u;
        vec2 lift = rise.xy * u * u * (0.95 - 0.75 * wet);
        float feather = 1.0 - smoothstep(0.25, 0.92, length(p.xy - lift) / radius);
        // Dilution offsets the increasing path length across the widening cone.
        float density = feather * feather / radius * smoothstep(0.0, 0.85, p.z)
                      * exp2(-1.85 * u) * (1.0 - smoothstep(0.58, 1.0, u));
        weight += density;
        moment += density * t;
    }
    if (weight <= 0.001) discard;
    float t = moment / weight;
    vec3 p = o + t * d;
    float w = max(t * view_step, 0.001);
    float focal = 0.5 * target_size.y * length(vec3(view_proj[0].y, view_proj[1].y, view_proj[2].y));
    float pixels = focal * f_geom.x / w;
    float fade = smoothstep(1.0, 7.0, pixels) * exp(-w * fog_density);
    float column = 1.0 - exp(-weight * span * 0.28);
    float strength = f_state.z * column * fade;
    if (strength < 0.001) discard;

    // World-up drift, with streamwise eddies travelling ~19 radii/s.
    // Integer drift rates keep each octave seamless at the clock wrap.
    float time = f_style.z;
    vec2 convection = vec2(0.0);
    if (pixels > 10.0) {
        vec3 world = f_x * p.x + f_y * p.y + f_z * p.z;
        convection = flow_noise(1.7 * world - vec3(0.0, 4.0 * time, 0.0));
    }
    vec3 q = (p - 0.08 * p.z * rise) * vec3(5.4, 5.4, 2.9);
    q.xy += 0.65 * convection;
    q.z -= time * 56.0;
    vec2 eddy = flow_noise(q);
    vec2 ripple = flow_noise(2.0 * q + vec3(0.46 * eddy, time * 4.0));
    vec2 bend = 0.52 * convection + eddy + 0.62 * ripple;
    if (pixels > 16.0) {
        vec2 fine = flow_noise(4.0 * q + vec3(0.54 * ripple, -time * 7.0));
        bend += 0.32 * smoothstep(16.0, 32.0, pixels) * fine;
    }
    vec2 offset = bend * strength;
    offset /= sqrt(1.0 + dot(offset, offset));
    vec2 sample_px = gl_FragCoord.xy + offset * min(0.155 * pixels, 0.0145 * target_size.y);
    vec2 blur = (vec2(1.45, 1.15) + 0.55 * eddy) * strength;
    color_out = 0.5 * refract_tap(sample_px, w)
              + 0.25 * (refract_tap(sample_px - blur, w) + refract_tap(sample_px + blur, w));
}
");

pub const FRAGMENT: &str = concat!(volume_glsl!(), "
vec3 burner(vec3 p, float r, float axial_step, vec2 sight) {
    float wet = f_state.y;
    float lightoff = 1.0 - smoothstep(0.12, 0.53, wet);
    float z = max(p.z, 0.0);
    float u = z / (f_style.w * (1.12 - 0.18 * lightoff + 0.012 * f_pulse.x));
    float width = (0.87 + 0.07 * wet) * (1.0 - 0.82 * u * u);
    if (u >= 1.0 || r >= 1.18 * width) return vec3(0.0);

    // Keep the pressure wave stationary while fine filaments stream through
    // it. Stretch the noise eight times farther along the flow than across.
    float time = f_style.z;
    vec2 flow = flow_noise(vec3(p.xy * 5.6, z * 0.70 - time * 29.0));
    vec2 silk = flow_noise(vec3(p.xy * 14.4 + 0.28 * flow, z * 1.80 - time * 79.0));
    // Correlate a little of the shimmer along each chord so integration
    // doesn't average the finer striations away.
    float span = dot(p.xy, vec2(-sight.y, sight.x));
    vec2 filament = flow_noise(vec3(16.0 * span, 0.7 * flow.y, 2.0 * z - 83.0 * time));
    float streak = 1.0 + 0.22 * flow.x + 0.16 * silk.x + 0.23 * filament.x;

    float pitch = (2.03 + 0.37 * wet) * (1.0 + 0.15 * min(f_state.w, 2.5));
    float phase = z / pitch * (1.0 + 0.055 * u) + 0.012 * f_pulse.y;
    float cell = (1.0 - u) * (1.0 - lightoff);
    float pinch = 0.035 * cell * cos(6.2831853 * phase);
    float rho = r / (width * (1.0 - pinch)) - 0.028 * flow.y - 0.017 * silk.y - 0.012 * filament.y;

    // A broad Gaussian raises the continuous core, never cutting gaps into it.
    float s = fract(phase + 0.04 + 0.072 * flow.y + 0.046 * filament.y) - 0.5;
    float step_cells = axial_step / pitch;
    float inv_sigma = inversesqrt(0.046 + 0.25 * step_cells * step_cells);
    float pressure = exp2(-1.45 * s * s * inv_sigma * inv_sigma) * (0.214 * inv_sigma) * cell;
    float core = exp2(-6.0 * rho * rho) * (1.0 - smoothstep(0.51, 0.94, rho));
    float rim = 1.0 - smoothstep(0.0, 0.22, abs(rho - 0.87));
    float veil = 1.0 - smoothstep(0.50, 1.10, rho);
    float grazing = 1.0 - abs(dot(sight, p.xy)) / max(r, 0.001);
    // The thin luminous edge diffuses into the surrounding gas downstream.
    float sheath = mix(0.19 * veil + (0.94 + 2.45 * grazing * grazing) * rim, 0.61 * veil, u)
                 * (1.0 + 0.19 * silk.y);

    vec3 shell = vec3(0.36, 0.91, 2.20);
    vec3 blush = vec3(12.7, 4.10, 3.80);
    vec3 hot = vec3(12.4, 6.9, 3.9);
    if (f_style.x == 1.0) {
        shell = vec3(1.67, 0.74, 0.26);
        blush = vec3(12.6, 5.3, 1.98);
        hot = vec3(12.8, 9.0, 4.2);
    } else if (f_style.x == 2.0) {
        shell = vec3(0.078, 0.125, 0.215);
        blush = vec3(0.58, 0.46, 0.42);
        hot = vec3(2.40, 1.68, 1.24);
    } else if (f_style.x == 3.0) {
        shell = vec3(0.40, 1.28, 2.15);
        blush = vec3(6.1, 9.0, 11.6);
        hot = vec3(9.4, 11.5, 12.7);
    }

    // Axial paths traverse the whole column. Thin the core more than the
    // sheath to preserve the hollow centre between the flameholders.
    float side = dot(sight, sight);
    float across = smoothstep(0.0, 0.60, side);
    float stream = core * (exp2(-24.0 * u) + 0.43 * exp2(-4.4 * u));
    stream *= 0.76 + 0.72 * pressure;
    vec3 plasma = shell * sheath * mix(0.015, 1.0, across) * exp2(-2.85 * u)
                + blush * stream * mix(0.0007, 1.0, across);
    float fade = 1.0 - smoothstep(0.45, 1.0, u);
    vec3 glow = plasma * (fade * streak * sqrt(wet));

    if (z < 1.05 && r > 0.24) {
        // Two annular flame fronts with stationary radial spray bars.
        float angle = atan(p.y, p.x);
        float spoke = pow(0.5 + 0.5 * cos(18.0 * angle), 5.0);
        float spray = textureLod(noise_tex, p.xy * (18.0 / (64.0 * r)), 0.0).r;
        float radius = r + 0.018 * flow.y + 0.012 * silk.y + 0.024 * (spray - 0.5);
        float outer = 1.0 - smoothstep(0.0, 0.105, abs(radius - 0.75));
        float inner = 1.0 - smoothstep(0.0, 0.078, abs(radius - 0.44));
        float bars = smoothstep(0.26, 0.44, r) * (1.0 - smoothstep(0.72, 0.88, r));
        float rings = (outer + 0.72 * inner) * (0.34 + 0.55 * spray + 0.22 * spoke)
                    + 0.075 * bars * spoke * (0.24 + spray);
        float jets = rings * (1.0 + 0.35 * flow.x + 0.24 * silk.x) * (1.0 - 0.25 * across);
        glow += hot * (jets * wet * (1.0 - smoothstep(0.0, 1.05, z)));
    }
    return glow * (1.0 + (0.070 + 0.25 * lightoff) * f_pulse.y);
}

// RGB is emission per nozzle radius, alpha is extinction by soot only.
vec4 exhaust(vec3 p, float axial_step, vec2 sight) {
    float z = p.z;
    float r = length(p.xy);
    float entry = smoothstep(-0.50, -0.07, z);
    float rev = f_style.y;
    float surge = f_state.z;
    float time = f_style.z;
    float soot = 0.0;
    vec3 glow = vec3(0.0);
    if (f_state.y > 0.01 && z < 1.20 * f_style.w)
        glow = burner(p, r, axial_step, sight);

    if (surge > 0.01) {
        // Only a compressor stall produces rolling eddies and soot.
        vec2 xy = mat2(0.8, -0.6, 0.6, 0.8) * p.xy;
        vec2 eddy = flow_noise(vec3(xy * 1.85, z * 0.78 - time * 12.0));
        vec2 detail = flow_noise(vec3(p.xy * 4.7 + 0.63 * eddy, z * 1.63 - time * 33.0));
        float curls = eddy.r + 0.54 * detail.g;
        float age = 1.0 - surge;
        float front = 2.4 + 4.1 * smoothstep(0.0, 0.63, age);
        float u = max(z, 0.0) / front;
        float radius = 0.76 + 0.62 * smoothstep(0.0, 0.42, u) - 0.75 * u * u;
        vec2 billow = flow_noise(vec3(p.xy * 2.7 + eddy, 2.1 * (z - front) - time * 6.0));
        float body = smoothstep(-0.17, 0.28, radius - r + 0.27 * curls + 0.42 * billow.g);
        float burn = smoothstep(0.27, 0.91, surge)
                   * (1.0 - smoothstep(0.45, 1.06, u - 0.21 * billow.r));
        float fuel = smoothstep(-0.61, 0.48, eddy.g + detail.r * 0.61 + billow.r * 0.55);
        vec3 amber = mix(vec3(1.0, 0.082, 0.005), vec3(1.0, 0.68, 0.18), body * fuel);
        glow += amber * (2.12 * body * burn * (0.14 + fuel));

        vec2 drift = vec2(f_x.y, f_y.y) * (0.48 * age);
        float puff = length(vec2(length(p.xy - drift) / (1.0 + 0.53 * age),
                                  (z - 1.4 - 4.5 * age) / 2.05));
        soot = (1.0 - smoothstep(0.28, 1.0, puff + 0.19 * curls)) * (0.16 + 0.13 * fuel)
             * smoothstep(0.03, 0.37, age) * smoothstep(0.0, 0.63, surge);
    }
    glow *= entry;
    float reverse_jet = 0.0;
    if (rev > 0.01) {
        // An annular sheet turns out and forward around the reverser buckets.
        vec2 q = vec2(r - 0.66, z - 0.12);
        float along = dot(q, vec2(0.83, -0.56));
        float across = dot(q, vec2(0.56, 0.83));
        vec2 flow = flow_noise(vec3(p.xy * 5.0, along * 0.84 - time * 43.0));
        float jet = 1.0 - smoothstep(0.06, 0.19 + 0.10 * max(along, 0.0), abs(across + 0.045 * flow.r));
        jet *= smoothstep(-0.16, 0.30, along) * (1.0 - smoothstep(0.39, 2.54, along));
        reverse_jet = 2.8 * rev * f_state.x * jet * (0.82 + 0.73 * flow.g);
    }
    return vec4(glow + vec3(0.060, 0.073, 0.09) * reverse_jet, soot * entry)
         * (1.0 - smoothstep(0.88 * f_geom.z, f_geom.z, r * f_geom.x));
}

void main() {
    vec3 o, d;
    float t0, t1, view_step, scene_t;
    interval(o, d, t0, t1, view_step, scene_t);
    float span = t1 - t0;
    // Keep a fixed sample count across neighbouring chords to avoid banding.
    int steps = f_state.y > 0.0 || f_state.z > 0.0 ? 20 : 14;
    if (abs(d.z) > 0.88 && f_style.w > 5.0) steps = 36;
    if (length(f_origin) > 160.0 * f_geom.x) steps = 10;
    // Concentrate samples at the short, bright throat on axial paths.
    float bias = 0.70 * d.z * smoothstep(3.0, 10.0, span);
    float dt = span / float(steps);
    vec4 sum = vec4(0.0);
    for (int i = 0; i < steps; i++) {
        float u = (float(i) + 0.5) / float(steps);
        float t = t0 + span * u * (1.0 + bias * (u - 1.0));
        float contact = smoothstep(0.0, 0.36, scene_t - t);
        float step_len = dt * (1.0 + bias * (2.0 * u - 1.0));
        sum += exhaust(o + d * t, step_len * abs(d.z), d.xy) * (contact * step_len);
    }

    // Leave the bright pass a linear HDR signal except on overlapping axial paths.
    float peak = max(sum.r, max(sum.g, sum.b));
    float shoulder = f_state.y > 0.0 ? 24.0 : 5.5;
    float excess = max(peak - shoulder, 0.0);
    vec3 flame = sum.rgb * ((shoulder + excess / (1.0 + 0.30 * excess)) / max(peak, shoulder));
    float alpha = 1.0 - exp(-sum.a);
    vec3 smoke = vec3(0.074, 0.065, 0.059) * (0.5 * (amb_low + amb_high) + 0.33 * sun_col);
    float fog = exp(-t0 * view_step * fog_density);
    color_out = vec4(flame + smoke * alpha, alpha) * (fog * f_visibility);
}
");

/// Orthonormal cross-axes perpendicular to unit `z`.
fn basis(z: V3) -> (V3, V3) {
    let ref_v = if z.y.abs() < 0.9 { v3(0.0, 1.0, 0.0) } else { v3(1.0, 0.0, 0.0) };
    let x = ref_v.cross(z).norm();
    let y = z.cross(x).norm();
    (x, y)
}

/// Build camera-relative volumetric plume boxes for all visible modular jet nozzles.
pub fn plume_mesh(visuals: &[NozzleVisual], eye: V3, time_s: f64) -> Vec<Vertex> {
    nozzle_mesh(visuals, eye, time_s, false)
}

/// Skip the full-resolution copy if a single clip plane excludes the
/// whole batch. A box can cross the viewport without any corner inside.
pub fn haze_in_view(vertices: &[Vertex], vp: &[f32; 16]) -> bool {
    let mut outside = 0b1111;
    for v in vertices {
        let clip = |i: usize| vp[i] * v[0] + vp[i + 4] * v[1] + vp[i + 8] * v[2] + vp[i + 12];
        let (x, y, w) = (clip(0), clip(1), clip(3));
        outside &= ((x < -w) as u8) | (((x > w) as u8) << 1) | (((y < -w) as u8) << 2) | (((y > w) as u8) << 3);
        if outside == 0 {
            return true;
        }
    }
    false
}

pub fn haze_mesh(visuals: &[NozzleVisual], eye: V3, time_s: f64) -> Vec<Vertex> {
    nozzle_mesh(visuals, eye, time_s, true)
}

fn nozzle_mesh(visuals: &[NozzleVisual], eye: V3, time_s: f64, haze: bool) -> Vec<Vertex> {
    let mut out = Vec::new();
    let phase = if time_s.is_finite() { time_s.rem_euclid(64.0) as f32 } else { 0.0 };

    for v in visuals {
        if !v.world_pos.x.is_finite() || !v.world_pos.y.is_finite() || !v.world_pos.z.is_finite() {
            continue;
        }
        let dir_len = v.exhaust_dir.len();
        if !dir_len.is_finite() || dir_len < 1e-4 {
            continue;
        }
        let rel = v.world_pos - eye;
        if rel.dot(rel) > RANGE * RANGE {
            continue;
        }

        let fraction = |x: f32| if x.is_finite() && x > 0.01 { x.min(1.0) } else { 0.0 };
        let dry = if haze && v.dry_frac.is_finite() { v.dry_frac.clamp(0.0, 1.0) } else { fraction(v.dry_frac) };
        let ab = fraction(v.ab_frac);
        let surge = fraction(v.surge_flash);
        let rev = fraction(v.reverser);
        let wet = fraction(ab * (1.0 - rev) * (1.0 - surge));
        // A hot dry engine has no luminous exhaust, even at military power.
        if !haze && wet == 0.0 && surge == 0.0 && (rev == 0.0 || dry == 0.0) {
            continue;
        }

        let open = if v.nozzle_open.is_finite() { v.nozzle_open.clamp(0.0, 1.0) } else { 0.5 };
        let mach = if v.mach.is_finite() { v.mach.clamp(0.0, 4.0) } else { 0.0 };
        let r0 = (if v.radius_m.is_finite() { v.radius_m } else { 0.35 }).clamp(0.08, 2.0) * (0.82 + 0.24 * open);
        let style = v.plume_style.min(3);
        let mut strength = surge;
        let flow_len = if haze {
            if !v.egt_c.is_finite() || v.egt_c <= 100.0 || (dry == 0.0 && wet == 0.0) || rel.len() > 900.0 * r0 as f64 {
                continue;
            }
            let heat = ((v.egt_c - 100.0) / 700.0).min(1.0).sqrt();
            strength = heat * (0.66 + 0.64 * dry + 0.68 * wet);
            6.0 + heat * (11.0 * dry + 18.0 * wet)
        } else if wet > 0.0 {
            let scale = if v.plume_scale.is_finite() { v.plume_scale.clamp(0.5, 1.75) } else { 1.0 };
            let length = (3.2 + 17.3 * wet) * (1.0 + 0.15 * mach.min(2.5)) * scale;
            if style == 2 { 0.82 * length } else { length }
        } else {
            0.0
        };

        // Keep the entire soft edge of each profile inside the proxy. The
        // reverser's sheet is the only one that reaches forward of the lip.
        // The burner fade can extend 20% past the nominal shock train.
        let mut end = if haze { flow_len } else { (1.20 * flow_len).max(0.8) };
        let mut radius = if haze { 2.80 } else { 1.24 };
        if !haze && surge > 0.0 {
            end = end.max(8.5);
            radius = 2.45;
        }
        let mut start = if haze { 0.0 } else { -0.50 };
        if !haze && rev > 0.0 {
            start = -2.05;
            radius = 3.35;
        }
        let plume_len = end * r0;
        let r_box = radius * r0;

        let ax_z = v.exhaust_dir * (1.0 / dir_len);
        let (ax_x, ax_y) = basis(ax_z);

        let seed_bits = (v.comp as u64 ^ v.vehicle_key.rotate_left(32)).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let seed = ((seed_bits >> 40) as f32) * (1.0 / 16_777_216.0);

        let z_min = (start * r0) as f64;
        let z_max = plume_len as f64;
        let rb = r_box as f64;
        let pt = |x: f64, y: f64, z: f64| v.world_pos + ax_x * x + ax_y * y + ax_z * z;
        let c = [
            pt(-rb, -rb, z_min),
            pt(rb, -rb, z_min),
            pt(rb, rb, z_min),
            pt(-rb, rb, z_min),
            pt(-rb, -rb, z_max),
            pt(rb, -rb, z_max),
            pt(rb, rb, z_max),
            pt(-rb, rb, z_max),
        ];
        let mid = v.world_pos + ax_z * (0.5 * (z_min + z_max));
        let faces = [
            [c[0], c[1], c[2], c[3]],
            [c[4], c[5], c[6], c[7]],
            [c[0], c[1], c[5], c[4]],
            [c[2], c[3], c[7], c[6]],
            [c[0], c[3], c[7], c[4]],
            [c[1], c[2], c[6], c[5]],
        ];

        let f3 = |u: V3| [u.x as f32, u.y as f32, u.z as f32];
        let o_f = f3(rel);
        let z_f = f3(ax_z);
        let x_f = f3(ax_x);
        let y_f = f3(ax_y);
        let geom = [r0, plume_len, r_box, z_min as f32];
        let state = [dry, wet, strength, mach];
        let style_v = [style as f32, rev, phase + 64.0 * seed, flow_len];

        let vert = |p: V3, inside: bool| -> Vertex {
            let d = p - eye;
            [
                d.x as f32, d.y as f32, d.z as f32, if inside { 1.0 } else { 0.0 },
                o_f[0], o_f[1], o_f[2],
                z_f[0], z_f[1], z_f[2],
                x_f[0], x_f[1], x_f[2],
                y_f[0], y_f[1], y_f[2],
                geom[0], geom[1], geom[2], geom[3],
                state[0], state[1], state[2], state[3],
                style_v[0], style_v[1], style_v[2], style_v[3],
            ]
        };

        let quads: [([V3; 4], f64); 6] = faces.map(|q| {
            let centre = (q[0] + q[1] + q[2] + q[3]) * 0.25;
            let outward = (centre - mid).norm();
            (q, outward.dot(eye - centre))
        });
        let inside = quads.iter().all(|&(_, past)| past < INSIDE_M);
        for (q, past) in quads {
            if (past > 0.0) != inside {
                out.extend([q[0], q[1], q[2], q[0], q[2], q[3]].map(|p| vert(p, inside)));
            }
        }
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_nozzle() -> NozzleVisual {
        NozzleVisual {
            comp: 42,
            vehicle_key: 7,
            rb: 0,
            world_pos: v3(100.0, 50.0, 0.0),
            exhaust_dir: v3(0.0, 0.0, -1.0),
            radius_m: 0.35,
            n1: 0.95,
            n2: 0.98,
            thrust_n: 80_000.0,
            dry_frac: 1.0,
            ab_frac: 0.85,
            egt_c: 920.0,
            surge_flash: 0.0,
            reverser: 0.0,
            nozzle_open: 0.8,
            plume_style: 0,
            plume_scale: 1.0,
            mach: 1.2,
            seen_ms: 1,
            ..Default::default()
        }
    }

    #[test]
    fn plume_fragments_compile_when_validator_is_available() {
        for fragment in [HAZE_FRAGMENT, FRAGMENT] {
            validate_fragment(fragment);
        }
    }

    fn validate_fragment(fragment: &str) {
        use std::io::Write;
        use std::process::{Command, Stdio};

        let mut validator = match Command::new("glslangValidator").args(["--stdin", "-S", "frag"]).stdin(Stdio::piped()).spawn() {
            Ok(child) => child,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return,
            Err(e) => panic!("glslangValidator: {e}"),
        };
        validator.stdin.take().unwrap().write_all(fragment.as_bytes()).unwrap();
        assert!(validator.wait().unwrap().success());
    }

    #[test]
    fn plume_box_emits_near_faces_outside_and_all_inside() {
        let n = sample_nozzle();
        // Outside, off a corner: 3 faces = 18 vertices.
        let out = plume_mesh(&[n], v3(115.0, 65.0, 10.0), 1.5);
        assert_eq!(out.len(), 18);
        assert!(out.iter().all(|v| v[3] == 0.0));
        assert!(out[0][17] > 4.0, "expected long AB plume, got {}", out[0][17]);

        // Inside the plume box: all 6 faces = 36 vertices with inside flag = 1.0.
        let inside = plume_mesh(&[n], v3(100.0, 50.0, -1.5), 1.5);
        assert_eq!(inside.len(), 36);
        assert!(inside.iter().all(|v| v[3] == 1.0));
    }

    #[test]
    fn cold_idle_and_out_of_range_nozzles_emit_nothing() {
        let cold = NozzleVisual {
            world_pos: v3(0.0, 0.0, 0.0),
            exhaust_dir: v3(0.0, 0.0, -1.0),
            dry_frac: 0.0,
            ab_frac: 0.0,
            surge_flash: 0.0,
            egt_c: 20.0,
            ..Default::default()
        };
        assert!(plume_mesh(&[cold], v3(0.0, 0.0, 10.0), 0.0).is_empty());

        let far = NozzleVisual {
            world_pos: v3(5000.0, 0.0, 0.0),
            ..sample_nozzle()
        };
        assert!(plume_mesh(&[far], V3::ZERO, 0.0).is_empty());
    }

    #[test]
    fn dry_idle_and_military_power_emit_nothing_even_at_high_egt() {
        for dry_frac in [0.12, 1.0] {
            for residual in [0.0, 0.01] {
                let dry = NozzleVisual {
                    dry_frac,
                    ab_frac: residual,
                    surge_flash: residual,
                    reverser: residual,
                    ..sample_nozzle()
                };
                assert!(plume_mesh(&[dry], V3::ZERO, 0.0).is_empty());
            }
        }
    }

    #[test]
    fn haze_copy_skips_empty_and_offscreen_batches_but_keeps_crossings() {
        let mut vp = [0.0; 16];
        vp[0] = 1.0;
        vp[15] = 1.0;
        let mut v = [0.0; 28];
        v[0] = 2.0;
        let mut opposite = v;
        opposite[0] = -2.0;
        assert!(!haze_in_view(&[], &vp));
        assert!(!haze_in_view(&[v], &vp));
        assert!(haze_in_view(&[v, opposite], &vp));
    }

    #[test]
    fn haze_requires_heat_and_flow_and_scales_from_idle_through_afterburner() {
        let mil = NozzleVisual { ab_frac: 0.0, ..sample_nozzle() };
        let mesh = |n| haze_mesh(&[n], V3::ZERO, 0.0);
        for egt_c in [20.0, f32::NAN] {
            assert!(mesh(NozzleVisual { egt_c, ..mil }).is_empty());
        }
        assert!(mesh(NozzleVisual { dry_frac: 0.0, ..mil }).is_empty());
        assert!(mesh(NozzleVisual { radius_m: 0.08, ..mil }).is_empty());
        let idle = mesh(NozzleVisual { dry_frac: 0.1, egt_c: 420.0, ..mil })[0];
        let full = mesh(mil)[0];
        let lightoff = mesh(NozzleVisual { ab_frac: 0.25, ..mil })[0];
        let wet = mesh(sample_nozzle())[0];
        for i in [17, 22] {
            assert!(0.0 < idle[i] && idle[i] < full[i] && full[i] < lightoff[i] && lightoff[i] < wet[i]);
        }
        let large = mesh(NozzleVisual { radius_m: mil.radius_m * 2.0, ..mil })[0];
        assert_eq!(large[17], full[17] * 2.0);
    }

    #[test]
    fn hot_plume_scales_with_exit_size_power_and_mach() {
        let n = sample_nozzle();
        let first = |v| plume_mesh(&[v], V3::ZERO, 0.0)[0];
        let base = first(n);
        let large = first(NozzleVisual { radius_m: 2.0 * n.radius_m, ..n });
        for i in 16..=19 {
            assert_eq!(large[i], 2.0 * base[i]);
        }
        assert_eq!(base[17], 1.20 * base[27] * base[16]);
        assert!(first(NozzleVisual { ab_frac: 0.5, ..n })[17] < base[17]);
        assert!(first(NozzleVisual { mach: 2.0, ..n })[17] > base[17]);
        assert!(first(NozzleVisual { plume_style: 2, ..n })[17] < base[17]);
        assert_eq!(first(NozzleVisual { plume_style: 3, ..n })[24], 3.0);
        for (plume_scale, expected) in [(0.1, 0.5), (1.25, 1.25), (2.0, 1.75), (f32::NAN, 1.0)] {
            let scaled = first(NozzleVisual { plume_scale, ..n });
            assert!((scaled[17] / base[17] - expected).abs() < 1e-5);
        }
    }

    #[test]
    fn flow_clock_is_bounded_and_staggered_across_nozzles() {
        let n = sample_nozzle();
        let phase = |v, time| plume_mesh(&[v], V3::ZERO, time)[0][26];
        let base = phase(n, 0.25);
        assert_eq!(base, phase(n, 64.25));
        assert_eq!(phase(n, f64::NAN), phase(n, 0.0));
        assert_ne!(base, phase(n, 0.5));
        assert_ne!(base, phase(NozzleVisual { comp: n.comp + 1, ..n }, 0.25));
        assert_ne!(base, phase(NozzleVisual { vehicle_key: n.vehicle_key + 1, ..n }, 0.25));
    }

    #[test]
    fn reverser_covers_the_forward_sheet_and_extinguishes_the_burner() {
        let n = sample_nozzle();
        let forward = plume_mesh(&[n], V3::ZERO, 0.0)[0];
        let reverse = plume_mesh(&[NozzleVisual { reverser: 1.0, ..n }], V3::ZERO, 0.0)[0];
        assert!(reverse[17] < forward[17]);
        assert!(reverse[18] > forward[18]);
        assert!(reverse[19] < -reverse[16]);
        assert_eq!(reverse[21], 0.0);
        assert_eq!(reverse[27], 0.0);
    }

    #[test]
    fn surge_burst_expands_box_even_without_afterburner() {
        let surge = NozzleVisual {
            dry_frac: 0.2,
            ab_frac: 0.0,
            surge_flash: 1.0,
            ..sample_nozzle()
        };
        let ms = plume_mesh(&[surge], v3(110.0, 55.0, 5.0), 0.5);
        assert!(!ms.is_empty());
        assert_eq!(ms[0][17], 8.5 * ms[0][16]);
        assert_eq!(ms[0][18], 2.45 * ms[0][16]);
        assert_eq!(ms[0][21], 0.0);
        assert_eq!(ms[0][22], 1.0);
    }
}
