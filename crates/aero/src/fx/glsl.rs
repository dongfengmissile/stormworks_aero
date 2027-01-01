//! The effects' shaders (`fx::draw` draws with them).
#![cfg_attr(not(windows), allow(dead_code))] // drawn by `fx::draw` (Windows only); tested everywhere

macro_rules! noise_glsl {
    () => {
"float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

float noise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), f.x), mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), f.x), f.y);
}
"
    };
}

macro_rules! light_glsl {
    () => {
"// The game's lights as its light pass (light.glslf) had them this frame: sun and moon colour ×
// intensity summed, sky light from below and from above. No shadows: the game's shadow map
// (stairs and stripes through the mist at any filtering) looked wrong on it.
uniform vec3 sun_col;
uniform vec3 amb_low;
uniform vec3 amb_high;

// Light on droplets: they scatter it every way, so the sun counts at any angle (as the game lights
// its particles). sky: how open they are to the sky above (0.5: as much as below); shade: how much
// sunlight gets through the mist over them.
vec3 droplet_light(float sky, float shade) {
    return mix(amb_low, amb_high, sky) + sun_col * shade;
}

// Colour of condensed mist with an optical depth `over` of mist above it. The wing's mist, the
// strakes' vortices and the trails all take it: of one colour, they blend into each other where
// they overlap, whichever is drawn first.
vec3 mist_light(float over) {
    float lit = exp(-0.08 * over);
    return 0.9 * droplet_light(mix(0.5, 1.0, lit), mix(0.4, 1.0, lit));
}
"
    };
}

/// The game's depth is log2(w * 0.01 + 1) / log2(202) (depth_utils.glslh): the scene's view depth here.
macro_rules! scene_w_glsl {
    () => {
"float scene_w() {
    float d = texture(gdepth, gl_FragCoord.xy / target_size).r;
    return (exp2(d * log2(202.0)) - 1.0) / 0.01;
}
"
    };
}

/// Floats per vertex attribute, in location order: the trails' (`VERTEX`) and the mist's.
pub const RIBBON_ATTRS: [usize; 3] = [3, 4, 3];
pub const CLOUD_ATTRS: [usize; 13] = [4, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4];

pub const CLOUD_VERTEX: &str = "#version 330
layout(location = 0) in vec4 pos; // camera-relative, and 1 when the camera is in the box
layout(location = 1) in vec3 root;
layout(location = 2) in vec3 ax_u;
layout(location = 3) in vec3 ax_s;
layout(location = 4) in vec3 ax_n;
layout(location = 5) in vec4 geom;
layout(location = 6) in vec4 col0;
layout(location = 7) in vec4 col1;
layout(location = 8) in vec4 mean0;
layout(location = 9) in vec4 mean1;
layout(location = 10) in vec4 par;
layout(location = 11) in vec4 par2;
layout(location = 12) in vec4 par3;
uniform mat4 view_proj;
out vec3 v_rel;
out float v_w;
flat out vec3 f_root, f_u, f_s, f_n;
flat out vec4 f_geom, f_c0, f_c1, f_m0, f_m1, f_par, f_par2, f_par3;
flat out float f_inside;
void main() {
    gl_Position = view_proj * vec4(pos.xyz, 1.0);
    v_w = gl_Position.w;
    v_rel = pos.xyz;
    f_inside = pos.w;
    f_root = root; f_u = ax_u; f_s = ax_s; f_n = ax_n;
    f_geom = geom; f_c0 = col0; f_c1 = col1; f_m0 = mean0; f_m1 = mean1; f_par = par; f_par2 = par2; f_par3 = par3;
}
";

// The mist over a wing panel (`fx::wing`): the camera ray marched through its box, from the face
// up to whatever the scene has behind (the wing itself), summing `fx::wing` density.
pub const CLOUD_FRAGMENT: &str = concat!("#version 330
in vec3 v_rel;
in float v_w;
flat in vec3 f_root, f_u, f_s, f_n;
flat in float f_inside; // the camera is in the box: these are its far faces
flat in vec4 f_geom, f_c0, f_c1, f_m0, f_m1, f_par, f_par2, f_par3; // (b, c_root, taper, tan sweep); condensate column per station (x2); its mean height, m (x2); (k, thick m, height, shock); (free tip, flow in streak units, span0 m, fade m); (slope, wake m, root spill m, tip spill m)
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
out vec4 color_out;
", noise_glsl!(), scene_w_glsl!(), light_glsl!(), "
// The stations' (column, mean height) at chord position x (`fx::wing::condense`), not smeared
// across the shock: the mist ends (or thins) within a few percent of the chord of it.
vec2 station(float x, float shock) {
    float s = clamp(x * 8.0 - 0.5, 0.0, 7.0);
    float i = min(floor(s), 6.0);
    float f = s - i;
    float xs = shock * 8.0 - 0.5;
    if (xs > i && xs < i + 1.0) f = smoothstep(xs - 0.35, xs + 0.35, s);
    // Stations i and i + 1 weighted, without indexing an array (slow on a GPU: it spills).
    const vec4 k0 = vec4(0.0, 1.0, 2.0, 3.0), k1 = vec4(4.0, 5.0, 6.0, 7.0);
    vec4 w0 = vec4(equal(k0, vec4(i))) * (1.0 - f) + vec4(equal(k0, vec4(i + 1.0))) * f;
    vec4 w1 = vec4(equal(k1, vec4(i))) * (1.0 - f) + vec4(equal(k1, vec4(i + 1.0))) * f;
    return vec2(dot(w0, f_c0) + dot(w1, f_c1), dot(w0, f_m0) + dot(w1, f_m1));
}

// Extinction at q (camera-relative), 1/m, and the optical depth of the mist over it.
vec2 density(vec3 q) {
    vec3 d = q - f_root;
    float b = f_geom.x;
    float eta = dot(d, f_s) / b;
    float c = f_geom.y * (1.0 + (f_geom.z - 1.0) * eta);
    float x = 0.5 - (dot(d, f_u) + f_geom.w * eta * b) / c;
    // Behind the trailing edge the mist rides the air leaving along the flight path.
    float aft = max(x - 1.0, 0.0) * c;
    float y = dot(d, f_n) - aft * f_par3.x;
    float er = eta * b, et = (1.0 - eta) * b;
    if (er < -f_par3.z || et < -f_par3.w || x < 0.0 || aft > f_par3.y || y < 0.0 || y > f_par.z) return vec2(0.0);
    // Towards a free tip the lift fades out, and with it the layer's density and thickness.
    float tip = f_par2.x > 0.5 ? sqrt(clamp(et / (0.15 * b), 0.0, 1.0)) : 1.0;
    float span = tip;
    // At a junction both panels draw half, each share fading out across the other's side: the
    // two add up to one sheet.
    if (f_par3.z > 0.0) span *= er < 0.0 ? 0.5 * (1.0 - smoothstep(0.0, f_par3.z, -er)) : mix(0.5, 1.0, smoothstep(0.0, f_par3.z, er));
    if (f_par3.w > 0.0) span *= et < 0.0 ? 0.5 * (1.0 - smoothstep(0.0, f_par3.w, -et)) : mix(0.5, 1.0, smoothstep(0.0, f_par3.w, et));
    // From the stagnation point; past the last station it evaporates as it goes.
    // The shock's line wavers a little along the span, and is a few percent of the chord deep.
    float sp0 = f_par2.z + er;
    vec2 st = station(x, f_par.w + 0.05 * (noise(vec2(sp0 * 0.7, 3.1)) - 0.5));
    float tail_fade = f_par3.y > 0.0 ? 1.0 - smoothstep(0.55 * f_par3.y, f_par3.y, aft) : 1.0;
    float col = st.x * min(x * 16.0, 1.0) * exp(-max(x - 0.9375, 0.0) * c / max(f_par2.w, 0.01)) * tail_fade;
    // Above the highest lumps there (most of the box, where it rises over the wake): nothing,
    // before the noise, which is most of the cost.
    float l0 = 4.0 * max(st.y, 0.005) * mix(0.3, 1.0, tip);
    if (col <= 0.0 || span <= 0.0 || y >= 1.6 * l0) return vec2(0.0);
    // Streaks along the flow, riding it at the airspeed (metres long, so they read as motion,
    // not a strobe), and billows: the layer's thickness heaves in lumps on the flow. Both as big
    // as the layer is thick (from 10 cm), or a thick one stands in thin fins.
    float sc = 0.1 / max(f_par.y, 0.1);
    float sp = sp0 * sc, along = x * c * sc - f_par2.y;
    float n = 0.6 * noise(vec2(sp * 3.0, along * 0.08)) + 0.4 * noise(vec2(sp * 7.0 + 31.0, along * 0.2));
    float lump = 0.6 * noise(vec2(sp * 3.0 + 57.0, along * 0.3)) + 0.4 * noise(vec2(sp * 8.0 + 91.0, along * 0.8));
    // LUMP = 0.6 (fx::wing). The column spread over a layer of that mean height, densest at the
    // surface and thinning to nothing at 4 mean heights (the box holds it all: no flat top).
    float l = l0 * (1.0 + 0.6 * (2.0 * lump - 1.0));
    if (y >= l) return vec2(0.0);
    // The noise only thins it.
    float amp = 0.25 + 0.35 * clamp(aft / max(f_par2.w, 0.1), 0.0, 1.0);
    float u = 1.0 - y / l, e0 = col * span * mix(1.0 - 2.0 * amp, 1.0, n);
    float e = e0 * 3.0 / l * u * u;
    // Few droplets show just past the threshold: it fades in rather than switching on.
    // Over it: the profile's integral up to the top, e0·u³ (taking the thin fade-in as dense).
    return f_par.x * vec2(e * e / (e + 0.25), e0 * u * u * u);
}

void main() {
    float t0 = length(v_rel);
    vec3 dir = v_rel / t0;
    float w_per_m = v_w / t0; // view depth per metre along the ray
    float scene_t = scene_w() / w_per_m;
    float b = f_geom.x;
    float len = length(vec3(b + f_par3.z + f_par3.w, f_geom.y * max(1.0, f_geom.z) + abs(f_geom.w) * b + f_par3.y, f_par.z));
    float t1 = min(t0 + len, scene_t);
    if (f_inside > 0.5) {
        // From the camera to the far face.
        t1 = min(t0, scene_t);
        t0 = 0.0;
    } else if (scene_t < t0 - 0.02) discard;
    // Only march where the mist can be: between the surface plane and the box top, and within the
    // span with its spills. A thin layer seen from above then gets every sample.
    float dn = dot(dir, f_n), ds = dot(dir, f_s);
    dn = (dn < 0.0 ? -1.0 : 1.0) * max(abs(dn), 1e-6);
    ds = (ds < 0.0 ? -1.0 : 1.0) * max(abs(ds), 1e-6);
    float on = -dot(f_root, f_n), os = -dot(f_root, f_s);
    float ya = -on / dn, yb = (f_par.z - on) / dn, sa = (-f_par3.z - os) / ds, sb = (b + f_par3.w - os) / ds;
    t0 = max(t0, max(min(ya, yb), min(sa, sb)));
    t1 = min(t1, min(max(ya, yb), max(sa, sb)));
    if (t1 <= t0) discard;
    // Samples: a step through the layer's height of under 0.4 of its mean height (it is densest
    // low down), and along it of under 4: from 8 (a short look down into it) to 32 (along it).
    float th = max(f_par.y, 0.05);
    float N = clamp(ceil((t1 - t0) * max(abs(dn) / (0.4 * th), 0.25 / th)), 8.0, 32.0);
    float dt = (t1 - t0) / N;
    float j = hash(gl_FragCoord.xy);
    // Front to back. Lit from above the wing: mist with more mist over it is in its shade (its
    // lumps' own: what makes it read as billows, not a film).
    vec3 col = vec3(0.0);
    float trans = 1.0;
    for (int i = 0; i < 32; i++) {
        if (float(i) >= N) break;
        float t = t0 + (float(i) + j) * dt;
        vec3 q = dir * t;
        vec2 s = density(q);
        if (s.x <= 0.0) continue;
        float a = 1.0 - exp(-s.x * dt);
        col += trans * a * mist_light(s.y);
        trans *= 1.0 - a;
        if (trans < 0.01) break;
    }
    if (trans > 0.999) discard;
    float fog = 1.0 / exp(v_w * fog_density);
    color_out = vec4(col, 1.0 - trans) * fog;
}
");

/// Floats per vertex attribute of a strake vortex's box (`fx::lerx::VortexVertex`).
pub const VORTEX_ATTRS: [usize; 14] = [4; 14];

pub const VORTEX_VERTEX: &str = "#version 330
layout(location = 0) in vec4 pos; // camera-relative, and 1 when the camera is in the box
layout(location = 1) in vec4 apex;
layout(location = 2) in vec4 ax_x;
layout(location = 3) in vec4 ax_s;
layout(location = 4) in vec4 ax_n;
layout(location = 5) in vec4 out0;
layout(location = 6) in vec4 out1;
layout(location = 7) in vec4 up0;
layout(location = 8) in vec4 up1;
layout(location = 9) in vec4 r0;
layout(location = 10) in vec4 r1;
layout(location = 11) in vec4 k0;
layout(location = 12) in vec4 k1;
layout(location = 13) in vec4 par;
uniform mat4 view_proj;
out vec4 v_pos;
flat out vec4 f_apex, f_x, f_s, f_n, f_o0, f_o1, f_h0, f_h1, f_r0, f_r1, f_k0, f_k1, f_par;
void main() {
    gl_Position = view_proj * vec4(pos.xyz, 1.0);
    v_pos = vec4(pos.xyz, gl_Position.w);
    f_apex = apex; f_x = ax_x; f_s = ax_s; f_n = ax_n;
    f_o0 = out0; f_o1 = out1; f_h0 = up0; f_h1 = up1; f_r0 = r0; f_r1 = r1; f_k0 = k0; f_k1 = k1;
    f_par = par;
}
";

// A strake's vortex (`fx::lerx`): the camera ray marched through its box, in its frame (x aft from
// the apex, y outboard, z up off the wing). Vapour like the wing's mist, lit as it is: soft to
// nothing at its edge, in filaments wound round it that ride the flow. Aft it spreads, flattens and
// thins into the sheet over the wing; ragged where it has burst.
pub const VORTEX_FRAGMENT: &str = concat!("#version 330
in vec4 v_pos; // camera-relative, view depth
flat in vec4 f_apex; // apex (camera-relative), length, m
flat in vec4 f_x, f_s, f_n; // aft, outboard and up axes; burst point (m aft), core / radius, twist (rad/m)
flat in vec4 f_o0, f_o1, f_h0, f_h1, f_r0, f_r1, f_k0, f_k1; // stations: axis outboard, axis up, radius (m), extinction per unit excess (1/m)
flat in vec4 f_par; // seed, air flowed past (m), widest radius (m), 0
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
out vec4 color_out;
", noise_glsl!(), scene_w_glsl!(), light_glsl!(), "
// Weight of a station at distance d from the point (a quadratic B-spline: no kinks between them).
vec4 weight(vec4 d) {
    vec4 e = max(1.5 - d, 0.0);
    return mix(0.5 * e * e, 0.75 - d * d, lessThan(d, vec4(0.5)));
}

// How far it has spread into the wing's mist at station coordinate t (0: at the strake, 1: aft),
// and its lateral stretch there (STRETCH, FLAT: fx::lerx).
float spread(float t) { return smoothstep(2.0, 6.5, t); }
vec4 stretch(vec4 t) { return mix(vec4(1.25), vec4(2.2), smoothstep(2.0, 6.5, t)); }

// Extinction at p (the vortex's frame), 1/m, and the optical depth of the vortex over it, and how far to
// the next sample, m: a few across the vortex where it is, less than to its edge outside it.
vec3 density(vec3 p) {
    float len = f_apex.w;
    if (p.x <= 0.0 || p.x >= len) return vec3(0.0, 0.0, 0.05);
    float t = 7.0 * sqrt(p.x / len);
    vec4 w0 = weight(abs(vec4(0.0, 1.0, 2.0, 3.0) - t)), w1 = weight(abs(vec4(4.0, 5.0, 6.0, 7.0) - t));
    float iw = 1.0 / (dot(w0, vec4(1.0)) + dot(w1, vec4(1.0)));
    float r = (dot(w0, f_r0) + dot(w1, f_r1)) * iw;
    float aft = spread(t);
    vec2 c = vec2((p.y - (dot(w0, f_o0) + dot(w1, f_o1)) * iw) / mix(1.25, 2.2, aft), p.z - (dot(w0, f_h0) + dot(w1, f_h1)) * iw);
    float d = length(c);
    // LUMP = 1.4 (fx::lerx).
    float next = max(0.25 * r, 0.7 * (d - 1.4 * r));
    if (d >= 1.4 * r) return vec3(0.0, 0.0, next);
    float k = (dot(w0, f_k0) + dot(w1, f_k1)) * iw;
    float seed = f_par.x;
    float torn = smoothstep(0.0, 6.0 * f_par.z, p.x - f_x.w);
    // Lumps as long as the vortex is wide, on the flow.
    float sc = 0.35 / max(f_par.z, 0.1);
    float along = (p.x - f_par.y) * sc;
    float lump = 0.6 * noise(vec2(along, seed)) + 0.4 * noise(vec2(along * 2.7, seed + 9.0));
    float n = 0.0, straight = smoothstep(2.5, 5.0, t);
    if (straight < 1.0) {
        // Filaments: points round the axis (no seam), turned with the swirl; the inner turns lead.
        float a = f_n.w * p.x + 2.5 * (1.0 - d / (1.4 * r)) * sign(f_n.w);
        float ca = cos(a), sa = sin(a);
        vec2 q = c / max(d, 1e-4);
        q = vec2(ca * q.x - sa * q.y, sa * q.x + ca * q.y);
        n = 0.55 * noise(q * 1.8 + vec2(seed, along * 0.5)) + 0.45 * noise(vec2(q.x * 4.5 + along * 1.2, q.y * 4.5 + seed));
    }
    if (straight > 0.0) {
        // Aft they straighten along the flow, as the streaks of the wing's mist.
        float across = c.x / max(f_r0.w, 0.02) + seed;
        n = mix(n, 0.6 * noise(vec2(across * 1.6, along * 0.5)) + 0.4 * noise(vec2(across * 3.7 + 31.0, along * 1.1)), straight);
    }
    // They reach out of its edge unevenly: no smooth tube.
    float rough = max(aft, torn);
    float rl = r * mix(0.75 + 0.3 * lump + 0.35 * n, 0.4 + 0.5 * lump + 0.5 * n, torn);
    float rho = d / rl;
    if (rho >= 1.0) return vec3(0.0, 0.0, next);
    // The drop past saturation: a Rankine vortex's (`fx::chord_depth`).
    float co = f_s.w, c2 = co * co;
    float ex = rho > co ? 1.0 / (rho * rho) - 1.0 : 2.0 / c2 - rho * rho / (c2 * c2) - 1.0;
    // Droplet growth, not the excess, bounds the core's (GROWN = 1.9, THINNED = 0.6, fx::lerx); the
    // narrow start of the cone is the fainter for its width.
    float e = k * ex, cap = 1.9 * (1.0 - 0.6 * aft) / max(max(r, 0.7 * f_r0.w), 0.02);
    // The noise only thins it, as the wing's mist: the edge and the aft part the most. Gone before
    // the box ends.
    float u = (1.0 - rho * rho) * (1.0 - smoothstep(5.8, 6.9, t));
    float amp = mix(0.3, 0.5, max(rho, rough));
    e = e / (1.0 + e / cap) * u * u * mix(1.0 - 2.0 * amp, 1.0, smoothstep(0.15, 0.75, n)) * mix(1.0, 1.6 * lump, 0.6 * rough);
    // Over it: up to the top of the vortex, through mist thinning that way.
    float over = 0.4 * e * max(sqrt(max(rl * rl - c.x * c.x, 0.0)) - c.y, 0.0);
    return vec3(e * e / (e + 0.25), over, next);
}

void main() {
    float tf = length(v_pos.xyz);
    vec3 dir = v_pos.xyz / tf;
    float scene_t = scene_w() / (v_pos.w / tf);
    // The ray in the vortex's frame, through the slabs the box is made of.
    vec3 o = -vec3(dot(f_apex.xyz, f_x.xyz), dot(f_apex.xyz, f_s.xyz), dot(f_apex.xyz, f_n.xyz));
    vec3 d = vec3(dot(dir, f_x.xyz), dot(dir, f_s.xyz), dot(dir, f_n.xyz));
    // As `fx::lerx::vortex_mesh`.
    vec4 g0 = 1.4 * f_r0, g1 = 1.4 * f_r1;
    vec4 s0 = g0 * stretch(vec4(1.5, 2.5, 3.5, 4.5)), s1 = g1 * stretch(vec4(5.5, 6.5, 7.5, 8.5));
    vec4 ylo = min(f_o0 - s0, f_o1 - s1), yhi = max(f_o0 + s0, f_o1 + s1);
    vec4 zlo = min(f_h0 - g0, f_h1 - g1), zhi = max(f_h0 + g0, f_h1 + g1);
    vec3 lo = vec3(0.0, min(min(ylo.x, ylo.y), min(ylo.z, ylo.w)), min(min(zlo.x, zlo.y), min(zlo.z, zlo.w)));
    vec3 hi = vec3(f_apex.w, max(max(yhi.x, yhi.y), max(yhi.z, yhi.w)), max(max(zhi.x, zhi.y), max(zhi.z, zhi.w)));
    vec3 sd = vec3(abs(d.x) < 1e-6 ? 1e-6 : d.x, abs(d.y) < 1e-6 ? 1e-6 : d.y, abs(d.z) < 1e-6 ? 1e-6 : d.z);
    vec3 ta = (lo - o) / sd, tb = (hi - o) / sd;
    vec3 tn = min(ta, tb), tx = max(ta, tb);
    float t0 = max(max(max(tn.x, tn.y), tn.z), 0.0);
    float t1 = min(min(min(tx.x, tx.y), tx.z), scene_t);
    if (t1 <= t0) discard;
    float j = hash(gl_FragCoord.xy);
    float t = t0 + 0.2 * f_r0.w * j;
    vec3 col = vec3(0.0);
    float trans = 1.0;
    for (int i = 0; i < 48; i++) {
        if (t >= t1) break;
        vec3 s = density(o + d * t);
        // At least as far as gets through the box with the samples left.
        float dt = max(s.z * (0.8 + 0.4 * j), (t1 - t) / float(48 - i));
        float at = t;
        t += dt;
        if (s.x <= 0.0) continue;
        // Close in front of the scene it fades: no hard line where it meets the wing.
        float a = (1.0 - exp(-s.x * dt)) * smoothstep(0.0, 0.2, scene_t - at);
        col += trans * a * mist_light(s.y);
        trans *= 1.0 - a;
        if (trans < 0.01) break;
    }
    if (trans > 0.999) discard;
    float fog = 1.0 / exp(v_pos.w * fog_density);
    color_out = vec4(col, 1.0 - trans) * fog;
}
");

/// Floats per vertex attribute of a vapour cone's box (`fx::mach::ConeVertex`).
pub const CONE_ATTRS: [usize; 8] = [4, 3, 3, 3, 3, 4, 4, 2];

pub const CONE_VERTEX: &str = "#version 330
layout(location = 0) in vec4 pos; // camera-relative, and 1 when the camera is in the box
layout(location = 1) in vec3 centre;
layout(location = 2) in vec3 ax_f;
layout(location = 3) in vec3 ax_1;
layout(location = 4) in vec3 ax_2;
layout(location = 5) in vec4 geom;
layout(location = 6) in vec4 look;
layout(location = 7) in vec2 flow;
uniform mat4 view_proj;
out vec3 v_rel;
out float v_w;
flat out vec3 f_c, f_f, f_1, f_2;
flat out vec4 f_geom, f_look;
flat out vec2 f_flow;
void main() {
    gl_Position = view_proj * vec4(pos.xyz, 1.0);
    v_w = gl_Position.w;
    v_rel = pos.xyz;
    f_c = centre; f_f = ax_f; f_1 = ax_1; f_2 = ax_2;
    f_geom = geom; f_look = look; f_flow = flow;
}
";

// A vapour cone (`fx::mach`): the camera ray marched through its box, in the cone's frame (x, y
// across the axis, z forward along the flight path from the shock's foot on the axis).
pub const CONE_FRAGMENT: &str = concat!("#version 330
in vec3 v_rel;
in float v_w;
flat in vec3 f_c, f_f, f_1, f_2; // shock base centre (camera-relative), flight path and cross axes
flat in vec4 f_geom; // r_inner, r_outer, length (m), shock sweep (m aft per m out)
flat in vec4 f_look; // leading edge exponent, evaporation length (m), extinction per unit excess (1/m), strength
flat in vec2 f_flow; // air flowed past (m), seed
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
out vec4 color_out;
", noise_glsl!(), scene_w_glsl!(), light_glsl!(), "
// Three 2D noises across each other: smooth in 3D, and fed points round the axis (not angles), no seam.
float n3(vec3 p) {
    return (noise(p.xy) + noise(p.yz + 17.3) + noise(p.zx + 41.7)) * (1.0 / 3.0);
}

// The air crosses the cold zone in milliseconds: droplet growth, not the excess vapour, bounds how
// much condenses. Extinction saturates at `cap` (at most 1/m, less across a wide cone so a grazing
// look through it stays at an optical depth of about 4), so humid air at sea level reads as a dense
// veil rather than a white wall, and cold thin air (little to condense) stays faint.
float grown(float e, float cap) {
    return e / (1.0 + e / cap);
}

// World up in the cone's cross axes, and how far it leans out of their plane.
vec2 g_up;
float g_upk;

// Extinction at p (cone frame), 1/m, and the optical depth of the cone above it.
vec2 density(vec3 p) {
    float ri = f_geom.x, ro = f_geom.y, len = f_geom.z, sw = f_geom.w;
    float r = length(p.xy);
    if (r > ro || r < 0.5 * ri) return vec2(0.0);
    // Where round the axis, as a point on the unit circle: no seam where the angle wraps.
    vec2 cs = p.xy / max(r, 1e-4);
    float seed = f_flow.y;
    // Fixed to the air streaming aft past the standing shock.
    float za = p.z + f_flow.x;
    // Past Mach 1 a clean cone; below it ragged and billowing.
    float crisp = smoothstep(0.12, 0.6, sw);
    // The shock's foot: swept back to the Mach angle, wavering a little round the axis.
    float zs = -sw * r + mix(0.08, 0.03, crisp) * ro * (n3(vec3(cs * 2.5 + seed, r * 0.6 + f_flow.x * 0.004)) - 0.5);
    if (p.z < zs - 3.0 * f_look.y || p.z > zs + 1.3 * len) return vec2(0.0);
    float u = clamp((r - ri) / max(ro - ri, 0.1), 0.0, 1.0);
    float billow = mix(0.25, 0.08, crisp) * (2.0 * n3(vec3(cs * 3.0 + seed, za * 0.5)) - 1.0);
    float zf = zs + len * pow(max(1.0 - u, 0.0), f_look.x) * (1.0 + billow);
    if (p.z > zf) return vec2(0.0);
    // Sharp behind the shock (the droplets evaporate in its heat), soft towards the leading edge.
    float rear = p.z < zs ? exp(-(zs - p.z) / max(f_look.y, 0.01)) : 1.0;
    float lead = smoothstep(0.0, 0.5, (zf - p.z) / max(zf - zs, 1e-3));
    // Drop past saturation: falls off outward from the body, to none at r_outer.
    float ex = min(ro * ro / max(r * r, ri * ri) - 1.0, 3.0) * smoothstep(0.5 * ri, ri, r);
    // Radial streaks and lumps riding the flow; the noise only thins it.
    float rays = n3(vec3(cs * 7.0 + seed, za * 0.15));
    float lumps = n3(vec3(p.xy * 1.2, za * 1.2));
    float tex = mix(mix(0.35, 1.0, 0.5 * (rays + lumps)), mix(0.6, 1.0, rays), crisp);
    float k = f_look.z * f_look.w;
    float cap = min(1.0, 3.0 / ro);
    float e = grown(k * ex * rear * lead * tex, cap);
    // Shade: the chord straight up out of the cone's radius, through mist of about unit excess.
    float b = dot(p.xy, g_up);
    float up = (-b + sqrt(max(ro * ro - (r * r - b * b), 0.0))) / g_upk;
    // Few droplets show just past the threshold: it fades in rather than switching on.
    return vec2(e * e / (e + 0.25 * cap), 0.5 * grown(k, cap) * up);
}

void main() {
    float tf = length(v_rel);
    vec3 dir = v_rel / tf;
    float w_per_m = v_w / tf; // view depth per metre along the ray
    float scene_t = scene_w() / w_per_m;
    // The ray in the cone's frame through the box (as `fx::mach::cone_mesh`), up to the scene.
    vec3 o = -vec3(dot(f_c, f_1), dot(f_c, f_2), dot(f_c, f_f));
    vec3 d = vec3(dot(dir, f_1), dot(dir, f_2), dot(dir, f_f));
    float ro = f_geom.y;
    float margin = 3.0 * f_look.y + 0.05 * ro;
    vec3 lo = vec3(-ro, -ro, -f_geom.w * ro - margin), hi = vec3(ro, ro, 1.35 * f_geom.z + margin);
    vec3 sd = vec3(abs(d.x) < 1e-6 ? 1e-6 : d.x, abs(d.y) < 1e-6 ? 1e-6 : d.y, abs(d.z) < 1e-6 ? 1e-6 : d.z);
    vec3 ta = (lo - o) / sd, tb = (hi - o) / sd;
    vec3 tn = min(ta, tb), tx = max(ta, tb);
    float t0 = max(max(max(tn.x, tn.y), tn.z), 0.0);
    float t1 = min(min(min(tx.x, tx.y), tx.z), scene_t);
    if (t1 <= t0) discard;
    vec2 up = vec2(f_1.y, f_2.y);
    g_upk = max(length(up), 0.2);
    g_up = length(up) > 1e-4 ? normalize(up) : vec2(0.0, 1.0);
    float N = clamp(ceil((t1 - t0) / max(0.06 * ro, 0.08)), 8.0, 32.0);
    float dt = (t1 - t0) / N;
    float j = hash(gl_FragCoord.xy);
    // Front to back; mist with more mist over it is in its shade.
    vec3 col = vec3(0.0);
    float trans = 1.0;
    for (int i = 0; i < 32; i++) {
        if (float(i) >= N) break;
        float t = t0 + (float(i) + j) * dt;
        vec2 s = density(o + d * t);
        if (s.x <= 0.0) continue;
        // Close in front of the scene it fades: no hard line where it meets the fuselage.
        float a = (1.0 - exp(-s.x * dt)) * clamp((scene_t - t) / 0.3, 0.0, 1.0);
        float lit = exp(-0.1 * s.y);
        col += trans * a * 0.9 * droplet_light(mix(0.5, 1.0, lit), mix(0.35, 1.0, lit));
        trans *= 1.0 - a;
        if (trans < 0.01) break;
    }
    if (trans > 0.999) discard;
    float fog = 1.0 / exp(v_w * fog_density);
    color_out = vec4(col, 1.0 - trans) * fog;
}
");

pub const VERTEX: &str = "#version 330
layout(location = 0) in vec3 pos;
layout(location = 1) in vec4 thread;
layout(location = 2) in vec3 coil;
uniform mat4 view_proj;
out vec4 v_thread;
out vec3 v_coil;
out float v_w;
void main() {
    gl_Position = view_proj * vec4(pos, 1.0);
    v_w = gl_Position.w;
    v_thread = thread;
    v_coil = coil;
}
";

// A condensed thread (`fx::chord_depth` across it) wound in a coil round the vortex axis, thick
// and thin along its length, streaked with wisps that turn with it. The game's depth is
// log2(w * 0.01 + 1) / log2(202) (depth_utils.glslh); fog as in apply_fog.
pub const FRAGMENT: &str = concat!("#version 330
in vec4 v_thread; // across from the ribbon's middle (m), thread radius (m), optical depth scale, core / radius
in vec3 v_coil;   // coil phase (rad), along the trail in radii, coil radius (m)
in float v_w;
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
out vec4 color_out;
", light_glsl!(), "

float chord_depth(float x, float c) {
    x = min(abs(x), 1.0);
    float l = sqrt(max(1.0 - x * x, 0.0));
    if (c >= 1.0) return 4.0 / 3.0 * l * l * l;
    float lc = min(sqrt(max(c * c - x * x, 0.0)), l);
    float o = x > 1e-4 ? atan(x * (l - lc), x * x + l * lc) / x : 1.0 / max(lc, 1e-4) - 1.0 / max(l, 1e-4);
    float c2 = c * c;
    float c4 = c2 * c2;
    return 2.0 * (o - (l - lc)) + 2.0 * lc * (2.0 / c2 - x * x / c4 - 1.0) - 2.0 / 3.0 * lc * lc * lc / c4;
}

",
noise_glsl!(),
scene_w_glsl!(),
"
// Streaks wound round the thread (six round it, a turn per six radii along), long along the helix.
float wisps(float around) {
    vec2 q = vec2((around + v_coil.x) * (6.0 / 6.2832) + v_coil.y, v_coil.y * 0.15);
    return 0.65 * noise(q) + 0.35 * noise(q * 2.7 + 5.3);
}

void main() {
    float sw = scene_w();
    // Behind geometry: hidden; close in front of it: fades, so no hard line where it cuts in.
    float soft = clamp((sw - v_w) / 0.5, 0.0, 1.0);
    // Thicker and thinner along its length; seen from the side the coil puts it off the middle.
    float lump = 0.6 + 0.8 * noise(vec2(v_coil.y * 0.4, 1.7));
    float r = max(v_thread.y * lump, 1e-3);
    float x = (v_thread.x - v_coil.z * sin(v_coil.x)) / r;
    if (abs(x) >= 1.0) discard;
    float front = asin(x);
    float streaks = mix(0.3, 1.7, 0.5 * (wisps(front) + wisps(3.14159 - front)));
    float tau = v_thread.z * lump * chord_depth(x, v_thread.w / lump) * streaks;
    float a = (1.0 - exp(-tau)) * soft / exp(v_w * fog_density);
    // Half of it over its middle: thick parts shade themselves a little, thin wisps stay bright.
    vec3 col = mist_light(0.5 * tau);
    color_out = vec4(col * a, a);
}
");

/// Floats per vertex of a propeller disc's box (`DISC_VERTEX`).
pub const DISC_ATTRS: [usize; 2] = [3, 3];
const _: () = assert!(crate::defs::DISC_BANDS == 48, "DISC_FRAGMENT's ring count");

pub const DISC_VERTEX: &str = "#version 330
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 local;
uniform mat4 view_proj;
out vec3 v_local;
out float v_w;
void main() {
    gl_Position = view_proj * vec4(pos, 1.0);
    v_w = gl_Position.w;
    v_local = local;
}
";

// A spinning propeller as the eye sees it (`blur::Disc`): the slab the blades sweep, each ring as
// deep along the shaft as its blade section at the drawn pitch, marched through along the view
// ray. Each ring in the blades' colour, covered as much as the blades sweep over it while the eye
// takes the picture (blurred blades at low revs, an even disc with a faint trace of them at high),
// lit with the blades' own face angle there (the sun glints off the side where they face it), in
// fine concentric streaks. Drawn on the box's far faces only, so it shows with the eye inside.
pub const DISC_FRAGMENT: &str = concat!("#version 330
in vec3 v_local; // in the disc's frame, tip radii: along disc_e1, disc_up × disc_e1, disc_up
in float v_w;
uniform sampler2D gdepth;
uniform vec2 target_size;
uniform float fog_density;
uniform vec4 rings[48];   // linear colour, share of the ring one blade covers seen along the shaft
uniform vec4 normals[48]; // the blades' face normal: across the ring, along disc_up, along the turn
uniform vec4 slabs[48];   // the blades' depth along the shaft, its middle (tip radii)
uniform vec3 disc_up;
uniform vec3 disc_e1;
uniform vec4 disc_spin;   // first blade's angle from disc_e1, smear angle (signed: the way they turn), angle between blades, fade-in
uniform vec4 disc_eye;    // the eye in the disc's frame
uniform vec4 disc_box;    // slab bottom and top along the shaft, intact blade slots (bit mask), blade slots
uniform vec3 sun_dir;     // the way the light travels
uniform vec3 sun_rgb;
uniform vec3 moon_dir;
uniform vec3 moon_rgb;
uniform vec3 amb_low;
uniform vec3 amb_high;
out vec4 color_out;
", noise_glsl!(), scene_w_glsl!(), "
// Drawn this much stronger than the real time-average (1: as faint as the eye sees it).
const float GAIN = 2.0;
// The blade pattern left at full speed (0: an even disc, as the eye sees it).
const float TRACE = 0.35;
// Blade paint: gloss and reflectance at normal incidence.
const float ROUGH = 0.45;
const float F0 = 0.04;
const float PI = 3.14159265;
// Steps along the view ray: one per four rings crossed or fifth of the slab's depth.
const int MAX_STEPS = 24;

float overlap(float a, float b, float c, float d) {
    return max(0.0, min(b, d) - max(a, c));
}

// The ring slab at radius r: its depth along the shaft and its middle (tip radii).
vec2 slab_at(float r) {
    float fr = min(r * 48.0 - 0.5, 47.0);
    int i = int(floor(fr));
    float u = i < 0 ? 0.0 : fr - float(i);
    return mix(slabs[clamp(i, 0, 47)].xy, slabs[min(i + 1, 47)].xy, u);
}

// How much of a blade slab a ray step passes through: the slab's weight across its depth (1 in
// the middle half, falling to 0 at 3/4 of the depth either side) averaged over the step's span
// h0..h1 of height above the slab's middle. Exact for any step length, so a thin coned slab is
// not missed or hit by turns between steps (that showed as concentric rings).
float slab_int(float h, float a, float b) {
    float x = abs(h);
    float g = x <= a ? x : (x < b ? a + ((b - a) * (b - a) - (b - x) * (b - x)) / (2.0 * (b - a)) : 0.5 * (a + b));
    return h < 0.0 ? -g : g;
}
float slab_weight(float h0, float h1, float depth) {
    float a = 0.25 * depth;
    float b = 0.75 * depth;
    float dh = h1 - h0;
    if (abs(dh) < 1e-3 * depth) return 1.0 - clamp((abs(0.5 * (h0 + h1)) - a) / (b - a), 0.0, 1.0);
    return (slab_int(h1, a, b) - slab_int(h0, a, b)) / dh;
}

// The game's sun term (light.glslf: diffuse + GGX specular, l·n applied twice to the specular).
vec3 lit(vec3 dir, vec3 rgb, vec3 n, vec3 v, vec3 albedo, float gloss) {
    float l_dot_n = max(0.0, -dot(dir, n));
    vec3 h = normalize(v - dir);
    float n_dot_h = max(0.0, dot(n, h));
    float l_dot_h = max(0.0, -dot(dir, h));
    float a2 = ROUGH * ROUGH * ROUGH * ROUGH;
    float d = (n_dot_h * a2 - n_dot_h) * n_dot_h + 1.0;
    float spec = F0 + (1.0 - F0) * pow(1.0 - l_dot_h, 5.0);
    spec *= a2 / (PI * d * d);
    return rgb * l_dot_n * (albedo + PI * spec * l_dot_n * gloss);
}

void main() {
    vec3 e = disc_eye.xyz;
    vec3 d = v_local - e;
    float t_frag = length(d);
    d /= max(t_frag, 1e-6);
    // The ray through the box: only its far face draws (once per pixel, the eye in it or not).
    vec3 safe = vec3(abs(d.x) < 1e-6 ? 1e-6 : d.x, abs(d.y) < 1e-6 ? 1e-6 : d.y, abs(d.z) < 1e-6 ? 1e-6 : d.z);
    vec3 t_lo = (vec3(-1.0, -1.0, disc_box.x) - e) / safe;
    vec3 t_hi = (vec3(1.0, 1.0, disc_box.y) - e) / safe;
    vec3 t_near = min(t_lo, t_hi);
    vec3 t_far = max(t_lo, t_hi);
    float t_out = min(min(t_far.x, t_far.y), t_far.z);
    float t_in = max(max(max(t_near.x, t_near.y), t_near.z), 0.0);
    if (abs(t_frag - t_out) > 1e-3 * t_frag + 1e-4) discard;
    // Within the tip circle.
    float qa = dot(d.xy, d.xy);
    float qb = dot(e.xy, d.xy);
    float qc = dot(e.xy, e.xy) - 1.0;
    if (qa > 1e-9) {
        float q = qb * qb - qa * qc;
        if (q <= 0.0) discard;
        q = sqrt(q);
        t_in = max(t_in, (-qb - q) / qa);
        t_out = min(t_out, (-qb + q) / qa);
    } else if (qc > 0.0) {
        discard;
    }
    // Not past the scene: view depth grows along the ray as at this pixel.
    float scene = scene_w();
    float w_per_t = v_w / max(t_frag, 1e-6);
    t_out = min(t_out, scene / max(w_per_t, 1e-9));
    if (t_out <= t_in) discard;

    float period = disc_spin.z;
    float s = abs(disc_spin.y);
    float sx = max(min(s, 0.75 * period), 1e-3);
    float keep = mix(1.0, TRACE, clamp((s - 0.5 * period) / (0.25 * period), 0.0, 1.0));
    float turn = disc_spin.y < 0.0 ? -1.0 : 1.0;
    int nb = max(int(disc_box.w + 0.5), 1);
    int mask = int(disc_box.z + 0.5);
    int full_mask = (1 << nb) - 1;
    bool partial = mask > 0 && mask != full_mask;
    // Blades lost: the rest are no longer evenly spaced, so each is smeared on its own round a full turn.
    float full_rev = 2.0 * PI;
    float sx_m = max(min(s, 0.75 * full_rev), 1e-3);
    float keep_m = mix(1.0, TRACE, clamp((s - 0.5 * full_rev) / (0.25 * full_rev), 0.0, 1.0));
    vec3 side = cross(disc_up, disc_e1);
    float span = t_out - t_in;
    int steps = clamp(int(ceil(length(d.xy) * span * 12.0 + abs(d.z) * span / max(0.2 * (disc_box.y - disc_box.x), 1e-4))), 3, MAX_STEPS);
    float dt = span / float(steps);
    // Fine concentric streaks, wavering round the disc (fixed to the part: no flicker); how they
    // waver and how strong they are taken once, at the middle of the ray's way through.
    vec2 mid = (e + d * (t_in + 0.5 * span)).xy;
    float waver = 2.0 * noise(mid * 3.0 + 11.0);
    float streaky = noise(mid * 2.0 + 5.0);
    float trans = 1.0;
    vec3 albedo = vec3(0.0);
    vec3 normal = vec3(0.0);
    float gloss = 0.0;
    for (int k = 0; k < MAX_STEPS; k++) {
        if (k >= steps) break;
        float t = t_in + (float(k) + 0.5) * dt;
        vec3 p = e + d * t;
        float r = length(p.xy);
        float fr = r * 48.0 - 0.5;
        if (fr >= 48.0) continue;
        int i = int(floor(fr));
        float u = i < 0 ? 0.0 : fr - float(i);
        int lo = clamp(i, 0, 47);
        int hi = min(i + 1, 47);
        vec4 ring = mix(rings[lo], i + 1 < 48 ? rings[hi] : vec4(rings[lo].rgb, 0.0), u);
        if (ring.a <= 0.0) continue;
        float depth = max(mix(slabs[lo].x, slabs[hi].x, u), 1e-4);
        vec3 p0 = p - 0.5 * dt * d;
        vec3 p1 = p + 0.5 * dt * d;
        float wz = slab_weight(p0.z - slab_at(length(p0.xy)).y, p1.z - slab_at(length(p1.xy)).y, depth);
        if (wz <= 0.0) continue;
        float streak = mix(1.0, 0.55 + 0.9 * noise(vec2(r * 55.0 + waver, 0.5)), streaky);
        // Time-averaged cover: each blade smeared over the angle it turned through. Past 3/4 of
        // the angle between blades the smear stops growing and fades to an even disc but for TRACE.
        float w = min(2.0 * PI * ring.a, period);
        float sector = 0.0;
        float f;
        if (partial) {
            int active_n = 0;
            for (int b = 0; b < 8; b++) {
                if (b >= nb) break;
                if (((mask >> b) & 1) == 0) continue;
                active_n += 1;
                float b_ang = disc_spin.x + float(b) * (full_rev / float(nb));
                float behind_b = mod(turn * (b_ang - atan(p.y, p.x)), full_rev);
                for (int j = -1; j <= 1; j++) {
                    float c = behind_b + float(j) * full_rev;
                    sector += overlap(c - 0.5 * w, c + 0.5 * w, 0.0, sx_m);
                }
            }
            float steady = min(float(active_n) * w / full_rev, 1.0);
            f = min(mix(steady, min(sector / sx_m, 1.0), keep_m) * mix(1.0, streak, 0.4), 0.97);
        } else {
            float behind = mod(turn * (disc_spin.x - atan(p.y, p.x)), period);
            for (int j = -1; j <= 1; j++) {
                float c = behind + float(j) * period;
                sector += overlap(c - 0.5 * w, c + 0.5 * w, 0.0, sx);
            }
            f = min(mix(w / period, sector / sx, keep) * mix(1.0, streak, 0.4), 0.97);
        }
        // Spread through the blades' depth: straight along the shaft it adds up to f.
        float sigma = -log(1.0 - f) * GAIN / depth;
        float soft = clamp((scene - w_per_t * t) / 0.05, 0.0, 1.0);
        float a = (1.0 - exp(-sigma * wz * dt)) * soft;
        if (a <= 0.0) continue;
        vec3 radial = r > 1e-4 ? (p.x * disc_e1 + p.y * side) / r : disc_e1;
        vec3 nb = mix(normals[lo].xyz, normals[hi].xyz, u);
        float wt = trans * a;
        albedo += wt * ring.rgb;
        normal += wt * (nb.x * radial + nb.y * disc_up + nb.z * cross(disc_up, radial));
        gloss += wt * streak;
        trans *= 1.0 - a;
        if (trans < 0.005) break;
    }
    float cover = 1.0 - trans;
    float alpha = cover * disc_spin.w;
    if (alpha <= 0.002) discard;
    albedo /= cover;
    gloss /= cover;
    vec3 n = dot(normal, normal) > 1e-10 ? normalize(normal) : disc_up;
    vec3 v = -normalize(d.x * disc_e1 + d.y * side + d.z * disc_up);
    vec3 col = albedo * mix(amb_low, amb_high, n.y * 0.5 + 0.5) + lit(sun_dir, sun_rgb, n, v, albedo, gloss) + lit(moon_dir, moon_rgb, n, v, albedo, gloss);
    float k = 1.0 / exp(w_per_t * t_in * fog_density);
    color_out = vec4(col * alpha, alpha) * k;
}
");

/// The ground's material round a camera-relative point, from the G-buffer's colour there (taps
/// hidden, off the ground's height or on steep faces skipped). Needs `view_proj`, `gdepth`,
/// `gcolor`, `gnormal` and `has_gnormal`.
macro_rules! ground_classify_glsl {
    () => {
"float decode_w(float d) {
    return (exp2(d * log2(202.0)) - 1.0) / 0.01;
}

// The ground's colour (linear) as dust: its tint and how much it raises (0: none); `snow` how
// much of that is snow, `no_snow` the same without it.
vec4 classify_ground(vec3 g_lin, out float snow, out vec4 no_snow) {
    vec3 c = pow(max(g_lin, vec3(0.0)), vec3(1.0 / 2.2));
    float cmax = max(c.r, max(c.g, c.b));
    float cmin = min(c.r, min(c.g, c.b));
    float chroma = cmax - cmin;
    float sat = chroma / max(cmax, 0.001);
    float lum = dot(c, vec3(0.2126, 0.7152, 0.0722));
    snow = smoothstep(0.915, 0.938, lum) * (1.0 - smoothstep(0.03, 0.08, chroma));
    float grass = smoothstep(-0.01, 0.03, c.g - c.r) * smoothstep(0.12, 0.22, c.g - c.b);
    // Sand and dirt only: pale or greyish concrete, saturated paint and red rock (no green over blue) stay clean.
    float earth = (1.0 - grass) * (1.0 - snow)
        * smoothstep(0.09, 0.18, c.r - c.b)
        * smoothstep(0.35, 0.44, sat) * (1.0 - smoothstep(0.66, 0.78, sat))
        * smoothstep(0.01, 0.05, c.r - c.g)
        * smoothstep(0.05, 0.09, c.g - c.b);
    float sand = smoothstep(0.38, 0.60, lum);
    float earth_amt = earth * mix(0.65, 1.0, sand);
    vec3 earth_tint = mix(c, vec3(1.0), 0.10);
    vec3 rest = grass * 0.20 * vec3(0.48, 0.44, 0.32) + earth_amt * earth_tint;
    float rest_amt = grass * 0.20 + earth_amt;
    no_snow = vec4(rest_amt > 0.0 ? rest / rest_amt : vec3(0.5), clamp(rest_amt, 0.0, 1.0));
    float amt = snow + rest_amt;
    vec3 tint = amt > 0.0 ? (snow * vec3(0.95, 0.97, 1.0) + rest) / amt : vec3(0.5);
    return vec4(tint, clamp(amt, 0.0, 1.0));
}

// The material (tint, amount) round `at` from taps `start`..`end` across the ground; `valid`: how
// many of them saw it. Taps 0..5: the point and close round it; 5..13: a ring past the vehicle's
// footprint (not under its fuselage or skids), so open terrain is still seen from the cockpit.
vec4 sample_ground(vec3 at, int start, int end, out int valid) {
    const vec3 taps[13] = vec3[13](vec3(0.0), vec3(2.5, 0.0, 0.0), vec3(-2.5, 0.0, 0.0), vec3(0.0, 0.0, 2.5), vec3(0.0, 0.0, -2.5),
        vec3(4.5, 0.0, 0.0), vec3(-4.5, 0.0, 0.0), vec3(0.0, 0.0, 4.5), vec3(0.0, 0.0, -4.5),
        vec3(8.0, 0.0, 0.0), vec3(-8.0, 0.0, 0.0), vec3(0.0, 0.0, 8.0), vec3(0.0, 0.0, -8.0));
    valid = 0;
    int snow_taps = 0;
    int dry_zero_taps = 0;
    vec3 tint_sum = vec3(0.0);
    float amt_sum = 0.0;
    vec3 tint_no_snow = vec3(0.0);
    float amt_no_snow = 0.0;
    for (int i = 0; i < 13; i++) {
        if (i < start) continue;
        if (i >= end) break;
        vec3 sp = at + taps[i];
        vec4 sp_clip = view_proj * vec4(sp, 1.0);
        if (sp_clip.w <= 0.2) continue;
        vec2 suv = sp_clip.xy / sp_clip.w * 0.5 + 0.5;
        if (suv.x < 0.01 || suv.x > 0.99 || suv.y < 0.01 || suv.y > 0.99) continue;
        // Something else in front of the ground there (or the ground well off this point): the
        // scene's point on that ray more than a little above or below the tap's height, so the
        // vehicle's own nose, skids and dashboard are rejected however steep the view.
        float sd = decode_w(textureLod(gdepth, suv, 0.0).r);
        if (sd <= 0.2) continue;
        float dy = sp.y * (sd / sp_clip.w - 1.0);
        if (abs(dy) >= 0.45) continue;
        // Walls and steep faces are not ground.
        if (has_gnormal == 1) {
            vec3 gn = textureLod(gnormal, suv, 0.0).xyz;
            float gl = length(gn);
            if (gl > 0.01 && (gn.y / gl) < 0.72) continue;
        }
        float snow;
        vec4 ns;
        vec4 m = classify_ground(textureLod(gcolor, suv, 0.0).rgb, snow, ns);
        valid++;
        if (snow > 0.5) snow_taps++;
        if (m.a < 0.05) dry_zero_taps++;
        tint_sum += m.rgb * m.a;
        amt_sum += m.a;
        tint_no_snow += ns.rgb * ns.a;
        amt_no_snow += ns.a;
    }
    if (valid == 0) return vec4(0.5, 0.5, 0.5, 0.0);
    // White next to bare ground is paint (runway markings), not snow.
    if (snow_taps < valid && dry_zero_taps > 0) {
        tint_sum = tint_no_snow;
        amt_sum = amt_no_snow;
    }
    return vec4(amt_sum > 0.0 ? tint_sum / amt_sum : vec3(0.5), amt_sum / float(valid));
}
"
    };
}

/// Floats per vertex attribute of a rotor wash dust puff's billboard (`fx::dust::dust_mesh_split`).
pub const DUST_ATTRS: [usize; 5] = [3, 3, 4, 4, 3];

// A rotor wash dust puff (`fx::dust`): the ground's material under its origin sets its tint and how
// much dust it holds. Tarmac, concrete and rock hold none. With that ground off screen (the camera
// under the dust, looking up): the vehicle's last material seen (`DUST_CACHE_VERTEX`). Off water the
// slot is -1 (thin mist) or -2 (foam flat on the surface).
pub const DUST_VERTEX: &str = concat!("#version 330
layout(location = 0) in vec3 pos;       // camera-relative billboard corner
layout(location = 1) in vec3 origin;    // camera-relative ground point the puff rose from
layout(location = 2) in vec4 uv_life;   // corner (-1..1), age (0..1), strength
layout(location = 3) in vec4 meta;      // size (m), water (1) or dry (0), seed, material cache slot (-1 mist, -2 foam)
layout(location = 4) in vec3 cloud_pos; // world-space noise coordinates of the corner
uniform mat4 view_proj;
uniform sampler2D gdepth;
uniform sampler2D gcolor;
uniform sampler2D mat_cache;
uniform int has_gcolor;
uniform sampler2D gnormal;
uniform int has_gnormal;
uniform float fog_density;
out vec3 v_world;
out vec3 v_view;
out vec2 v_uv;
out vec2 v_radial;
out float v_height;
out float v_w;
out float v_fog;
flat out float v_age;
flat out float v_size;
flat out float v_alpha_scale; // fade in and out × strength × material amount
flat out float v_erode;
flat out vec3 v_albedo;       // linear
flat out float v_foam; // 0, or 1 + the foam's seed

", ground_classify_glsl!(), "
void main() {
    gl_Position = view_proj * vec4(pos, 1.0);
    v_w = gl_Position.w;
    v_world = cloud_pos;
    v_view = pos;
    v_uv = uv_life.xy;
    v_fog = exp(-max(gl_Position.w, 0.0) * fog_density);
    v_age = uv_life.z;
    v_size = meta.x;
    // Where on the cloud: how high over its ground (0..1) and which way out from under the hub.
    v_height = clamp((pos.y - origin.y) / max(meta.x * 1.6, 2.5), 0.0, 1.0);
    vec2 rad = pos.xz - origin.xz;
    v_radial = length(rad) > 0.1 ? normalize(rad) : vec2(0.0);
    vec3 tint = vec3(0.5);
    float mat_amt = 0.0;
    v_foam = 0.0;
    if (meta.w < -1.5) {
        tint = vec3(0.90, 0.95, 1.0); // linear
        mat_amt = 0.85;
        v_foam = 1.0 + meta.z;
    } else if (meta.w < -0.5) {
        tint = vec3(0.90, 0.95, 0.99);
        mat_amt = 0.09;
    } else if (has_gcolor == 1) {
        // The point itself only; the cache covers it when off screen or covered.
        int valid;
        vec4 m = sample_ground(origin, 0, 1, valid);
        if (valid == 0) m = texelFetch(mat_cache, ivec2(clamp(int(meta.w + 0.5), 0, 15), 0), 0);
        tint = m.rgb;
        mat_amt = m.a;
    }
    // The same for the whole puff: worked out here, not per pixel.
    float fade = smoothstep(0.0, 0.14, uv_life.z) * (1.0 - smoothstep(0.45, 1.0, uv_life.z));
    v_alpha_scale = fade * uv_life.w * mat_amt;
    v_erode = meta.w < -1.5 ? mix(0.18, 0.42, uv_life.z) : mix(0.02, 0.28, uv_life.z * uv_life.z);
    // The ground's tint is its display-space colour; lit as linear albedo.
    v_albedo = meta.w < -1.5 ? tint : pow(max(tint, vec3(0.0)), vec3(2.2));
    // Nothing to draw (bare ground, not yet faded in or gone): every corner outside the clip
    // volume, so the quad is clipped whole and runs no fragments.
    if (v_alpha_scale <= 0.002) gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
}
");

/// Floats per point of the dust's ground material cache (`fx::dust::dust_cache_probes`).
pub const DUST_CACHE_ATTRS: [usize; 1] = [4];

// One vehicle's ground material, on a ring round its dust's mean origin, into its texel of the 16x1
// cache (`DUST_VERTEX` falls back to it).
pub const DUST_CACHE_VERTEX: &str = concat!("#version 330
layout(location = 0) in vec4 probe; // camera-relative ground point, cache slot (0..15)
uniform mat4 view_proj;
uniform sampler2D gdepth;
uniform sampler2D gcolor;
uniform int has_gcolor;
uniform sampler2D gnormal;
uniform int has_gnormal;
out vec4 v_mat;
out float v_valid;

", ground_classify_glsl!(), "
void main() {
    gl_Position = vec4(((probe.w + 0.5) / 16.0) * 2.0 - 1.0, 0.0, 0.0, 1.0);
    gl_PointSize = 1.0;
    int valid = 0;
    v_mat = has_gcolor == 1 ? sample_ground(probe.xyz, 5, 13, valid) : vec4(0.0);
    // Bare ground only over most of the ring: a stray tap must not wipe the material seen.
    v_valid = v_mat.a < 0.05 && valid < 3 ? 0.0 : float(valid);
}
");

// No ground seen this frame: the texel keeps the last material seen.
pub const DUST_CACHE_FRAGMENT: &str = "#version 330
in vec4 v_mat;
in float v_valid;
out vec4 frag_color;
void main() {
    if (v_valid < 0.5) discard;
    frag_color = v_mat;
}
";

// A soft billboard of dust: seamless 3D world-space noise (no pattern swimming as it turns to the
// camera) eats into a radial falloff, eroding as it ages. Lit as one macro cloud: a dense darker
// base, bright sunlit billows up top, a lit sun side and a shaded far side, glowing looking into
// the sun. Faded where it meets the scene, so no hard line at the ground.
pub const DUST_FRAGMENT: &str = concat!("#version 330
in vec3 v_world;
in vec3 v_view;
in vec2 v_uv;
in vec2 v_radial;
in float v_height;
in float v_w;
in float v_fog;
flat in float v_age;
flat in float v_size;
flat in float v_alpha_scale;
flat in float v_erode;
flat in vec3 v_albedo;
flat in float v_foam;
uniform sampler2D gdepth;
uniform sampler2D noise_tex; // two tileable 64x64 value noises, R and G
uniform vec2 target_size;
uniform vec3 sun_dir; // the way the light travels
uniform vec3 sun_rgb;
uniform vec3 moon_dir;
uniform vec3 moon_rgb;
out vec4 color_out;
", light_glsl!(), scene_w_glsl!(), "
// Three 2D noises across each other: smooth in 3D, no seam. Filtered by the texture unit, a
// lattice cell per unit.
float n3_tex(vec3 p) {
    return (texture(noise_tex, p.xy * (1.0 / 64.0)).r + texture(noise_tex, p.yz * (1.0 / 64.0) + 0.37).g + texture(noise_tex, p.zx * (1.0 / 64.0) + 0.71).r) * (1.0 / 3.0);
}

void main() {
    float r2 = dot(v_uv, v_uv);
    if (r2 >= 1.0) discard;
    if (v_foam > 0.5) {
        // Sea foam: lace of froth along the noise's mid-level lines with holes between, fixed to
        // the patch as it spreads, thinning to its rim and breaking up as it ages.
        vec3 q = vec3(v_uv * v_size * 1.4, 0.6 * v_age) + (v_foam - 1.0) * 61.7;
        float lace = 1.0 - abs(2.0 * n3_tex(q) - 1.0);
        lace *= lace * lace;
        float froth = 0.65 * lace + 0.35 * n3_tex(q * 2.9 + 5.3);
        float radial = 1.0 - smoothstep(0.30, 1.0, sqrt(r2));
        float foam = smoothstep(v_erode, v_erode + 0.22, froth * (0.55 + 0.45 * radial)) * radial;
        // Holes skip the scene depth read.
        if (foam <= 0.002) discard;
        // It lies 0.08 m over the water, so no soft fade against it. No hardware depth test in
        // this pass: the scene depth hides it behind the vehicle and land, with slack for its
        // height over the water.
        float depth_mask = smoothstep(-0.02, 0.04, scene_w() - v_w);
        if (depth_mask <= 0.002) discard;
        // Flat, facing up: the sun from above and the sky over it.
        vec3 lit = v_albedo * (amb_high + sun_rgb * max(0.0, -sun_dir.y) + moon_rgb * max(0.0, -moon_dir.y));
        float a = clamp(foam * v_alpha_scale, 0.0, 0.65) * depth_mask * v_fog;
        if (a <= 0.002) discard;
        color_out = vec4(lit * a, a);
        return;
    }
    // Rising as it ages.
    vec3 p3 = v_world * 0.32 + vec3(0.0, -v_age * 0.65, 0.0);
    float n = 0.62 * n3_tex(p3) + 0.38 * n3_tex(p3 * 2.15 + 17.3);
    float base = (1.0 - r2) * (1.0 - r2);
    float cloud = smoothstep(v_erode, v_erode + 0.55, base * (0.45 + 1.15 * n));
    // Eroded away: skip the scene depth read.
    if (cloud <= 0.002) discard;
    float sun_side = 0.5 + 0.5 * dot(v_radial, -sun_dir.xz);
    float h_lit = mix(0.58, 1.0, v_height);
    float ridge = mix(0.76, 1.12, n);
    float hg = pow(max(0.0, dot(normalize(v_view), -sun_dir)), 4.0) * 0.25 * (1.0 - 0.5 * cloud);
    vec3 amb = mix(amb_low, amb_high, 0.30 + 0.55 * v_height) * h_lit;
    vec3 direct = sun_rgb * ((0.55 + 0.45 * sun_side) * h_lit * ridge + hg) + moon_rgb * (0.65 * h_lit);
    vec3 lit = v_albedo * (amb + direct);
    float soft = clamp((scene_w() - v_w) / max(0.55 * v_size, 0.5), 0.0, 1.0);
    // Several puffs overlap: each stays thin.
    float a = clamp(1.55 * cloud * v_alpha_scale * soft, 0.0, 0.45) * v_fog;
    if (a <= 0.002) discard;
    color_out = vec4(lit * a, a);
}
");

#[cfg(test)]
mod tests {
    /// The shaders compile (skipped without glslangValidator).
    #[test]
    fn shaders_compile() {
        for (name, src) in [("r.vert", super::VERTEX), ("r.frag", super::FRAGMENT), ("c.vert", super::CLOUD_VERTEX), ("c.frag", super::CLOUD_FRAGMENT), ("l.vert", super::VORTEX_VERTEX), ("l.frag", super::VORTEX_FRAGMENT), ("d.vert", super::DISC_VERTEX), ("d.frag", super::DISC_FRAGMENT), ("m.vert", super::CONE_VERTEX), ("m.frag", super::CONE_FRAGMENT), ("u.vert", super::DUST_VERTEX), ("u.frag", super::DUST_FRAGMENT), ("k.vert", super::DUST_CACHE_VERTEX), ("k.frag", super::DUST_CACHE_FRAGMENT), ("p.vert", crate::fx::jet_plume::VERTEX), ("p.frag", crate::fx::jet_plume::FRAGMENT)] {
            let path = std::env::temp_dir().join(format!("aero_fx_{name}"));
            std::fs::write(&path, src).unwrap();
            let Ok(out) = std::process::Command::new("glslangValidator").arg(&path).output() else { return };
            assert!(out.status.success(), "{name}: {}", String::from_utf8_lossy(&out.stdout));
        }
    }
}
