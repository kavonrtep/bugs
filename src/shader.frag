#version 300 es
precision highp float;

in vec2 v_pos;
flat in vec3 v_shape;
flat in vec2 v_blur;
flat in vec4 v_color;
flat in vec4 v_misc;
flat in vec2 v_axis;
flat in vec4 v_cover;
in vec2 v_world;

uniform highp int u_pass;     // 0 body, 1 shadow, 2 light edge
uniform float u_edge;   // strength of the light edge
uniform float u_px;     // logical pixels per device pixel

out vec4 o_color;

const vec3 LIGHT = vec3(-0.424, -0.566, 0.707);

float hash(vec2 p) {
    p = fract(p * vec2(0.1031, 0.1130));
    p += dot(p, p.yx + 33.33);
    return fract((p.x + p.y) * p.x * 57.31);
}

float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x),
               mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
}

void main() {
    // Under a window: hidden there, and dimmer right next to it.
    float dim = 1.0;
    if (v_cover.z > v_cover.x) {
        vec2 gap = max(v_cover.xy - v_world, v_world - v_cover.zw);
        float d = length(max(gap, 0.0));
        if (d <= 0.0) discard;
        if (v_misc.w < 1.5) dim = mix(0.3, 1.0, smoothstep(0.0, 9.0, d));
    }
    float len = v_shape.x;
    float seed = v_misc.x, hair = v_misc.y, gloss = v_misc.z;
    bool ellipsoid = mod(v_misc.w, 2.0) > 0.5;
    int material = int(v_color.w + 0.5);

    float dist;      // signed distance to the outline, in logical pixels
    float radius;    // local half-width
    float hair_at;   // coordinate along the outline, for placing hairs
    vec2 q;          // normalised position, -1..1 on ellipsoids
    vec3 n;          // normal in the primitive's own frame

    if (ellipsoid) {
        float w = v_shape.y * (1.0 + v_shape.z * clamp(v_pos.x / len, -1.0, 1.0));
        q = vec2(v_pos.x / len, v_pos.y / w);
        float k = length(q);
        vec2 grad = vec2(q.x / len, q.y / w) / max(k, 1e-3);
        dist = (k - 1.0) / max(length(grad), 1e-4);
        radius = w;
        n = vec3(q.x * w / len, q.y, sqrt(max(1.0 - k * k, 0.0)) + 0.05);
        hair_at = atan(q.y, q.x) * 0.5 * (w + len);
    } else {
        float t = clamp(v_pos.x / max(len, 1e-3), 0.0, 1.0);
        radius = mix(v_shape.y, v_shape.z, t);
        vec2 off = v_pos - vec2(t * len, 0.0);
        dist = length(off) - radius;
        vec2 u = off / max(radius, 1e-3);
        n = vec3(u, sqrt(max(1.0 - dot(u, u), 0.0)) + 0.05);
        q = vec2(t, u.y);
        // Hairs lean towards the foot.
        hair_at = v_pos.x - max(dist, 0.0) * 0.8 + sign(v_pos.y) * 37.0;
    }

    if (material == 7) {
        // Crumbs are lumpy.
        dist += (noise(v_pos * 2.4 / v_shape.y + seed) - 0.5) * v_shape.y * 0.55;
    }

    bool wing = material == 10 || material == 11;

    if (u_pass == 2) {
        // Nothing may shine through a clear wing.
        if (wing) discard;
        // A thin light outline, strongest towards the light. It hardly shows
        // on bright windows but lifts the critters off dark ones.
        vec2 dir = v_axis * n.x + vec2(-v_axis.y, v_axis.x) * n.y;
        float facing = 0.5 + 0.5 * dot(dir / max(length(dir), 1e-3), normalize(LIGHT.xy));
        float a = 1.0 - smoothstep(0.0, 1.0 + 0.6 * min(radius, 1.0), dist);
        a *= u_edge * mix(0.25, 1.0, facing) * min(1.0, 0.45 + 0.4 * radius) * dim;
        o_color = vec4(vec3(1.0, 0.93, 0.82) * a, a);
        return;
    }

    if (u_pass == 1) {
        float blur = ellipsoid ? v_blur.x : mix(v_blur.x, v_blur.y, q.x);
        float a = 1.0 - smoothstep(-blur, blur, dist);
        // Thin parts high above the surface cast fainter shadows.
        a *= radius / (radius + 0.35 * blur);
        if (wing) a *= material == 10 ? 0.35 : 0.12;
        o_color = vec4(0.0, 0.0, 0.0, 0.55 * a);
        return;
    }

    // Limbs thinner than a pixel fade instead of flickering.
    float cover = clamp(0.5 - dist / u_px, 0.0, 1.0) * min(1.0, 2.0 * radius / u_px);

    // Cockroaches are flat on top.
    if (material == 5 || material == 6 || material == 9) n.xy *= 0.6;
    if (wing) n.xy *= 0.15;
    n = normalize(n);
    n = vec3(v_axis * n.x + vec2(-v_axis.y, v_axis.x) * n.y, n.z);

    vec3 base = v_color.rgb;
    float grain = noise(v_pos * 1.7 + seed);
    base *= 0.85 + 0.3 * grain;

    if (material == 1) {
        // Overlapping plates, each with a paler rear edge.
        float s = (q.x + 0.12 * q.y * q.y) * 2.3 + 0.35;
        float e = fract(s);
        base *= mix(1.0, 0.45, smoothstep(0.16, 0.0, e));
        base += vec3(0.10, 0.065, 0.035) * smoothstep(0.72, 1.0, e);
    } else if (material == 2) {
        // Dark rings on the legs.
        float ring = smoothstep(0.30, 0.12, abs(q.x - 0.55)) * 0.45 + smoothstep(0.82, 1.0, q.x) * 0.4;
        base *= 1.0 - ring;
        base *= 0.8 + 0.4 * noise(vec2(v_pos.x * 0.7 + seed, v_pos.y * 2.5));
    } else if (material == 3) {
        // Pale midline and margins, with grooves radiating from the centre.
        vec2 c = q - vec2(-0.2, 0.0);
        float mid = smoothstep(0.22, 0.08, abs(q.y) + 0.10 * q.x);
        float edge = smoothstep(0.72, 0.9, abs(q.y));
        base = mix(base * 0.55, base * 1.75, max(mid, edge * 0.7));
        base *= 1.0 - 0.3 * smoothstep(0.75, 1.0, cos(atan(c.y, c.x) * 8.0)) * smoothstep(0.1, 0.4, length(c));
        base *= 0.8 + 0.4 * noise(v_pos * vec2(0.6, 1.6) + seed);
    } else if (material == 4) {
        // Folium: a dark leaf shape with a pale heart mark and chevrons.
        float y = abs(q.y);
        float leaf = 0.56 + 0.08 * sin(q.x * 16.0) - 0.18 * q.x * q.x;
        float in_leaf = smoothstep(leaf + 0.05, leaf - 0.05, y);
        vec3 dark = base * 0.45, pale = base * 1.7;
        vec3 c = mix(base * 1.05, dark, in_leaf);
        c = mix(c, pale, 0.6 * smoothstep(0.07, 0.0, abs(y - leaf)));
        float heart = smoothstep(0.17, 0.10, y + 0.12 * abs(q.x - 0.5)) * smoothstep(0.02, 0.2, q.x);
        float chev = smoothstep(0.32, 0.12, abs(fract((q.x + y * 0.55) * 4.0) - 0.5));
        chev *= smoothstep(0.12, -0.05, q.x) * smoothstep(0.42, 0.3, y);
        c = mix(c, pale, max(heart, chev * 0.65));
        // Short fur, stretched along the body.
        base = c * (0.65 + 0.7 * noise(vec2(v_pos.x * 0.55, v_pos.y * 1.9) + seed));
    }

    if (material == 5) {
        // Folded wings: one overlaps the other, with veins fanning backwards.
        float seam = q.y + 0.16 * smoothstep(0.7, -0.6, q.x) - 0.05;
        float fan = atan(abs(seam), 1.5 - q.x);
        float vein = smoothstep(0.35, 0.0, abs(fract(fan * 16.0) - 0.5));
        base *= 1.0 - 0.28 * vein;
        base *= 0.85 + 0.3 * noise(vec2(v_pos.x * 0.35, v_pos.y * 1.5) + seed);
        base *= mix(1.0, 0.4, smoothstep(0.05, 0.0, abs(seam)));
        // Thin edges let light through.
        base = mix(base, base * vec3(1.7, 1.75, 1.6), smoothstep(0.62, 0.95, abs(q.y)));
        base *= mix(0.72, 1.0, smoothstep(0.9, 0.5, q.x));
    } else if (material == 6) {
        // Neck shield: pale rim around two merged dark blotches.
        vec2 b = vec2(q.x * 0.95 + 0.05, abs(q.y) - 0.30);
        float blotch = smoothstep(0.62, 0.42, length(b * vec2(1.0, 1.15)));
        vec3 pale = base * vec3(1.75, 2.1, 2.0);
        base = mix(pale, base * 0.42, blotch);
        base *= 0.9 + 0.2 * noise(v_pos * 0.8 + seed);
    }

    if (material == 8) {
        // Caterpillar from the side: dark back, a pale line along the
        // flank, light belly, creases between the segments.
        float y = q.y * seed;
        base *= mix(0.70, 1.0, smoothstep(0.0, 0.3, q.x) * smoothstep(1.0, 0.7, q.x));
        base *= mix(0.62, 1.0, smoothstep(-0.95, -0.35, y));
        base = mix(base, base * 1.6 + 0.07, smoothstep(0.17, 0.06, abs(y - 0.22)));
        base *= mix(1.0, 1.25, smoothstep(0.5, 0.9, y));
    } else if (material == 9) {
        // Back plate: two grooves and a dark, shiny rear edge.
        float y = abs(q.y);
        base *= mix(0.6, 1.0, smoothstep(0.0, 0.10, abs(y - 0.42)));
        base *= mix(0.35, 1.0, smoothstep(-0.85, -0.35, q.x));
        base = mix(base, base * 1.35, smoothstep(0.7, 0.95, y));
    }

    float clear = 1.0;
    if (material == 10) {
        // Glassy wing: veins fan out from the hinge, the front edge is stout.
        float y = q.y * sign(seed), x = q.x * 0.5 + 0.5;
        float fan = y / (0.35 + 0.65 * x);
        float line = 1.6 * max(u_px, 0.5) / radius;
        float vein = 0.0;
        for (int i = 0; i < 4; i++) {
            float at = -0.62 + 0.42 * float(i) + 0.10 * x * x * float(i - 1);
            vein = max(vein, smoothstep(line, 0.0, abs(fan - at)) * smoothstep(1.0, 0.8, x));
        }
        vein = max(vein, smoothstep(line, 0.0, abs(x - 0.58 - 0.15 * y)) * step(-0.62, fan) * step(fan, 0.22));
        vein = max(vein, smoothstep(-1.5 * max(u_px, 0.4), 0.0, dist) * (y < 0.0 ? 1.0 : 0.55));
        // A hint of rainbow, as on any thin film.
        vec3 film = 0.5 + 0.5 * cos(vec3(0.0, 2.1, 4.2) + x * 7.0 + y * 4.0);
        base = mix(base * (0.88 + 0.24 * film), vec3(0.13, 0.10, 0.07), vein);
        clear = mix(0.34, 0.85, vein);
    } else if (material == 11) {
        clear = 0.14 * smoothstep(1.0, 0.3, length(q)) * smoothstep(-1.1, -0.3, q.x);
    } else if (material == 12) {
        // Four dark stripes along the back.
        float y = abs(q.y);
        float stripe = max(smoothstep(0.10, 0.05, abs(y - 0.18)), smoothstep(0.11, 0.05, abs(y - 0.52)));
        base *= mix(1.0, 0.3, stripe * step(gloss, 1.0));
    } else if (material == 13) {
        // Dark midline, and darker rear edges on the segments.
        float e = fract(q.x * 1.9 + 0.1 * q.y * q.y);
        float dark = smoothstep(0.28, 0.0, e) * 0.5;
        dark = max(dark, smoothstep(0.16, 0.05, abs(q.y)) * 0.65 * step(gloss, 1.0));
        base *= 1.0 - dark;
    }

    float diffuse = max(dot(n, LIGHT), 0.0);
    vec3 h = normalize(LIGHT + vec3(0.0, 0.0, 1.0));
    float ndh = max(dot(n, h), 0.0);
    float rim = pow(1.0 - n.z, 3.0);
    vec3 c = base * (0.38 + 1.05 * diffuse);
    c += gloss * (0.42 * pow(ndh, 60.0) + 0.13 * pow(ndh, 9.0)) * vec3(1.0, 0.97, 0.92);
    c += rim * (0.05 + 0.3 * base) * vec3(0.8, 0.9, 1.0);

    c *= dim;

    float a = cover * clear;
    if (hair > 0.0 && dist > -0.5) {
        float pitch = 1.5 * max(u_px, hair * 0.45);
        float cell = floor(hair_at / pitch);
        float reach = hair * (0.35 + 0.65 * hash(vec2(cell, seed)));
        float strand = smoothstep(0.5, 0.15, abs(fract(hair_at / pitch) - 0.5));
        float fuzz = 0.55 * strand * (1.0 - smoothstep(0.0, reach, dist));
        c = mix(v_color.rgb * 0.9, c, cover);
        a = max(cover, fuzz);
    }
    o_color = vec4(min(c, 1.0) * a, a);
}
