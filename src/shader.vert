#version 300 es
precision highp float;

layout(location = 0) in vec4 a_ends;   // p0, p1
layout(location = 1) in vec4 a_shape;  // r0, r1, z0, z1
layout(location = 2) in vec4 a_color;  // rgb, material
layout(location = 3) in vec4 a_misc;   // seed, hair, gloss, kind

layout(location = 4) in vec4 a_cover;  // min.xy, max.xy of a covering window

uniform vec4 u_view;    // origin.xy, size.xy in logical pixels
uniform highp int u_pass;     // 0 body, 1 shadow, 2 light edge

out vec2 v_pos;         // position along/across the primitive, in pixels
flat out vec3 v_shape;  // length, r0, r1
flat out vec2 v_blur;   // shadow softness at each end
flat out vec4 v_color;
flat out vec4 v_misc;
flat out vec2 v_axis;
flat out vec4 v_cover;
out vec2 v_world;

// Matches the light direction in the fragment shader.
const vec2 SHADOW_DIR = vec2(0.6, 0.8);

void main() {
    vec2 corner = vec2(gl_VertexID & 1, gl_VertexID >> 1) * 2.0 - 1.0;
    vec2 p0 = a_ends.xy, p1 = a_ends.zw;
    vec2 z = a_shape.zw;
    vec2 blur = vec2(0.0);
    if (u_pass == 1) {
        p0 += SHADOW_DIR * z.x;
        p1 += SHADOW_DIR * z.y;
        blur = 0.8 + 0.32 * z;
    }
    vec2 d = p1 - p0;
    float len = length(d);
    vec2 axis = len > 1e-4 ? d / len : vec2(1.0, 0.0);
    float pad = 2.5 + max(blur.x, blur.y) + a_misc.y;
    vec2 center, extent;
    if (mod(a_misc.w, 2.0) > 0.5) {
        center = p0;
        extent = vec2(len, a_shape.x * (1.0 + abs(a_shape.y))) + pad;
        v_pos = corner * extent;
    } else {
        float r = max(a_shape.x, a_shape.y);
        center = 0.5 * (p0 + p1);
        extent = vec2(0.5 * len + r, r) + pad;
        v_pos = corner * extent + vec2(0.5 * len, 0.0);
    }
    vec2 world = center + axis * corner.x * extent.x + vec2(-axis.y, axis.x) * corner.y * extent.y;
    vec2 ndc = (world - u_view.xy) / u_view.zw * 2.0 - 1.0;
    gl_Position = vec4(ndc.x, -ndc.y, 0.0, 1.0);
    v_shape = vec3(len, a_shape.xy);
    v_blur = blur;
    v_color = a_color;
    v_misc = a_misc;
    v_axis = axis;
    v_cover = a_cover;
    v_world = world;
}
