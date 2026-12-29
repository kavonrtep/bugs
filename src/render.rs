use glow::HasContext;

use crate::anatomy::Prim;
use crate::sim::Rect;

pub struct Renderer {
    gl: glow::Context,
    program: glow::Program,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    u_view: Option<glow::UniformLocation>,
    u_pass: Option<glow::UniformLocation>,
    u_edge: Option<glow::UniformLocation>,
    u_px: Option<glow::UniformLocation>,
}

impl Renderer {
    /// The EGL context must be current, here and in `draw`.
    pub fn new(gl: glow::Context) -> Result<Renderer, String> {
        unsafe {
            let program = gl.create_program()?;
            for (kind, src) in [
                (glow::VERTEX_SHADER, include_str!("shader.vert")),
                (glow::FRAGMENT_SHADER, include_str!("shader.frag")),
            ] {
                let shader = gl.create_shader(kind)?;
                gl.shader_source(shader, src);
                gl.compile_shader(shader);
                if !gl.get_shader_compile_status(shader) {
                    return Err(format!("shader error: {}", gl.get_shader_info_log(shader)));
                }
                gl.attach_shader(program, shader);
                gl.delete_shader(shader);
            }
            gl.link_program(program);
            if !gl.get_program_link_status(program) {
                return Err(format!(
                    "shader link error: {}",
                    gl.get_program_info_log(program)
                ));
            }

            let vao = gl.create_vertex_array()?;
            let vbo = gl.create_buffer()?;
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            for i in 0..5 {
                gl.enable_vertex_attrib_array(i);
                let stride = size_of::<Prim>() as i32;
                gl.vertex_attrib_pointer_f32(i, 4, glow::FLOAT, false, stride, 16 * i as i32);
                gl.vertex_attrib_divisor(i, 1);
            }
            gl.use_program(Some(program));
            gl.enable(glow::BLEND);
            Ok(Renderer {
                u_view: gl.get_uniform_location(program, "u_view"),
                u_pass: gl.get_uniform_location(program, "u_pass"),
                u_edge: gl.get_uniform_location(program, "u_edge"),
                u_px: gl.get_uniform_location(program, "u_px"),
                gl,
                program,
                vao,
                vbo,
            })
        }
    }

    pub fn draw(&self, view: Rect, scale: i32, edge: f32, prims: &[Prim]) {
        let gl = &self.gl;
        unsafe {
            gl.viewport(0, 0, view.w as i32 * scale, view.h as i32 * scale);
            gl.clear_color(0.0, 0.0, 0.0, 0.0);
            gl.clear(glow::COLOR_BUFFER_BIT);
            gl.use_program(Some(self.program));
            gl.bind_vertex_array(Some(self.vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            // Prim is repr(C) and all f32, so it has no padding.
            let bytes = std::slice::from_raw_parts(prims.as_ptr().cast::<u8>(), size_of_val(prims));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes, glow::STREAM_DRAW);
            gl.uniform_4_f32(self.u_view.as_ref(), view.x, view.y, view.w, view.h);
            gl.uniform_1_f32(self.u_px.as_ref(), 1.0 / scale as f32);

            // Shadows first, merged with MAX so overlapping parts of a critter
            // don't darken each other.
            gl.blend_equation(glow::MAX);
            gl.uniform_1_i32(self.u_pass.as_ref(), 1);
            gl.draw_arrays_instanced(glow::TRIANGLE_STRIP, 0, 4, prims.len() as i32);
            if edge > 0.0 {
                gl.uniform_1_i32(self.u_pass.as_ref(), 2);
                gl.uniform_1_f32(self.u_edge.as_ref(), edge);
                gl.draw_arrays_instanced(glow::TRIANGLE_STRIP, 0, 4, prims.len() as i32);
            }

            gl.blend_equation(glow::FUNC_ADD);
            gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
            gl.uniform_1_i32(self.u_pass.as_ref(), 0);
            gl.draw_arrays_instanced(glow::TRIANGLE_STRIP, 0, 4, prims.len() as i32);
        }
    }
}
