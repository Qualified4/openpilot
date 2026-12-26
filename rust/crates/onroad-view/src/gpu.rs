//! UI 가 연 GL 컨텍스트에서 그린다. raylib 과 컨텍스트를 나눠 쓰므로 바꾼 상태는 되돌려 놓는다.

use std::ffi::CString;
use std::num::NonZeroU32;
use std::rc::Rc;

use glow::HasContext;
use raster::{Stage, gles};
use scene::{Fonts, Scene};

use crate::{Error, Video};

const EXTERNAL: u32 = 0x8D65;
const EXTERNAL_BINDING: u32 = 0x8D67;
/// `raster`가 쓰는 텍스처 칸의 수
const UNITS: usize = 3;

/// 그림을 받을 면.
#[derive(Clone, Copy, Debug)]
pub struct Surface {
    pub framebuffer: u32,
    pub width: i32,
    pub height: i32,
}

pub(crate) struct Gpu {
    gl: Rc<glow::Context>,
    renderer: gles::Renderer,
}

impl Gpu {
    pub fn open(stage: &Stage) -> Result<Self, Error> {
        let gl = Rc::new(context()?);
        let kept = Kept::take(&gl);
        let renderer = gles::Renderer::new(gl.clone(), stage).map_err(|error| Error::because("GL", error))?;
        drop(kept);
        Ok(Self { gl, renderer })
    }

    pub fn paint(
        &mut self,
        scene: &Scene,
        fonts: &Fonts,
        stage: &mut Stage,
        video: Video<'_>,
        surface: Surface,
    ) -> Result<(), Error> {
        let _kept = Kept::take(&self.gl);
        // 앞서 다른 쪽이 남긴 오류를 우리 것으로 보지 않는다.
        gles::forget_errors(&self.gl);
        let video = match video {
            Video::None => gles::Video::None,
            Video::Memory(frame) => gles::Video::Memory(frame),
            Video::External(name) => name_of(name)
                .map_or(gles::Video::None, |name| gles::Video::External(glow::NativeTexture(name))),
        };
        let target = gles::Target {
            framebuffer: name_of(surface.framebuffer).map(glow::NativeFramebuffer),
            width: surface.width,
            height: surface.height,
            turn: gles::Turn::Upright,
        };
        self.renderer.draw(scene, fonts, stage, video, target).map_err(|error| Error::because("GL", error))
    }
}

fn name_of(name: u32) -> Option<NonZeroU32> {
    NonZeroU32::new(name)
}

/// 지금 묶인 컨텍스트의 함수들. GLES 3 의 셰이더를 읽지 못하면 실패한다.
fn context() -> Result<glow::Context, Error> {
    // SAFETY: 이름이 널로 끝나는 문자열이다. 라이브러리는 프로세스가 끝날 때까지 닫지 않는다.
    let library = unsafe {
        let open = |name: &std::ffi::CStr| libc::dlopen(name.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL);
        let first = open(c"libGLESv2.so");
        if first.is_null() { open(c"libGLESv2.so.2") } else { first }
    };
    if library.is_null() {
        return Err(Error("libGLESv2 를 열 수 없다".into()));
    }
    let find = |name: &str| {
        let Ok(name) = CString::new(name) else { return std::ptr::null() };
        // SAFETY: 위에서 연 라이브러리와 널로 끝나는 이름이다.
        unsafe { libc::dlsym(library, name.as_ptr()).cast_const() }
    };
    // glow 는 만들면서 버전을 묻는다. 묶인 컨텍스트가 없으면 널이 와서 거기서 멈춘다.
    let query = find("glGetString");
    if query.is_null() {
        return Err(Error("glGetString 이 없다".into()));
    }
    // SAFETY: GLES 2 부터 있는 함수의 모양 그대로이다.
    let version = unsafe {
        let query: extern "C" fn(u32) -> *const libc::c_char = std::mem::transmute(query);
        query(glow::VERSION)
    };
    if version.is_null() {
        return Err(Error("묶인 GL 컨텍스트가 없다".into()));
    }
    // SAFETY: 이 스레드에 컨텍스트가 묶여 있고, 찾은 함수는 그 컨텍스트의 것이다.
    let gl = unsafe { glow::Context::from_loader_function(find) };
    let version = gl.version();
    let enough = match version.is_embedded {
        true => version.major >= 3,
        // PC 의 GL 은 4.3 부터 GLES 3 의 셰이더도 읽는다.
        false => (version.major, version.minor) >= (4, 3),
    };
    if !enough {
        return Err(Error(format!("GLES 3 이 아니다: {version:?}")));
    }
    Ok(gl)
}

/// 부르기 전의 GL 상태. 버릴 때 되돌린다.
struct Kept<'a> {
    gl: &'a glow::Context,
    framebuffer: Option<glow::Framebuffer>,
    viewport: [i32; 4],
    scissor: [i32; 4],
    switches: [(u32, bool); 5],
    program: Option<glow::Program>,
    array: Option<glow::VertexArray>,
    buffer: Option<glow::Buffer>,
    unpack: i32,
    clear: [f32; 4],
    blend: [u32; 4],
    unit: u32,
    textures: [Option<glow::Texture>; UNITS],
    external: Option<glow::Texture>,
}

impl<'a> Kept<'a> {
    fn take(gl: &'a glow::Context) -> Self {
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 묻기만 한다. 텍스처 칸은 되돌린다.
        unsafe {
            let four = |name| {
                let mut out = [0; 4];
                gl.get_parameter_i32_slice(name, &mut out);
                out
            };
            let unit = gl.get_parameter_i32(glow::ACTIVE_TEXTURE) as u32;
            let textures = core::array::from_fn(|i| {
                gl.active_texture(glow::TEXTURE0 + i as u32);
                gl.get_parameter_texture(glow::TEXTURE_BINDING_2D)
            });
            gl.active_texture(glow::TEXTURE0);
            let external = gl
                .supported_extensions()
                .contains("GL_OES_EGL_image_external")
                .then(|| gl.get_parameter_texture(EXTERNAL_BINDING))
                .flatten();
            gl.active_texture(unit);
            let mut clear = [0.0; 4];
            gl.get_parameter_f32_slice(glow::COLOR_CLEAR_VALUE, &mut clear);
            let blend =
                [glow::BLEND_SRC_RGB, glow::BLEND_DST_RGB, glow::BLEND_SRC_ALPHA, glow::BLEND_DST_ALPHA];
            let switches = [glow::BLEND, glow::CULL_FACE, glow::DEPTH_TEST, glow::SCISSOR_TEST, glow::DITHER];
            Self {
                gl,
                framebuffer: gl.get_parameter_framebuffer(glow::FRAMEBUFFER_BINDING),
                viewport: four(glow::VIEWPORT),
                scissor: four(glow::SCISSOR_BOX),
                switches: switches.map(|name| (name, gl.is_enabled(name))),
                program: gl.get_parameter_program(glow::CURRENT_PROGRAM),
                array: gl.get_parameter_vertex_array(glow::VERTEX_ARRAY_BINDING),
                buffer: gl.get_parameter_buffer(glow::ARRAY_BUFFER_BINDING),
                unpack: gl.get_parameter_i32(glow::UNPACK_ALIGNMENT),
                clear,
                blend: blend.map(|name| gl.get_parameter_i32(name) as u32),
                unit,
                textures,
                external,
            }
        }
    }
}

impl Drop for Kept<'_> {
    fn drop(&mut self) {
        let gl = self.gl;
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 되돌리는 이름은 부르기 전에 묶여 있던 것이다.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, self.framebuffer);
            let [x, y, w, h] = self.viewport;
            gl.viewport(x, y, w, h);
            let [x, y, w, h] = self.scissor;
            gl.scissor(x, y, w, h);
            for (name, on) in self.switches {
                if on { gl.enable(name) } else { gl.disable(name) }
            }
            gl.use_program(self.program);
            gl.bind_vertex_array(self.array);
            gl.bind_buffer(glow::ARRAY_BUFFER, self.buffer);
            gl.pixel_store_i32(glow::UNPACK_ALIGNMENT, self.unpack);
            let [r, g, b, a] = self.clear;
            gl.clear_color(r, g, b, a);
            let [src, dst, src_alpha, dst_alpha] = self.blend;
            gl.blend_func_separate(src, dst, src_alpha, dst_alpha);
            for (i, texture) in self.textures.into_iter().enumerate() {
                gl.active_texture(glow::TEXTURE0 + i as u32);
                gl.bind_texture(glow::TEXTURE_2D, texture);
            }
            if let Some(texture) = self.external {
                gl.active_texture(glow::TEXTURE0);
                gl.bind_texture(EXTERNAL, Some(texture));
            }
            gl.active_texture(self.unit);
        }
    }
}
