use openpilot_msgq::{VisionFrame, VisionLayout, VisionMetadata};
use openpilot_startup_ui::{
    camera::PlaneFormat,
    egl::{Context, FrameLayout, OwnedImage},
    gles::GlesApi,
};
use openpilot_ui_framework::{
    draw::{Draw, PixelBuffer, TextureResource},
    Error,
};
use std::{
    collections::HashMap,
    os::fd::{AsFd, OwnedFd},
    rc::Rc,
};

// Raylib binds the quad texture as GL_TEXTURE_2D. The samplerExternalOES on
// the same unit needs a different name, first bound as GL_TEXTURE_EXTERNAL_OES.
const TEXTURE0: u32 = 0x84C0;
const ACTIVE_TEXTURE: u32 = 0x84E0;
const EXTERNAL: u32 = 0x8D65;
const BINDING_EXTERNAL: u32 = 0x8D67;
const TEXTURE_2D: u32 = 0x0DE1;
const BINDING_2D: u32 = 0x8069;

struct External {
    gl: GlesApi,
    name: u32,
}

impl External {
    fn new(mut gl: GlesApi) -> Result<Self, Error> {
        let name = gl.generate_texture()?;
        if name == 0 {
            return Err(Error::Contract("external texture allocation failed"));
        }
        Ok(Self { gl, name })
    }

    fn bind<'a>(&'a mut self, egl: &'a Context, image: &OwnedImage) -> Binding<'a> {
        let active = self.gl.integer(ACTIVE_TEXTURE) as u32;
        egl.active_texture(TEXTURE0);
        let external = self.gl.integer(BINDING_EXTERNAL) as u32;
        let plane = self.gl.integer(BINDING_2D) as u32;
        image.bind(self.name);
        Binding {
            gl: &mut self.gl,
            egl,
            active,
            external,
            plane,
        }
    }
}

impl Drop for External {
    fn drop(&mut self) {
        if let Err(err) = self.gl.delete_texture(self.name) {
            eprintln!("Failed to delete external camera texture: {err}");
        }
    }
}

struct Binding<'a> {
    gl: &'a mut GlesApi,
    egl: &'a Context,
    active: u32,
    external: u32,
    plane: u32,
}

impl Drop for Binding<'_> {
    fn drop(&mut self) {
        self.egl.active_texture(TEXTURE0);
        for (target, name) in [(EXTERNAL, self.external), (TEXTURE_2D, self.plane)] {
            if let Err(err) = self.gl.bind_texture(target, name) {
                eprintln!("Failed to restore camera texture binding: {err}");
            }
        }
        self.egl.active_texture(self.active);
    }
}

/// The current frame, for as long as its image is bound.
pub struct Bound<'a> {
    pub metadata: VisionMetadata,
    /// Bound `GL_TEXTURE_EXTERNAL_OES` texture. `None` when the frame is in `bytes`.
    pub external: Option<u32>,
    pub bytes: &'a [u8],
    luma: u32,
    chroma: Option<u32>,
}

pub(super) struct Textures {
    /// Keep a copy of the frame's bytes every this many frames, also when it is drawn from EGL.
    pub sample_every: Option<u32>,
    sampled: Option<VisionMetadata>,
    pub frame: Option<VisionMetadata>,
    pub luma: Option<Box<dyn TextureResource>>,
    pub chroma: Option<Box<dyn TextureResource>>,
    egl: Option<Rc<Context>>,
    external: Option<External>,
    images: HashMap<usize, OwnedImage>,
    bytes: Vec<u8>,
    pending_image: Option<(usize, FrameLayout, OwnedFd)>,
}
fn error(error: impl std::error::Error + Send + Sync + 'static) -> Error {
    Error::Io(std::io::Error::other(error))
}
fn integer(value: usize) -> Result<i32, Error> {
    i32::try_from(value).map_err(|_| Error::Contract("camera layout exceeds native dimensions"))
}
impl Textures {
    pub fn new(external: bool, draw: &mut dyn Draw) -> Result<Self, Error> {
        let egl = if external {
            Some(Rc::new(Context::new().map_err(error)?))
        } else {
            None
        };
        let luma = if external {
            Some(draw.upload_pixels(PixelBuffer {
                dimensions: (1, 1),
                rgba: &[0, 0, 0, 255],
            })?)
        } else {
            None
        };
        Ok(Self {
            sample_every: None,
            sampled: None,
            frame: None,
            luma,
            chroma: None,
            egl,
            external: None,
            images: HashMap::new(),
            bytes: Vec::new(),
            pending_image: None,
        })
    }
    pub fn initialize(&mut self, layout: VisionLayout, draw: &mut dyn Draw) -> Result<(), Error> {
        self.external = None;
        self.images.clear();
        self.pending_image = None;
        if self.egl.is_none() {
            self.luma = Some(draw.camera_plane(
                (integer(layout.stride)?, integer(layout.height)?),
                PlaneFormat::Luma,
            )?);
            self.chroma = Some(draw.camera_plane(
                (integer(layout.stride / 2)?, integer(layout.height / 2)?),
                PlaneFormat::Chroma,
            )?);
            self.bytes.resize(layout.len, 0);
        }
        Ok(())
    }
    pub fn receive(&mut self, frame: &VisionFrame<'_>, draw: &mut dyn Draw) -> Result<(), Error> {
        let metadata = *frame.metadata();
        if self.egl.is_some() {
            self.pending_image = None;
            if !self.images.contains_key(&metadata.index) {
                let layout = FrameLayout {
                    width: integer(metadata.width)?,
                    height: integer(metadata.height)?,
                    stride: integer(metadata.stride)?,
                    uv_offset: integer(metadata.uv_offset)?,
                };
                self.pending_image =
                    Some((metadata.index, layout, frame.as_fd().try_clone_to_owned()?));
            }
            if self
                .sample_every
                .is_some_and(|every| metadata.frame_id % every == 0)
            {
                self.bytes.resize(metadata.len, 0);
                frame.copy_into(&mut self.bytes).map_err(error)?;
                self.sampled = Some(metadata);
            }
        } else {
            self.bytes.resize(metadata.len, 0);
            frame.copy_into(&mut self.bytes).map_err(error)?;
            let luma = self
                .luma
                .as_ref()
                .ok_or(Error::Contract("camera luma not initialized"))?;
            let chroma = self
                .chroma
                .as_ref()
                .ok_or(Error::Contract("camera chroma not initialized"))?;
            let (y, uv) = self.bytes.split_at(metadata.uv_offset);
            draw.update_camera_plane(luma.id(), y)?;
            draw.update_camera_plane(chroma.id(), uv)?;
        }
        self.frame = Some(metadata);
        Ok(())
    }
    /// The bytes copied last, once per copy.
    pub fn take_sample(&mut self) -> Option<(VisionMetadata, &[u8])> {
        let metadata = if self.egl.is_some() {
            self.sampled.take()?
        } else {
            let every = self.sample_every?;
            self.frame.filter(|frame| frame.frame_id % every == 0)?
        };
        Some((metadata, &self.bytes))
    }
    pub fn draw(
        &mut self,
        draw: impl FnOnce(u32, Option<u32>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        self.with_frame(|frame| match frame {
            Some(frame) => draw(frame.luma, frame.chroma),
            None => Ok(()),
        })
    }
    /// Binds the current frame and gives it to `paint`, or `None` when there is nothing to show.
    pub fn with_frame(
        &mut self,
        paint: impl FnOnce(Option<Bound<'_>>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let Some(metadata) = self.frame else {
            return paint(None);
        };
        let mut external = None;
        let _binding = if let Some(egl) = &self.egl {
            if let Some((index, layout, fd)) = &self.pending_image {
                if *index == metadata.index {
                    match egl.create_owned(*layout, fd.as_fd()) {
                        Ok(image) => {
                            self.images.insert(*index, image);
                            self.pending_image = None;
                        }
                        Err(error) => {
                            eprintln!("Failed to create EGL image: {error}");
                            return paint(None);
                        }
                    }
                }
            }
            let Some(image) = self.images.get(&metadata.index) else {
                return paint(None);
            };
            if self.external.is_none() {
                self.external = Some(External::new(GlesApi::open("libGLESv2.so")?)?);
            }
            external = self.external.as_ref().map(|texture| texture.name);
            self.external
                .as_mut()
                .map(|texture| texture.bind(egl, image))
        } else {
            None
        };
        let quad = self
            .luma
            .as_ref()
            .ok_or(Error::Contract("camera texture missing"))?;
        paint(Some(Bound {
            metadata,
            external,
            bytes: &self.bytes,
            luma: quad.id(),
            chroma: self.chroma.as_ref().map(|t| t.id()),
        }))
    }
    pub fn close(&mut self) {
        self.external = None;
        self.images.clear();
        self.pending_image = None;
        self.frame = None;
        self.luma = None;
        self.chroma = None;
        self.bytes.clear();
    }
}

#[cfg(all(test, target_os = "linux"))]
#[test]
fn external_camera_egl_binding_lifetime() -> Result<(), Box<dyn std::error::Error>> {
    use std::{fs, process::Command};
    let temp = tempfile::tempdir()?;
    let source = temp.path().join("camera.c");
    let library = temp.path().join("camera.so");
    fs::write(
        &source,
        r#"
#define glGetIntegerv old_query
#define glActiveTexture old_active
#define glBindTexture old_bind
#define glEGLImageTargetTexture2DOES old_target
#define eglGetProcAddress old_proc
#include "cluster_gles_dmabuf_provider.c"
#undef glGetIntegerv
#undef glActiveTexture
#undef glBindTexture
#undef glEGLImageTargetTexture2DOES
#undef eglGetProcAddress
static unsigned int unit=0x84C1, external=17, samples;
void glActiveTexture(unsigned int value){unit=value;}
void glGetIntegerv(unsigned int pname, int *value){
  switch(pname){
    case 0x84E0:*value=unit;break;
    case 0x8D67:*value=external;break;
    case 1:*value=live_textures;break;
    case 2:*value=samples;break;
    case 3:*value=live_images;break;
    default:old_query(pname,value);
  }
}
void glBindTexture(unsigned int target,unsigned int name){
  if(unit!=0x84C0) error_code=0x502;
  if(target==0x8D65 && name!=texture) external=name;
  else if(target==0x0DE1 && name!=external) texture=name;
  else error_code=0x502;
}
void glEGLImageTargetTexture2DOES(unsigned int target,void *image){
  if(target==0x8D65 && external==next_texture && live_textures==1 && image) ++samples;
  else error_code=0x502;
}
void *eglGetProcAddress(const char *name){
  if(!strcmp(name,"glEGLImageTargetTexture2DOES")) return (void *)glEGLImageTargetTexture2DOES;
  return old_proc(name);
}
"#,
    )?;
    assert!(Command::new("cc")
        .args(["-shared", "-fPIC", "-I../../tools/fixtures"])
        .arg(source)
        .arg("-o")
        .arg(&library)
        .status()?
        .success());
    let path = library.to_str().unwrap();
    let egl = Rc::new(Context::with_libraries(path, path)?);
    let gl = GlesApi::open(path)?;
    let file = fs::File::open("/dev/null")?;
    for _ in 0..2 {
        let image = egl.create_owned(
            FrameLayout {
                width: 16,
                height: 8,
                stride: 16,
                uv_offset: 128,
            },
            file.as_fd(),
        )?;
        let mut texture = External::new(GlesApi::open(path)?)?;
        for _ in 0..2 {
            {
                let binding = texture.bind(&egl, &image);
                assert_eq!(gl.integer(ACTIVE_TEXTURE), TEXTURE0 as i32);
                assert_ne!(gl.integer(BINDING_EXTERNAL), gl.integer(BINDING_2D));
                binding.gl.bind_texture(TEXTURE_2D, 42)?;
                egl.active_texture(TEXTURE0 + 2);
            }
            assert_eq!(gl.integer(ACTIVE_TEXTURE), (TEXTURE0 + 1) as i32);
            assert_eq!(gl.integer(BINDING_EXTERNAL), 17);
            assert_eq!(gl.integer(BINDING_2D), 23);
            assert_eq!(gl.error(), 0);
        }
    }
    assert_eq!((gl.integer(1), gl.integer(2), gl.integer(3)), (0, 4, 0));
    Ok(())
}
