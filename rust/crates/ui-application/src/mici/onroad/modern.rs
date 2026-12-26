//! The compact camera screen, drawn by `openpilot-onroad-view`.
//!
//! It reads the messages the UI already received and draws one picture, camera included, that
//! raylib places on the screen.
use crate::{context::Context, onroad::camera::CameraView};
use num_traits::ToPrimitive;
use openpilot_msgq::{VisionMetadata, VisionStream};
use openpilot_onroad_view::{Eye, Nv12, Service, Surface, Video, View, SIZE};
use openpilot_startup_ui::{
    overlay_cache::Backend,
    renderer::{RenderTarget, TargetPaint},
};
use openpilot_ui_framework::{
    draw::{Draw, PixelBuffer, TextureResource},
    geometry::{Point, Rect},
    Error,
};

/// Day and night change slowly.
const SAMPLE_EVERY: u32 = 10;

pub struct ModernRoad {
    view: View,
    /// When the drive on the screen began. A new one starts without the old one's memory.
    started: f64,
    language: String,
    applied: [i64; Service::ALL.len()],
    target: Option<RenderTarget>,
    picture: Option<Box<dyn TextureResource>>,
}
fn error(error: impl std::error::Error + Send + Sync + 'static) -> Error {
    Error::Io(std::io::Error::other(error))
}
fn nanoseconds(seconds: f64) -> Result<u64, Error> {
    (seconds * 1e9)
        .to_u64()
        .ok_or(Error::Contract("invalid UI timestamp"))
}
fn nv12<'a>(metadata: &VisionMetadata, bytes: &'a [u8]) -> Option<Nv12<'a>> {
    let (y, uv) = bytes.split_at_checked(metadata.uv_offset)?;
    Some(Nv12 {
        width: metadata.width,
        height: metadata.height,
        stride: metadata.stride,
        y,
        uv,
    })
}
impl ModernRoad {
    pub fn new(context: &Context, camera: &mut CameraView) -> Result<Self, Error> {
        camera.sample_every(SAMPLE_EVERY);
        let language = context.translations.language();
        Ok(Self {
            view: View::open(&context.source_root, &language).map_err(error)?,
            started: context.ui.borrow().started_time,
            language,
            applied: [-1; Service::ALL.len()],
            target: None,
            picture: None,
        })
    }
    /// Takes in the messages that came since the last call and lays out the screen.
    pub fn update(
        &mut self,
        context: &Context,
        camera: &mut CameraView,
        now: f64,
        recording: bool,
    ) -> Result<(), Error> {
        let (started, language) = (
            context.ui.borrow().started_time,
            context.translations.language(),
        );
        if started != self.started || language != self.language {
            self.view.restart(&language);
            self.applied = [-1; Service::ALL.len()];
            (self.started, self.language) = (started, language);
        }
        let messages = context.messages.borrow();
        for (service, applied) in Service::ALL.iter().zip(&mut self.applied) {
            let topic = messages
                .state
                .topic(service.name())
                .map_err(crate::Error::from)?;
            if !topic.seen || topic.receive_frame == *applied {
                continue;
            }
            *applied = topic.receive_frame;
            let received = nanoseconds(topic.receive_time)?;
            let event = topic.event().map_err(crate::Error::from)?;
            if let Err(error) = self.view.apply(*service, event, received) {
                eprintln!("onroad view: {}: {error}", service.name());
            }
        }
        let eye = camera.frame().map(|_| match camera.stream() {
            VisionStream::WideRoad => Eye::Wide,
            _ => Eye::Road,
        });
        self.view.compose(nanoseconds(now)?, eye, recording);
        if let Some((metadata, bytes)) = camera.take_sample() {
            if let Some(frame) = nv12(&metadata, bytes) {
                self.view.measure(&frame);
            }
        }
        Ok(())
    }
    /// Draws the laid out screen at `rect`.
    pub fn draw(
        &mut self,
        draw: &mut dyn Draw,
        camera: &mut CameraView,
        rect: Rect,
    ) -> Result<(), Error> {
        let destination = Rect {
            x: rect.x,
            y: rect.y,
            width: openpilot_ui_framework::text_layout::float(f64::from(SIZE.0)),
            height: openpilot_ui_framework::text_layout::float(f64::from(SIZE.1)),
        };
        let on_gpu = draw.native_renderer().is_some() && self.view.uses_gpu();
        if on_gpu {
            match self.draw_gpu(draw, camera, destination) {
                Ok(()) => return Ok(()),
                // The view goes on without the GPU, so this frame is drawn below.
                Err(error) => eprintln!("onroad view: {error}"),
            }
        }
        let mut picture = None;
        let view = &mut self.view;
        camera.with_frame(|frame| {
            let video = frame
                .as_ref()
                .filter(|frame| frame.external.is_none())
                .and_then(|frame| nv12(&frame.metadata, frame.bytes));
            picture = Some(draw.upload_pixels(PixelBuffer {
                dimensions: SIZE,
                rgba: view.pixels(video),
            })?);
            Ok(())
        })?;
        self.picture = picture;
        let Some(picture) = &self.picture else {
            return Ok(());
        };
        draw.image(openpilot_ui_framework::draw::ImageDraw {
            id: picture.id(),
            source: Rect {
                x: 0.0,
                y: 0.0,
                ..destination
            },
            destination,
            origin: Point::default(),
            rotation: 0.0,
            tint: u32::MAX,
        })
    }
    fn draw_gpu(
        &mut self,
        draw: &mut dyn Draw,
        camera: &mut CameraView,
        destination: Rect,
    ) -> Result<(), Error> {
        let renderer = draw
            .native_renderer()
            .ok_or(Error::Contract("onroad view needs the native renderer"))?;
        if self.target.is_none() {
            self.target = Some(renderer.render_target(SIZE)?);
        }
        let target = self
            .target
            .as_ref()
            .ok_or(Error::Contract("onroad view target"))?;
        let framebuffer = renderer.target_info(target)?.framebuffer;
        // What raylib has collected so far must reach its own framebuffer first.
        Backend::flush(renderer);
        let view = &mut self.view;
        camera.with_frame(|frame| {
            let video = match &frame {
                None => Video::None,
                Some(frame) => match frame.external {
                    Some(name) => Video::External(name),
                    None => nv12(&frame.metadata, frame.bytes).map_or(Video::None, Video::Memory),
                },
            };
            let surface = Surface {
                framebuffer,
                width: SIZE.0,
                height: SIZE.1,
            };
            view.paint(surface, video).map_err(error)
        })?;
        renderer.target_texture(
            target,
            TargetPaint {
                source: Rect {
                    x: 0.0,
                    y: 0.0,
                    width: destination.width,
                    height: -destination.height,
                },
                destination,
                origin: Point::default(),
                rotation: 0.0,
                tint: u32::MAX,
            },
        )
    }
}
