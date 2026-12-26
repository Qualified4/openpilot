//! 모던 주행 화면을 기존 UI 프로세스 안에서 그린다.
//!
//! 메시지는 UI 가 이미 받은 것을 쓰고, 그림은 UI 가 만든 면에 그린다. 화면과 터치는 UI 의 것이다.

mod brightness;
mod gpu;

use std::fmt;
use std::path::Path;

use components::{Frame, Layers, Screen};
use ingest::files::{FilePaths, FileReader, Now};
use ingest::{DecodeError, SnapshotBuilder};
use model::{Clock, Device};
use openpilot_cereal::log_capnp::event;
use raster::{Assets, Stage, cpu};
use scene::{Fonts, Scene};

pub use components::Eye;
pub use gpu::Surface;
pub use ingest::Service;
pub use raster::Nv12;

/// C4 화면의 크기.
pub const SIZE: (i32, i32) = (536, 240);

/// 화면을 그리지 못한 까닭.
#[derive(Debug)]
pub struct Error(String);

impl Error {
    fn because(what: &str, why: impl fmt::Display) -> Self {
        Self(format!("{what}: {why}"))
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// 화면에 깔 카메라 영상.
#[derive(Clone, Copy, Debug)]
pub enum Video<'a> {
    None,
    Memory(Nv12<'a>),
    /// `GL_TEXTURE_EXTERNAL_OES` 텍스처의 이름
    External(u32),
}

pub struct View {
    builder: SnapshotBuilder,
    files: FileReader,
    fonts: Fonts,
    screen: Screen,
    scene: Scene,
    assets: Assets,
    stage: Stage,
    painter: Painter,
}

enum Painter {
    Unopened,
    Gpu(gpu::Gpu),
    Cpu(Box<Cpu>),
}

struct Cpu {
    renderer: cpu::Renderer,
    canvas: cpu::Canvas,
}

impl View {
    /// `source`는 openpilot 저장소의 맨 위 폴더다.
    pub fn open(source: &Path, language: &str) -> Result<Self, Error> {
        let shared = source.join("openpilot/selfdrive/assets");
        let folder = shared.join("onroad");
        let font = std::fs::read(folder.join("fonts/PretendardVariable.ttf"))
            .map_err(|error| Error::because("PretendardVariable.ttf", error))?;
        // 한자처럼 첫 글꼴에 없는 글자가 나올 때 쓴다.
        let fallbacks =
            ["KaiGenGothicKR-Bold.ttf", "unifont.otf"].map(|name| shared.join("fonts").join(name));
        let fonts = Fonts::new(font, fallbacks.into()).map_err(|error| Error::because("fonts", error))?;
        let assets = Assets::load(&folder.join("images")).map_err(|error| Error::because("images", error))?;
        Ok(Self {
            builder: builder(),
            files: FileReader::spawn(FilePaths::open(), now)
                .map_err(|error| Error::because("files", error))?,
            fonts,
            screen: Screen::new(Device::C4, language),
            scene: Scene::default(),
            stage: Stage::new(assets.clone(), SIZE.0 as f32),
            assets,
            painter: Painter::Unopened,
        })
    }

    /// 앞 주행의 기억을 버린다. 구워 둔 글자와 GPU 의 것은 그대로 쓴다.
    pub fn restart(&mut self, language: &str) {
        let inputs = std::mem::take(self.builder.inputs_mut());
        self.builder = builder();
        *self.builder.inputs_mut() = inputs;
        self.screen = Screen::new(Device::C4, language);
    }

    /// 받은 메시지 하나를 넣는다.
    pub fn apply(
        &mut self,
        service: Service,
        event: event::Reader,
        received_ns: u64,
    ) -> Result<(), DecodeError> {
        self.builder.apply(service, event, received_ns)
    }

    /// 지금까지 받은 것으로 화면을 만든다. `eye`는 깔 영상을 찍은 카메라다.
    pub fn compose(&mut self, now_ns: u64, eye: Option<Eye>, recording: bool) {
        let inputs = self.builder.inputs_mut();
        self.files.poll(inputs);
        inputs.recording = recording;
        // 충격 안내는 UI 전체에 뜨는 것이 따로 있다.
        inputs.files.impact = None;
        let snapshot = self.builder.snapshot(now_ns);
        let time = now_ns as f64 / 1e9;
        self.screen.compose(
            Frame { snapshot, time, video: eye, layers: Layers::default() },
            &self.fonts,
            &mut self.scene,
        );
    }

    /// 밤낮에 맞춰 글자 밝기를 고르게 한다. 천천히 바뀌므로 몇 장에 한 번이면 된다.
    pub fn measure(&mut self, frame: &Nv12<'_>) {
        if let Some(brightness) = brightness::measure(frame, &self.scene) {
            self.builder.inputs_mut().brightness = Some(brightness);
        }
    }

    /// GLES 3 을 쓸 수 있으면 참. 아니면 [`pixels`](Self::pixels)로 그려야 한다.
    /// UI 의 GL 컨텍스트가 묶인 스레드에서 부른다.
    pub fn uses_gpu(&mut self) -> bool {
        if matches!(self.painter, Painter::Unopened) {
            self.painter = match gpu::Gpu::open(&self.stage) {
                Ok(gpu) => Painter::Gpu(gpu),
                Err(error) => {
                    eprintln!("onroad view: GPU 를 쓰지 못해 CPU 로 그린다. {error}");
                    self.cpu()
                }
            };
        }
        matches!(self.painter, Painter::Gpu(_))
    }

    fn cpu(&self) -> Painter {
        Painter::Cpu(Box::new(Cpu {
            renderer: cpu::Renderer::new(&self.stage),
            canvas: cpu::Canvas::default(),
        }))
    }

    /// 만들어 둔 화면을 `surface`에 그린다. GL 상태는 부르기 전으로 돌려놓는다.
    /// 실패하면 다음부터 CPU 로 그린다.
    pub fn paint(&mut self, surface: Surface, video: Video<'_>) -> Result<(), Error> {
        let Painter::Gpu(gpu) = &mut self.painter else {
            return Err(Error("GPU painter is not open".into()));
        };
        let painted = gpu.paint(&self.scene, &self.fonts, &mut self.stage, video, surface);
        if painted.is_err() {
            // 굽던 글자 가운데 GPU 에만 올라간 것이 있다.
            self.stage = Stage::new(self.assets.clone(), SIZE.0 as f32);
            self.painter = self.cpu();
        }
        painted
    }

    /// 만들어 둔 화면을 메모리에 그린다. 맨 윗줄부터 담긴 RGBA 다.
    pub fn pixels(&mut self, video: Option<Nv12<'_>>) -> &[u8] {
        if !matches!(self.painter, Painter::Cpu(_)) {
            self.painter = self.cpu();
        }
        let Painter::Cpu(cpu) = &mut self.painter else { return &[] };
        cpu.renderer.draw(&self.scene, &self.fonts, &mut self.stage, video, &mut cpu.canvas);
        cpu.canvas.pixels.as_flattened()
    }
}

fn builder() -> SnapshotBuilder {
    let mut builder = SnapshotBuilder::new();
    builder.inputs_mut().device = Device::C4;
    builder
}

fn now() -> Now {
    use rustix::time::{ClockId, clock_gettime};
    let clock = clock_gettime(ClockId::Monotonic);
    Now { monotonic_s: clock.tv_sec as f64 + clock.tv_nsec as f64 / 1e9, local: local_clock() }
}

fn local_clock() -> Clock {
    // SAFETY: `tm`은 0 으로 채운 값이 유효하고, 두 함수는 넘긴 곳에만 쓴다.
    let local = unsafe {
        let seconds = libc::time(std::ptr::null_mut());
        let mut local: libc::tm = std::mem::zeroed();
        libc::localtime_r(&seconds, &mut local);
        local
    };
    Clock {
        hour: local.tm_hour as u8,
        minute: local.tm_min as u8,
        month: local.tm_mon as u8 + 1,
        day: local.tm_mday as u8,
        weekday: local.tm_wday as u8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SECOND: u64 = 1_000_000_000;

    fn send(view: &mut View, service: Service, now_ns: u64, fill: impl FnOnce(event::Builder)) {
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now_ns);
        root.set_valid(true);
        fill(root);
        view.apply(service, message.get_root_as_reader().unwrap(), now_ns).unwrap();
    }

    fn drive(view: &mut View, now_ns: u64) -> Vec<u8> {
        send(view, Service::DeviceState, now_ns, |e| e.init_device_state().set_started(true));
        send(view, Service::PandaStates, now_ns, |e| {
            let mut panda = e.init_panda_states(1).get(0);
            panda.set_panda_type(openpilot_cereal::log_capnp::panda_state::PandaType::Cuatro);
            panda.set_ignition_line(true);
        });
        view.compose(now_ns, None, false);
        send(view, Service::CarState, now_ns + 1, |e| e.init_car_state().set_v_ego_cluster(20.0));
        view.compose(now_ns + SECOND / 20, None, false);
        view.pixels(None).to_vec()
    }

    #[test]
    fn a_new_drive_shows_nothing_of_the_last_one() {
        let source = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../.."));
        let mut view = View::open(source, "ko").unwrap();
        view.compose(SECOND, None, false);
        let standby = view.pixels(None).to_vec();
        assert_eq!(standby.len(), (SIZE.0 * SIZE.1 * 4) as usize);
        let driving = drive(&mut view, 2 * SECOND);
        assert_ne!(driving, standby);
        view.restart("ko");
        view.compose(3 * SECOND, None, false);
        assert_eq!(view.pixels(None), standby);
    }
}
