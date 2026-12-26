mod border;
use crate::{
    context::Context,
    mici::onroad as compact,
    onroad,
    paint::color,
    params::Read,
    state::{messages, Status},
};
use num_traits::ToPrimitive;
use openpilot_msgq::VisionStream;
use openpilot_ui_framework::{
    canvas::Canvas,
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout::{float, Horizontal, Vertical},
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};
/// What only the large screen draws. The compact one is one picture, `modern`.
struct Large {
    model: onroad::model_renderer::ModelRenderer,
    hud: onroad::hud::Hud,
    alerts: onroad::alert::Alerts,
    driver: onroad::driver_preview::DriverPreview,
}
pub struct Road {
    overlay_state: crate::overlay_state::Shared,
    state: WidgetState,
    context: Context,
    pub camera: onroad::camera::CameraView,
    calibration: onroad::calibration::Calibration,
    large: Option<Box<Large>>,
    /// Built when the camera view is first shown, so the robot face does not pay for it.
    modern: Option<compact::modern::ModernRoad>,
    label: UnifiedLabel,
    recording: Rc<Cell<bool>>,
    plot_mode: i32,
    plot_next: f64,
    publisher: openpilot_messaging::runtime::PubMaster,
    border_params: crate::cache::TimedCache<border::Parameters>,
    nav_map: onroad::nav_map::NavMap,
    diagnostics: Option<crate::render_diagnostics::RenderDiagnostics>,
    face: compact::face::FaceView,
    face_touch: compact::face::FaceTouch,
    /// mici: robot face (default) or camera view; a tap switches while onroad.
    pub face_mode: bool,
}
fn measure(
    values: &mut [f64; 6],
    timing: &mut Option<crate::render_diagnostics::RenderDiagnostics>,
    index: usize,
    run: &mut dyn FnMut() -> Result<(), Error>,
) -> Result<(), Error> {
    let start = std::time::Instant::now();
    let result = match timing.as_mut() {
        Some(timing) => timing
            .call(
                ["camera", "model", "driver_state", "hud", "alert", "border"][index],
                || run().map_err(crate::Error::from),
            )
            .map_err(Error::from),
        None => run(),
    };
    values[index] += start.elapsed().as_secs_f64() * 1000.0;
    result
}
impl Road {
    pub fn new(
        context: Context,
        canvas: &mut Canvas,
        recording: Rc<Cell<bool>>,
    ) -> Result<Self, Error> {
        Self::with_camera(context, canvas, recording, "camerad")
    }
    pub fn with_camera(
        context: Context,
        canvas: &mut Canvas,
        recording: Rc<Cell<bool>>,
        name: &str,
    ) -> Result<Self, Error> {
        let big = context.big;
        let mut camera = onroad::camera::CameraView::new(
            context.clone(),
            onroad::camera::Config {
                name: name.into(),
                stream: VisionStream::Road,
                compact: !big,
            },
            canvas,
        )?;
        camera.background = Some(if big {
            color(0x12, 0x28, 0x39, 255)
        } else {
            color(0, 0, 0, 255)
        });
        let overlay_state = Rc::new(RefCell::new(crate::overlay_state::State::default()));
        let large = if big {
            let mut large = Large {
                model: onroad::model_renderer::ModelRenderer::new(context.clone())?,
                hud: onroad::hud::Hud::new(context.clone(), canvas)?,
                alerts: onroad::alert::Alerts::new(context.clone()),
                driver: onroad::driver_preview::DriverPreview::new(context.clone()),
            };
            large.model.set_overlay_state(overlay_state.clone());
            large.hud.set_overlay_state(overlay_state.clone());
            Some(Box::new(large))
        } else {
            None
        };
        let mut label = UnifiedLabel::new("start the car to\nuse openpilot");
        label.size = 54.0;
        label.font = Font::Display;
        label.color = color(255, 255, 255, 229);
        label.horizontal = Horizontal::Center;
        label.vertical = Vertical::Middle;
        let show_mici_face = !big
            && crate::state::parameters::show_mici_face(context.params.as_ref()).unwrap_or(true);
        Ok(Self {
            overlay_state,
            state: WidgetState::default(),
            calibration: Default::default(),
            camera,
            large,
            modern: None,
            context,
            recording,
            label,
            plot_mode: 0,
            plot_next: 0.0,
            publisher: openpilot_messaging::runtime::PubMaster::for_runtime(&["uiDebug"])
                .map_err(|error| Error::Io(std::io::Error::other(error)))?,
            border_params: crate::cache::TimedCache::new(border::Parameters::default()),
            nav_map: onroad::nav_map::NavMap::new(),
            diagnostics: if big {
                Some(crate::render_diagnostics::RenderDiagnostics::new("ui")?)
            } else {
                None
            },
            face: compact::face::FaceView::new(),
            face_touch: compact::face::FaceTouch::default(),
            face_mode: show_mici_face,
        })
    }
    /// Called every frame by `Compact::tick` even when `Road` is offscreen (e.g. clock / home)
    /// so ignition OFF resets greeting/30-min timers and non-Park driving time stays accurate.
    pub fn sync_face_background(&mut self, now: f64) -> compact::face::demo::DemoTransition {
        if self.context.big {
            return compact::face::demo::DemoTransition::None;
        }
        let (started, started_time) = {
            let ui = self.context.ui.borrow();
            (ui.started, ui.started_time)
        };
        let non_park_fresh = if started {
            let sm = self.context.messages.borrow();
            let car_fresh = sm
                .state
                .topic("carState")
                .is_ok_and(|t| t.seen && t.valid && t.alive);
            let is_park = crate::state::messages::car_state(&sm.state).is_ok_and(|cs| {
                cs.get_gear_shifter()
                    == Ok(openpilot_cereal::car_capnp::car_state::GearShifter::Park)
            });
            car_fresh && !is_park
        } else {
            false
        };
        if !started {
            self.face_touch.reset(now, &mut self.face);
        }
        let is_onroad_zero =
            matches!(self.context.params.bytes("IsOnroad"), Ok(Some(bytes)) if bytes == b"0");
        let demo_blocked = started || !is_onroad_zero;
        self.face
            .sync_background(now, started, demo_blocked, started_time, non_park_fresh)
    }
    pub fn face_demo_active(&self) -> bool {
        !self.context.big && self.face.demo_active()
    }
    pub fn is_swiping_left(&self) -> bool {
        false
    }
    pub fn road_view_mode(&self) -> Result<i32, crate::Error> {
        let ui = self.context.ui.borrow();
        Ok(if ui.started {
            ui.slow.show_model_view.clamp(0, 3)
        } else {
            0
        })
    }
    fn switch(&mut self) -> Result<(), Error> {
        let sm = self.context.messages.borrow();
        let wide = self
            .camera
            .available_streams
            .contains(&VisionStream::WideRoad);
        let experimental = messages::selfdrive_state(&sm.state)?.get_experimental_mode();
        let speed = f64::from(messages::car_state(&sm.state)?.get_v_ego());
        let target = if experimental && wide {
            let (low, high) = if self.context.big {
                (10.0, 15.0)
            } else {
                (5.0, 10.0)
            };
            if speed < low {
                VisionStream::WideRoad
            } else if speed > high {
                VisionStream::Road
            } else {
                self.camera.stream()
            }
        } else {
            VisionStream::Road
        };
        self.camera.switch_stream(target)
    }
    fn render_child(
        widget: &mut dyn Widget,
        rect: Rect,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        widget.set_rect(rect);
        widget.render(frame, draw)?;
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn paint_road(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        rect: Rect,
        big: bool,
        started: bool,
        now: f64,
        timing: &mut Option<crate::render_diagnostics::RenderDiagnostics>,
    ) -> Result<[f64; 6], Error> {
        let _ = now;
        let _ = started;
        if !big {
            return self.paint_modern(frame, draw, rect, now, timing);
        }
        let content = Rect {
            x: float(f64::from(rect.x) + 30.0),
            y: float(f64::from(rect.y) + 30.0),
            width: rect.width - 60.0,
            height: rect.height - 60.0,
        };
        let Some(mut large) = self.large.take() else {
            return Err(Error::Contract("large screen parts"));
        };
        let result = self.paint_large(frame, draw, rect, content, now, &mut large, timing);
        self.large = Some(large);
        result
    }
    #[allow(clippy::too_many_arguments)]
    fn paint_large(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        rect: Rect,
        content: Rect,
        now: f64,
        large: &mut Large,
        timing: &mut Option<crate::render_diagnostics::RenderDiagnostics>,
    ) -> Result<[f64; 6], Error> {
        self.switch()?;
        self.calibration.update(&self.context)?;
        draw.scissor(Some(Rect {
            x: content.x.trunc(),
            y: content.y.trunc(),
            width: content.width.trunc(),
            height: content.height.trunc(),
        }))?;
        let mut values = [0.0; 6];
        let mut measure = |index, run: &mut dyn FnMut() -> Result<(), Error>| {
            measure(&mut values, timing, index, run)
        };
        measure(0, &mut || {
            self.camera.prepare(frame, draw)?;
            if self.camera.frame().is_some() {
                let speed = f64::from(
                    messages::car_state(&self.context.messages.borrow().state)?.get_v_ego(),
                );
                let (camera, model) =
                    self.calibration
                        .matrices(content, self.camera.stream(), speed, true)?;
                self.camera.transform = onroad::camera::Transform::Matrix(camera);
                large.model.set_transform(model);
            }
            Self::render_child(&mut self.camera, rect, frame, draw)
        })?;
        self.overlay_state.borrow_mut().update(
            &self.context.ui.borrow(),
            &self.context.messages.borrow().state,
            self.camera.overlay_camera(),
            crate::overlay_state::Mode::Large,
            !frame.events.is_empty(),
        )?;
        measure(1, &mut || {
            Self::render_child(&mut large.model, content, frame, draw)
        })?;
        // Under the HUD, so speeds, signs and alerts stay on top of it.
        self.nav_map.draw(&self.context, content, now, draw)?;
        measure(3, &mut || {
            Self::render_child(&mut large.hud, content, frame, draw)
        })?;
        measure(4, &mut || {
            Self::render_child(&mut large.alerts, content, frame, draw)
        })?;
        measure(2, &mut || {
            let alert = large.alerts.current()?.is_some();
            large
                .driver
                .draw_onroad(content, alert, frame.monotonic, draw)?;
            Ok(())
        })?;
        draw.scissor(None)?;
        measure(5, &mut || self.border(draw, rect))?;
        Ok(values)
    }
    fn paint_modern(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        rect: Rect,
        now: f64,
        timing: &mut Option<crate::render_diagnostics::RenderDiagnostics>,
    ) -> Result<[f64; 6], Error> {
        self.switch()?;
        self.calibration.update(&self.context)?;
        let has_video = matches!(self.road_view_mode()?, 0 | 1);
        let mut values = [0.0; 6];
        measure(&mut values, timing, 0, &mut || {
            if has_video {
                self.camera.prepare(frame, draw)?;
            }
            Ok(())
        })?;
        let modern = match &mut self.modern {
            Some(modern) => modern,
            None => self.modern.insert(compact::modern::ModernRoad::new(
                &self.context,
                &mut self.camera,
            )?),
        };
        measure(&mut values, timing, 1, &mut || {
            modern.update(&self.context, &mut self.camera, now, self.recording.get())
        })?;
        measure(&mut values, timing, 3, &mut || {
            modern.draw(draw, &mut self.camera, rect)
        })?;
        Ok(values)
    }
    /// D1: the face replaces camera, model path, HUD, alerts (D2), traffic light and confidence ball;
    /// only it is drawn. The offroad dimming, label and recording dot stay.
    fn paint_face(
        &mut self,
        draw: &mut dyn Draw,
        rect: Rect,
        started: bool,
        now: f64,
        timing: &mut Option<crate::render_diagnostics::RenderDiagnostics>,
    ) -> Result<[f64; 6], Error> {
        let mut values = [0.0; 6];
        let start = std::time::Instant::now();
        let face = &mut self.face;
        let context = &self.context;
        let mut run = || face.render(context, rect, now, draw);
        match timing.as_mut() {
            Some(timing) => timing
                .call("hud", || run().map_err(crate::Error::from))
                .map_err(Error::from)?,
            None => run()?,
        }
        values[3] = start.elapsed().as_secs_f64() * 1000.0;
        if !started && !face.demo_active() {
            draw.rounded(
                Rect {
                    x: rect.x.trunc(),
                    y: rect.y.trunc(),
                    width: rect.width.trunc(),
                    height: rect.height.trunc(),
                },
                0.0,
                color(0, 0, 0, 175),
            )?;
            face.offroad_label(draw, rect, &self.label.text.get())?;
        }
        if self.recording.get() {
            draw.circle(
                Point {
                    x: float((f64::from(rect.x) + 16.0).trunc()),
                    y: float((f64::from(rect.y) + f64::from(rect.height) - 16.0).trunc()),
                },
                6.0,
                color(255, 0, 0, 220),
            )?;
        }
        Ok(values)
    }
}
impl Widget for Road {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        let started = {
            let ui = self.context.ui.borrow();
            self.label.text = (if ui.panda_type == 0 {
                "system booting"
            } else if ui.ignition && !ui.started {
                "openpilot can't start\ncheck alerts"
            } else {
                "start the car to\nuse openpilot"
            })
            .to_owned()
            .into();
            ui.started
        };
        if !self.context.big {
            let now = (self.context.now_monotonic)();
            if self.face_mode && started {
                self.face_touch.update(
                    self.state.is_pressed(),
                    self.state.interaction_gate,
                    now,
                    &mut self.face,
                );
            } else {
                self.face_touch.reset(now, &mut self.face);
            }
        }
        Ok(())
    }
    fn mouse_press(&mut self, pos: Point, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        if let Some(large) = &self.large {
            if !large.hud.user_interacting() {
                if let Some(callback) = self.state.click.as_mut() {
                    callback();
                }
            }
        } else if self.face_mode && self.context.ui.borrow().started {
            let now = (self.context.now_monotonic)();
            self.face_touch.on_press(pos, now, &mut self.face);
        }
        Ok(())
    }
    fn mouse_event(
        &mut self,
        event: openpilot_ui_framework::geometry::MouseEvent,
        _: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        if !self.context.big && self.face_mode && self.context.ui.borrow().started {
            let now = (self.context.now_monotonic)();
            if !event.pressed && !event.released {
                self.face_touch.on_move(event.pos, now, &mut self.face);
            }
        }
        Ok(())
    }
    fn mouse_release(
        &mut self,
        _: Point,
        frame: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        if !self.context.big {
            let started = self.context.ui.borrow().started;
            match compact::face::on_tap(self.face_mode, started) {
                compact::face::Tap::Face => {
                    let now = (self.context.now_monotonic)();
                    self.face_touch.on_release(now, &mut self.face);
                }
                compact::face::Tap::Ignore => {}
                compact::face::Tap::Home => {
                    self.face.stop_demo();
                    self.state.release(frame.now);
                }
            }
        }
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let now = (self.context.now_monotonic)();
        if now >= self.plot_next {
            self.plot_next = now + 2.0;
            self.plot_mode = self
                .context
                .params
                .integer("ShowPlotMode")
                .unwrap_or(0)
                .clamp(0, 255);
            if !self.context.big {
                if let Ok(value) =
                    crate::state::parameters::show_mici_face(self.context.params.as_ref())
                {
                    self.face_mode = value;
                }
            }
        }
        let big = self.context.big;
        let started = self.context.ui.borrow().started;
        if big && !started {
            return Ok(RenderResult::None);
        }
        let elapsed = std::time::Instant::now();
        let mut timing = self.diagnostics.take();
        if let Some(timing) = &mut timing {
            timing.start();
        }
        let rect = self.state.rect;
        let demo_active = !started && self.face.demo_active();
        let face_mode = !big && (self.face_mode || demo_active);
        let values = if face_mode {
            self.context.ui.borrow_mut().fast_frame = true;
            self.modern = None;
            self.paint_face(draw, rect, started, now, &mut timing)?
        } else {
            self.paint_road(frame, draw, rect, big, started, now, &mut timing)?
        };
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<openpilot_cereal::log_capnp::event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(
            (now * 1e9)
                .to_u64()
                .ok_or(Error::Contract("invalid UI diagnostic timestamp"))?,
        );
        let mut debug = event.init_ui_debug();
        debug.set_draw_time_millis(float(elapsed.elapsed().as_secs_f64() * 1000.0));
        debug.set_camera_time_millis(float(values[0]));
        debug.set_model_time_millis(float(values[1]));
        debug.set_driver_state_time_millis(float(values[2]));
        debug.set_hud_time_millis(float(values[3]));
        debug.set_alert_time_millis(float(values[4]));
        debug.set_extras_time_millis(float(values[5]));
        debug.set_plot_mode(
            u8::try_from(self.plot_mode).map_err(|_| Error::Contract("uiDebug plot mode"))?,
        );
        debug.set_recording(self.recording.get());
        self.publisher
            .send(
                "uiDebug",
                &capnp::serialize::write_message_to_words(&message),
            )
            .map_err(|error| Error::Io(std::io::Error::other(error)))?;
        if let Some(mut timing) = timing {
            timing.finish()?;
            self.diagnostics = Some(timing);
        }
        Ok(RenderResult::None)
    }
}
