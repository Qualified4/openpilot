mod actions;
pub mod hardware;
mod native;
use crate::{
    context::Context,
    device,
    params::Read,
    root_layout::Main,
    scheduling,
    settings::resources::Resources,
    state::{self, messages},
};
use openpilot_ui_framework::{
    application::Application,
    callback::Callback,
    widget::{NavigationRequest, WidgetHandle},
    Error,
};
/// Frame rate while the mici robot face is on screen.
const FACE_FPS: i32 = 30;
const UI_READY_ENV: &str = "CARROT_UI_READY_FILE";
const UI_READY_MAX_ATTEMPTS: u8 = 10;
use std::{
    cell::{Cell, RefCell},
    io::Write,
    path::{Path, PathBuf},
    rc::Rc,
    time::Duration,
};
pub struct Runtime {
    pub context: Context,
    pub root: WidgetHandle,
    pub onboarding: WidgetHandle,
    pub recording: Rc<Cell<bool>>,
    hardware: Box<dyn hardware::Hardware>,
    scheduler: scheduling::Scheduler,
    platform: scheduling::Native,
    effects: actions::Effects,
    network: openpilot_ui_framework::network::WifiSession,
    pub app: Application,
    impact: RefCell<crate::impact_prompt::Prompt>,
    demo_wake: crate::mici::onroad::face::demo::WakeWatcher,
    ui_ready_file: Option<PathBuf>,
    ui_ready_attempts: u8,
}
impl Runtime {
    pub fn new(
        mut app: Application,
        context: Context,
        resources: Resources,
        hardware: Box<dyn hardware::Hardware>,
        camera: &str,
        updater: PathBuf,
    ) -> Result<Self, Error> {
        let recording = Rc::new(Cell::new(app.diagnostics.is_recording()));
        let root = WidgetHandle::new(Main::new(
            context.clone(),
            &mut app.canvas,
            resources.clone(),
            recording.clone(),
            camera,
        )?);
        app.push(root.clone());
        let (onboarding, completed) = if context.big {
            let onboarding = crate::layouts::onboarding::Onboarding::new(context.clone())?;
            let completed = onboarding.completed();
            (WidgetHandle::new(onboarding), completed)
        } else {
            let queue = app.navigation.clone();
            let target = root.downgrade();
            let completed = Rc::new(move || {
                if let Some(target) = target.upgrade() {
                    queue.push(NavigationRequest::PopTo {
                        target,
                        instant: false,
                        callback: None,
                    });
                }
            });
            let preview = crate::mici::onroad::driver_camera::Preview::with_camera(
                context.clone(),
                &mut app.canvas,
                camera,
                20.0,
                true,
            )?;
            let onboarding = crate::mici::layouts::onboarding::Onboarding::with_preview(
                context.clone(),
                &mut app.canvas,
                completed,
                preview,
            )?;
            let completed = onboarding.completed();
            (WidgetHandle::new(onboarding), completed)
        };
        if !completed {
            app.push(onboarding.clone());
        }
        let board = !context.pc;
        let mut runtime = Self {
            context: context.clone(),
            impact: RefCell::new(crate::impact_prompt::Prompt::new(context.clone())),
            demo_wake: crate::mici::onroad::face::demo::WakeWatcher::new(),
            root,
            onboarding,
            recording,
            hardware,
            scheduler: scheduling::Scheduler::for_ui(board, &context.device_type),
            platform: scheduling::Native { root: "/".into() },
            effects: actions::Effects::new(
                context.clone(),
                updater,
                camera.into(),
                app.diagnostics.options.show_touches,
                app.diagnostics.options.show_fps,
            )?,
            network: resources.network.session,
            app,
            ui_ready_file: std::env::var_os(UI_READY_ENV)
                .filter(|value| !value.is_empty())
                .map(PathBuf::from),
            ui_ready_attempts: 0,
        };
        runtime.scheduler.update(
            scheduling::Request {
                onroad: false,
                force: true,
                child_pid: None,
                now: (context.now_monotonic)(),
            },
            &mut runtime.platform,
        )?;
        Ok(runtime)
    }
    pub fn step(&mut self) -> Result<bool, Error> {
        let Self {
            app,
            context,
            root,
            onboarding,
            recording,
            hardware,
            scheduler,
            platform,
            effects,
            network,
            impact,
            demo_wake,
            ui_ready_file,
            ui_ready_attempts,
        } = self;
        if !context.big && !app.should_render {
            let (started, ignition) = {
                let ui = context.ui.borrow();
                (ui.started, ui.ignition)
            };
            let offroad_allowed = !started
                && matches!(context.params.bytes("IsOnroad"), Ok(Some(bytes)) if bytes == b"0");
            let now = (context.now_monotonic)();
            if demo_wake.should_wake(now, offroad_allowed) {
                context
                    .device
                    .borrow_mut()
                    .reset_interactive_timeout(now, ignition);
                app.awake = true;
                app.should_render = true;
            }
        }
        let rendered = app.render_cycle_with_input(
            |events| impact.borrow_mut().input(events).map_err(Error::from),
            |frame, stack, _| root.get_mut::<Main>()?.tick(root, onboarding, stack, frame),
            |frame, canvas, diagnostics, stack, rendered| {
                if rendered {
                    root.get_mut::<Main>()?
                        .finish_render(diagnostics, &mut canvas.renderer)?;
                    let width = canvas.renderer.dimensions().0;
                    impact.borrow_mut().render(frame.monotonic, width, canvas)?;
                }
                effects.drain(root, frame, canvas, diagnostics, stack, hardware.as_mut())?;
                recording.set(diagnostics.is_recording());
                context
                    .messages
                    .borrow_mut()
                    .update_with_optional(Duration::ZERO, &["livePose"])
                    .map_err(|error| Error::Io(std::io::Error::other(error)))?;
                let input = state::Input::from_messages(
                    &context.messages.borrow().state,
                    messages::Clock {
                        now: (context.now_monotonic)(),
                        fps: canvas.renderer.fps(),
                    },
                )?;
                let models = {
                    let ui = context.ui.borrow();
                    if input.now - ui.param_update_time > 5.0 {
                        (context.model_status)()?
                    } else {
                        state::ModelStatus {
                            compiled: ui.slow.usbgpu_compiled,
                            compile_pending: ui.slow.usbgpu_compile_pending,
                            delivery_badge: ui.slow.delivery_badge.clone(),
                            recovery_badge: ui.slow.recovery_badge.clone(),
                            jetlink_badge: ui.slow.jetlink_badge.clone(),
                        }
                    }
                };
                let transitions =
                    context
                        .ui
                        .borrow_mut()
                        .update(&input, context.params.as_ref(), models)?;
                context
                    .ui
                    .borrow_mut()
                    .refresh_egpu_progress(input.now, || {
                        use openpilot_jetlink::status;
                        status::read_startup_progress(
                            std::path::Path::new(status::RECOVERY_STATUS),
                            input.now,
                        )
                    });
                for transition in transitions {
                    context.transition(transition);
                }
                let values = context.device.borrow_mut().update(
                    &context.ui.borrow(),
                    device::Input {
                        now: (context.now_monotonic)(),
                        left_down: frame.events.iter().any(|event| event.down),
                        brightness_worker_busy: hardware.brightness_busy(),
                    },
                );
                for effect in values {
                    match effect {
                        device::Effect::Brightness(value) => hardware.brightness(value)?,
                        device::Effect::DisplayPower(value) => hardware.display_power(value)?,
                        device::Effect::InteractiveTimeout => {
                            context.event(crate::context::Event::InteractiveTimeout)
                        }
                    }
                }
                root.get_mut::<Main>()?
                    .events(root, onboarding, stack, frame)?;
                effects.drain(root, frame, canvas, diagnostics, stack, hardware.as_mut())?;
                context.sync_services();
                network.process()?;
                scheduler.update(
                    scheduling::Request {
                        onroad: context.ui.borrow().started,
                        force: false,
                        child_pid: diagnostics
                            .recording_child_pid()
                            .map(i32::try_from)
                            .transpose()
                            .map_err(|_| Error::Contract("recording child pid overflow"))?,
                        now: (context.now_monotonic)(),
                    },
                    platform,
                )?;
                Ok(())
            },
        )?;
        app.awake = context.device.borrow().awake;
        app.should_render = app.awake;
        // the robot face's springs and bobbing read as judder at the 20 Hz base rate
        let fast = std::mem::take(&mut context.ui.borrow_mut().fast_frame);
        app.boost_fps(fast.then_some(FACE_FPS));
        app.set_show_touches(effects.show_touches);
        app.set_show_fps(effects.show_fps);
        if rendered {
            if let Some(path) = ui_ready_file.as_deref() {
                if try_mark_ui_ready(path, ui_ready_attempts) {
                    *ui_ready_file = None;
                }
            }
        }
        Ok(rendered)
    }
    pub fn run(&mut self) -> Result<(), Error> {
        let result = (|| {
            while !self.app.is_closed() {
                self.step()?;
            }
            Ok(())
        })();
        let close = self.close();
        result.and(close)
    }
    pub fn close(&mut self) -> Result<(), Error> {
        self.context.poll_gate.update(true, false);
        self.app.request_close();
        self.app.clear_widgets();
        self.app.diagnostics.stop_recording()?;
        self.context.params.flush()?;
        self.context.memory.flush()?;
        Ok(())
    }
}
impl Drop for Runtime {
    fn drop(&mut self) {
        if let Err(error) = self.close() {
            openpilot_startup_ui::logging::emit(
                openpilot_logging::record::Level::Error,
                format!("UI close failed: {error}"),
            );
        }
    }
}

fn try_mark_ui_ready(path: &Path, attempts: &mut u8) -> bool {
    match write_ui_ready_atomic(path, std::process::id()) {
        Ok(()) => true,
        Err(error) => {
            *attempts = attempts.saturating_add(1);
            if *attempts == 1 || *attempts >= UI_READY_MAX_ATTEMPTS {
                eprintln!(
                    "ui ready marker write failed (attempt {}/{}, {}): {error}",
                    *attempts,
                    UI_READY_MAX_ATTEMPTS,
                    path.display()
                );
            }
            *attempts >= UI_READY_MAX_ATTEMPTS
        }
    }
}

fn write_ui_ready_atomic(path: &Path, pid: u32) -> std::io::Result<()> {
    let parent = path.parent().ok_or_else(|| {
        std::io::Error::new(std::io::ErrorKind::InvalidInput, "missing parent directory")
    })?;
    let temp = parent.join(format!(".ui-first-frame.{pid}.tmp"));
    let write_result = (|| -> std::io::Result<()> {
        let mut file = std::fs::File::create(&temp)?;
        writeln!(file, "pid={pid}")?;
        file.sync_all()?;
        std::fs::rename(&temp, path)?;
        Ok(())
    })();
    if write_result.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    write_result
}

#[cfg(test)]
mod ui_ready_tests {
    use super::*;

    #[test]
    fn retries_transient_failure_then_stops_permanently_on_success() {
        let dir = tempfile::tempdir().unwrap();
        let nested = dir.path().join("delayed-dir");
        let marker = nested.join("ui-first-frame");
        let mut slot = Some(marker.clone());
        let mut attempts = 0;

        // First attempt fails because parent directory does not exist yet -> keeps slot for retry.
        if let Some(path) = slot.as_deref() {
            if try_mark_ui_ready(path, &mut attempts) {
                slot = None;
            }
        }
        assert!(slot.is_some());
        assert_eq!(attempts, 1);
        assert!(!marker.exists());

        // Parent directory appears -> next rendered frame succeeds and clears slot permanently.
        std::fs::create_dir(&nested).unwrap();
        if let Some(path) = slot.as_deref() {
            if try_mark_ui_ready(path, &mut attempts) {
                slot = None;
            }
        }
        assert!(slot.is_none());
        assert_eq!(
            std::fs::read_to_string(&marker).unwrap(),
            format!("pid={}\n", std::process::id())
        );

        // Persistent failure stops after UI_READY_MAX_ATTEMPTS without panicking.
        let missing = dir.path().join("never-exists").join("ui-first-frame");
        let mut persist_slot = Some(missing);
        let mut persist_attempts = 0;
        for _ in 0..UI_READY_MAX_ATTEMPTS {
            if let Some(path) = persist_slot.as_deref() {
                if try_mark_ui_ready(path, &mut persist_attempts) {
                    persist_slot = None;
                }
            }
        }
        assert!(persist_slot.is_none());
        assert_eq!(persist_attempts, UI_READY_MAX_ATTEMPTS);
    }
}
