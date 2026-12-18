use crate::{
    context::{actions::UpdaterAction, Action, Context},
    mici::widgets::big_button::BigButton,
    paint,
    params::{typed, Read},
};
use openpilot_ui_framework::{
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    geometry::{Point, Rect},
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Idle,
    Waiting,
    Responding,
}
#[derive(Clone, Debug, PartialEq, Eq)]
enum Status {
    Default,
    Download,
    Reboot,
    Ready,
    Timeout,
    Failed,
    Current,
    Checking,
    Progress(String),
}
impl Status {
    fn action(&self, started: bool) -> UpdaterAction {
        match self {
            Self::Download => UpdaterAction::Download,
            Self::Reboot if !started => UpdaterAction::Reboot,
            _ => UpdaterAction::Check,
        }
    }
    fn label(&self) -> &str {
        match self {
            Self::Default => "",
            Self::Download => "Download",
            Self::Reboot => "Reboot and Update",
            Self::Ready => "ready on restart",
            Self::Timeout => "updater failed to respond",
            Self::Failed => "failed to update",
            Self::Current => "up to date",
            Self::Checking => "checking...",
            Self::Progress(text) => text,
        }
    }
}
pub(super) struct Updater {
    status: Status,
    button: BigButton,
    context: Context,
    icons: [Texture; 3],
    waiting: Option<f64>,
    hide: Option<f64>,
    state: State,
}
impl Updater {
    pub fn new(context: Context, canvas: &mut Canvas) -> Result<Self, Error> {
        let icons = [
            paint::texture(canvas, "icons_mici/settings/device/update.png", (64, 75))?,
            paint::texture(canvas, "icons_mici/settings/device/reboot.png", (64, 70))?,
            paint::texture(
                canvas,
                "icons_mici/settings/device/up_to_date.png",
                (64, 64),
            )?,
        ];
        let mut button = BigButton::new("update openpilot", |path, size| {
            paint::texture(canvas, path, size)
        })?;
        button.icon = Some(icons[0]);
        Ok(Self {
            status: Status::Default,
            button,
            context,
            icons,
            waiting: None,
            hide: None,
            state: State::Idle,
        })
    }
    pub fn offroad(&mut self) {
        self.button.state.enabled = true.into();
    }
    fn refresh(&mut self, now: f64) -> Result<(), Error> {
        let started = self.context.ui.borrow().started;
        if self.state == State::Idle {
            self.button.state.enabled = true.into();
        }
        let updater = self.context.params.string("UpdaterState")?;
        let failed =
            typed::integer_value(self.context.params.as_ref(), "UpdateFailedCount", false)?
                .is_some_and(|value| value != "0" && !value.starts_with('-'));
        if self.context.params.boolean("UpdateAvailable")?
            && !(started && self.context.params.boolean("UpdaterFetchAvailable")?)
        {
            self.button.set_rotate(false, now);
            self.button.state.enabled = true.into();
            self.status = if started {
                Status::Ready
            } else {
                Status::Reboot
            };
            self.button.icon = Some(self.icons[1]);
        } else {
            match self.state {
                State::Waiting => {
                    self.button.set_rotate(true, now);
                    if updater != "idle" {
                        self.state = State::Responding;
                    }
                    let since = *self.waiting.get_or_insert(now);
                    if now - since > 10.0 {
                        self.button.set_rotate(false, now);
                        self.status = Status::Timeout;
                        self.state = State::Idle;
                        self.hide = Some(now);
                    }
                }
                State::Responding => {
                    if updater == "idle" {
                        self.button.set_rotate(false, now);
                        self.state = State::Idle;
                        self.hide = Some(now);
                    } else {
                        self.status = if updater == "checking..." {
                            Status::Checking
                        } else {
                            Status::Progress(updater)
                        };
                    }
                }
                State::Idle => {
                    self.button.set_rotate(false, now);
                    if failed {
                        self.status = Status::Failed;
                    } else if self.context.params.boolean("UpdaterFetchAvailable")? {
                        self.button.state.enabled = true.into();
                        self.status = Status::Download;
                    } else if let Some(since) = self.hide {
                        self.button.state.enabled = true.into();
                        if self.status == Status::Checking {
                            self.status = Status::Current;
                            self.button.icon = Some(self.icons[2]);
                        }
                        if now - since > 3.0 {
                            self.hide = None;
                            self.status = Status::Default;
                            self.button.icon = Some(self.icons[0]);
                        }
                    } else {
                        self.status = Status::Default;
                    }
                }
            }
        }
        if self.state != State::Waiting {
            self.waiting = None;
        }
        Ok(())
    }
}
impl Widget for Updater {
    fn state(&self) -> &WidgetState {
        &self.button.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.button.state
    }
    fn set_position(&mut self, x: f32, y: f32) {
        self.button.set_position(x, y);
    }
    fn set_rect(&mut self, rect: Rect) {
        self.button.set_rect(rect);
    }
    fn update(&mut self, frame: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        self.refresh(frame.now)
    }
    fn mouse_release(
        &mut self,
        position: Point,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        self.button.mouse_release(position, frame, draw)?;
        if !self.context.system_time_valid()? {
            self.context.actions.push(Action::MiciAlert {
                title: String::new(),
                description: self.context.tr("Please connect to Wi-Fi to update."),
            });
            return Ok(());
        }
        self.button.state.enabled = false.into();
        self.state = State::Waiting;
        self.button.icon = Some(self.icons[0]);
        let action = self.status.action(self.context.ui.borrow().started);
        self.context.actions.push(Action::Updater(action));
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        self.button.text = if self.status == Status::Default {
            self.context.tr("update openpilot")
        } else {
            String::new()
        };
        self.button.value = self.context.tr(self.status.label());
        self.button.paint(frame, draw)
    }
}

#[test]
fn korean_labels_do_not_drive_actions() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/ui/translations");
    let ko = openpilot_ui_framework::multilang::Multilang::new(&root, Some("ko")).unwrap();
    for label in [
        Status::Download.label(),
        Status::Reboot.label(),
        "checking...",
        "downloading...",
        "finalizing update...",
        "Wrong password",
        "Enter password",
        "connecting...",
        "obtaining IP...",
        "slide to forget",
        "not in range",
    ] {
        assert_ne!(ko.tr(label), label);
    }
    assert!(matches!(
        Status::Download.action(false),
        UpdaterAction::Download
    ));
    assert!(matches!(
        Status::Reboot.action(false),
        UpdaterAction::Reboot
    ));
    assert!(matches!(Status::Reboot.action(true), UpdaterAction::Check));
    assert!(matches!(
        Status::Progress("update now".into()).action(false),
        UpdaterAction::Check
    ));
}
