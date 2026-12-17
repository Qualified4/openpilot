//! Source: selfdrive/ui/mici/layouts/home.py (MIT).
use crate::{context::Context, paint, params::Read, state::messages};
use openpilot_ui_framework::{
    assets::Texture,
    callback::Callback,
    canvas::Canvas,
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::float,
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
struct NetworkIcon {
    wifi: [Texture; 5],
    cell: [Texture; 5],
}
impl NetworkIcon {
    fn new(canvas: &mut Canvas) -> Result<Self, Error> {
        let texture = |canvas: &mut Canvas, name: &str, size| {
            paint::texture(
                canvas,
                &format!("icons_mici/settings/network/{name}.png"),
                size,
            )
        };
        Ok(Self {
            wifi: [
                texture(canvas, "wifi_strength_slash", (50, 44))?,
                texture(canvas, "wifi_strength_none", (50, 37))?,
                texture(canvas, "wifi_strength_low", (50, 37))?,
                texture(canvas, "wifi_strength_medium", (50, 37))?,
                texture(canvas, "wifi_strength_full", (50, 37))?,
            ],
            cell: [
                texture(canvas, "cell_strength_none", (54, 36))?,
                texture(canvas, "cell_strength_low", (54, 36))?,
                texture(canvas, "cell_strength_medium", (54, 36))?,
                texture(canvas, "cell_strength_high", (54, 36))?,
                texture(canvas, "cell_strength_full", (54, 36))?,
            ],
        })
    }
    fn paint(
        &self,
        draw: &mut dyn Draw,
        rect: Rect,
        network: u16,
        strength: u16,
    ) -> Result<(), Error> {
        let strength = if strength > 0 {
            strength.saturating_add(1).min(5)
        } else {
            0
        };
        let texture = match network {
            1 => {
                self.wifi[match strength {
                    0 => 1,
                    2 => 2,
                    3 => 3,
                    4 | 5 => 4,
                    _ => 2,
                }]
            }
            2..=5 => {
                self.cell[match strength {
                    0 => 0,
                    2 => 1,
                    3 => 2,
                    4 => 3,
                    5 => 4,
                    _ => 0,
                }]
            }
            _ => self.wifi[0],
        };
        let y = rect.y + (rect.height - texture.height) / 2.0
            - if texture.id == self.wifi[0].id {
                (self.wifi[0].height - self.wifi[1].height) / 2.0
            } else {
                0.0
            };
        texture.draw(
            draw,
            Point {
                x: rect.x + (rect.width - texture.width) / 2.0,
                y,
            },
            1.0,
            paint::color(255, 255, 255, 229),
        )
    }
}

const FOOTER_HEIGHT: f32 = 48.0;

struct HomeLabels {
    title: UnifiedLabel,
    version: UnifiedLabel,
    ip: UnifiedLabel,
}

impl HomeLabels {
    fn new() -> Self {
        fn label(value: &str, size: f64, font: Font, gray: bool) -> UnifiedLabel {
            let mut l = UnifiedLabel::new(value);
            l.size = size;
            l.font = font;
            l.wrap = false;
            l.max_width = Some(480.0);
            l.state.rect = Rect {
                x: 0.0,
                y: 0.0,
                width: 480.0,
                height: float(size),
            };
            if gray {
                l.color = paint::color(130, 130, 130, 255);
            }
            l
        }
        Self {
            title: label("openpilot", 96.0, Font::Bold, false),
            version: label("", 36.0, Font::Regular, false),
            ip: label("Offline", 26.0, Font::Regular, true),
        }
    }

    fn layout(&mut self, rect: Rect, title_font: Font) {
        // v1.0 uses y=-16. At 96 px the first ink of "i" is 15 px below
        // the Inter origin but only 6 px below the KaiGen locale fallback.
        let fallback = title_font == Font::Display;
        let x = rect.x + 6.0;
        self.title
            .set_position(x, rect.y - if fallback { 2.0 } else { 12.0 });
        self.version
            .set_position(x, rect.y + if fallback { 108.0 } else { 96.0 });
        self.ip
            .set_position(x, rect.y + if fallback { 152.0 } else { 144.0 });
    }
}

pub struct Home {
    pub state: WidgetState,
    context: Context,
    pub last_refresh: f64,
    pub experimental: bool,
    mouse_down: Option<f64>,
    pub did_long_press: bool,
    pressed_previous: bool,
    carrot_pressed: bool,
    settings: Texture,
    carrot: Texture,
    experimental_icon: Texture,
    mic: Texture,
    network: NetworkIcon,
    pub carrot_rect: Rect,
    labels: HomeLabels,
    pub on_settings: Option<Callback<()>>,
    pub on_carrot_web: Option<Callback<()>>,
}
impl Home {
    pub fn new(context: Context, canvas: &mut Canvas) -> Result<Self, Error> {
        Ok(Self {
            state: WidgetState::default(),
            context,
            last_refresh: 0.0,
            experimental: false,
            mouse_down: None,
            did_long_press: false,
            pressed_previous: false,
            carrot_pressed: false,
            settings: paint::texture(canvas, "icons_mici/settings.png", (48, 48))?,
            carrot: paint::texture(canvas, "icons/carrot_web.png", (48, 48))?,
            experimental_icon: paint::texture(
                canvas,
                "icons_mici/experimental_mode.png",
                (48, 48),
            )?,
            mic: paint::texture(canvas, "icons_mici/microphone.png", (32, 46))?,
            network: NetworkIcon::new(canvas)?,
            carrot_rect: Rect::default(),
            labels: HomeLabels::new(),
            on_settings: None,
            on_carrot_web: None,
        })
    }
    fn refresh_params(&mut self) -> Result<(), crate::Error> {
        self.labels.version.text = self.context.params.string("Version")?.into();
        let address = self.context.memory.string("NetworkAddress")?;
        let address = openpilot_ui_framework::text::trim(&address);
        self.labels.ip.text = match address {
            "" | "0.0.0.0" => String::from("Offline"),
            _ => address.to_owned(),
        }
        .into();
        self.experimental = self.context.params.boolean("ExperimentalMode")?;
        Ok(())
    }
}
impl Widget for Home {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn show(&mut self, _: &Frame<'_>) {
        if let Err(e) = self.refresh_params() {
            self.context
                .actions
                .push(crate::context::Action::Failure(e));
        }
    }
    fn update(&mut self, frame: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        let pressed = self.state.is_pressed();
        let now = (self.context.now_monotonic)();
        if pressed && !self.pressed_previous {
            self.mouse_down = Some(now);
        } else if !pressed && self.pressed_previous {
            self.mouse_down = None;
            self.did_long_press = false;
        }
        self.pressed_previous = pressed;
        if self
            .mouse_down
            .is_some_and(|start| !self.carrot_pressed && now - start > 0.5)
        {
            if self.context.ui.borrow().slow.has_longitudinal_control {
                self.experimental = !self.experimental;
                self.context
                    .params
                    .put_bool("ExperimentalMode", self.experimental)?;
            }
            self.mouse_down = None;
            self.did_long_press = true;
        }
        if frame.now - self.last_refresh > 5.0 {
            self.last_refresh = frame.now;
            self.refresh_params()?;
        }
        Ok(())
    }
    fn mouse_press(
        &mut self,
        position: Point,
        _: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        self.carrot_pressed = self.carrot_rect.contains(position);
        Ok(())
    }
    fn mouse_release(
        &mut self,
        position: Point,
        _: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        if self.carrot_pressed && self.carrot_rect.contains(position) {
            if let Some(c) = &self.on_carrot_web {
                c.call(());
            }
        } else if !self.did_long_press {
            if let Some(c) = &self.on_settings {
                c.call(());
            }
        }
        self.carrot_pressed = false;
        self.did_long_press = false;
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let rect = self.state.rect;
        self.labels
            .layout(rect, draw.resolve_font(self.labels.title.font, "openpilot"));
        self.labels.title.render(frame, draw)?;
        self.labels.version.render(frame, draw)?;
        self.labels.ip.render(frame, draw)?;
        let y = rect.y + rect.height - FOOTER_HEIGHT;
        let x = rect.x + 8.0;
        self.settings
            .draw(draw, Point { x, y }, 1.0, paint::color(255, 255, 255, 229))?;
        let sm = self.context.messages.borrow();
        let ds = messages::device_state(&sm.state)?;
        self.network.paint(
            draw,
            Rect {
                x: x + 66.0,
                y: y + 2.0,
                width: 54.0,
                height: 44.0,
            },
            ds.get_network_type()
                .map(u16::from)
                .unwrap_or_else(|capnp::NotInSchema(raw)| raw),
            ds.get_network_strength()
                .map(u16::from)
                .unwrap_or_else(|capnp::NotInSchema(raw)| raw),
        )?;
        self.carrot_rect = Rect {
            x: x + 138.0,
            y,
            width: 48.0,
            height: 48.0,
        };
        self.carrot.draw(
            draw,
            Point {
                x: self.carrot_rect.x,
                y,
            },
            1.0,
            paint::color(255, 255, 255, 229),
        )?;
        let mut x = x + 204.0;
        if self.experimental {
            self.experimental_icon.draw(
                draw,
                Point { x, y },
                1.0,
                paint::color(255, 255, 255, 255),
            )?;
            x += 66.0;
        }
        if self.context.ui.borrow().recording_audio {
            self.mic.draw(
                draw,
                Point { x, y: y + 1.0 },
                1.0,
                paint::color(255, 255, 255, 255),
            )?;
        }
        Ok(RenderResult::None)
    }
}

#[test]
fn home_labels_follow_the_page_and_clear_the_footer() {
    let mut labels = HomeLabels::new();
    labels.version.text = String::from("1.0").into();
    labels.ip.text = String::from("192.168.1.133").into();
    for (x, font, title_y, version_y, ip_y) in [
        (0.0, Font::Bold, -12.0, 96.0, 144.0),
        (-268.0, Font::Display, -2.0, 108.0, 152.0),
    ] {
        let page = Rect {
            x,
            y: 0.0,
            width: 536.0,
            height: 240.0,
        };
        labels.layout(page, font);
        for (label, text, y, size) in [
            (&labels.title, "openpilot", title_y, 96.0),
            (&labels.version, "1.0", version_y, 36.0),
            (&labels.ip, "192.168.1.133", ip_y, 26.0),
        ] {
            assert_eq!(label.text.get(), text);
            assert_eq!((label.state.rect.x, label.state.rect.y), (x + 6.0, y));
            assert_eq!(label.size, size);
            assert!(!label.wrap && !label.scroll);
        }
        let ip = labels.ip.state.rect;
        assert!(ip.y + ip.height <= page.height - FOOTER_HEIGHT);
    }
}
