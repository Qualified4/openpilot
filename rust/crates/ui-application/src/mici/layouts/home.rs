//! Source: selfdrive/ui/mici/layouts/home.py (MIT).
use crate::{context::Context, paint, params::Read, state::messages};
use chrono::TimeZone;
use openpilot_ui_framework::{
    assets::Texture,
    callback::Callback,
    canvas::Canvas,
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{float, Horizontal},
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
fn alert_hit(rect: Option<Rect>, position: Point) -> bool {
    rect.is_some_and(|r| r.contains(position))
}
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
const FOOTER_INSET: f32 = 4.0;
const TITLE_SIZE: f64 = 84.0;
const VERSION_SIZE: f64 = 34.0;
const LINE_WIDTH: f32 = 480.0;

struct HomeLabels {
    title: UnifiedLabel,
    version: UnifiedLabel,
    branch: UnifiedLabel,
    commit: UnifiedLabel,
    date: UnifiedLabel,
    ip: UnifiedLabel,
}

impl HomeLabels {
    fn new() -> Self {
        fn label(value: &str, size: f64, font: Font, gray: bool) -> UnifiedLabel {
            let mut l = UnifiedLabel::new(value);
            l.size = size;
            l.font = font;
            l.wrap = false;
            l.elide = false;
            l.max_width = Some(f64::from(LINE_WIDTH));
            l.state.rect = Rect {
                x: 0.0,
                y: 0.0,
                width: LINE_WIDTH,
                height: float(size),
            };
            if gray {
                l.color = paint::color(130, 130, 130, 255);
            }
            l
        }
        Self {
            title: label("openpilot", TITLE_SIZE, Font::Bold, false),
            version: label("", VERSION_SIZE, Font::Regular, true),
            branch: label("", 38.0, Font::Regular, true),
            commit: label("", 28.0, Font::Regular, true),
            date: label("", 28.0, Font::Regular, true),
            ip: label("Offline", 22.0, Font::Regular, true),
        }
    }

    fn set_build(&mut self, version: &str, branch: &str, commit: &str, raw_date: &str) {
        self.version.text = version.trim().to_owned().into();
        self.branch.text = branch.trim().to_owned().into();
        self.commit.text = commit.trim().chars().take(7).collect::<String>().into();
        // GitCommitDate stores the quoted output of git show --format='%ct %ci'.
        self.date.text = raw_date
            .trim()
            .trim_matches('\'')
            .split_whitespace()
            .next()
            .and_then(|s| s.parse::<i64>().ok())
            .and_then(|seconds| chrono::Local.timestamp_opt(seconds, 0).single())
            .map(|time| time.format("%b %d").to_string())
            .unwrap_or_default()
            .into();
    }

    fn layout(&mut self, rect: Rect, title_font: Font) {
        let fallback = title_font == Font::Display;
        let x = rect.x + 8.0;
        // At 1.16 scale the title advances 393.24px in KaiGen and 371.25px
        // in Inter. Reserve a separate column after a 12px gap.
        let title_width = if fallback { 394.0 } else { 372.0 };
        self.title.size = if fallback { 72.0 } else { TITLE_SIZE };
        self.title.state.rect.width = title_width;
        self.version.size = VERSION_SIZE;
        self.version.state.rect.width = LINE_WIDTH - title_width - 12.0;
        self.branch.size = if fallback { 34.0 } else { 38.0 };
        self.title.state.rect.height = 96.0;
        self.title.set_position(x, rect.y);
        // Align the digits with the round letters in the title.
        self.version.set_position(
            x + title_width + 12.0,
            rect.y + if fallback { 40.0 } else { 47.0 },
        );
        self.branch.set_position(x, rect.y + 96.0);
        self.commit.state.rect.width = 256.0;
        self.commit.set_position(x, rect.y + 144.0);
        let right = rect.x + rect.width - 8.0;
        self.date.horizontal = Horizontal::Right;
        self.date.state.rect.width = 208.0;
        self.date.set_position(right - 208.0, rect.y + 144.0);
        // All five icons occupy x=8..310. Leave a gap even with the mic on.
        self.ip.horizontal = Horizontal::Right;
        self.ip.state.rect.width = 208.0;
        self.ip.size = if fallback { 22.0 } else { 26.0 };
        let center = rect.y + rect.height - FOOTER_INSET - FOOTER_HEIGHT / 2.0;
        self.ip
            .set_position(right - 208.0, center - if fallback { 13.0 } else { 15.0 });
    }

    fn render(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<(), Error> {
        for label in [
            &mut self.title,
            &mut self.version,
            &mut self.branch,
            &mut self.commit,
            &mut self.date,
            &mut self.ip,
        ] {
            // Measure the complete line before drawing, including longer build names.
            let width = f64::from(label.state.rect.width);
            label.content_height(draw, width);
            let measured = label.text_width();
            if measured > width {
                label.size *= (width - 1.0) / measured;
            }
            label.render(frame, draw)?;
        }
        Ok(())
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
    pub has_alerts: bool,
    pub on_alerts: Option<Callback<()>>,
    bell: Texture,
    alert_rect: Option<Rect>,
    alert_pressed: bool,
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
            has_alerts: false,
            on_alerts: None,
            alert_rect: None,
            alert_pressed: false,
            bell: paint::texture(canvas, "icons_mici/alerts_bell.png", (44, 48))?,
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
        self.labels.set_build(
            &self.context.params.string("Version")?,
            &self.context.params.string("GitBranch")?,
            &self.context.params.string("GitCommit")?,
            &self.context.params.string("GitCommitDate")?,
        );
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
            .is_some_and(|start| !self.carrot_pressed && !self.alert_pressed && now - start > 0.5)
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
        self.alert_pressed = alert_hit(self.alert_rect, position);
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
        } else if self.alert_pressed
            && self.has_alerts
            && !self.context.ui.borrow().started
            && alert_hit(self.alert_rect, position)
        {
            if let Some(c) = &self.on_alerts {
                c.call(());
            }
        } else if !self.did_long_press {
            if let Some(c) = &self.on_settings {
                c.call(());
            }
        }
        self.carrot_pressed = false;
        self.alert_pressed = false;
        self.did_long_press = false;
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let rect = self.state.rect;
        self.labels
            .layout(rect, draw.resolve_font(self.labels.title.font, "openpilot"));
        self.labels.render(frame, draw)?;
        let y = rect.y + rect.height - FOOTER_HEIGHT - FOOTER_INSET;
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
        self.alert_rect = None;
        if self.has_alerts && !self.context.ui.borrow().started {
            let x = rect.x + rect.width - 8.0 - self.bell.width;
            self.bell
                .draw(draw, Point { x, y }, 1.0, paint::color(255, 255, 255, 229))?;
            self.alert_rect = Some(Rect {
                x,
                y,
                width: self.bell.width,
                height: self.bell.height,
            });
        }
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
    // Bound the actual atlas quads, including offsets and descenders.
    // The nominal line height alone cannot detect clipping or elision.
    fn field(line: &str, prefix: &str) -> f32 {
        line.split_whitespace()
            .find_map(|part| part.strip_prefix(prefix))
            .unwrap()
            .parse()
            .unwrap()
    }

    // Return inclusive left/top and exclusive right/bottom bounds plus a
    // round glyph baseline, using the same advance and scaling as raylib.
    fn bounds(label: &UnifiedLabel, atlas: &str) -> (f32, f32, f32, f32, f32) {
        let scale = float(label.size * 1.16) / field(atlas.lines().nth(1).unwrap(), "lineHeight=");
        let rect = label.state.rect;
        assert!(!label.wrap && !label.scroll && !label.elide);
        let mut pen = 0.0;
        let mut left = f32::INFINITY;
        let mut top = f32::INFINITY;
        let mut right = 0.0_f32;
        let mut bottom = 0.0_f32;
        let mut baseline = 0.0;
        for ch in label.text.get().chars() {
            let id = format!("char id={} ", u32::from(ch));
            let glyph = atlas.lines().find(|line| line.starts_with(&id)).unwrap();
            let x = pen + field(glyph, "xoffset=") * scale;
            let y = rect.y + field(glyph, "yoffset=") * scale;
            let lower = y + field(glyph, "height=") * scale;
            left = left.min(x);
            top = top.min(y);
            right = right.max(x + field(glyph, "width=") * scale);
            bottom = bottom.max(lower);
            if matches!(ch, 'o' | '0') {
                baseline = lower;
            }
            pen += field(glyph, "xadvance=") * scale;
        }
        assert!(pen <= rect.width && f64::from(pen) <= label.max_width.unwrap());
        let x = if label.horizontal == Horizontal::Right {
            rect.x + rect.width - pen
        } else {
            rect.x
        };
        (
            (x + left).floor(),
            top.floor(),
            (x + right).ceil(),
            bottom.ceil(),
            baseline,
        )
    }

    let fonts = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/assets/fonts");
    let read = |name| std::fs::read_to_string(fonts.join(format!("{name}.fnt"))).unwrap();
    let mut labels = HomeLabels::new();
    let timestamp = chrono::Local
        .with_ymd_and_hms(2026, 12, 18, 12, 0, 0)
        .single()
        .unwrap()
        .timestamp();
    labels.set_build(
        "1.0",
        "ccnc-hda1-rust",
        "a0208ea66",
        &format!("'{timestamp} 2026-12-18'"),
    );
    assert_eq!(labels.title.text.get(), "openpilot");
    assert_eq!(labels.version.text.get(), "1.0");
    assert_eq!(labels.branch.text.get(), "ccnc-hda1-rust");
    assert_eq!(labels.commit.text.get(), "a0208ea");
    assert_eq!(labels.date.text.get(), "Dec 18");
    assert_eq!(labels.title.color, paint::color(255, 255, 255, 229));
    for detail in [
        &labels.version,
        &labels.branch,
        &labels.commit,
        &labels.date,
        &labels.ip,
    ] {
        assert_eq!(detail.color, paint::color(130, 130, 130, 255));
    }
    for (font, title, body) in [
        (Font::Bold, "Inter-Bold", "Inter-Regular"),
        (Font::Display, "KaiGenGothicKR-Bold", "KaiGenGothicKR-Bold"),
    ] {
        let title = read(title);
        let body = read(body);
        for (x, address) in [
            (0.0, "192.168.1.133"),
            (-268.0, "255.255.255.255"),
            (0.0, "Offline"),
        ] {
            let page = Rect {
                x,
                y: 0.0,
                width: 536.0,
                height: 240.0,
            };
            labels.ip.text = address.to_owned().into();
            labels.layout(page, font);
            assert_eq!(labels.version.size, VERSION_SIZE);
            assert_eq!(labels.version.font, Font::Regular);
            for label in [&labels.date, &labels.ip] {
                assert_eq!(label.horizontal, Horizontal::Right);
                assert_eq!(label.state.rect.x + label.state.rect.width, x + 528.0);
            }
            let t = bounds(&labels.title, &title);
            let v = bounds(&labels.version, &body);
            let b = bounds(&labels.branch, &body);
            let c = bounds(&labels.commit, &body);
            let d = bounds(&labels.date, &body);
            let ip = bounds(&labels.ip, &body);
            for (left, top, right, bottom, _) in [t, v, b, c, d, ip] {
                assert!(left > x && top > 0.0 && right <= x + 528.0 && bottom < 240.0);
            }
            assert!(t.2 < v.0 && v.2 <= x + 8.0 + LINE_WIDTH && (t.4 - v.4).abs() <= 1.0);
            assert!(t.3.max(v.3) < b.1 && b.3 < c.1.min(d.1));
            assert!(c.2 < d.0 && c.3.max(d.3) < 188.0);
            assert!(ip.0 > x + 310.0 && ip.1 >= 188.0 && ip.3 <= 236.0);
            assert!(((ip.1 + ip.3) / 2.0 - 212.0).abs() <= 2.0);
        }
    }
}

#[test]
fn only_drawn_bell_bounds_hit() {
    let rect = Rect {
        x: 484.,
        y: 184.,
        width: 44.,
        height: 48.,
    };
    let inside = Point { x: 485., y: 185. };
    assert!(!alert_hit(None, inside));
    assert!(alert_hit(Some(rect), inside));
    for (x, y) in [(483., 185.), (529., 185.), (485., 183.), (485., 233.)] {
        assert!(!alert_hit(Some(rect), Point { x, y }));
    }
}
