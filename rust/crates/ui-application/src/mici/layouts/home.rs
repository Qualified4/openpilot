//! Source: selfdrive/ui/mici/layouts/home.py (MIT).
use crate::{context::Context, paint, params::Read, state::messages};
use chrono::TimeZone;
use nix::{
    ifaddrs::{getifaddrs, InterfaceAddress},
    net::if_::InterfaceFlags,
};
use openpilot_mici_face::{director::Badge, paint::gpu};
use openpilot_ui_framework::{
    assets::Texture,
    callback::Callback,
    canvas::Canvas,
    draw::{Draw, PixelBuffer, TextureResource, WHITE},
    geometry::{Point, Rect},
    text::Font,
    text_layout::{float, Horizontal},
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
use std::{
    io::{Read as _, Write as _},
    net::Ipv4Addr,
    os::unix::net::UnixStream,
    path::Path,
    time::{Duration, Instant},
};

fn alert_hit(rect: Option<Rect>, position: Point) -> bool {
    rect.is_some_and(|r| r.contains(position))
}

fn is_tailscale_ipv4(ip: Ipv4Addr) -> bool {
    let [a, b, _, _] = ip.octets();
    a == 100 && b & 0xc0 == 64
}

// Local tunnel readiness, independent of peer reachability.
fn is_tailscale_interface(interface: InterfaceAddress) -> bool {
    interface.interface_name == "tailscale0"
        && interface
            .flags
            .contains(InterfaceFlags::IFF_UP | InterfaceFlags::IFF_RUNNING)
        && interface
            .address
            .as_ref()
            .and_then(|a| a.as_sockaddr_in())
            .is_some_and(|a| is_tailscale_ipv4(a.ip()))
}

// tailscaled LocalAPI covers userspace-networking mode, which has no tailscale0.
const TAILSCALED_SOCKETS: [&str; 2] = [
    "/data/tailscale/tailscaled.sock",
    "/var/run/tailscale/tailscaled.sock",
];
const LOCALAPI_TIMEOUT: Duration = Duration::from_millis(100);

fn tailscale_status_ready(body: &[u8]) -> bool {
    let Ok(status) = serde_json::from_slice::<serde_json::Value>(body) else {
        return false;
    };
    status["BackendState"] == "Running"
        && status["Self"]["Online"].as_bool() != Some(false)
        && status["TailscaleIPs"].as_array().is_some_and(|ips| {
            ips.iter()
                .filter_map(|ip| ip.as_str()?.parse::<Ipv4Addr>().ok())
                .any(is_tailscale_ipv4)
        })
}

// None when tailscaled can't be reached or answers malformed, so the caller falls back.
fn query_tailscaled(path: &Path) -> Option<bool> {
    let deadline = Instant::now() + LOCALAPI_TIMEOUT;
    let mut stream = UnixStream::connect(path).ok()?;
    stream.set_read_timeout(Some(LOCALAPI_TIMEOUT)).ok()?;
    stream.set_write_timeout(Some(LOCALAPI_TIMEOUT)).ok()?;
    stream
        .write_all(b"GET /localapi/v0/status HTTP/1.0\r\nHost: local-tailscaled.sock\r\n\r\n")
        .ok()?;
    let mut response = Vec::new();
    let mut chunk = [0; 4096];
    loop {
        match stream.read(&mut chunk).ok()? {
            0 => break,
            n => response.extend_from_slice(&chunk[..n]),
        }
        if Instant::now() > deadline || response.len() > 1 << 20 {
            return None;
        }
    }
    let status = response.split(|&b| b == b' ').nth(1)?;
    if !response.starts_with(b"HTTP/1.") || status != b"200" {
        return None;
    }
    let body = response.windows(4).position(|w| w == b"\r\n\r\n")? + 4;
    Some(tailscale_status_ready(&response[body..]))
}

fn tailscale_connected() -> bool {
    TAILSCALED_SOCKETS
        .iter()
        .find_map(|path| query_tailscaled(Path::new(path)))
        .unwrap_or_else(|| {
            getifaddrs().is_ok_and(|mut interfaces| interfaces.any(is_tailscale_interface))
        })
}

const ICON_SIZE: usize = 40;

fn tailscale_pixels() -> Vec<u8> {
    let mut rgba = vec![0; ICON_SIZE * ICON_SIZE * 4];
    // Sample a 10 px disc on an 8×8 subpixel grid, then reuse its coverage for all nine dots.
    for y in 0..10 {
        for x in 0..10 {
            let mut covered = 0;
            for sy in 0..8 {
                for sx in 0..8 {
                    let dx = (x * 8 + sx) as f32 + 0.5 - 40.0;
                    let dy = (y * 8 + sy) as f32 + 0.5 - 40.0;
                    if dx * dx + dy * dy <= 40.0 * 40.0 {
                        covered += 1;
                    }
                }
            }
            let alpha = ((covered * 255 + 32) / 64) as u8;
            for row in 0..3 {
                for col in 0..3 {
                    let value = if row == 1 || (row == 2 && col == 1) {
                        255
                    } else {
                        0x48
                    };
                    let i = ((row * 15 + y) * ICON_SIZE + col * 15 + x) * 4;
                    rgba[i..i + 4].copy_from_slice(&[value, value, value, alpha]);
                }
            }
        }
    }
    rgba
}

fn tailscale_position(connected: bool, origin: Point) -> Option<Point> {
    let offset = (FOOTER_HEIGHT - ICON_SIZE as f32) / 2.0;
    connected.then_some(Point {
        x: origin.x + offset,
        y: origin.y + offset,
    })
}

fn tailscale_icon(
    connected: bool,
    origin: Point,
    texture: &dyn TextureResource,
    draw: &mut dyn Draw,
) -> Result<f32, Error> {
    let Some(position) = tailscale_position(connected, origin) else {
        return Ok(origin.x);
    };
    let size = ICON_SIZE as f32;
    Texture {
        id: texture.id(),
        width: size,
        height: size,
    }
    .draw(draw, position, 1.0, WHITE)?;
    Ok(origin.x + 66.0)
}

#[derive(Debug, PartialEq, Eq)]
enum HomeTap {
    Settings,
    Alerts,
}

fn home_tap(
    alert_pressed: bool,
    visible_bell: Option<Rect>,
    position: Point,
    long_press: bool,
) -> Option<HomeTap> {
    if alert_pressed && alert_hit(visible_bell, position) {
        Some(HomeTap::Alerts)
    } else if long_press {
        None
    } else {
        Some(HomeTap::Settings)
    }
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

fn gpu_status(s: &crate::state::SlowParams) -> Badge {
    Badge::from_status(
        s.usbgpu_present,
        s.usbgpu_loading,
        s.usbgpu_active,
        s.usbgpu_startup_failed,
    )
}

fn gpu_texture(canvas: &mut Canvas, failed: bool) -> Result<Box<dyn TextureResource>, Error> {
    let (width, rgba) = gpu::pixels(failed);
    canvas.upload_pixels(PixelBuffer {
        dimensions: (width, gpu::HEIGHT),
        rgba: &rgba,
    })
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

    fn layout(&mut self, rect: Rect, title_font: Font, bell: bool, icons_end: f32) {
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
        // Keep the right edge fixed and fit even a long IP between the last icon and bell.
        let right = right - if bell { 56.0 } else { 0.0 };
        let width = (right - icons_end - 8.0).clamp(1.0, 208.0);
        self.ip.horizontal = Horizontal::Right;
        self.ip.state.rect.width = width;
        self.ip.size = if fallback { 22.0 } else { 26.0 };
        let center = rect.y + rect.height - FOOTER_INSET - FOOTER_HEIGHT / 2.0;
        self.ip
            .set_position(right - width, center - if fallback { 13.0 } else { 15.0 });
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
    pub has_alerts: bool,
    pub on_alerts: Option<Callback<()>>,
    bell: Texture,
    alert_rect: Option<Rect>,
    alert_pressed: bool,
    settings: Texture,
    tailscale: bool,
    tailscale_texture: Box<dyn TextureResource>,
    gpu: Box<dyn TextureResource>,
    gpu_failed: Box<dyn TextureResource>,
    experimental_icon: Texture,
    mic: Texture,
    network: NetworkIcon,
    labels: HomeLabels,
    pub on_settings: Option<Callback<()>>,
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
            has_alerts: false,
            on_alerts: None,
            alert_rect: None,
            alert_pressed: false,
            bell: paint::texture(canvas, "icons_mici/alerts_bell.png", (44, 48))?,
            settings: paint::texture(canvas, "icons_mici/settings.png", (48, 48))?,
            tailscale: false,
            tailscale_texture: canvas.upload_pixels(PixelBuffer {
                dimensions: (ICON_SIZE as i32, ICON_SIZE as i32),
                rgba: &tailscale_pixels(),
            })?,
            gpu: gpu_texture(canvas, false)?,
            gpu_failed: gpu_texture(canvas, true)?,
            experimental_icon: paint::texture(
                canvas,
                "icons_mici/experimental_mode.png",
                (48, 48),
            )?,
            mic: paint::texture(canvas, "icons_mici/microphone.png", (32, 46))?,
            network: NetworkIcon::new(canvas)?,
            labels: HomeLabels::new(),
            on_settings: None,
        })
    }
    fn refresh_params(&mut self) -> Result<(), crate::Error> {
        self.tailscale = tailscale_connected();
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
            .is_some_and(|start| !self.alert_pressed && now - start > 0.5)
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
        self.alert_pressed = alert_hit(self.alert_rect, position);
        Ok(())
    }
    fn mouse_release(
        &mut self,
        position: Point,
        _: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        let bell = self
            .alert_rect
            .filter(|_| self.has_alerts && !self.context.ui.borrow().started);
        let callback = match home_tap(self.alert_pressed, bell, position, self.did_long_press) {
            Some(HomeTap::Alerts) => self.on_alerts.as_ref(),
            Some(HomeTap::Settings) => self.on_settings.as_ref(),
            None => None,
        };
        if let Some(c) = callback {
            c.call(());
        }
        self.alert_pressed = false;
        self.did_long_press = false;
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let rect = self.state.rect;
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
        let mut x = tailscale_icon(
            self.tailscale,
            Point { x: x + 138.0, y },
            self.tailscale_texture.as_ref(),
            draw,
        )?;
        let ui = self.context.ui.borrow();
        let badge = gpu_status(&ui.slow);
        let mut icons_end = x;
        if badge != Badge::Hidden {
            let (texture, tint) = match badge {
                Badge::Active => (&self.gpu, paint::color(65, 217, 154, 255)),
                Badge::Error => (&self.gpu_failed, paint::color(255, 171, 29, 255)),
                _ => (&self.gpu, WHITE),
            };
            let (width, height) = texture.dimensions();
            let icon = Texture {
                id: texture.id(),
                width: width as f32,
                height: height as f32,
            };
            icon.draw(
                draw,
                Point {
                    x,
                    y: y + ((FOOTER_HEIGHT - icon.height) * 0.5).round(),
                },
                1.0,
                tint,
            )?;
            icons_end = x + icon.width;
            x = icons_end + 14.0;
        }
        self.alert_rect = None;
        if self.has_alerts && !ui.started {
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
        if self.experimental {
            self.experimental_icon.draw(
                draw,
                Point { x, y },
                1.0,
                paint::color(255, 255, 255, 255),
            )?;
            icons_end = x + self.experimental_icon.width;
            x += 66.0;
        }
        if ui.recording_audio {
            icons_end = x + self.mic.width;
            self.mic.draw(
                draw,
                Point { x, y: y + 1.0 },
                1.0,
                paint::color(255, 255, 255, 255),
            )?;
        }
        self.labels.layout(
            rect,
            draw.resolve_font(self.labels.title.font, "openpilot"),
            self.alert_rect.is_some(),
            icons_end,
        );
        self.labels.render(frame, draw)?;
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
            labels.layout(page, font, false, x + 310.0);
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

#[test]
fn tailscale_range() {
    for (ip, expected) in [
        ("100.64.0.1", true),
        ("100.127.255.254", true),
        ("100.63.255.255", false),
        ("100.128.0.0", false),
        ("192.168.1.1", false),
        ("101.64.0.1", false),
    ] {
        assert_eq!(is_tailscale_ipv4(ip.parse().unwrap()), expected, "{ip}");
    }
}

#[test]
fn only_running_tailscale_with_an_ipv4_address_qualifies() {
    let mut interface = InterfaceAddress {
        interface_name: "tailscale0".into(),
        flags: InterfaceFlags::IFF_UP | InterfaceFlags::IFF_RUNNING,
        address: Some(std::net::SocketAddrV4::new(Ipv4Addr::new(100, 64, 1, 2), 0).into()),
        netmask: None,
        broadcast: None,
        destination: None,
    };
    assert!(is_tailscale_interface(interface.clone()));
    for flags in [InterfaceFlags::IFF_UP, InterfaceFlags::IFF_RUNNING] {
        assert!(!is_tailscale_interface(InterfaceAddress {
            flags,
            ..interface.clone()
        }));
    }
    assert!(!is_tailscale_interface(InterfaceAddress {
        address: None,
        ..interface.clone()
    }));
    interface.interface_name = "wlan0".into();
    assert!(!is_tailscale_interface(interface));
}

#[test]
fn tailscale_icon_collapses_when_disconnected() {
    let origin = Point { x: 146., y: 188. };
    assert!(tailscale_position(false, origin).is_none());
    let position = tailscale_position(true, origin).unwrap();
    assert_eq!((position.x, position.y), (150., 192.));
}

#[test]
fn tailscale_dots_are_round_and_antialiased() {
    let rgba = tailscale_pixels();
    let pixel = |x: usize, y: usize| {
        let i = (y * ICON_SIZE + x) * 4;
        &rgba[i..i + 4]
    };
    for i in 0..9 {
        let x = i % 3 * 15;
        let y = i / 3 * 15;
        let v = if [3, 4, 5, 7].contains(&i) { 255 } else { 0x48 };
        assert_eq!(pixel(x + 5, y + 5), &[v, v, v, 255]);
        assert_eq!(pixel(x, y)[3], 0);
        assert!((1..255).contains(&pixel(x + 3, y)[3]));
        for dy in 0..10 {
            for dx in 0..10 {
                assert_eq!(pixel(x + dx, y + dy), pixel(x + 9 - dy, y + dx));
            }
        }
    }
}

#[test]
fn home_status_taps_open_settings_and_bell_opens_alerts() {
    let bell = Some(Rect {
        x: 484.,
        y: 184.,
        width: 44.,
        height: 48.,
    });
    let inside = Point { x: 485., y: 185. };
    let status = Point { x: 170., y: 208. };
    assert_eq!(
        home_tap(false, bell, status, false),
        Some(HomeTap::Settings)
    );
    assert_eq!(home_tap(true, bell, inside, false), Some(HomeTap::Alerts));
    assert_eq!(
        home_tap(false, bell, inside, false),
        Some(HomeTap::Settings)
    );
    assert_eq!(home_tap(true, None, inside, false), Some(HomeTap::Settings));
    assert_eq!(home_tap(false, bell, status, true), None);
}

#[cfg(test)]
fn serve_localapi(response: &'static [u8]) -> (tempfile::TempDir, std::path::PathBuf) {
    let dir = tempfile::Builder::new()
        .prefix("orca-scratch-ts-localapi-")
        .tempdir()
        .unwrap();
    let path = dir.path().join("tailscaled.sock");
    let listener = std::os::unix::net::UnixListener::bind(&path).unwrap();
    std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut request = [0; 512];
        let n = stream.read(&mut request).unwrap();
        assert!(request[..n].starts_with(b"GET /localapi/v0/status HTTP/1.0\r\n"));
        stream.write_all(response).unwrap();
    });
    (dir, path)
}

#[test]
fn localapi_reports_running_tailscale() {
    let (_dir, path) = serve_localapi(
        b"HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n\r\n\
          {\"BackendState\":\"Running\",\"TailscaleIPs\":[\"100.74.112.63\",\"fd7a:115c:a1e0::1\"],\"Self\":{\"Online\":true}}",
    );
    assert_eq!(query_tailscaled(&path), Some(true));
}

#[test]
fn localapi_rejects_stopped_offline_or_foreign_ip() {
    for body in [
        r#"{"BackendState":"Stopped","TailscaleIPs":["100.74.112.63"],"Self":{"Online":true}}"#,
        r#"{"BackendState":"Running","TailscaleIPs":["100.74.112.63"],"Self":{"Online":false}}"#,
        r#"{"BackendState":"Running","TailscaleIPs":["192.168.1.5","fd7a:115c:a1e0::1"],"Self":{"Online":true}}"#,
        r#"{"BackendState":"Running","TailscaleIPs":[],"Self":{"Online":true}}"#,
        r#"{"BackendState":"NeedsLogin","TailscaleIPs":null}"#,
    ] {
        assert!(!tailscale_status_ready(body.as_bytes()), "{body}");
    }
    assert!(tailscale_status_ready(
        br#"{"BackendState":"Running","TailscaleIPs":["100.64.0.1"]}"#
    ));
}

#[test]
fn localapi_failures_fall_back_without_panicking() {
    let dir = tempfile::Builder::new()
        .prefix("orca-scratch-ts-localapi-")
        .tempdir()
        .unwrap();
    assert_eq!(query_tailscaled(&dir.path().join("missing.sock")), None);
    for response in [
        &b"HTTP/1.0 403 Forbidden\r\n\r\naccess denied"[..],
        b"garbage",
        b"",
    ] {
        let (_dir, path) = serve_localapi(response);
        assert_eq!(query_tailscaled(&path), None);
    }
    let (_dir, path) = serve_localapi(b"HTTP/1.0 200 OK\r\n\r\nnot json");
    assert_eq!(query_tailscaled(&path), Some(false));
}

#[test]
fn gpu_needs_presence_and_actual_activation() {
    let mut s = crate::state::SlowParams::default();
    assert_eq!(gpu_status(&s), Badge::Hidden);
    s.usbgpu_present = true;
    assert_eq!(gpu_status(&s), Badge::Loading);
    s.usbgpu_active = true;
    assert_eq!(gpu_status(&s), Badge::Active);
    s.usbgpu_loading = true;
    assert_eq!(gpu_status(&s), Badge::Loading);
    s.usbgpu_startup_failed = true;
    assert_eq!(gpu_status(&s), Badge::Error);
    s.usbgpu_present = false;
    assert_eq!(gpu_status(&s), Badge::Hidden);
}

#[test]
fn bell_moves_ip_left_without_covering_gpu_or_microphone() {
    let mut labels = HomeLabels::new();
    let page = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    for end in [264.0, 278.0, 390.0] {
        for bell in [false, true, false] {
            labels.layout(page, Font::Bold, bell, end);
            let ip = labels.ip.state.rect;
            assert!(ip.x >= end + 8.0);
            assert_eq!(ip.x + ip.width, if bell { 472.0 } else { 528.0 });
            assert_eq!(
                labels.date.state.rect.x + labels.date.state.rect.width,
                528.0
            );
        }
    }
}
