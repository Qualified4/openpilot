use std::borrow::Cow;

use crate::{
    config::Config,
    draw::{self, Draw, RoundedOutline, TextDraw},
    geometry::{Point, Rect},
    text::{self, Font, Measure},
    Error,
};

const MICI_LOGO_CENTER: Point = Point { x: 118.0, y: 106.0 };
const MICI_LOGO_SCALE: f32 = 1.75;
const MICI_CAVIN_X: f32 = 222.0;
const MICI_CAVIN_Y: f32 = 66.0;
const MICI_TEXT_X: f32 = 224.0;
const MICI_TEXT_RIGHT: f32 = 516.0;
const MICI_TEXT_MAX_WIDTH: f32 = MICI_TEXT_RIGHT - MICI_TEXT_X;
const MICI_PILOT_Y: f32 = 118.0;
const MICI_STATUS_Y: f32 = 156.0;
const MICI_STATUS_LINE_HEIGHT: f32 = 24.0;
const MICI_PERCENT_GAP: f32 = 8.0;
const MICI_NET_RIGHT: f32 = 516.0;
const MICI_NET_Y: f32 = 14.0;

const MICI_CAVIN_SIZE: f32 = 50.0;
const MICI_PILOT_SIZE: f32 = 26.0;
const MICI_STATUS_SIZE: f32 = 19.0;
const MICI_PERCENT_SIZE: f32 = 17.0;
const MICI_NET_SIZE: f32 = 15.0;

const COLOR_LEAF_LEFT: u32 = u32::from_le_bytes([0x62, 0xcf, 0x6b, 0xff]);
const COLOR_LEAF_RIGHT: u32 = u32::from_le_bytes([0x43, 0xb5, 0x52, 0xff]);
const COLOR_BODY_EMPTY: u32 = u32::from_le_bytes([0x2a, 0x1a, 0x10, 0xff]);
const COLOR_BODY_STROKE: u32 = u32::from_le_bytes([0x6b, 0x3d, 0x1c, 0xff]);
const COLOR_ORANGE_TOP: [u8; 4] = [0xff, 0xb0, 0x66, 0xff];
const COLOR_ORANGE_BOT: [u8; 4] = [0xf4, 0x77, 0x2a, 0xff];
const COLOR_FACE: u32 = u32::from_le_bytes([0x14, 0x19, 0x1c, 0xff]);
const COLOR_EYE_TOP: [u8; 4] = [0xb4, 0xf8, 0xe3, 0xff];
const COLOR_EYE_BOT: [u8; 4] = [0x5f, 0xe3, 0xbf, 0xff];
const COLOR_TEXT_PILOT: u32 = u32::from_le_bytes([0xbd, 0xbd, 0xbd, 0xff]);
const COLOR_TEXT_STATUS: u32 = u32::from_le_bytes([0xf2, 0xf2, 0xf2, 0xff]);
const COLOR_TEXT_PERCENT: u32 = u32::from_le_bytes([0x9f, 0xf3, 0xdc, 0xff]);
const COLOR_TEXT_NET: u32 = u32::from_le_bytes([0x9a, 0x9a, 0x9a, 0xff]);

#[derive(Debug, serde::Serialize)]
pub struct Spinner {
    pub rotation: f64,
    pub progress: Option<u8>,
    pub status: String,
    pub lines: Vec<String>,
    elapsed: f64,
    display_progress: f32,
    eye_progress: f32,
    wait_mix: f32,
}

impl Default for Spinner {
    fn default() -> Self {
        Self {
            rotation: 0.0,
            progress: None,
            status: String::new(),
            lines: Vec::new(),
            elapsed: 0.0,
            display_progress: 0.0,
            eye_progress: 0.0,
            wait_mix: 1.0,
        }
    }
}

impl Spinner {
    pub fn set_text(
        &mut self,
        text: &str,
        config: Config,
        measure: &impl Measure,
    ) -> Result<(), Error> {
        let text = text::trim(text);
        if !text.is_empty() && text.chars().all(crate::digits::is_digit) {
            if text.chars().count() > 4300 {
                return Err(Error::Integer);
            }
            let mut value = 0_u16;
            for digit in text.chars() {
                let digit = crate::digits::decimal(digit).ok_or(Error::Integer)?;
                value = (value * 10 + u16::from(digit)).min(101);
            }
            self.progress = Some(u8::try_from(value.min(100)).map_err(|_| Error::Integer)?);
            self.lines.clear();
        } else {
            self.status = text.into();
            if self.progress.is_none() {
                let tokens = config.spinner();
                self.lines = text::wrap(
                    text,
                    config.scaled_font(tokens.font),
                    config.width() - tokens.margin,
                    measure,
                );
            }
        }
        Ok(())
    }

    pub fn render(
        &mut self,
        config: Config,
        ip: &str,
        dt: f32,
        draw: &mut impl Draw,
    ) -> Result<(), Error> {
        if config.large_viewport {
            self.render_large(config, ip, dt, draw)
        } else {
            self.render_mici(ip, dt, draw)
        }
    }

    fn render_large(
        &mut self,
        config: Config,
        ip: &str,
        dt: f32,
        draw: &mut impl Draw,
    ) -> Result<(), Error> {
        let t = config.spinner();
        let width = config.width();
        let height = config.height();

        let ip_size = draw.measure(Font::Pretendard, ip, config.scaled_font(t.ip_font), 0.0);
        draw.text(TextDraw {
            font: Font::Pretendard,
            text: ip,
            position: Point {
                x: (width / 2.0 - ip_size.x / 2.0).round_ties_even(),
                y: t.ip_top,
            },
            size: config.scaled_font(t.ip_font),
            spacing: 0.0,
            color: draw::IP,
        })?;
        let (spacing, center_y) = if self.lines.is_empty() {
            (t.center_gap, height / 2.0)
        } else {
            let total =
                t.texture + t.wrapped_gap + crate::number::float(self.lines.len()) * t.line_height;
            (t.wrapped_gap, (height - total) / 2.0 + t.texture / 2.0)
        };
        let y = center_y + t.texture / 2.0 + spacing;
        let center = Point {
            x: width / 2.0,
            y: center_y,
        };
        self.rotation = (self.rotation + 360.0 * f64::from(dt)) % 360.0;
        draw.texture(
            true,
            Rect {
                x: center.x,
                y: center.y,
                width: t.texture,
                height: t.texture,
            },
            Point {
                x: t.texture / 2.0,
                y: t.texture / 2.0,
            },
            crate::number::float(self.rotation),
        )?;
        draw.texture(
            false,
            Rect {
                x: center.x - t.texture / 2.0,
                y: center.y - t.texture / 2.0,
                width: t.texture,
                height: t.texture,
            },
            Point::default(),
            0.0,
        )?;
        if let Some(progress) = self.progress {
            let mut bar = Rect {
                x: center.x - t.bar_width / 2.0,
                y,
                width: t.bar_width,
                height: t.bar_height,
            };
            draw.rounded(bar, 1.0, draw::DARKGRAY)?;
            bar.width *= f32::from(progress) / 100.0;
            draw.rounded(bar, 1.0, draw::WHITE)?;
            if !self.status.is_empty() {
                let status = text::fit_single_line(
                    &self.status,
                    config.scaled_font(t.status_font),
                    width - t.margin,
                    draw,
                );
                let size = draw.measure(
                    Font::Pretendard,
                    &status,
                    config.scaled_font(t.status_font),
                    0.0,
                );
                draw.text(TextDraw {
                    font: Font::Pretendard,
                    text: &status,
                    position: Point {
                        x: (center.x - size.x / 2.0).round_ties_even(),
                        y: y - t.status_gap - size.y,
                    },
                    size: config.scaled_font(t.status_font),
                    spacing: 0.0,
                    color: draw::LIGHTGRAY,
                })?;
            }
        } else {
            for (index, line) in self.lines.iter().enumerate() {
                let size = draw.measure(Font::Normal, line, config.scaled_font(t.font), 0.0);
                draw.text(TextDraw {
                    font: Font::Normal,
                    text: line,
                    position: Point {
                        x: center.x - size.x / 2.0,
                        y: y + crate::number::float(index) * t.line_height,
                    },
                    size: config.scaled_font(t.font),
                    spacing: 0.0,
                    color: draw::WHITE,
                })?;
            }
        }
        Ok(())
    }

    fn render_mici(&mut self, ip: &str, dt: f32, draw: &mut impl Draw) -> Result<(), Error> {
        let dt_clamped = f64::from(dt).clamp(0.0, 0.1);
        self.elapsed += dt_clamped;

        let waiting = self.progress.is_none();
        let localized_status = if self.status.is_empty() {
            Cow::Borrowed("")
        } else {
            localize_status(&self.status, self.progress.is_some())
        };
        let instant_done = waiting && is_boot_ready_signal(&self.status);

        let target = self.progress.map_or(0.0_f64, |p| f64::from(p) / 100.0);
        let body_target = if instant_done { 1.0_f64 } else { target };
        let body_tau = if instant_done || self.progress == Some(100) {
            0.14
        } else {
            0.25
        };
        let alpha_p = 1.0 - (-dt_clamped / body_tau).exp();
        let next_p = f64::from(self.display_progress)
            + (body_target - f64::from(self.display_progress)) * alpha_p;
        self.display_progress = crate::number::float(next_p.clamp(0.0, 1.0));

        let eye_target = if instant_done { 1.0_f64 } else { target };
        let eye_tau = if instant_done || self.progress == Some(100) {
            0.14
        } else {
            0.25
        };
        let alpha_e = 1.0 - (-dt_clamped / eye_tau).exp();
        let next_e =
            f64::from(self.eye_progress) + (eye_target - f64::from(self.eye_progress)) * alpha_e;
        self.eye_progress = crate::number::float(next_e.clamp(0.0, 1.0));

        let wait_target = if waiting && !instant_done {
            1.0_f64
        } else {
            0.0_f64
        };
        let wait_tau = if instant_done { 0.10 } else { 0.30 };
        let alpha_w = 1.0 - (-dt_clamped / wait_tau).exp();
        let next_w = f64::from(self.wait_mix) + (wait_target - f64::from(self.wait_mix)) * alpha_w;
        self.wait_mix = crate::number::float(next_w.clamp(0.0, 1.0));

        let p = f64::from(self.display_progress);
        let wm = f64::from(self.wait_mix);
        let br = 0.5 + 0.5 * (self.elapsed * 2.2).sin();
        let fill_level = crate::number::float(mix(p, 0.12 + 0.10 * br, wm) * 58.0);
        let (eye_height, eye_alpha) = mici_eye_state(f64::from(self.eye_progress), self.elapsed, br);

        draw_mici_logo(
            draw,
            MICI_LOGO_CENTER,
            MICI_LOGO_SCALE,
            fill_level,
            eye_height,
            eye_alpha,
        )?;

        // Network label at top-right (516, 26 baseline -> top 14), right-aligned.
        let net_text = localize_network(ip);
        let net_font = if net_text.is_ascii() {
            Font::PretendardRaw
        } else {
            Font::Pretendard
        };
        let net_size = draw.measure(net_font, net_text, MICI_NET_SIZE, 0.0);
        draw.text(TextDraw {
            font: net_font,
            text: net_text,
            position: Point {
                x: (MICI_NET_RIGHT - net_size.x).round_ties_even(),
                y: MICI_NET_Y,
            },
            size: MICI_NET_SIZE,
            spacing: 0.0,
            color: COLOR_TEXT_NET,
        })?;

        // Brand title "Cavin" + "Pilot".
        draw.text(TextDraw {
            font: Font::BoldRaw,
            text: "Cavin",
            position: Point {
                x: MICI_CAVIN_X,
                y: MICI_CAVIN_Y,
            },
            size: MICI_CAVIN_SIZE,
            spacing: -1.0,
            color: draw::WHITE,
        })?;
        draw.text(TextDraw {
            font: Font::NormalRaw,
            text: "Pilot",
            position: Point {
                x: MICI_TEXT_X,
                y: MICI_PILOT_Y,
            },
            size: MICI_PILOT_SIZE,
            spacing: 0.0,
            color: COLOR_TEXT_PILOT,
        })?;

        // Localized status text, up to 2 lines within x 224..516, ellipsis if overflowing.
        let status_lines = if localized_status.is_empty() {
            Vec::new()
        } else {
            text::fit_two_lines(
                &localized_status,
                Font::Pretendard,
                MICI_STATUS_SIZE,
                MICI_TEXT_MAX_WIDTH,
                draw,
            )
        };
        for (index, line) in status_lines.iter().enumerate() {
            draw.text(TextDraw {
                font: Font::Pretendard,
                text: line,
                position: Point {
                    x: MICI_TEXT_X,
                    y: MICI_STATUS_Y + crate::number::float(index) * MICI_STATUS_LINE_HEIGHT,
                },
                size: MICI_STATUS_SIZE,
                spacing: 0.0,
                color: COLOR_TEXT_STATUS,
            })?;
        }

        // Show percentage only while progress is active and below 100%.
        if let Some(pct) = self.progress.filter(|&value| value < 100) {
            let pct_text = format!("{pct}%");
            let status_rows = status_lines.len().max(1);
            let pct_y = MICI_STATUS_Y
                + crate::number::float(status_rows) * MICI_STATUS_LINE_HEIGHT
                + MICI_PERCENT_GAP;
            draw.text(TextDraw {
                font: Font::PretendardRaw,
                text: &pct_text,
                position: Point {
                    x: MICI_TEXT_X,
                    y: pct_y,
                },
                size: MICI_PERCENT_SIZE,
                spacing: 0.0,
                color: COLOR_TEXT_PERCENT,
            })?;
        }

        Ok(())
    }
}

pub fn localize_network(ip: &str) -> &str {
    if ip == "no network" {
        "네트워크 없음"
    } else {
        ip
    }
}

/// Maps known launcher/installer boot status messages to concise Korean.
/// `runtime-installer::progress::Spinner::update` joins multiline messages with `": "` on stdin,
/// so both `": "` and `'\n'` forms are accepted. Unknown messages stay in their original form,
/// and error details are never dropped.
pub fn localize_status(raw: &str, has_progress: bool) -> Cow<'_, str> {
    let trimmed = text::trim(raw);
    let normalized: Cow<'_, str> = if trimmed.contains('\n') {
        Cow::Owned(trimmed.replace('\n', ": "))
    } else {
        Cow::Borrowed(trimmed)
    };
    let s = normalized.as_ref();
    match s {
        "Starting openpilot" => return Cow::Borrowed("시동 준비 중"),
        "Starting openpilot: ready" => return Cow::Borrowed("준비 끝"),
        "Starting openpilot: checking the runtime package" => {
            return Cow::Borrowed("런타임 패키지 확인 중")
        }
        "Starting openpilot: checking the clock" => return Cow::Borrowed("시각 확인 중"),
        "Starting openpilot: checking AGNOS" => return Cow::Borrowed("AGNOS 확인 중"),
        "Installing the update: checking the downloaded update" => {
            return Cow::Borrowed("업데이트 확인 중")
        }
        "Installing the update: starting the new version" => {
            return Cow::Borrowed("새 버전 시작 중")
        }
        "USB eGPU model: checking the eGPU for this boot" => {
            return Cow::Borrowed("eGPU 확인 중")
        }
        "USB eGPU model: checking the selected model" => {
            return Cow::Borrowed("주행 모델 확인 중")
        }
        "USB eGPU model: checking model catalog" => return Cow::Borrowed("모델 목록 확인 중"),
        "USB eGPU model: checking" => return Cow::Borrowed("eGPU 모델 확인 중"),
        "USB eGPU model: verified model" => return Cow::Borrowed("모델 검증 완료"),
        "USB eGPU model: waiting for ignition" => return Cow::Borrowed("시동 대기 중"),
        "USB eGPU model: ready" => return Cow::Borrowed("주행 모델 준비됨"),
        "Runtime update: checking release" => return Cow::Borrowed("업데이트 확인 중"),
        "Runtime update: extracting package" => return Cow::Borrowed("업데이트 압축 푸는 중"),
        "Runtime update: reusing unchanged files" => return Cow::Borrowed("기존 파일 재사용 중"),
        "Runtime update: verifying files" => return Cow::Borrowed("파일 검증 중"),
        _ => {}
    }

    if let Some(rest) = s.strip_prefix("USB eGPU model: Downloading ") {
        return if has_progress {
            Cow::Borrowed("주행 모델 내려받는 중")
        } else {
            Cow::Owned(format!("주행 모델 내려받는 중 {rest}"))
        };
    }
    if let Some(rest) = s.strip_prefix("USB eGPU model: Waiting for network (") {
        if let Some((code, _)) = rest.split_once("); retrying in 30s") {
            return Cow::Owned(format!("네트워크 대기 중 ({code}), 30초 후 재시도"));
        }
    }
    if let Some(rest) = s.strip_prefix("Runtime update: downloading full package ") {
        return Cow::Owned(format!("업데이트 내려받는 중 {rest}"));
    }
    if let Some(rest) = s.strip_prefix("Runtime update: downloading changed files ") {
        return Cow::Owned(format!("변경 파일 내려받는 중 {rest}"));
    }
    if let Some(rest) = s.strip_prefix("Runtime update failed: ") {
        if let Some((reason, tail)) = rest.split_once(": starting the installed version ") {
            return Cow::Owned(format!("업데이트 실패: {reason} (기존 버전 {tail})"));
        }
        return Cow::Owned(format!("업데이트 실패: {rest}"));
    }
    if let Some(rest) = s.strip_prefix("Update not installed: ") {
        if let Some((reason, _)) = rest.split_once(": starting the current version") {
            return Cow::Owned(format!("업데이트 미적용: {reason} (현재 버전 실행)"));
        }
        return Cow::Owned(format!("업데이트 미적용: {rest}"));
    }

    Cow::Borrowed(trimmed)
}

/// Only the final boot-ready signal triggers the instant eye-open + body-fill completion animation.
/// Intermediate model-preparation statuses (such as `USB eGPU model: ready`) do not.
pub fn is_boot_ready_signal(raw: &str) -> bool {
    let trimmed = text::trim(raw);
    matches!(
        trimmed,
        "Starting openpilot: ready" | "Starting openpilot\nready" | "준비 끝"
    )
}

fn mix(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn smoothstep(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Computes `(eye_height, eye_alpha)` in logo units (`2.4` closed .. `20.0` open).
/// At 0%/waiting the eyes stay closed at height `2.4` with ~60% gently breathing brightness,
/// open along `smoothstep(p * 1.02)` as progress rises, and blink occasionally only once open.
fn mici_eye_state(eye_p: f64, elapsed: f64, br: f64) -> (f32, f32) {
    let p = eye_p.clamp(0.0, 1.0);
    let open = smoothstep(p * 1.02);
    let done = smoothstep((p - 0.94) / 0.06);
    let blink_phase = (((elapsed + 2.0) % 4.2) - 0.08) / 0.08;
    let blink = if blink_phase.abs() < 1.0 {
        blink_phase.abs()
    } else {
        1.0
    };
    let h = (mix(2.4, 20.0, open) * if done > 0.9 { blink } else { 1.0 }).max(2.4);
    let alpha = mix(0.56 + 0.08 * br, 1.0, smoothstep(p * 1.6)).clamp(0.0, 1.0);
    (crate::number::float(h), crate::number::float(alpha))
}

fn scale_alpha(color: [u8; 4], alpha: f32) -> [u8; 4] {
    let a = (f32::from(color[3]) * alpha.clamp(0.0, 1.0))
        .round()
        .clamp(0.0, 255.0) as u8;
    [color[0], color[1], color[2], a]
}

fn lerp_rgba(top: [u8; 4], bot: [u8; 4], t: f32) -> u32 {
    let t = t.clamp(0.0, 1.0);
    let mix_u8 = |a: u8, b: u8| -> u8 {
        let v = f32::from(a) + (f32::from(b) - f32::from(a)) * t;
        v.round().clamp(0.0, 255.0) as u8
    };
    u32::from_le_bytes([
        mix_u8(top[0], bot[0]),
        mix_u8(top[1], bot[1]),
        mix_u8(top[2], bot[2]),
        mix_u8(top[3], bot[3]),
    ])
}

fn draw_mici_logo(
    draw: &mut impl Draw,
    center: Point,
    scale: f32,
    fill_level: f32,
    eye_height: f32,
    eye_alpha: f32,
) -> Result<(), Error> {
    // 1. Sprout leaves at local (0, -27) batched into one draw call.
    let mut leaf_points = Vec::with_capacity(96);
    let mut leaf_colors = Vec::with_capacity(96);
    push_leaf(
        &mut leaf_points,
        &mut leaf_colors,
        center,
        scale,
        [
            (0.0, 2.0),
            (-2.0, -9.0),
            (-12.0, -14.0),
            (-21.0, -12.0),
            (-20.0, -3.0),
            (-11.0, 3.0),
        ],
        COLOR_LEAF_LEFT,
    );
    push_leaf(
        &mut leaf_points,
        &mut leaf_colors,
        center,
        scale,
        [
            (0.0, 2.0),
            (1.0, -11.0),
            (11.0, -18.0),
            (22.0, -16.0),
            (21.0, -5.0),
            (12.0, 3.0),
        ],
        COLOR_LEAF_RIGHT,
    );
    draw.colored_triangles(&leaf_points, &leaf_colors)?;

    // 2. Unfilled dark-brown body + border.
    let body = Rect {
        x: center.x - 37.0 * scale,
        y: center.y - 27.0 * scale,
        width: 74.0 * scale,
        height: 54.0 * scale,
    };
    let body_roundness = 25.0 / 27.0;
    draw.rounded_segments(body, body_roundness, 20, COLOR_BODY_EMPTY, false)?;
    draw.rounded_outline(
        body,
        RoundedOutline {
            roundness: body_roundness,
            segments: 20,
            thickness: 1.0 * scale,
            color: COLOR_BODY_STROKE,
        },
    )?;

    // 3. Orange gradient body clipped from bottom up.
    let clip = Rect {
        x: center.x - 60.0 * scale,
        y: center.y + (29.0 - fill_level) * scale,
        width: 120.0 * scale,
        height: (fill_level + 4.0) * scale,
    };
    draw.scissor(Some(clip))?;
    let mut body_points = Vec::with_capacity(144);
    let mut body_colors = Vec::with_capacity(144);
    push_rounded_gradient(
        &mut body_points,
        &mut body_colors,
        body,
        25.0 * scale,
        COLOR_ORANGE_TOP,
        COLOR_ORANGE_BOT,
        10,
    );
    draw.colored_triangles(&body_points, &body_colors)?;
    draw.scissor(None)?;

    // 4. Inner dark face plate.
    let face = Rect {
        x: center.x - 29.0 * scale,
        y: center.y - 19.0 * scale,
        width: 58.0 * scale,
        height: 38.0 * scale,
    };
    draw.rounded_segments(face, 18.0 / 19.0, 20, COLOR_FACE, false)?;

    // 5. Eyes with soft mint glow and vertical mint gradient (superellipse n=3.3, batched in one draw call).
    let eye_w = 12.0 * scale;
    let eye_h = eye_height * scale;
    let eye_y = center.y - eye_h / 2.0;
    let eye_top = scale_alpha(COLOR_EYE_TOP, eye_alpha);
    let eye_bot = scale_alpha(COLOR_EYE_BOT, eye_alpha);
    let mut eye_points = Vec::with_capacity(1152);
    let mut eye_colors = Vec::with_capacity(1152);
    for local_x in [-17.0_f32, 5.0_f32] {
        let eye = Rect {
            x: center.x + local_x * scale,
            y: eye_y,
            width: eye_w,
            height: eye_h,
        };
        for &(pad, alpha) in &[(9.0_f32, 12_u8), (5.0, 22), (2.0, 36)] {
            let glow = Rect {
                x: eye.x - pad,
                y: eye.y - pad,
                width: eye.width + pad * 2.0,
                height: eye.height + pad * 2.0,
            };
            let glow_a = (f32::from(alpha) * eye_alpha.clamp(0.0, 1.0))
                .round()
                .clamp(0.0, 255.0) as u8;
            let glow_rgba = [0x6f, 0xe8, 0xc6, glow_a];
            push_superellipse_gradient(&mut eye_points, &mut eye_colors, glow, glow_rgba, glow_rgba, 16);
        }
        push_superellipse_gradient(&mut eye_points, &mut eye_colors, eye, eye_top, eye_bot, 20);
    }
    draw.colored_triangles(&eye_points, &eye_colors)?;

    // 6. White steering wheel rim with both hands on top, batched in one draw call.
    let mut wheel_points = Vec::with_capacity(576);
    let mut wheel_colors = Vec::with_capacity(576);
    push_wheel_rim(&mut wheel_points, &mut wheel_colors, center, scale);
    for local_x in [-19.0_f32, 19.0_f32] {
        let hand = Rect {
            x: center.x + (local_x - 7.5) * scale,
            y: center.y + 23.5 * scale,
            width: 15.0 * scale,
            height: 15.0 * scale,
        };
        push_rounded_gradient(
            &mut wheel_points,
            &mut wheel_colors,
            hand,
            7.5 * scale,
            COLOR_ORANGE_TOP,
            COLOR_ORANGE_BOT,
            10,
        );
    }
    draw.colored_triangles(&wheel_points, &wheel_colors)?;

    Ok(())
}

/// Pushes the upper arc of the wheel as a white round-capped stroke along
/// `y = 29 + 6 * (x / 26)^2` in logo units, 7 units thick. The top overlaps the
/// body so its outline does not show as a stray line above the rim.
fn push_wheel_rim(points: &mut Vec<Point>, colors: &mut Vec<u32>, center: Point, scale: f32) {
    const STEPS: usize = 24;
    const HALF_SPAN: f32 = 26.0;
    const TOP_Y: f32 = 29.0;
    const DROP: f32 = 6.0;
    const HALF_WIDTH: f32 = 3.5;

    let edges_at = |i: usize| {
        let u = 2.0 * i as f32 / STEPS as f32 - 1.0;
        let (sin, cos) = (2.0 * DROP * u / HALF_SPAN).atan().sin_cos();
        [-HALF_WIDTH, HALF_WIDTH].map(|offset| Point {
            x: center.x + (u * HALF_SPAN - offset * sin) * scale,
            y: center.y + (TOP_Y + DROP * u * u + offset * cos) * scale,
        })
    };
    for i in 0..STEPS {
        let [top, bottom] = edges_at(i);
        let [next_top, next_bottom] = edges_at(i + 1);
        points.extend([top, bottom, next_top, next_top, bottom, next_bottom]);
        colors.extend([draw::WHITE; 6]);
    }
    let white = draw::WHITE.to_le_bytes();
    for end_x in [-HALF_SPAN, HALF_SPAN] {
        let cap = Rect {
            x: center.x + (end_x - HALF_WIDTH) * scale,
            y: center.y + (TOP_Y + DROP - HALF_WIDTH) * scale,
            width: 2.0 * HALF_WIDTH * scale,
            height: 2.0 * HALF_WIDTH * scale,
        };
        push_rounded_gradient(points, colors, cap, HALF_WIDTH * scale, white, white, 6);
    }
}

fn cubic_bezier(p0: (f32, f32), p1: (f32, f32), p2: (f32, f32), p3: (f32, f32), t: f32) -> (f32, f32) {
    let u = 1.0 - t;
    let tt = t * t;
    let uu = u * u;
    let uuu = uu * u;
    let ttt = tt * t;
    (
        uuu * p0.0 + 3.0 * uu * t * p1.0 + 3.0 * u * tt * p2.0 + ttt * p3.0,
        uuu * p0.1 + 3.0 * uu * t * p1.1 + 3.0 * u * tt * p2.1 + ttt * p3.1,
    )
}

fn push_leaf(
    points: &mut Vec<Point>,
    colors: &mut Vec<u32>,
    center: Point,
    scale: f32,
    ctrl: [(f32, f32); 6],
    color: u32,
) {
    const STEPS: usize = 8;
    let mut ring = Vec::with_capacity(STEPS * 2);
    let to_screen = |(x, y): (f32, f32)| Point {
        x: center.x + x * scale,
        y: center.y + (y - 27.0) * scale,
    };
    for i in 0..STEPS {
        let t = i as f32 / STEPS as f32;
        ring.push(to_screen(cubic_bezier(ctrl[0], ctrl[1], ctrl[2], ctrl[3], t)));
    }
    for i in 0..STEPS {
        let t = i as f32 / STEPS as f32;
        ring.push(to_screen(cubic_bezier(ctrl[3], ctrl[4], ctrl[5], ctrl[0], t)));
    }
    let count = ring.len() as f32;
    let centroid = Point {
        x: ring.iter().map(|p| p.x).sum::<f32>() / count,
        y: ring.iter().map(|p| p.y).sum::<f32>() / count,
    };
    for i in 0..ring.len() {
        let next = (i + 1) % ring.len();
        points.push(centroid);
        points.push(ring[i]);
        points.push(ring[next]);
        colors.extend_from_slice(&[color, color, color]);
    }
}

fn push_rounded_gradient(
    points: &mut Vec<Point>,
    colors: &mut Vec<u32>,
    rect: Rect,
    radius: f32,
    top_color: [u8; 4],
    bot_color: [u8; 4],
    corner_segments: usize,
) {
    let r = radius.min(rect.width * 0.5).min(rect.height * 0.5).max(0.0);
    let corners = [
        (
            rect.x + rect.width - r,
            rect.y + r,
            -std::f32::consts::FRAC_PI_2,
            0.0_f32,
        ),
        (
            rect.x + rect.width - r,
            rect.y + rect.height - r,
            0.0_f32,
            std::f32::consts::FRAC_PI_2,
        ),
        (
            rect.x + r,
            rect.y + rect.height - r,
            std::f32::consts::FRAC_PI_2,
            std::f32::consts::PI,
        ),
        (
            rect.x + r,
            rect.y + r,
            std::f32::consts::PI,
            std::f32::consts::PI + std::f32::consts::FRAC_PI_2,
        ),
    ];
    let mut ring = Vec::with_capacity(4 * (corner_segments + 1));
    for (cx, cy, a0, a1) in corners {
        for i in 0..=corner_segments {
            let t = i as f32 / corner_segments as f32;
            let angle = a0 + (a1 - a0) * t;
            ring.push(Point {
                x: cx + r * angle.cos(),
                y: cy + r * angle.sin(),
            });
        }
    }
    let mid = Point {
        x: rect.x + rect.width * 0.5,
        y: rect.y + rect.height * 0.5,
    };
    let inv_h = if rect.height > 0.0 {
        1.0 / rect.height
    } else {
        0.0
    };
    let color_at = |y: f32| lerp_rgba(top_color, bot_color, (y - rect.y) * inv_h);
    let mid_color = color_at(mid.y);

    for i in 0..ring.len() {
        let next = (i + 1) % ring.len();
        points.push(mid);
        points.push(ring[i]);
        points.push(ring[next]);
        colors.push(mid_color);
        colors.push(color_at(ring[i].y));
        colors.push(color_at(ring[next].y));
    }
}

/// Pushes a superellipse `|2x/w|^3.3 + |2y/h|^3.3 = 1` with vertical gradient, matching `mici-face`.
fn push_superellipse_gradient(
    points: &mut Vec<Point>,
    colors: &mut Vec<u32>,
    rect: Rect,
    top_color: [u8; 4],
    bot_color: [u8; 4],
    half_steps: usize,
) {
    let cx = rect.x + rect.width * 0.5;
    let cy = rect.y + rect.height * 0.5;
    let hw = rect.width * 0.5;
    let hh = rect.height * 0.5;
    let inv_h = if rect.height > 0.0 {
        1.0 / rect.height
    } else {
        0.0
    };
    let color_at = |y: f32| lerp_rgba(top_color, bot_color, (y - rect.y) * inv_h);
    let mid = Point { x: cx, y: cy };
    let mid_color = color_at(cy);
    let mut ring = Vec::with_capacity(2 * half_steps + 2);
    for i in 0..=half_steps {
        let xn = -(std::f32::consts::PI * i as f32 / half_steps as f32).cos();
        let yn = (1.0 - f64::from(xn.abs()).powf(3.3))
            .max(0.0)
            .powf(1.0 / 3.3) as f32;
        ring.push(Point {
            x: cx + xn * hw,
            y: cy - yn * hh,
        });
    }
    for i in (0..=half_steps).rev() {
        let xn = -(std::f32::consts::PI * i as f32 / half_steps as f32).cos();
        let yn = (1.0 - f64::from(xn.abs()).powf(3.3))
            .max(0.0)
            .powf(1.0 / 3.3) as f32;
        ring.push(Point {
            x: cx + xn * hw,
            y: cy + yn * hh,
        });
    }
    for i in 0..ring.len() {
        let next = (i + 1) % ring.len();
        points.push(mid);
        points.push(ring[i]);
        points.push(ring[next]);
        colors.push(mid_color);
        colors.push(color_at(ring[i].y));
        colors.push(color_at(ring[next].y));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Debug)]
    struct RecordedText {
        text: String,
        rect: Rect,
    }

    #[derive(Default)]
    struct MockDraw {
        texts: Vec<RecordedText>,
        textures: usize,
        scissors: Vec<Option<Rect>>,
        triangles: Vec<Point>,
        rounded: Vec<Rect>,
    }

    impl Measure for MockDraw {
        fn measure(&self, _font: Font, text: &str, size: f32, spacing: f32) -> Point {
            let mut width = 0.0_f32;
            let count = text.chars().count();
            for ch in text.chars() {
                // Wide estimate for Hangul/CJK, standard estimate for ASCII.
                let advance = if ch.is_ascii() { size * 0.58 } else { size * 0.95 };
                width += advance;
            }
            if count > 1 {
                width += (count - 1) as f32 * spacing;
            }
            Point { x: width, y: size }
        }
    }

    impl Draw for MockDraw {
        fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
            let size = self.measure(text.font, text.text, text.size, text.spacing);
            self.texts.push(RecordedText {
                text: text.text.to_owned(),
                rect: Rect {
                    x: text.position.x,
                    y: text.position.y,
                    width: size.x,
                    height: size.y,
                },
            });
            Ok(())
        }
        fn rounded(&mut self, rect: Rect, _roundness: f32, _color: u32) -> Result<(), Error> {
            self.rounded.push(rect);
            Ok(())
        }
        fn rounded_segments(
            &mut self,
            rect: Rect,
            _roundness: f32,
            _segments: i32,
            _color: u32,
            _border: bool,
        ) -> Result<(), Error> {
            self.rounded.push(rect);
            Ok(())
        }
        fn rounded_outline(&mut self, _rect: Rect, _style: RoundedOutline) -> Result<(), Error> {
            Ok(())
        }
        fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
            assert_eq!(points.len(), colors.len());
            assert_eq!(points.len() % 3, 0);
            self.triangles.extend_from_slice(points);
            Ok(())
        }
        fn border(&mut self, _rect: Rect, _roundness: f32, _color: u32) -> Result<(), Error> {
            Ok(())
        }
        fn texture(
            &mut self,
            _track: bool,
            _rect: Rect,
            _origin: Point,
            _rotation: f32,
        ) -> Result<(), Error> {
            self.textures += 1;
            Ok(())
        }
        fn scissor(&mut self, rect: Option<Rect>) -> Result<(), Error> {
            self.scissors.push(rect);
            Ok(())
        }
    }

    fn rects_overlap(a: Rect, b: Rect) -> bool {
        a.x < b.x + b.width
            && a.x + a.width > b.x
            && a.y < b.y + b.height
            && a.y + a.height > b.y
    }

    fn mici_config() -> Config {
        Config {
            big: false,
            large_viewport: false,
            pc: true,
            scale: 1.0,
        }
    }

    fn logo_bounds() -> Rect {
        // Body, leaf, wheel and hand envelope: x in [52, 184], y in [30, 174].
        Rect {
            x: 52.0,
            y: 30.0,
            width: 132.0,
            height: 144.0,
        }
    }

    #[test]
    fn mici_layout_has_no_text_or_logo_overlaps_across_states() {
        let cfg = mici_config();
        let cases: &[(&str, Option<u8>, &str)] = &[
            ("USB eGPU model\nchecking the eGPU for this boot", None, "no network"),
            (
                "USB eGPU model\nDownloading 49%",
                Some(49),
                "192.168.1.20:6999",
            ),
            ("USB eGPU model\nready", Some(100), "192.168.1.20:6999"),
            (
                "Runtime update\ndownloading changed files 12/25 49% (123.4/250.0 MB)",
                Some(49),
                "192.168.100.254:6999",
            ),
            (
                "Runtime update failed: manifest signature verification failed for generation 42\nstarting the installed version abc1234",
                Some(49),
                "no network",
            ),
        ];

        for &(status, progress, ip) in cases {
            let mut spinner = Spinner::default();
            let mut draw = MockDraw::default();
            spinner.set_text(status, cfg, &draw).unwrap();
            if let Some(p) = progress {
                spinner.set_text(&p.to_string(), cfg, &draw).unwrap();
            }
            for _ in 0..40 {
                draw = MockDraw::default();
                spinner.render(cfg, ip, 0.05, &mut draw).unwrap();
            }

            assert_eq!(draw.textures, 0, "mici spinner must not draw legacy green ring textures");
            assert!(!draw.triangles.is_empty(), "mici spinner must draw Cavin logo geometry");
            assert_eq!(draw.scissors.len(), 2, "fill clip must open and close scissor");
            assert!(draw.scissors[0].is_some() && draw.scissors[1].is_none());

            let logo = logo_bounds();
            for point in &draw.triangles {
                assert!(
                    (logo.x..=logo.x + logo.width).contains(&point.x)
                        && (logo.y..=logo.y + logo.height).contains(&point.y),
                    "logo geometry {point:?} leaves {logo:?}"
                );
            }
            for item in &draw.texts {
                assert!(
                    item.rect.x >= 0.0 && item.rect.x + item.rect.width <= 536.0,
                    "text {:?} out of horizontal bounds: {:?}",
                    item.text,
                    item.rect
                );
                assert!(
                    item.rect.y >= 0.0 && item.rect.y + item.rect.height <= 240.0,
                    "text {:?} out of vertical bounds: {:?}",
                    item.text,
                    item.rect
                );
                assert!(
                    !rects_overlap(item.rect, logo),
                    "text {:?} ({:?}) overlaps logo ({:?})",
                    item.text,
                    item.rect,
                    logo
                );
            }
            for i in 0..draw.texts.len() {
                for j in (i + 1)..draw.texts.len() {
                    assert!(
                        !rects_overlap(draw.texts[i].rect, draw.texts[j].rect),
                        "text {:?} ({:?}) overlaps {:?} ({:?})",
                        draw.texts[i].text,
                        draw.texts[i].rect,
                        draw.texts[j].text,
                        draw.texts[j].rect
                    );
                }
            }
        }
    }

    #[test]
    fn progress_smoothly_follows_backward_values_without_sudden_drop() {
        let cfg = mici_config();
        let mut spinner = Spinner::default();
        let mut draw = MockDraw::default();
        spinner.set_text("80", cfg, &draw).unwrap();
        for _ in 0..60 {
            spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        }
        let at_80 = spinner.display_progress;
        assert!(at_80 > 0.78, "expected smoothed progress near 0.80, got {at_80}");

        spinner.set_text("20", cfg, &draw).unwrap();
        spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        let after_one_frame = spinner.display_progress;
        assert!(
            after_one_frame < at_80 && after_one_frame > 0.60,
            "backward progress must decay smoothly, not jump to 0.20: {after_one_frame}"
        );
        for _ in 0..60 {
            spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        }
        assert!(
            (spinner.display_progress - 0.20).abs() < 0.02,
            "expected convergence to 0.20, got {}",
            spinner.display_progress
        );
    }

    #[test]
    fn localize_status_covers_known_messages_and_preserves_unknown_and_errors() {
        assert_eq!(
            localize_status("USB eGPU model: checking the eGPU for this boot", false),
            "eGPU 확인 중"
        );
        assert_eq!(
            localize_status("USB eGPU model\nchecking the eGPU for this boot", false),
            "eGPU 확인 중"
        );
        assert_eq!(
            localize_status("USB eGPU model: Downloading 49%", true),
            "주행 모델 내려받는 중"
        );
        assert_eq!(
            localize_status("USB eGPU model\nDownloading 49%", false),
            "주행 모델 내려받는 중 49%"
        );
        assert_eq!(
            localize_status("Starting openpilot: ready", true),
            "준비 끝"
        );
        assert!(is_boot_ready_signal("Starting openpilot: ready"));
        assert!(is_boot_ready_signal("Starting openpilot\nready"));
        assert!(!is_boot_ready_signal("USB eGPU model: ready"));
        assert_eq!(
            localize_status("USB eGPU model: ready", true),
            "주행 모델 준비됨"
        );
        assert_eq!(
            localize_status(
                "USB eGPU model\nWaiting for network (dns); retrying in 30s",
                false
            ),
            "네트워크 대기 중 (dns), 30초 후 재시도"
        );
        assert_eq!(
            localize_status(
                "Runtime update failed: checksum mismatch\nstarting the installed version abc123",
                false
            ),
            "업데이트 실패: checksum mismatch (기존 버전 abc123)"
        );
        assert_eq!(
            localize_status("Custom unknown status message", false),
            "Custom unknown status message"
        );
        assert_eq!(localize_network("no network"), "네트워크 없음");
        assert_eq!(localize_network("192.168.1.20:6999"), "192.168.1.20:6999");
    }

    #[test]
    fn large_viewport_preserves_legacy_spinner_textures() {
        let cfg = Config {
            big: true,
            large_viewport: true,
            pc: true,
            scale: 1.0,
        };
        let mut spinner = Spinner::default();
        let mut draw = MockDraw::default();
        spinner.set_text("Starting openpilot", cfg, &draw).unwrap();
        spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        assert_eq!(draw.textures, 2);
        assert!(draw.triangles.is_empty());
        assert!(draw.texts.iter().any(|t| t.text == "no network"));
    }

    #[test]
    fn mici_eye_height_and_brightness_follow_progress_and_smooth_finish() {
        // Waiting / 0%: closed rounded line (height 2.4, no height bounce) and ~60% breathing brightness.
        let (h0_lo, a0_lo) = mici_eye_state(0.0, 0.0, 0.0);
        let (h0_hi, a0_hi) = mici_eye_state(0.0, 1.5, 1.0);
        assert!((h0_lo - 2.4).abs() < 1e-4 && (h0_hi - 2.4).abs() < 1e-4);
        assert!((0.55..=0.65).contains(&a0_lo) && (0.55..=0.65).contains(&a0_hi));
        assert!(a0_hi > a0_lo);

        // 10%: barely starting to open; 49%: roughly half open; 100%: fully open (20.0).
        let (h10, _) = mici_eye_state(0.10, 0.0, 0.5);
        let (h49, _) = mici_eye_state(0.49, 0.0, 0.5);
        let (h100, a100) = mici_eye_state(1.00, 0.0, 0.5);
        assert!(h10 > 2.4 && h10 < 4.5, "10% eye height unexpected: {h10}");
        assert!(h49 > 10.0 && h49 < 12.5, "49% eye height unexpected: {h49}");
        assert!((h100 - 20.0).abs() < 1e-4, "100% eye height unexpected: {h100}");
        assert!((a100 - 1.0).abs() < 1e-4);

        // Instant finish without progress opens smoothly over ~0.4s rather than snapping.
        let cfg = mici_config();
        let mut spinner = Spinner::default();
        let mut draw = MockDraw::default();
        spinner
            .set_text("USB eGPU model: checking the eGPU for this boot", cfg, &draw)
            .unwrap();
        for _ in 0..10 {
            spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        }
        assert!(spinner.eye_progress < 0.01);
        spinner
            .set_text("Starting openpilot: ready", cfg, &draw)
            .unwrap();
        spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        assert!(
            spinner.eye_progress > 0.1 && spinner.eye_progress < 0.6,
            "instant finish must open smoothly, not snap: {}",
            spinner.eye_progress
        );
        for _ in 0..7 {
            spinner.render(cfg, "no network", 0.05, &mut draw).unwrap();
        }
        assert!(
            spinner.eye_progress > 0.90,
            "expected eyes mostly open after ~0.4s, got {}",
            spinner.eye_progress
        );
        assert!(
            spinner.display_progress > 0.90 && spinner.wait_mix < 0.05,
            "expected body filled after ~0.4s of instant ready, got p={} wm={}",
            spinner.display_progress,
            spinner.wait_mix
        );
    }
}
