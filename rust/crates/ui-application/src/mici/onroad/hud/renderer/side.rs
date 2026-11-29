use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::hud::style::{self, Anchor, Text},
    paint::color,
    params::Read,
};
use chrono::Datelike;
use openpilot_ui_framework::{geometry::Point, text::Font, text_layout};
impl Hud {
    pub(super) fn side(
        &self,
        draw: &mut dyn Draw,
        wheel: Texture,
        position: [f64; 2],
    ) -> Result<(), Error> {
        let [x, y] = position;
        let time_x = x + f64::from(wheel.width) / 2.0 + 15.0;
        let mut right = time_x;
        let ui = self.context.ui.borrow();
        let date_mode = ui.slow.show_date_time;
        let debug = ui.slow.show_debug_ui;
        drop(ui);
        let now = (self.context.now_wall)();
        let weekdays = ["월", "화", "수", "목", "금", "토", "일"];
        let day = usize::try_from(now.weekday().num_days_from_monday())
            .map_err(|_| Error::Contract("HUD weekday"))?;
        let date = format!("{}({})", now.format("%m-%d"), weekdays[day]);
        let time = now.format("%H:%M").to_string();
        let time_full = now.format("%H:%M:%S").to_string();
        let flat_text = |draw: &mut dyn Draw,
                         value: &str,
                         position: [f64; 2],
                         size: f64,
                         tint: u32,
                         border: f64,
                         anchor: Anchor| {
            style::text(
                draw,
                Text {
                    value,
                    position,
                    size,
                    font: Font::Display,
                    color: tint,
                    anchor,
                    border,
                    shadow: 0.0,
                    y_offset: 0.0,
                },
            )
        };
        match date_mode {
            1 => {
                let time_font = (f64::from(wheel.height) * 1.05).trunc();
                let date_font = (time_font * 0.58).trunc().max(18.0);
                let time_size = text_layout::measure(draw, Font::Display, &time, time_font, 0.0);
                let date_size = text_layout::measure(draw, Font::Display, &date, date_font, 0.0);
                let gap = (time_font * 0.02).trunc().max(2.0);
                let total = f64::from(time_size.y) + gap + f64::from(date_size.y);
                let base_y = y - total / 2.0;
                let width = f64::from(time_size.x.max(date_size.x));
                flat_text(
                    draw,
                    &time,
                    [time_x + (width - f64::from(time_size.x)) / 2.0, base_y],
                    time_font,
                    color(255, 255, 255, 235),
                    1.0,
                    Anchor::LeftTop,
                )?;
                flat_text(
                    draw,
                    &date,
                    [
                        time_x + (width - f64::from(date_size.x)) / 2.0,
                        base_y + f64::from(time_size.y) + gap,
                    ],
                    date_font,
                    color(255, 255, 255, 220),
                    1.0,
                    Anchor::LeftTop,
                )?;
                right = time_x + width;
            }
            2 | 3 => {
                let (text, size, tint, border) = if date_mode == 2 {
                    (
                        &time_full,
                        (f64::from(wheel.height) * 0.72).trunc(),
                        color(255, 255, 255, 235),
                        2.0,
                    )
                } else {
                    (
                        &date,
                        (f64::from(wheel.height) * 0.72).trunc(),
                        color(255, 255, 255, 220),
                        1.0,
                    )
                };
                let measured = text_layout::measure(draw, Font::Display, text, size, 0.0);
                flat_text(
                    draw,
                    text,
                    [time_x, y - f64::from(measured.y) / 2.0],
                    size,
                    tint,
                    border,
                    Anchor::LeftTop,
                )?;
                right = time_x + f64::from(measured.x);
            }
            _ => {}
        }
        if self.traffic(draw, [(right + 12.0).trunc(), y.trunc()])? || debug == 0 {
            return Ok(());
        }
        // Match ccnc-hda1 mici HUD: five right-aligned compact lines at top-right,
        // ending at y+137 above the C4 DM inset starting at y+144.
        self.draw_infos(
            draw,
            (f64::from(self.state.rect.x) + f64::from(self.state.rect.width) - 18.0).trunc(),
            f64::from(self.state.rect.y),
        )
    }
    fn draw_infos(&self, draw: &mut dyn Draw, pos_x: f64, top_y: f64) -> Result<(), Error> {
        const FONT_SIZE: f64 = 14.0;
        const LINE_HEIGHT: f64 = FONT_SIZE + 2.0;
        let messages = self.context.messages.borrow();
        let cpu = messages::device_state(&messages.state)
            .ok()
            .and_then(|ds| ds.get_cpu_temp_c().ok())
            .filter(|temps| !temps.is_empty())
            .map(|temps| {
                let avg = temps.iter().map(f64::from).sum::<f64>() / f64::from(temps.len());
                format!("{avg:.1}")
            })
            .unwrap_or_else(|| "--".into());
        let ld = messages::live_delay(&messages.state)
            .ok()
            .map(|d| format!("{:.2}", f64::from(d.get_lateral_delay())))
            .unwrap_or_else(|| "-.--".into());
        let sr = messages::live_parameters(&messages.state)
            .ok()
            .map(|p| format!("{:.2}", f64::from(p.get_steer_ratio())))
            .unwrap_or_else(|| "--.-".into());
        let (af, fr) = messages::live_torque(&messages.state)
            .ok()
            .map(|t| {
                (
                    format!("{:.3}", f64::from(t.get_lat_accel_factor_filtered())),
                    format!("{:.3}", f64::from(t.get_friction_coefficient_filtered())),
                )
            })
            .unwrap_or_else(|| ("-.--".into(), "-.--".into()));
        let lines = [cpu, ld, sr, af, fr];
        for (index, info_text) in lines.iter().enumerate() {
            style::text(
                draw,
                Text {
                    value: info_text,
                    position: [pos_x, top_y + 59.0 + (index as f64) * LINE_HEIGHT],
                    size: FONT_SIZE,
                    font: Font::Display,
                    color: color(230, 230, 230, 255),
                    anchor: Anchor::RightTop,
                    border: 2.0,
                    shadow: 0.0,
                    y_offset: 0.0,
                },
            )?;
        }
        Ok(())
    }
    pub(super) fn traffic_info(&self) -> Result<Option<TrafficInfo>, crate::Error> {
        if crate::signal_status::Status::from_messages(&self.context.messages.borrow().state)?
            .paused
        {
            return Ok(Some(("paused".into(), "0".into(), None)));
        }
        if self.debug_traffic {
            let stamps: [f64; 5] = std::array::from_fn(|_| (self.context.now_monotonic)());
            let now = (self.context.now_monotonic)();
            let index = math::integer((now / 2.0).floor())?.rem_euclid(5);
            let (lamp, remain) = match index {
                0 => ("red", "13"),
                1 => ("green", "8"),
                2 => ("left", "7"),
                3 => ("right", "5"),
                _ => ("uturn", "4"),
            };
            return Ok(Some((
                lamp.into(),
                remain.into(),
                Some(stamps[index as usize]),
            )));
        }
        let Some(raw) = self.context.memory.bytes("TrafficLight")? else {
            return Ok(None);
        };
        use openpilot_logmessaged::{JsonValue, JsonView};
        let Some(value) = std::str::from_utf8(&raw)
            .ok()
            .and_then(|raw| JsonValue::parse(raw).ok())
        else {
            return Ok(None);
        };
        let Some(lamp) = value.get("lamp").and_then(|value| value.to_utf8()) else {
            return Ok(None);
        };
        let lamp = openpilot_ui_framework::text::trim(&lamp);
        if !matches!(lamp, "red" | "green" | "left" | "right" | "uturn") {
            return Ok(None);
        }
        let remain = value
            .get("remain")
            .map_or(Some("0".into()), |value| match value.view() {
                JsonView::Text(_) => crate::params::typed::integer_text(&value.to_utf8()?),
                JsonView::Bool(value) => Some(i32::from(value).to_string()),
                JsonView::Integer(value) => Some(value.to_owned()),
                JsonView::Float(value) if value.is_finite() => {
                    Some(format!("{:.0}", value.trunc()))
                }
                JsonView::Null | JsonView::Float(_) | JsonView::Array(_) | JsonView::Object(_) => {
                    None
                }
            });
        let Some(remain) = remain.filter(|value| value != "0" && !value.starts_with('-')) else {
            return Ok(None);
        };
        let timestamp = value
            .get("ts")
            .map_or(Some(0.0), |value| match value.view() {
                JsonView::Text(_) => openpilot_hardware_info::parse_float(&value.to_utf8()?).ok(),
                JsonView::Bool(value) => Some(f64::from(value)),
                JsonView::Integer(value) => {
                    value.parse::<f64>().ok().filter(|value| value.is_finite())
                }
                JsonView::Float(value) => Some(value),
                JsonView::Null | JsonView::Array(_) | JsonView::Object(_) => None,
            });
        let Some(timestamp) = timestamp else {
            return Ok(None);
        };
        if timestamp > 0.0 && (self.context.now_monotonic)() - timestamp > 2.5 {
            return Ok(None);
        }
        Ok(Some((lamp.into(), remain.to_string(), None)))
    }
    fn traffic(&self, draw: &mut dyn Draw, position: [f64; 2]) -> Result<bool, Error> {
        let Some((lamp, remain, _)) = &self.traffic else {
            return Ok(false);
        };
        let [x, y] = position;
        if lamp == "paused" {
            crate::signal_status::draw_pause(draw, x + 24., y, 24.)?;
            return Ok(true);
        }
        let center = Point {
            x: math::float(x + 24.0),
            y: math::float(y),
        };
        match lamp.as_str() {
            "red" | "green" => {
                draw.circle(
                    center,
                    24.0,
                    if lamp == "red" {
                        color(255, 70, 70, 245)
                    } else {
                        color(0, 220, 80, 245)
                    },
                )?;
                draw.circle_lines(
                    (math::integer(x + 24.0)?, math::integer(y)?),
                    24.0,
                    color(255, 255, 255, 220),
                )?;
            }
            "left" | "right" | "uturn" => {
                let (text, tint) = match lamp.as_str() {
                    "left" => ("<-", color(0, 255, 100, 240)),
                    "right" => ("->", color(0, 255, 100, 240)),
                    _ => ("U", color(255, 220, 80, 240)),
                };
                style::text(
                    draw,
                    Text {
                        value: text,
                        position: [x + 24.0, y],
                        size: 48.0,
                        font: Font::Display,
                        color: tint,
                        anchor: Anchor::Center,
                        border: 1.0,
                        shadow: 0.0,
                        y_offset: 0.0,
                    },
                )?;
            }
            _ => return Ok(false),
        }
        let size = text_layout::measure(draw, Font::SemiBold, remain, 28.0, 0.0);
        style::text(
            draw,
            Text {
                value: remain,
                position: [x + 24.0 + 24.0 + 5.0, (y - f64::from(size.y) / 2.0).trunc()],
                size: 28.0,
                font: Font::Display,
                color: color(255, 255, 255, 235),
                anchor: Anchor::LeftTop,
                border: 1.0,
                shadow: 0.0,
                y_offset: 0.0,
            },
        )?;
        Ok(true)
    }
}
