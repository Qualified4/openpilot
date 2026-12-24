use super::Alerts;
use crate::{onroad::alert::Alert, paint::color};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{draw::Draw, geometry::Rect, text_layout::float, Error};
impl Alerts {
    pub(super) fn background(&self, draw: &mut dyn Draw, alert: &Alert) -> Result<(), Error> {
        let (r, g, b) = match alert.status {
            1 => (255, 115, 0),
            2 => (255, 0, 21),
            _ => (0, 0, 0),
        };
        let solid = color(
            r,
            g,
            b,
            (255.0 * 0.90 * self.alpha.x)
                .to_u8()
                .ok_or(Error::Contract("invalid alert background opacity"))?,
        );
        let clear = color(r, g, b, 0);
        let rect = self.state.rect;
        let height = match alert.alert_type.split('/').next().unwrap_or_default() {
            "preLaneChangeLeft" | "preLaneChangeRight" | "laneChange" => {
                (f64::from(rect.height) * 0.583).round_ties_even()
            }
            "laneChangeBlocked" => (f64::from(rect.height) * 0.833).round_ties_even(),
            _ => f64::from(rect.height).trunc(),
        };
        let fill = (height * 0.2).round_ties_even();
        draw.rounded(
            Rect {
                x: rect.x.trunc(),
                y: rect.y.trunc(),
                width: rect.width.trunc(),
                height: float(fill),
            },
            0.0,
            solid,
        )?;
        draw.gradient(
            Rect {
                x: rect.x.trunc(),
                y: float((f64::from(rect.y) + fill).trunc()),
                width: rect.width.trunc(),
                height: float((height - fill).trunc()),
            },
            [solid, clear, clear, solid],
        )
    }
}
