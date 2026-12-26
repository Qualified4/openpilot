//! Render the planner's actual suspension, never a UI road guess.
use crate::{paint::color, state::messages, Error};
use openpilot_messaging::state::State;
use openpilot_ui_framework::{draw::Draw, geometry::Point, text_layout::float};
/// The planner ignores traffic lights on this road.
pub fn paused(state: &State) -> Result<bool, Error> {
    let topic = state.topic("longitudinalPlan")?;
    Ok(topic.valid
        && topic.alive
        && messages::longitudinal_plan(state)?.get_signal_detection_suspended())
}
pub fn draw_pause(
    draw: &mut dyn Draw,
    cx: f64,
    cy: f64,
    radius: f64,
) -> Result<(), openpilot_ui_framework::Error> {
    use num_traits::ToPrimitive;
    let center = (
        cx.to_i32()
            .ok_or(openpilot_ui_framework::Error::Contract("signal x overflow"))?,
        cy.to_i32()
            .ok_or(openpilot_ui_framework::Error::Contract("signal y overflow"))?,
    );
    let cx = f64::from(center.0);
    let cy = f64::from(center.1);
    draw.circle(
        Point {
            x: float(cx),
            y: float(cy),
        },
        float(radius),
        color(75, 80, 85, 245),
    )?;
    draw.circle_lines(center, float(radius), color(215, 220, 225, 255))?;
    for side in [-1., 1.] {
        let x = float(cx + side * radius * 0.27);
        draw.line(
            Point {
                x,
                y: float(cy - radius * 0.45),
            },
            Point {
                x,
                y: float(cy + radius * 0.45),
            },
            float((radius * 0.18).max(3.)),
            color(235, 235, 235, 255),
        )?;
    }
    Ok(())
}
