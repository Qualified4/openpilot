//! 기어와 당근 크루즈 상태.

use model::CarrotCruiseState;
use scene::{Painter, Rgba};

use crate::layout::SpeedBlock;
use crate::{tokens, Look, Ui};

pub fn resolve(ui: &Ui<'_>) -> (&'static str, Rgba) {
    let t = tokens::drive_mode::get(ui.device);
    let car = &ui.now.car;
    match car.carrot_cruise_state {
        CarrotCruiseState::Active => ("CARROT", t.carrot),
        // 기다리는 동안에는 색을 넣지 않아 아직 쓰지 않는 것을 알린다.
        CarrotCruiseState::Waiting => ("CARROT", t.mode),
        CarrotCruiseState::None => ("", t.mode),
    }
}

pub fn draw(ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
    let gear = &block.gear;
    ui.text(p, &gear.text, gear.x, gear.y, Look::value(gear.size, gear.color));
    let mode = &block.mode;
    ui.text(p, &mode.text, mode.x, mode.y, Look::text(mode.size, mode.color));
}
