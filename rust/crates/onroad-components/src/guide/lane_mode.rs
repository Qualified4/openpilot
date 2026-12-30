//! 모델 경로 양옆의 불빛과 레인리스 표시.

use arrayvec::ArrayVec;
use scene::{Lay, Painter, Ribbon};

use crate::layout::Layout;
use crate::road::curve_wall::{smooth, HALF};
use crate::road::RoadScene;
use crate::tokens::lane_mode::C3 as T;
use crate::{lerp, Look, Ui};

/// 자리를 옮길 때 20 Hz 한 프레임 뒤에 남는 거리
const KEEP: f32 = 0.75;

#[derive(Debug, Default)]
pub struct LaneMode {
    /// 시각과 글자 밑줄 자리
    last: Option<(f64, f32)>,
}

impl LaneMode {
    /// `shift`는 길을 따라 옆으로 옮길 px 이다.
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, shift: f32, p: &mut Painter<'_>) {
        let y = self.follow(ui.time, layout.dock.label_y);
        let lay = Lay {
            middle: (ui.width() / 2.0 + shift).round(),
            top: (y - T.baseline * T.height / T.depth).round(),
            depth: T.depth,
            height: T.height,
            far: T.far,
            near: T.near,
        };
        let word = "laneless";
        // 길에 묻히지 않게 늘 흰색에 가깝게 둔다.
        ui.text(&mut p.laid(lay), word, 0.0, T.baseline, Look::value(T.size, T.ink).centered());
    }

    /// 차로 안내가 나오고 들어갈 때 미끄러지듯 옮긴다.
    fn follow(&mut self, time: f64, goal: f32) -> f32 {
        let y = match self.last {
            Some((last, y)) if (0.0..=0.35).contains(&(time - last)) => {
                lerp(goal, y, KEEP.powf((time - last) as f32 * 20.0))
            }
            _ => goal,
        };
        self.last = Some((time, y));
        y
    }
}

/// 불빛을 나누는 줄 수
const ROWS: usize = 14;

/// 모델 경로의 양쪽 가장자리를 비춘다.
#[derive(Debug, Default)]
pub struct GuideLight {}

impl GuideLight {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let road = scene.road;
        if !ui.is_c3() || road.path.len() < 2 {
            return;
        }
        let ink = scene.path_ink(ui).mix(T.ink, T.light_mix);
        let distances: [f32; ROWS] = core::array::from_fn(|i| lerp(2.6, 14.5, i as f32 / (ROWS - 1) as f32));
        for side in [-1.0, 1.0] {
            for (half, alpha) in [(T.glow_half, T.glow_alpha), (T.light_half, T.light_alpha)] {
                let edge = |x: f32, by: f32| scene.on_path(x, side * HALF + by, 0.0);
                let rows = distances.iter().map(|&x| Some([edge(x, -half)?, edge(x, half)?]));
                let Some(rows) = rows.collect::<Option<ArrayVec<_, ROWS>>>() else { continue };
                p.even_ribbon(Ribbon::new(&rows), |row| {
                    ink.alpha((alpha * smooth((14.5 - distances[row]) / 9.0)).min(1.0))
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::Memory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    #[test]
    fn the_word_slides_to_its_new_place() {
        let mut word = LaneMode::default();
        assert_eq!(word.follow(1.0, 1032.0), 1032.0);
        assert!((word.follow(1.05, 984.0) - 1020.0).abs() < 0.01);
        // 오래 끊겼거나 되감으면 바로 그 자리다.
        assert_eq!(word.follow(2.0, 984.0), 984.0);
        assert_eq!(word.follow(1.0, 1032.0), 1032.0);
    }

    #[test]
    fn moving_along_the_road_does_not_change_the_letters() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let layout = Layout::new(&ui, &mut Memory::default());
        let [still, moved] = [0.0, 41.4].map(|shift| {
            let mut scene = Scene::default();
            LaneMode::default().draw(&ui, &layout, shift, &mut Painter::new(&mut scene));
            let [Item::Text(text)] = &scene.items[..] else { panic!("글자 하나") };
            (text.lay.unwrap().middle, scene.glyphs)
        });
        assert_eq!(moved.0 - still.0, 41.0);
        assert_eq!(moved.1, still.1);
    }
}
