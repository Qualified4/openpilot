//! Font sizes and line spacing that keep a button's words whole and its text off itself.
use openpilot_ui_framework::{
    draw::Draw,
    text::{whitespace, Font},
    text_layout::{measure, wrap, Vertical},
    unified_label::UnifiedLabel,
};
pub(super) const VALUE_SIZE: f64 = 36.0;
/// Below this the text cannot be read from the driver's seat, so a longer word is broken instead.
pub(crate) const MIN_SIZE: f64 = 24.0;
/// `UnifiedLabel` steps lines by its `line_height` times this.
pub(crate) const LINE_STEP: f64 = 0.9;

/// Where letters start and end inside a line, as fractions of its height, from the font atlases.
/// The Korean display font draws below the line it reports; Inter leaves room above and below.
/// In that font Hangul starts higher than Latin letters but has no tails below.
pub(crate) fn ink(font: Font, text: &str) -> (f64, f64) {
    if font != Font::Display {
        return (0.17, 0.97);
    }
    let hangul = |c: char| matches!(c, '\u{ac00}'..='\u{d7a3}');
    let latin = |c: char| c.is_ascii_alphanumeric() || c == '-' || whitespace(c);
    let tail = |c: char| {
        matches!(c, 'g' | 'j' | 'p' | 'q' | 'y' | 'Q')
            || !(latin(c) || hangul(c) || matches!(c, '.' | '!' | '%' | ':'))
    };
    (
        if text.chars().all(latin) { 0.06 } else { 0.02 },
        if text.chars().any(tail) { 1.13 } else { 0.98 },
    )
}
/// Line spacing, never below `least`, at which letters of two lines stay visibly apart. Inter's
/// own spacing already does; the display font fills its lines, so it gets a gap on top.
pub(crate) fn line_height(font: Font, text: &str, least: f64) -> f64 {
    let (top, bottom) = ink(font, text);
    let gap = if font == Font::Display { 0.04 } else { 0.0 };
    least.max((bottom - top + gap) / LINE_STEP)
}
/// The picture in the top right corner, measured from the top left of the text area.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Corner {
    pub left: f64,
    pub bottom: f64,
}
/// Where a label may draw. `height` is what its lines may take, `area` the whole text area that
/// `vertical` aligns them in.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Room {
    pub width: f64,
    pub height: f64,
    pub area: f64,
    pub corner: Option<Corner>,
}
#[derive(PartialEq)]
struct Key {
    text: String,
    font: Font,
    largest: f64,
    line_height: f64,
    vertical: Vertical,
    room: Room,
}
#[derive(Clone, Copy)]
struct Answer {
    size: f64,
    width: f64,
    line_height: f64,
}
/// The last answer. Buttons draw every frame, but their text and room rarely change.
#[derive(Default)]
pub(super) struct Fit(Option<(Key, Answer)>);
impl Fit {
    /// Widens the label's line spacing until letters of two lines cannot touch, then lowers its
    /// size to the largest whole one at which no word is wider than the room, the lines are no
    /// higher than it and none of them reaches the corner picture. Returns the width to wrap at.
    pub fn apply(&mut self, label: &mut UnifiedLabel, draw: &dyn Draw, room: Room) -> f64 {
        let text = label.text.get();
        let key = Key {
            font: draw.resolve_font(label.font, &text),
            text,
            largest: label.size,
            line_height: label.line_height,
            vertical: label.vertical,
            room,
        };
        let answer = match &self.0 {
            Some((last, answer)) if *last == key => *answer,
            _ => {
                let answer = key.solve(draw);
                self.0 = Some((key, answer));
                answer
            }
        };
        label.size = answer.size;
        label.line_height = answer.line_height;
        answer.width
    }
}
impl Key {
    fn solve(&self, draw: &dyn Draw) -> Answer {
        let line_height = line_height(self.font, &self.text, self.line_height);
        let beside = self
            .room
            .corner
            .map(|corner| corner.left.min(self.room.width));
        let mut size = self.largest;
        loop {
            for width in std::iter::once(self.room.width).chain(beside) {
                if self.fits(draw, size, width, line_height * LINE_STEP) {
                    return Answer {
                        size,
                        width,
                        line_height,
                    };
                }
            }
            if size <= MIN_SIZE {
                return Answer {
                    size,
                    width: beside.unwrap_or(self.room.width),
                    line_height,
                };
            }
            size = (size - 1.0).max(MIN_SIZE);
        }
    }
    fn fits(&self, draw: &dyn Draw, size: f64, width: f64, step: f64) -> bool {
        let across = |text: &str| f64::from(measure(draw, self.font, text, size, 0.0).x);
        if self.text.split(whitespace).any(|word| across(word) > width) {
            return false;
        }
        let (top, bottom) = ink(self.font, &self.text);
        let line = size * draw.font_scale();
        let lines = wrap(draw, self.font, &self.text, size, 0.0, width);
        let offsets = || std::iter::successors(Some(0.0), |offset| Some(offset + step * line));
        let height = offsets().nth(lines.len().saturating_sub(1)).unwrap_or(0.0) + line;
        if height + line * (bottom - 1.0) > self.room.height {
            return false;
        }
        let start = match self.vertical {
            Vertical::Bottom => self.room.area - height,
            _ => 0.0,
        };
        self.room.corner.is_none_or(|corner| {
            offsets().zip(&lines).all(|(offset, text)| {
                start + offset + line * top >= corner.bottom || across(text) <= corner.left
            })
        })
    }
}
