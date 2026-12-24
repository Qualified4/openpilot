//! Font sizes that keep a button's words whole and its title off its value.
use openpilot_ui_framework::{
    draw::Draw,
    text::{whitespace, Font},
    text_layout::measure,
    unified_label::UnifiedLabel,
};
pub(super) const VALUE_SIZE: f64 = 36.0;
/// Below this the text cannot be read from the driver's seat, so a longer word is broken instead.
pub(super) const MIN_SIZE: f64 = 24.0;

/// Where letters start and end inside a line, as fractions of its height, from the font atlases.
/// The Korean display font draws below the line it reports; Inter leaves room above and below.
pub(super) fn ink(font: Font) -> (f64, f64) {
    if font == Font::Display {
        (0.02, 1.13)
    } else {
        (0.17, 0.97)
    }
}
#[derive(PartialEq)]
struct Key {
    text: String,
    font: Font,
    largest: f64,
    width: f64,
    height: f64,
    overhang: f64,
}
/// The last answer. Buttons draw every frame, but their text and room rarely change.
#[derive(Default)]
pub(super) struct Fit(Option<(Key, f64)>);
impl Fit {
    /// Lowers `label.size` to the largest whole size at which no word is wider than `width` and
    /// the wrapped text is at most `height` high, counting `overhang` of one line below it.
    pub fn apply(
        &mut self,
        label: &mut UnifiedLabel,
        draw: &dyn Draw,
        (width, height): (f64, f64),
        overhang: f64,
    ) {
        let text = label.text.get();
        let key = Key {
            font: draw.resolve_font(label.font, &text),
            text,
            largest: label.size,
            width,
            height,
            overhang,
        };
        if let Some((last, size)) = &self.0 {
            if *last == key {
                label.size = *size;
                return;
            }
        }
        while label.size > MIN_SIZE {
            let whole = key
                .text
                .split(whitespace)
                .all(|word| f64::from(measure(draw, key.font, word, label.size, 0.0).x) <= width);
            let below = label.size * draw.font_scale() * overhang;
            if whole && label.content_height(draw, width) + below <= height {
                break;
            }
            label.size = (label.size - 1.0).max(MIN_SIZE);
        }
        self.0 = Some((key, label.size));
    }
}
