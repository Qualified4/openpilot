//! The title and explanation of an alert.
use crate::{
    mici::widgets::big_button::fit::{ink, line_height, LINE_STEP},
    onroad::alert::Alert,
    paint::color,
};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::Rect,
    text::{whitespace, Font},
    text_layout::{float, measure, wrap, Horizontal},
    unified_label::UnifiedLabel,
    widget::{Frame, Widget},
    Error,
};
/// Where the title's line starts when its letters allow it.
const REST: f64 = -4.0;
/// Space kept above the highest letter, and between the title and the explanation.
const GAP: f64 = 3.0;
/// The screen's rounded corner cuts this much off the right end of a line at the very top.
const CORNER: f32 = 12.0;
/// The speed panel (`hud::renderer::panel`) reaches this far up from the bottom with its numbers
/// and the pointer above the set speed.
const PANEL: f64 = 126.0;
/// Alerts may get a little smaller than buttons, so that the longest one is not cut.
const SMALLEST: f64 = 22.0;
/// The explanation shrinks to this part of its size before the title has to give way.
const LEAST_SUBTITLE: f64 = 0.7;
const LINE_HEIGHT: f64 = 0.86;
#[derive(Clone, Copy)]
pub(super) struct Place {
    pub rect: Rect,
    /// A turn signal or blind spot picture stands beside the text.
    pub icon: bool,
    /// Align to the right, because the picture is on the left.
    pub right: bool,
    pub alpha: f64,
}
pub(super) struct Words {
    title: UnifiedLabel,
    subtitle: UnifiedLabel,
    last: Option<(Key, Layout)>,
}
/// Everything the layout depends on. An alert draws every frame but rarely changes.
#[derive(PartialEq)]
struct Key {
    title: Text,
    subtitle: Option<Text>,
    width: f64,
    height: f64,
}
#[derive(PartialEq)]
struct Text {
    value: String,
    font: Font,
    largest: f64,
    spacing: f64,
}
/// One text at one size: distances from the top of its first line.
#[derive(Clone, Copy)]
struct Block {
    size: f64,
    line_height: f64,
    top: f64,
    bottom: f64,
    height: f64,
}
/// Tops of the two texts, and how high they may get before they are cut.
#[derive(Clone, Copy)]
struct Layout {
    title: (Block, f64, f64),
    subtitle: Option<(Block, f64, f64)>,
}
impl Text {
    fn new(label: &UnifiedLabel, draw: &dyn Draw) -> Self {
        let value = label.text.get();
        Self {
            font: draw.resolve_font(label.font, &value),
            value,
            largest: label.size,
            spacing: label.letter_spacing,
        }
    }
    /// `None` when a word would break. `lines` replaces the real number of lines.
    fn block(&self, draw: &dyn Draw, size: f64, width: f64, lines: Option<f64>) -> Option<Block> {
        let spacing = size * self.spacing;
        let lines = match lines {
            Some(lines) => lines,
            None => {
                let whole = self.value.split(whitespace).all(|word| {
                    f64::from(measure(draw, self.font, word, size, spacing).x) <= width
                });
                if !whole {
                    return None;
                }
                wrap(draw, self.font, &self.value, size, spacing, width)
                    .len()
                    .to_f64()?
            }
        };
        let (top, bottom) = ink(self.font, &self.value);
        let line_height = line_height(self.font, &self.value, LINE_HEIGHT);
        let line = size * draw.font_scale();
        let last = (lines - 1.0) * line_height * LINE_STEP * line;
        Some(Block {
            size,
            line_height,
            top: line * top,
            bottom: last + line * bottom,
            height: last + line,
        })
    }
    fn blocks<'a>(
        &'a self,
        draw: &'a dyn Draw,
        width: f64,
        least: f64,
    ) -> impl Iterator<Item = Block> + 'a {
        std::iter::successors(Some(self.largest), move |size| {
            (*size > least).then(|| (size - 1.0).max(least))
        })
        .filter_map(move |size| self.block(draw, size, width, None))
    }
}
impl Key {
    fn title_y(title: &Block) -> f64 {
        REST.max(GAP - title.top)
    }
    fn subtitle_y(title: &Block, subtitle: &Block) -> f64 {
        Self::title_y(title) + (title.height - 4.0).max(title.bottom + GAP - subtitle.top)
    }
    /// The largest title, then the largest explanation, whose letters all end above the numbers.
    fn solve(&self, draw: &dyn Draw) -> Layout {
        let limit = self.height - PANEL;
        let subtitles: Option<Vec<_>> = self.subtitle.as_ref().map(|text| {
            let least = (text.largest * LEAST_SUBTITLE).max(SMALLEST);
            text.blocks(draw, self.width, least).collect()
        });
        for title in self.title.blocks(draw, self.width, SMALLEST) {
            let y = Self::title_y(&title);
            if let Some(subtitles) = &subtitles {
                for subtitle in subtitles {
                    let below = Self::subtitle_y(&title, subtitle);
                    if below + subtitle.bottom <= limit {
                        return Layout {
                            title: (title, y, self.height),
                            subtitle: Some((*subtitle, below, self.height)),
                        };
                    }
                }
            } else if y + title.bottom <= limit {
                return Layout {
                    title: (title, y, self.height),
                    subtitle: None,
                };
            }
        }
        self.cut(draw, limit)
    }
    /// Text that is too long at every size: the labels end what does not fit with an ellipsis.
    fn cut(&self, draw: &dyn Draw, limit: f64) -> Layout {
        let lines = |text: &Text, room: f64| -> Block {
            let line = SMALLEST * draw.font_scale();
            let count = (1..)
                .map(f64::from)
                .take_while(|count| {
                    text.block(draw, SMALLEST, self.width, Some(*count))
                        .is_some_and(|block| {
                            block
                                .bottom
                                .max(count * block.line_height * LINE_STEP * line)
                                <= room
                        })
                })
                .last()
                .unwrap_or(1.0);
            let wrapped = wrap(
                draw,
                text.font,
                &text.value,
                SMALLEST,
                SMALLEST * text.spacing,
                self.width,
            );
            let count = wrapped.len().to_f64().map_or(count, |all| all.min(count));
            text.block(draw, SMALLEST, self.width, Some(count))
                .unwrap_or(Block {
                    size: SMALLEST,
                    line_height: LINE_HEIGHT,
                    top: 0.0,
                    bottom: line,
                    height: line,
                })
        };
        let room = |block: &Block| block.bottom.max(block.height) + 0.5;
        let Some(text) = &self.subtitle else {
            let title = lines(&self.title, limit - GAP);
            return Layout {
                title: (title, Self::title_y(&title), room(&title)),
                subtitle: None,
            };
        };
        let subtitle = lines(text, limit / 3.0);
        let title = lines(&self.title, limit - subtitle.bottom - GAP * 2.0);
        Layout {
            title: (title, Self::title_y(&title), room(&title)),
            subtitle: Some((
                subtitle,
                Self::subtitle_y(&title, &subtitle),
                room(&subtitle),
            )),
        }
    }
}
impl Words {
    pub fn new() -> Self {
        let mut title = UnifiedLabel::new("");
        title.size = 48.0;
        title.font = Font::Display;
        title.letter_spacing = -0.02;
        let mut subtitle = UnifiedLabel::new("");
        subtitle.size = 16.0;
        subtitle.font = Font::Regular;
        subtitle.letter_spacing = 0.025;
        Self {
            title,
            subtitle,
            last: None,
        }
    }
    pub fn draw(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        alert: &Alert,
        mut place: Place,
    ) -> Result<(), Error> {
        place.rect.width -= CORNER;
        let title = alert
            .text1
            .to_lowercase()
            .replace("calibrating: ", "calibrating:\n");
        let length = title.chars().count();
        let second = length <= 16;
        let mut size = if length <= 12 {
            60.0
        } else if length <= 16 {
            50.0
        } else {
            40.0
        };
        if place.icon {
            size -= 10.0;
        }
        let alignment = if place.right {
            Horizontal::Right
        } else {
            Horizontal::Left
        };
        self.title.text = title.into();
        self.title.size = size;
        self.title.horizontal = alignment;
        self.title.color = color(
            255,
            255,
            255,
            (255.0 * 0.9 * place.alpha)
                .to_u8()
                .ok_or(Error::Contract("invalid alert text opacity"))?,
        );
        let subtitle = alert.text2.to_lowercase();
        let shown = (second || alert.size != 1) && !subtitle.is_empty();
        if shown {
            self.subtitle.size = if subtitle.chars().count() > 24 {
                32.0
            } else if subtitle.chars().count() > 16 {
                36.0
            } else {
                40.0
            };
            self.subtitle.text = subtitle.into();
            self.subtitle.horizontal = alignment;
            self.subtitle.color = color(
                255,
                255,
                255,
                (255.0 * 0.65 * place.alpha)
                    .to_u8()
                    .ok_or(Error::Contract("invalid alert subtitle opacity"))?,
            );
        }
        let key = Key {
            title: Text::new(&self.title, draw),
            subtitle: shown.then(|| Text::new(&self.subtitle, draw)),
            width: f64::from(place.rect.width.trunc()),
            height: f64::from(place.rect.height),
        };
        let layout = match &self.last {
            Some((last, layout)) if *last == key => *layout,
            _ => {
                let layout = key.solve(draw);
                self.last = Some((key, layout));
                layout
            }
        };
        let mut show = |label: &mut UnifiedLabel, (block, y, height): (Block, f64, f64)| {
            label.size = block.size;
            label.line_height = block.line_height;
            label.set_rect(Rect {
                y: float(f64::from(place.rect.y) + y),
                height: float(height),
                ..place.rect
            });
            label.render(frame, draw)
        };
        show(&mut self.title, layout.title)?;
        if let Some(subtitle) = layout.subtitle {
            show(&mut self.subtitle, subtitle)?;
        }
        Ok(())
    }
}
