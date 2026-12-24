//! Draws text with the metrics of the shipped font atlases and remembers where every letter went.
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, TextDraw},
    geometry::{MouseEvent, Point, Rect},
    keys::KeyboardInput,
    text::{Font, Measure},
    widget::{Frame, NavigationQueue},
    Error,
};
use std::{cell::Cell, collections::HashMap, path::PathBuf};

pub(crate) fn repository(path: &str) -> PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive")
        .join(path)
}
struct Glyph {
    left: f32,
    right: f32,
    top: f32,
    bottom: f32,
    advance: f32,
}
struct Atlas {
    size: f32,
    glyphs: HashMap<u32, Glyph>,
}
impl Atlas {
    fn load(name: &str) -> Self {
        let text = std::fs::read_to_string(repository(&format!("assets/fonts/{name}.fnt")))
            .expect("font atlas");
        let field = |line: &str, key: &str| -> f32 {
            line.split_whitespace()
                .find_map(|token| token.strip_prefix(key)?.strip_prefix('='))
                .and_then(|value| value.parse().ok())
                .unwrap_or_else(|| panic!("{name}: {key}"))
        };
        let glyphs = text
            .lines()
            .filter(|line| line.starts_with("char "))
            .map(|line| {
                let (left, top) = (field(line, "xoffset"), field(line, "yoffset"));
                let glyph = Glyph {
                    left,
                    right: left + field(line, "width"),
                    top,
                    bottom: top + field(line, "height"),
                    advance: field(line, "xadvance"),
                };
                (field(line, "id") as u32, glyph)
            })
            .collect();
        Self {
            size: field(text.lines().next().expect("info line"), "size").abs(),
            glyphs,
        }
    }
    fn glyph(&self, c: char) -> &Glyph {
        self.glyphs
            .get(&u32::from(c))
            .unwrap_or_else(|| &self.glyphs[&u32::from('?')])
    }
}
/// Boxes around the visible part of each letter.
pub(crate) struct Line {
    pub display: bool,
    pub letters: Vec<Rect>,
    pub text: String,
    pub size: f32,
    pub left: f32,
    pub right: f32,
    pub top: f32,
    pub bottom: f32,
}
/// Records text and measures it as the renderer does. A Korean UI uses the display font everywhere.
pub(crate) struct Page {
    korean: bool,
    bold: Atlas,
    regular: Atlas,
    display: Atlas,
    pub lines: Vec<Line>,
    pub measured: Cell<usize>,
}
impl Page {
    pub(crate) fn new(korean: bool) -> Self {
        Self {
            korean,
            bold: Atlas::load("Inter-Bold"),
            regular: Atlas::load("Inter-Regular"),
            display: Atlas::load("KaiGenGothicKR-Bold"),
            lines: Vec::new(),
            measured: Cell::new(0),
        }
    }
    fn atlas(&self, font: Font) -> &Atlas {
        match font {
            Font::Display => &self.display,
            _ if self.korean => &self.display,
            Font::Bold => &self.bold,
            Font::Regular => &self.regular,
            other => panic!("unexpected font {other:?}"),
        }
    }
}
impl Measure for Page {
    fn resolve_font(&self, font: Font, _: &str) -> Font {
        if self.korean {
            Font::Display
        } else {
            font
        }
    }
    fn measure(&self, font: Font, text: &str, size: f32, spacing: f32) -> Point {
        self.measured.set(self.measured.get() + 1);
        let atlas = self.atlas(font);
        let advance: f32 = text.chars().map(|c| atlas.glyph(c).advance).sum();
        let gaps = text.chars().count().saturating_sub(1) as f32;
        Point {
            x: advance * size / atlas.size + gaps * spacing,
            y: size,
        }
    }
}
impl Draw for Page {
    fn font_scale(&self) -> f64 {
        1.16
    }
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        let width = self
            .measure(text.font, text.text, text.size, text.spacing)
            .x;
        let atlas = self.atlas(text.font);
        let scale = text.size / atlas.size;
        let ink = |pick: fn(&Glyph) -> f32, best: fn(f32, f32) -> f32| {
            text.text
                .chars()
                .filter(|c| *c != ' ')
                .map(|c| pick(atlas.glyph(c)) * scale)
                .reduce(best)
                .expect("empty line drawn")
        };
        let mut cursor = text.position.x;
        let mut letters = Vec::new();
        for c in text.text.chars() {
            let glyph = atlas.glyph(c);
            if c != ' ' {
                letters.push(Rect {
                    x: cursor + glyph.left * scale,
                    y: text.position.y + glyph.top * scale,
                    width: (glyph.right - glyph.left) * scale,
                    height: (glyph.bottom - glyph.top) * scale,
                });
            }
            cursor += glyph.advance * scale + text.spacing;
        }
        let line = Line {
            display: self.korean || text.font == Font::Display,
            letters,
            text: text.text.into(),
            size: text.size / 1.16,
            left: text.position.x,
            right: text.position.x + width,
            top: text.position.y + ink(|glyph| glyph.top, f32::min),
            bottom: text.position.y + ink(|glyph| glyph.bottom, f32::max),
        };
        self.lines.push(line);
        Ok(())
    }
    fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
        Ok(())
    }
    fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        Ok(())
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        Ok(())
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        Ok(())
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
        Ok(())
    }
}

pub(crate) fn with_frame<R>(run: impl FnOnce(&Frame<'_>) -> R) -> R {
    let (keyboard, navigation) = (KeyboardInput::default(), NavigationQueue::default());
    run(&Frame {
        index: 0,
        now: 0.0,
        monotonic: 0.0,
        keyboard: &keyboard,
        navigation: &navigation,
        dt: 0.05,
        target_fps: 20.0,
        awake: true,
        events: &[],
        last_event: MouseEvent::default(),
        cursor: Point::default(),
        wheel: 0.0,
        show_touches: false,
    })
}
/// Inter's "g" and "f" meet exactly at its own spacing, so only a real overlap counts there. Two
/// lines of the display font must leave a whole pixel.
pub(crate) fn touch(above: &Line, below: &Line) -> bool {
    let gap = if above.display && below.display {
        1.0
    } else {
        -0.01
    };
    above.letters.iter().any(|a| {
        below
            .letters
            .iter()
            .any(|b| a.x <= b.x + b.width && b.x <= a.x + a.width && b.y < a.y + a.height + gap)
    })
}
