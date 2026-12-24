//! Every big button of the mici settings, drawn with the metrics of the shipped font atlases.
use super::*;
use openpilot_ui_framework::{
    draw::TextDraw, geometry::MouseEvent, keys::KeyboardInput, multilang::Multilang, text::Measure,
    widget::NavigationQueue,
};
use std::{cell::Cell, collections::HashMap, path::PathBuf};

fn repository(path: &str) -> PathBuf {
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
struct Line {
    letters: Vec<Rect>,
    text: String,
    size: f32,
    left: f32,
    right: f32,
    top: f32,
    bottom: f32,
}
/// Records text and measures it as the renderer does. A Korean UI uses the display font everywhere.
struct Page {
    korean: bool,
    bold: Atlas,
    regular: Atlas,
    display: Atlas,
    lines: Vec<Line>,
    measured: Cell<usize>,
}
impl Page {
    fn new(korean: bool) -> Self {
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
            _ if self.korean => &self.display,
            Font::Bold => &self.bold,
            Font::Regular => &self.regular,
            other => panic!("unexpected button font {other:?}"),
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
    fn measure(&self, font: Font, text: &str, size: f32, _: f32) -> Point {
        self.measured.set(self.measured.get() + 1);
        let atlas = self.atlas(font);
        let advance: f32 = text.chars().map(|c| atlas.glyph(c).advance).sum();
        Point {
            x: advance * size / atlas.size,
            y: size,
        }
    }
}
impl Draw for Page {
    fn font_scale(&self) -> f64 {
        1.16
    }
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        let width = self.measure(text.font, text.text, text.size, 0.0).x;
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
            cursor += glyph.advance * scale;
        }
        let line = Line {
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

#[derive(Clone, Copy, PartialEq)]
enum Shape {
    Button,
    /// A button without a picture.
    Plain,
    /// Settings menu and pairing buttons, which ask for 64.
    Menu,
    Toggle,
    Multiple,
}
/// (title, values, shape, title and values go through the translations)
type Entry = (&'static str, &'static [&'static str], Shape, bool);
const NONE: &[&str] = &[""];
/// Wi-Fi network cards scroll one line and circle buttons have no text, so neither is here.
const BUTTONS: &[Entry] = &[
    ("toggles", NONE, Shape::Menu, false),
    ("network", NONE, Shape::Menu, false),
    ("device", NONE, Shape::Menu, false),
    ("firehose", NONE, Shape::Menu, false),
    ("eGPU", NONE, Shape::Menu, false),
    ("developer", NONE, Shape::Menu, false),
    ("pair", &["connect.comma.ai"], Shape::Menu, false),
    (
        "paired",
        &["subscribed", "upgrade to prime"],
        Shape::Menu,
        false,
    ),
    (
        "driving personality",
        &["aggressive", "standard", "relaxed", "moreRelaxed"],
        Shape::Multiple,
        false,
    ),
    ("experimental mode", NONE, Shape::Toggle, false),
    ("use metric units", NONE, Shape::Toggle, false),
    ("lane departure warnings", NONE, Shape::Toggle, false),
    ("always-on driver monitor", NONE, Shape::Toggle, false),
    ("record & upload driver camera", NONE, Shape::Toggle, false),
    ("record & upload mic audio", NONE, Shape::Toggle, false),
    ("enable openpilot", NONE, Shape::Toggle, false),
    ("update openpilot", NONE, Shape::Button, true),
    (
        "",
        &[
            "Download",
            "Reboot and Update",
            "ready on restart",
            "updater failed to respond",
            "failed to update",
            "up to date",
            "checking...",
            "downloading...",
            "finalizing update...",
        ],
        Shape::Button,
        true,
    ),
    ("", &["Scanning Wi-Fi networks..."], Shape::Plain, true),
    ("review\ntraining guide", NONE, Shape::Button, false),
    ("driver\ncamera preview", NONE, Shape::Button, false),
    ("terms &\nconditions", NONE, Shape::Button, false),
    ("regulatory info", NONE, Shape::Button, false),
    ("reset calibration", NONE, Shape::Button, false),
    ("uninstall openpilot", NONE, Shape::Button, false),
    (
        "check connection",
        &[
            "",
            "checking...",
            "no errors",
            "USB not connected",
            "USB link 480 Mbps",
            "firmware mismatch",
            "12V off (7999 mV)",
            "12V / PCIe not ready",
            "USB link errors",
            "GPU incompatible",
            "GPU check timed out",
            "USB disconnected during GPU check",
            "eGPU power fault (12000 mV, 10000 mA)",
        ],
        Shape::Button,
        false,
    ),
    ("compile model", &["keep ignition on"], Shape::Button, false),
    ("joystick debug mode", NONE, Shape::Toggle, false),
    ("longitudinal maneuver mode", NONE, Shape::Toggle, false),
    ("alpha longitudinal", NONE, Shape::Toggle, false),
    ("ui debug mode", NONE, Shape::Toggle, false),
    (
        "SSH keys",
        &["Not set", "Loading...", "commaai"],
        Shape::Button,
        false,
    ),
    (
        "Wi-Fi Network Metered",
        &["default", "metered", "unmetered"],
        Shape::Multiple,
        true,
    ),
    ("Enable Tethering", NONE, Shape::Toggle, true),
    ("Tethering Password", NONE, Shape::Button, true),
    ("Enable Roaming", NONE, Shape::Toggle, true),
    ("APN Setting", &["EDIT"], Shape::Button, true),
    ("Cellular Metered", NONE, Shape::Toggle, true),
];

/// Size of the picture in the top right corner, from the code that builds each button.
fn icon(title: &str) -> Option<(f32, f32)> {
    Some(match title {
        "toggles" => (64.0, 64.0),
        "network" | "eGPU" | "check connection" => (76.0, 56.0),
        "device" => (72.0, 58.0),
        "firehose" => (52.0, 62.0),
        "developer" => (64.0, 60.0),
        "pair" | "paired" => (33.0, 60.0),
        "SSH keys" => (56.0, 64.0),
        "reset calibration" => (122.0, 64.0),
        "Tethering Password" | "테더링 비밀번호" => (64.0, 54.0),
        "" | "update openpilot" | "openpilot 업데이트" => (64.0, 75.0),
        "compile model" => (64.0, 70.0),
        "review\ntraining guide"
        | "driver\ncamera preview"
        | "terms &\nconditions"
        | "regulatory info"
        | "uninstall openpilot" => (64.0, 64.0),
        _ => return None,
    })
}
fn button(title: &str, value: &str, shape: Shape) -> BigButton {
    let texture = |_: &str, size: (i32, i32)| {
        Ok(Texture {
            id: 1,
            width: size.0 as f32,
            height: size.1 as f32,
        })
    };
    let mut button = BigButton::new(title, texture).expect("button");
    button.value = value.into();
    button.icon = icon(title).map(|(width, height)| Texture {
        id: 1,
        width,
        height,
    });
    match shape {
        Shape::Button => {}
        Shape::Plain => button.icon = None,
        Shape::Menu => button.font_size = Some(64.0),
        Shape::Toggle => button.kind = Kind::Toggle(false),
        Shape::Multiple => {
            button.kind = Kind::Multiple {
                checked: false,
                options: vec![value.into(); 4],
            }
        }
    }
    button
}
fn draw(button: &mut BigButton, page: &mut Page) {
    let (keyboard, navigation) = (KeyboardInput::default(), NavigationQueue::default());
    page.lines.clear();
    let frame = Frame {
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
    };
    button.draw_content(&frame, page, 0.0).expect("draw");
}
/// Inter's "g" and "f" meet exactly at its own spacing, so only a real overlap counts.
fn touch(above: &Line, below: &Line) -> bool {
    above.letters.iter().any(|a| {
        below
            .letters
            .iter()
            .any(|b| a.x <= b.x + b.width && b.x <= a.x + a.width && b.y + 0.01 < a.y + a.height)
    })
}
/// What is wrong with a drawn button, or nothing.
fn faults(title: &str, value: &str, button: &BigButton, lines: &[Line]) -> Vec<&'static str> {
    let words = |text: &str| -> Vec<String> { text.split_whitespace().map(Into::into).collect() };
    let title_words = words(title);
    let mut count = 0;
    let split = lines
        .iter()
        .position(|line| {
            let done = count >= title_words.len();
            count += words(&line.text).len();
            done
        })
        .unwrap_or(lines.len());
    let (above, below) = lines.split_at(split);
    let drawn = |lines: &[Line]| -> Vec<String> {
        lines.iter().flat_map(|line| words(&line.text)).collect()
    };
    let mut faults = Vec::new();
    if drawn(above) != title_words || drawn(below) != words(value) {
        faults.push("broken or cut word");
    }
    let bottom = above
        .iter()
        .map(|line| line.bottom)
        .fold(f32::MIN, f32::max);
    if below.iter().any(|line| line.top < bottom) {
        faults.push("title over value");
    }
    let rect = button.state.rect;
    let picture = button
        .icon
        .map(|icon| (rect.width - 30.0 - icon.width, 30.0 + icon.height))
        .or(matches!(button.kind, Kind::Toggle(_)).then_some((344.0, 40.0)));
    if picture.is_some_and(|(left, bottom)| {
        lines
            .iter()
            .any(|line| line.right > left - 2.9 && line.top < bottom)
    }) {
        faults.push("text over icon");
    }
    if [above, below]
        .iter()
        .any(|text| text.windows(2).any(|pair| touch(&pair[0], &pair[1])))
    {
        faults.push("lines touch");
    }
    let right = rect.x + 40.0 + button.width_hint() as f32;
    if lines.iter().any(|line| {
        line.left < rect.x || line.right > right || line.top < 0.0 || line.bottom > rect.height
    }) {
        faults.push("outside the button");
    }
    faults
}

#[test]
fn every_settings_button_shows_its_whole_title_and_value() {
    let mut bad = Vec::new();
    for korean in [false, true] {
        let catalog = Multilang::new(&repository("ui/translations"), korean.then_some("ko"))
            .expect("translations");
        let mut page = Page::new(korean);
        for (title, values, shape, translated) in BUTTONS {
            for value in *values {
                let tr = |text: &str| -> String {
                    if *translated && !text.is_empty() {
                        catalog.tr(text).into()
                    } else {
                        text.into()
                    }
                };
                let (title, value) = (tr(title), tr(value));
                let mut button = button(&title, &value, *shape);
                draw(&mut button, &mut page);
                let sizes: Vec<_> = page
                    .lines
                    .iter()
                    .map(|line| format!("{}@{:.0}", line.text, line.size))
                    .collect();
                let found = faults(&title, &value, &button, &page.lines);
                println!(
                    "ROW\t{}\t{title:?}\t{value:?}\t{}\t{found:?}",
                    if korean { "ko" } else { "en" },
                    sizes.join(" / ")
                );
                if !found.is_empty() {
                    bad.push(format!(
                        "ko={korean} {title:?} {value:?}: {found:?} {sizes:?}"
                    ));
                }
            }
        }
    }
    assert!(
        bad.is_empty(),
        "{} bad buttons:\n{}",
        bad.len(),
        bad.join("\n")
    );
}

/// The font files did not change, so a button that was fine keeps the size it always had.
#[test]
fn text_that_fits_keeps_its_size() {
    for (title, value, shape, title_size) in [
        ("toggles", "", Shape::Menu, 64.0),
        ("pair", "connect.comma.ai", Shape::Menu, 64.0),
        ("driving personality", "aggressive", Shape::Multiple, 42.0),
        ("check connection", "checking...", Shape::Button, 48.0),
        ("experimental mode", "", Shape::Toggle, 48.0),
    ] {
        let mut page = Page::new(false);
        draw(&mut button(title, value, shape), &mut page);
        assert_eq!(page.lines[0].size.round(), title_size, "{title}");
        if !value.is_empty() {
            assert_eq!(
                page.lines.last().expect("value").size.round(),
                36.0,
                "{value}"
            );
        }
    }
}
#[test]
fn sizes_are_worked_out_again_only_when_the_text_changes() {
    let mut page = Page::new(true);
    let mut button = button("check connection", "checking...", Shape::Button);
    draw(&mut button, &mut page);
    let first = page.measured.replace(0);
    draw(&mut button, &mut page);
    let second = page.measured.replace(0);
    // What is left is one measurement per drawn line by the recorder itself.
    assert_eq!(second, page.lines.len());
    assert!(first > second);
    button.value = "firmware mismatch".into();
    draw(&mut button, &mut page);
    assert!(page.measured.get() > page.lines.len());
    assert!(faults(
        "check connection",
        "firmware mismatch",
        &button,
        &page.lines
    )
    .is_empty());
}
/// A word too long for the smallest size is broken, but it still stays inside the button.
#[test]
fn a_word_that_never_fits_is_broken_without_covering_the_title() {
    for korean in [false, true] {
        let mut page = Page::new(korean);
        // GitHub allows 39 characters.
        let user = "abcdefghijklmnopqrstuvwxyz0123456789abc".to_owned();
        let mut button = button("SSH keys", &user, Shape::Button);
        draw(&mut button, &mut page);
        let value: String = page.lines[1..]
            .iter()
            .map(|line| line.text.as_str())
            .collect();
        assert_eq!(
            (page.lines[0].text.as_str(), value),
            ("SSH keys", user.clone())
        );
        let found = faults("SSH keys", &user, &button, &page.lines);
        assert_eq!(found, ["broken or cut word"]);
    }
}
