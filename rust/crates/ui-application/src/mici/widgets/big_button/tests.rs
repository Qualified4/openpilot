//! Every big button of the mici settings, drawn with the metrics of the shipped font atlases.
use super::*;
use crate::mici::widgets::test_page::{repository, touch, with_frame, Line, Page};
use openpilot_ui_framework::multilang::Multilang;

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
    page.lines.clear();
    with_frame(|frame| button.draw_content(frame, page, 0.0)).expect("draw");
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
