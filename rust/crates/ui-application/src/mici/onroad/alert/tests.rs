//! Every alert of the device's own table, drawn over the speed panel with the shipped font metrics.
use super::words::{Place, Words};
use crate::{
    mici::widgets::test_page::{repository, touch, with_frame, Line, Page},
    onroad::alert::Alert,
};
use openpilot_ui_framework::{
    draw::Draw,
    draw::TextDraw,
    geometry::{Point, Rect},
    multilang::Multilang,
    text::{Font, Measure},
};

type Values = &'static [(&'static str, &'static str)];
/// Alerts written while driving, with the longest values they really get: (title, sub, values,
/// size, status). `rust/crates/selfdrived/src/callbacks.rs` builds them.
const WRITTEN: &[(&str, &str, Values, u16, u16)] = &[
    (
        "WARNING: This branch is not tested",
        "ccnc-hda1-rust",
        &[],
        1,
        1,
    ),
    (
        "openpilot Unavailable",
        "Drive above {speed} to engage",
        &[("{speed}", "188 km/h")],
        2,
        0,
    ),
    (
        "Steer Assist Unavailable Below {speed}",
        "",
        &[("{speed}", "60 km/h")],
        1,
        1,
    ),
    (
        "Calibrating: 100%",
        "Drive Above {speed}",
        &[("{speed}", "24 km/h")],
        2,
        0,
    ),
    (
        "Recalibrating: 100%",
        "Drive Above {speed}",
        &[("{speed}", "24 km/h")],
        2,
        0,
    ),
    (
        "Recording Audio Feedback",
        "{seconds} seconds remaining. Press again to save early.",
        &[("{seconds}", "10")],
        2,
        0,
    ),
    (
        "NNFF Torque Controller not available",
        "Donate logs to Twilsonco to get it added!",
        &[],
        2,
        1,
    ),
    (
        "NNFF Torque Controller loaded",
        "HYUNDAI_SONATA_HEV_DN8",
        &[],
        2,
        1,
    ),
    (
        "Out of Storage",
        "{percent}% full",
        &[("{percent}", "100")],
        2,
        0,
    ),
    (
        "Posenet Speed Invalid",
        "Speed Error: {error:.1f} m/s",
        &[("{error:.1f}", "-12.3")],
        2,
        0,
    ),
    (
        "Process Not Running",
        "dmonitoringmodeld, ccnc-visiond",
        &[],
        2,
        0,
    ),
    (
        "Communication Issue Between Processes",
        "carState, radarState",
        &[],
        2,
        0,
    ),
    (
        "Camera Malfunction",
        "roadCamera, driverCamera, wideRoadCamera",
        &[],
        2,
        0,
    ),
    (
        "Calibration Invalid",
        "Remount Device (Pitch: {pitch:.1f}°, Yaw: {yaw:.1f}°)",
        &[("{pitch:.1f}", "-10.5"), ("{yaw:.1f}", "-10.5")],
        2,
        0,
    ),
    (
        "Steering misalignment detected",
        "Angle offset too high (Offset: {angle_offset:.1f}°)",
        &[("{angle_offset:.1f}", "-10.5")],
        2,
        0,
    ),
    (
        "Steer ratio mismatch",
        "Steering rack geometry may be off (Ratio: {steer_ratio:.1f})",
        &[("{steer_ratio:.1f}", "21.5")],
        2,
        0,
    ),
    (
        "Abnormal tire stiffness",
        "Check tires, pressure, or alignment (Factor: {stiffness_factor:.1f})",
        &[("{stiffness_factor:.1f}", "10.5")],
        2,
        0,
    ),
    (
        "paramsd Temporary Error",
        "openpilot Unavailable",
        &[],
        2,
        0,
    ),
    (
        "System Overheated",
        "{temperature:.0f} °C",
        &[("{temperature:.0f}", "105")],
        2,
        0,
    ),
    (
        "Low Memory",
        "{percent}% used",
        &[("{percent}", "100")],
        2,
        0,
    ),
    (
        "Driving Model Lagging",
        "{percent:.1f}% frames dropped",
        &[("{percent:.1f}", "100.0")],
        2,
        0,
    ),
    (
        "openpilot Unavailable",
        "Enable Adaptive Cruise to Engage",
        &[],
        2,
        0,
    ),
    (
        "openpilot Unavailable",
        "Enable Main Switch to Engage",
        &[],
        2,
        0,
    ),
    (
        "Joystick Mode",
        "Gas: {gas}%, Steer: {steer}%",
        &[("{gas}", "-100"), ("{steer}", "-100")],
        2,
        0,
    ),
    (
        "Driving Personality: {personality}",
        "",
        &[("{personality}", "Morerelaxed")],
        1,
        0,
    ),
    ("Unavailable Until Restart", "Too Distracted", &[], 2, 0),
    ("30 minutes Left", "Too Distracted", &[], 2, 0),
    (
        "Pay Attention to Engage",
        "openpilot Unavailable",
        &[],
        2,
        0,
    ),
    (
        "Invalid LKAS setting",
        "Switch to Traffic-Aware Cruise Control to engage",
        &[],
        2,
        0,
    ),
    (
        "Invalid LKAS setting",
        "Toggle stock LKAS on or off to engage",
        &[],
        2,
        0,
    ),
    (
        "CAN Error: Enable CameraSCC",
        "SCC detected on camera bus",
        &[],
        2,
        0,
    ),
    ("CAN Error: Check Connections!!", "", &[], 1, 0),
    // The alerts the UI itself falls back to when selfdrived is silent.
    ("openpilot Unavailable", "Waiting to start", &[], 2, 0),
    ("TAKE CONTROL IMMEDIATELY", "System Unresponsive", &[], 3, 2),
    ("System Unresponsive", "Reboot Device", &[], 3, 2),
];
/// The detail comes first on this device, so these titles are the variable part.
const DETAIL_FIRST: &[&str] = &[
    "openpilot Unavailable",
    "Posenet Speed Invalid",
    "Process Not Running",
    "Communication Issue Between Processes",
    "Steering misalignment detected",
    "Steer ratio mismatch",
    "Abnormal tire stiffness",
];

fn alerts(catalog: &Multilang) -> Vec<Alert> {
    let table =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../selfdrived/data/alerts.json");
    let table: serde_json::Value =
        serde_json::from_slice(&std::fs::read(table).expect("alert table")).expect("alert table");
    let tr = |text: &str| -> String {
        if text.is_empty() {
            String::new()
        } else {
            catalog.tr(text).into()
        }
    };
    let mut alerts = Vec::new();
    for event in table["mici"].as_array().expect("mici events") {
        for entry in event["definitions"].as_array().expect("definitions") {
            let definition = &entry["definition"];
            let kind = format!(
                "{}/{}",
                event["name"].as_str().expect("name"),
                entry["category"].as_str().expect("category")
            );
            if let Some(alert) = definition.get("alert") {
                let number = |key: &str| alert[key].as_u64().expect("number") as u16;
                alerts.push(Alert {
                    text1: tr(alert["alert_text_1"].as_str().expect("title")),
                    text2: tr(alert["alert_text_2"].as_str().unwrap_or_default()),
                    size: number("alert_size"),
                    status: number("alert_status"),
                    alert_type: kind,
                    ..Alert::default()
                });
            } else if let Some(text) = definition["callback"]["text"].as_str() {
                // A soft disable: first the notice, then the same reason as a critical alert.
                for (title, status) in [
                    ("TAKE CONTROL IMMEDIATELY", 2),
                    ("openpilot will disengage", 1),
                ] {
                    alerts.push(Alert {
                        text1: tr(title),
                        text2: tr(text),
                        size: 3,
                        status,
                        alert_type: kind.clone(),
                        ..Alert::default()
                    });
                }
            }
        }
    }
    for (title, sub, values, size, status) in WRITTEN {
        let fill = |text: &str| {
            values
                .iter()
                .fold(tr(text), |text, (key, value)| text.replace(key, value))
        };
        let (mut text1, mut text2) = (fill(title), fill(sub));
        if DETAIL_FIRST.contains(title) && !matches!(*sub, "Waiting to start") {
            std::mem::swap(&mut text1, &mut text2);
        }
        alerts.push(Alert {
            text1,
            text2,
            size: *size,
            status: *status,
            ..Alert::default()
        });
    }
    alerts.retain(|alert| alert.size > 0 && !alert.text1.is_empty());
    alerts.sort_by(|a, b| {
        (&a.text1, &a.text2, a.size, a.status).cmp(&(&b.text1, &b.text2, b.size, b.status))
    });
    alerts.dedup_by(|a, b| {
        (&a.text1, &a.text2, a.size, a.status) == (&b.text1, &b.text2, b.size, b.status)
    });
    alerts
}
fn place(alert: &Alert) -> Place {
    let left = match alert.alert_type.split('/').next() {
        Some("preLaneChangeLeft" | "preLaneChangeRight" | "laneChange") => 106.0,
        Some("laneChangeBlocked") => 142.0,
        _ => 18.0,
    };
    let icon = left > 18.0;
    Place {
        rect: Rect {
            x: left,
            y: 0.0,
            width: 476.0 - 18.0 - if icon { left } else { 0.0 },
            height: 240.0,
        },
        icon,
        right: icon,
        alpha: 1.0,
    }
}
/// The numbers `hud::renderer::panel` draws: speed, set speed, the target of an active slowdown,
/// following gap and gear, each as wide as it gets.
fn numbers(page: &mut Page) -> Vec<Line> {
    page.lines.clear();
    let (x, y, width, height) = (10.0, 115.0, 307.0, 115.0);
    for (text, size, centre, top) in [
        ("188", 80.0, None, 121.0),
        ("188", 40.0, Some(x + width * 0.76), 129.0),
        ("188", 40.0, Some(x + width * 0.90 + 50.0), 120.0),
        ("4", 28.0, Some(x + width * 0.90), y + height * 0.82 - 16.0),
        ("D", 44.0, Some(x + width + 34.0), y + height * 0.50),
    ] {
        let size: f32 = size * 1.16;
        let wide = page.measure(Font::Display, text, size, 0.0).x;
        let position = Point {
            x: centre.map_or(28.0, |centre| centre - wide * 0.5),
            y: top,
        };
        page.text(TextDraw {
            font: Font::Display,
            text,
            position,
            size,
            spacing: 0.0,
            color: 0,
        })
        .expect("number");
    }
    std::mem::take(&mut page.lines)
}
fn draw(words: &mut Words, page: &mut Page, alert: &Alert) {
    page.lines.clear();
    with_frame(|frame| words.draw(frame, page, alert, place(alert))).expect("draw");
}
fn faults(alert: &Alert, lines: &[Line], numbers: &[Line]) -> Vec<&'static str> {
    let words = |text: &str| -> Vec<String> {
        text.to_lowercase()
            .split_whitespace()
            .map(Into::into)
            .collect()
    };
    let shown: Vec<_> = lines.iter().flat_map(|line| words(&line.text)).collect();
    let mut expected = words(&alert.text1);
    // A one-line alert with a long title has never shown its second text.
    if alert.size != 1 || alert.text1.chars().count() <= 16 {
        expected.extend(words(&alert.text2));
    }
    let area = place(alert).rect;
    let mut faults = Vec::new();
    if shown != expected {
        faults.push("broken or cut word");
    }
    if lines.windows(2).any(|pair| touch(&pair[0], &pair[1])) {
        faults.push("lines touch");
    }
    if lines.iter().any(|line| {
        line.top < 0.0 || line.left < area.x - 0.5 || line.right > area.x + area.width - 11.5
    }) {
        faults.push("outside the screen");
    }
    let meets = |a: &Rect, b: &Rect| {
        a.x < b.x + b.width && b.x < a.x + a.width && a.y < b.y + b.height && b.y < a.y + a.height
    };
    if lines.iter().flat_map(|line| &line.letters).any(|letter| {
        numbers
            .iter()
            .flat_map(|line| &line.letters)
            .any(|number| meets(letter, number))
    }) {
        faults.push("over a number");
    }
    // The pointer above the set speed, in `images/speed_bg.png`.
    let pointer = Rect {
        x: 207.0,
        y: 115.0,
        width: 71.0,
        height: 16.0,
    };
    if lines
        .iter()
        .flat_map(|line| &line.letters)
        .any(|letter| meets(letter, &pointer))
    {
        faults.push("over the pointer");
    }
    faults
}

#[test]
fn every_alert_is_whole_and_clear_of_the_speed_panel() {
    let (mut bad, mut count) = (Vec::new(), 0);
    for korean in [false, true] {
        let catalog = Multilang::new(&repository("ui/translations"), korean.then_some("ko"))
            .expect("translations");
        let mut page = Page::new(korean);
        let numbers = numbers(&mut page);
        let mut words = Words::new();
        for alert in alerts(&catalog) {
            draw(&mut words, &mut page, &alert);
            count += 1;
            let sizes: Vec<_> = page
                .lines
                .iter()
                .map(|line| format!("{}@{:.0}", line.text, line.size))
                .collect();
            let found = faults(&alert, &page.lines, &numbers);
            println!(
                "ALERT\t{}\t{}\t{:?}\t{:?}\t{}\t{found:?}",
                if korean { "ko" } else { "en" },
                alert.status,
                alert.text1,
                alert.text2,
                sizes.join(" / ")
            );
            if !found.is_empty() {
                bad.push(format!("ko={korean} {found:?} {sizes:?}"));
            }
        }
    }
    assert!(
        bad.is_empty(),
        "{} of {count} bad alerts:\n{}",
        bad.len(),
        bad.join("\n")
    );
}

fn critical(title: &str, sub: &str) -> Alert {
    Alert {
        text1: title.into(),
        text2: sub.into(),
        size: 3,
        status: 2,
        ..Alert::default()
    }
}
#[test]
fn an_unchanged_alert_is_not_measured_again() {
    let mut page = Page::new(true);
    let mut words = Words::new();
    let alert = critical("즉시 수동 조작하세요", "컨트롤 불일치");
    draw(&mut words, &mut page, &alert);
    let first = page.measured.replace(0);
    draw(&mut words, &mut page, &alert);
    // What is left is one measurement per drawn line by the page itself.
    assert_eq!(page.measured.replace(0), page.lines.len());
    assert!(first < 2000, "{first} measurements for a new alert");
    draw(&mut words, &mut page, &critical("브레이크!", "추돌 위험"));
    assert!(page.measured.get() > page.lines.len());
}
/// Several long service names cannot fit at any size. They are cut, but cover nothing.
#[test]
fn text_that_never_fits_is_cut_without_covering_anything() {
    let services =
        "driverMonitoringState, driverCameraState, wideRoadCameraState, longitudinalPlan";
    for korean in [false, true] {
        let mut page = Page::new(korean);
        let numbers = numbers(&mut page);
        for alert in [
            critical(services, "프로세스 간 통신 문제"),
            critical("TAKE CONTROL IMMEDIATELY", &services.repeat(3)),
            critical(&services.repeat(3), ""),
        ] {
            draw(&mut Words::new(), &mut page, &alert);
            let found = faults(&alert, &page.lines, &numbers);
            let shown: Vec<_> = page.lines.iter().map(|line| &line.text).collect();
            println!("CUT {shown:?}");
            assert!(
                found.is_empty() || found == ["broken or cut word"],
                "{found:?} {shown:?}"
            );
        }
    }
}
