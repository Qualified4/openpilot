use super::*;

const WIDTH: i32 = 64;
const HEIGHT: i32 = 32;
const FPS: i32 = 20;
const PICTURE_BYTES: usize = 64 * 32 * 4;

fn encoding(timing: Timing, capacity: usize) -> Encoding {
    Encoding {
        width: WIDTH,
        height: HEIGHT,
        fps: FPS,
        timing,
        quality: 23,
        bitrate: String::new(),
        preset: "ultrafast",
        capacity,
    }
}

fn shade(value: u8) -> Vec<u8> {
    [value, value, value, 255].repeat(PICTURE_BYTES / 4)
}

/// The shade on screen at every tick of a steady `FPS` player.
fn played(path: &Path) -> Vec<u8> {
    let output = Command::new("ffmpeg")
        .args(["-v", "error", "-i"])
        .arg(path)
        .args(["-r", &FPS.to_string(), "-f", "rawvideo", "-pix_fmt", "rgba"])
        .arg("pipe:1")
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    output
        .stdout
        .chunks_exact(PICTURE_BYTES)
        .map(|picture| picture[PICTURE_BYTES / 2])
        .collect()
}

#[test]
fn pictures_play_at_the_time_they_were_drawn() {
    let directory = tempfile::tempdir().unwrap();
    let output = directory.path().join("screen.mp4");
    // Regular pictures, a slow second, and an encoder that was busy for two.
    let drawn = [
        (0, 40),
        (150, 70),
        (1150, 100),
        (1300, 130),
        (3300, 160),
        (3450, 190),
    ];
    let mut recorder = Recorder::start(&encoding(Timing::Drawn, 8), &output).unwrap();
    for (milliseconds, value) in drawn {
        recorder
            .submit(shade(value), 5000.0 + f64::from(milliseconds) / 1000.0)
            .unwrap();
    }
    // Close at once: pictures already accepted must still reach this file.
    recorder.close().unwrap();
    assert_eq!((recorder.accepted, recorder.dropped), (6, 0));

    let shades = played(&output);
    assert!((68..=72).contains(&shades.len()), "{} ticks", shades.len());
    for (milliseconds, value) in drawn {
        let shown = shades[usize::try_from(milliseconds * FPS / 1000).unwrap()];
        assert!(
            shown.abs_diff(value) <= 4,
            "{milliseconds} ms: {shown}, not {value}"
        );
    }
}

#[test]
fn a_full_queue_drops_pictures_without_shortening_the_recording() {
    let directory = tempfile::tempdir().unwrap();
    let output = directory.path().join("screen.mp4");
    let mut recorder = Recorder::start(&encoding(Timing::Drawn, 2), &output).unwrap();
    // Hold the encoder still so that the pipe and then the queue fill up.
    let encoder = rustix::process::Pid::from_child(&recorder.child);
    rustix::process::kill_process(encoder, rustix::process::Signal::STOP).unwrap();
    for index in 0..100_u8 {
        recorder.submit(shade(60), f64::from(index) * 0.05).unwrap();
    }
    // Two queued, one being written, and what fits in a 64 KiB pipe.
    assert!(recorder.accepted <= 2 + 1 + 8, "{}", recorder.accepted);
    rustix::process::kill_process(encoder, rustix::process::Signal::CONT).unwrap();
    while !recorder.can_accept() {
        std::thread::sleep(Duration::from_millis(5));
    }
    recorder.submit(shade(200), 6.0).unwrap();
    recorder.close().unwrap();
    assert_eq!(recorder.accepted + recorder.dropped, 101);

    let shades = played(&output);
    assert!(
        (119..=123).contains(&shades.len()),
        "{} ticks",
        shades.len()
    );
    assert!(shades[110].abs_diff(60) <= 4);
    assert!(shades[120].abs_diff(200) <= 4);
}

#[test]
fn a_fixed_rate_recording_ignores_drawing_times() {
    let directory = tempfile::tempdir().unwrap();
    let output = directory.path().join("clip.mp4");
    let timing = Timing::Fixed {
        capture_every: 1,
        speed: 1,
    };
    let mut recorder = Recorder::start(&encoding(timing, 60), &output).unwrap();
    for index in 0..20_u8 {
        recorder.submit(shade(90), f64::from(index) * 3.0).unwrap();
    }
    recorder.close().unwrap();
    assert_eq!(played(&output).len(), 20);
}
