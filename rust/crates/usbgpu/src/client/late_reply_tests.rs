//! carrot's precompiled_runner with its python worker after the handover: a
//! reply later than 150 ms is absorbed (nothing published, worker kept); a
//! reply still missing at 450 ms falls back with the retryable timeout.
use super::{Client, Frame};
use crate::worker::{Info, Input, Metadata};
use std::{collections::BTreeMap, path::Path, process::Command, time::Instant};

const CAMERA: [u32; 2] = [1344, 760];

fn info() -> Info {
    let input = |name: &str, shape: &[usize]| Input {
        name: name.into(),
        shape: shape.to_vec(),
    };
    Info::new(
        Metadata {
            model_sha256: String::new(),
            checkpoint: "test".into(),
            inputs: vec![
                input("desire", &[8]),
                input("traffic_convention", &[1, 2]),
                input("action_t", &[1, 2]),
            ],
            output_count: 8,
            output_slices: BTreeMap::from([("plan".into(), [Some(0), Some(8), None])]),
        },
        CAMERA,
    )
    .unwrap()
}

/// Request n sleeps for the n-th entry of DELAYS seconds, then answers "1".
fn slow_worker(info: &Info, delays: &str) -> Command {
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            r#"truncate -s "$SIZE" "$2" && printf '%s\n' "$INFO" || exit 1
set -- $DELAYS
while c=$(dd bs=1 count=1 2>/dev/null) && [ -n "$c" ]; do
  if [ "$c" = r ]; then sleep "${1:-0}"; [ $# -gt 0 ] && shift; fi
  printf '1\n'
done"#,
            "slow-worker",
        ])
        .env("SIZE", info.size.to_string())
        .env("INFO", serde_json::to_string(info).unwrap())
        .env("DELAYS", delays);
    command
}

#[test]
fn a_python_worker_late_reply_is_absorbed_then_falls_back_at_450_ms() {
    let info = info();
    let mut client = Client::load_command(
        slow_worker(&info, "0 0 0.3 0 0.9"),
        Path::new("model"),
        CAMERA,
    )
    .expect("fake worker ready");
    client.python = true;
    client.enter_live();
    let image = vec![7u8; info.frame_size];
    let inputs = [0f32; 12];
    let run = |client: &mut Client| {
        let started = Instant::now();
        let result = client
            .run_when_ready(false, || Frame {
                main: &image,
                extra: &image,
                transforms: [[0.; 9]; 2],
                inputs: &inputs,
            })
            .map(|values| values.is_some());
        (result, started.elapsed().as_secs_f64())
    };
    // 1, 2: handover's first frame and a normal frame.
    assert!(matches!(run(&mut client), (Ok(true), _)));
    assert!(matches!(run(&mut client), (Ok(true), _)));
    // 3: 300 ms reply. Absorbed after 150 ms; the frame loop is not held 5 s.
    let (result, waited) = run(&mut client);
    assert!(matches!(result, Ok(false)), "{result:?}");
    assert!(waited < 0.25, "held the frame loop {waited:.3} s");
    // 4: the late reply is consumed within 450 ms, then a frame answers at once.
    let consumed = Instant::now();
    loop {
        let (result, waited) = run(&mut client);
        assert!(waited < 0.25, "{waited:.3} s");
        match result {
            Ok(true) => break,
            Ok(false) => assert!(consumed.elapsed().as_secs_f64() < 0.45),
            Err(error) => panic!("a 300 ms reply fell back: {error}"),
        }
    }
    // 5: no reply within 450 ms falls back with the retryable timeout.
    let mut failure = None;
    for _ in 0..4 {
        match run(&mut client) {
            (Ok(false), waited) => assert!(waited < 0.25, "{waited:.3} s"),
            (Err(error), _) => {
                failure = Some(error.to_string());
                break;
            }
            (Ok(true), _) => panic!("a 900 ms reply was published"),
        }
    }
    assert_eq!(
        failure.as_deref(),
        Some("precompiled eGPU worker timed out")
    );
}
