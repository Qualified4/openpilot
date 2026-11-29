//! The bytes a worker reads from the shared file at each 'r' must follow the
//! worker layout exactly, whatever buffers the client copies them through.
use super::{Client, Frame};
use crate::worker::{Info, Input, Metadata};
use std::{collections::BTreeMap, path::Path, process::Command};

const CAMERA: [u32; 2] = [1928, 1208];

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
                input("nav_map", &[1, 1, 256, 256]),
                input("navigation", &[1, 47]),
            ],
            output_count: 8,
            output_slices: BTreeMap::from([("plan".into(), [Some(0), Some(8), None])]),
        },
        CAMERA,
    )
    .unwrap()
}

/// Answers every 'r' and 'z' with "1\n" and keeps a copy of the shared file
/// as it was when each 'r' arrived.
fn fake_worker(info: &Info, dump: &Path) -> Command {
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            r#"truncate -s "$SIZE" "$2" && printf '%s\n' "$INFO" || exit 1
n=0
while c=$(dd bs=1 count=1 2>/dev/null) && [ -n "$c" ]; do
  if [ "$c" = r ]; then n=$((n+1)); cp "$2" "$DUMP.$n"; fi
  printf '1\n'
done"#,
            "fake-worker",
        ])
        .env("SIZE", info.size.to_string())
        .env("INFO", serde_json::to_string(info).unwrap())
        .env("DUMP", dump);
    command
}

fn pattern(seed: usize, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| ((i * 131 + seed * 17) % 251) as u8)
        .collect()
}

struct Expected<'a> {
    info: &'a Info,
    bytes: Vec<u8>,
}

impl<'a> Expected<'a> {
    fn new(info: &'a Info) -> Self {
        Self {
            info,
            bytes: vec![0; info.input_bytes],
        }
    }
    fn floats(&mut self, offset: usize, values: impl IntoIterator<Item = f32>) {
        for (index, value) in values.into_iter().enumerate() {
            let at = offset + index * 4;
            self.bytes[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
    }
    fn named(&mut self, name: &str, values: impl IntoIterator<Item = f32>) {
        self.floats(self.info.layout[name].offset, values);
    }
    fn frame(&mut self, main: &[u8], extra: &[u8], transforms: [[f32; 9]; 2], inputs: &[f32]) {
        self.floats(0, transforms.into_iter().flatten());
        self.named("desire", inputs[..8].iter().copied());
        self.named("traffic_convention", inputs[8..10].iter().copied());
        self.named("action_t", inputs[10..12].iter().copied());
        let size = self.info.frame_size;
        for (name, bytes) in [("img", main), ("big_img", extra)] {
            let offset = self.info.layout[name].offset;
            self.bytes[offset..offset + size].copy_from_slice(&bytes[..size]);
        }
    }
}

#[test]
fn shared_file_holds_exactly_the_worker_layout_at_each_request() {
    let info = info();
    let directory = tempfile::tempdir().unwrap();
    let dump = directory.path().join("request");
    let mut client = Client::load_command(fake_worker(&info, &dump), Path::new("model"), CAMERA)
        .expect("fake worker ready");
    let mut expected = Expected::new(&info);
    let mut requests = Vec::new();
    // Camera buffers are longer than the frame the worker reads (VisionIPC
    // padding); only the first frame_size bytes may reach the worker.
    let camera = |seed| pattern(seed, info.frame_size + 4096);
    let transforms = |seed: f32| {
        [[seed; 9], [seed + 0.5; 9]].map(|m| {
            let mut m = m;
            m.iter_mut().enumerate().for_each(|(i, v)| *v += i as f32);
            m
        })
    };
    let inputs = |seed: f32| (0..12).map(|i| seed + i as f32 * 0.25).collect::<Vec<_>>();
    let navigation = |seed: f32| std::array::from_fn::<f32, 47, _>(|i| seed - i as f32);
    let map = pattern(9, 256 * 256);

    // 1: navigation with a map.
    client.set_navigation(&navigation(1.0), Some(&map)).unwrap();
    let (main, extra) = (camera(1), camera(2));
    client
        .run(Frame {
            main: &main[..info.frame_size],
            extra: &extra[..info.frame_size],
            transforms: transforms(1.0),
            inputs: &inputs(1.0),
        })
        .unwrap();
    expected.named("navigation", navigation(1.0));
    expected.named("nav_map", map.iter().map(|v| f32::from(*v)));
    expected.frame(&main, &extra, transforms(1.0), &inputs(1.0));
    requests.push(expected.bytes.clone());

    // 2: new navigation, unchanged map stays in the shared input.
    client.set_navigation(&navigation(2.0), None).unwrap();
    let (main, extra) = (camera(3), camera(4));
    client
        .run(Frame {
            main: &main[..info.frame_size],
            extra: &extra[..info.frame_size],
            transforms: transforms(2.0),
            inputs: &inputs(2.0),
        })
        .unwrap();
    expected.named("navigation", navigation(2.0));
    expected.frame(&main, &extra, transforms(2.0), &inputs(2.0));
    requests.push(expected.bytes.clone());

    // 3: after a reset every input not given again is zero.
    client.reset().unwrap();
    let (main, extra) = (camera(5), camera(6));
    client
        .run(Frame {
            main: &main[..info.frame_size],
            extra: &extra[..info.frame_size],
            transforms: transforms(3.0),
            inputs: &inputs(3.0),
        })
        .unwrap();
    let mut after_reset = Expected::new(&info);
    after_reset.frame(&main, &extra, transforms(3.0), &inputs(3.0));
    requests.push(after_reset.bytes);

    drop(client);
    for (index, want) in requests.iter().enumerate() {
        let got = std::fs::read(format!("{}.{}", dump.display(), index + 1)).unwrap();
        assert_eq!(got.len(), info.size, "request {}", index + 1);
        assert!(
            got[..info.input_bytes] == want[..],
            "request {} input bytes differ",
            index + 1
        );
    }
}
