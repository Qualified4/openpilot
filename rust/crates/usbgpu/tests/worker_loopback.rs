//! Exercise the real Unix worker loop independently from USB, firmware and ORT.
use openpilot_usbgpu::{
    worker::{serve, Info, Input, Metadata, Runtime},
    Error,
};
use std::{collections::BTreeMap, os::unix::fs::FileExt};

struct Loopback(f32);

impl Runtime for Loopback {
    fn prepare(&mut self, _: &[u8], _: &Info, _: &mut [u8]) -> Result<bool, Error> {
        Ok(false)
    }

    fn run(&mut self, packed: &[u8], info: &Info, output: &mut [u8]) -> Result<(), Error> {
        assert_eq!(packed.len(), info.input_bytes);
        self.0 += 1.0;
        output.copy_from_slice(&self.0.to_le_bytes());
        Ok(())
    }

    fn reset(&mut self) -> Result<(), Error> {
        self.0 = 0.;
        Ok(())
    }
}

fn layout() -> Info {
    let metadata = Metadata {
        model_sha256: String::new(),
        checkpoint: "loopback".into(),
        inputs: [
            ("desire", vec![8]),
            ("traffic_convention", vec![1, 2]),
            ("action_t", vec![1, 2]),
        ]
        .into_iter()
        .map(|(name, shape)| Input {
            name: name.into(),
            shape,
        })
        .collect(),
        output_count: 1,
        output_slices: BTreeMap::from([("plan".into(), [Some(0), Some(1), None])]),
    };
    Info::new(metadata, [1344, 760]).unwrap()
}

#[test]
fn prepare_run_reset_and_quit_preserve_native_handshake() {
    let info = layout();
    let file = tempfile::tempfile().unwrap();
    let mut replies = vec![];
    serve(
        &mut Loopback(5.),
        &file,
        &info,
        &mut &b"przrq?"[..],
        &mut replies,
    )
    .unwrap();
    let mut lines = replies.splitn(2, |b| *b == b'\n');
    let ready: Info = serde_json::from_slice(lines.next().unwrap()).unwrap();
    assert!(ready == info);
    assert_eq!(lines.next().unwrap(), b"0\n1\n1\n1\n");
    let mut output = [0; 4];
    file.read_exact_at(&mut output, info.input_bytes as u64)
        .unwrap();
    assert_eq!(f32::from_le_bytes(output), 1.);
}

#[test]
fn nonfinite_result_is_never_published() {
    let info = layout();
    let file = tempfile::tempfile().unwrap();
    let mut replies = vec![];
    let result = serve(
        &mut Loopback(f32::NAN),
        &file,
        &info,
        &mut &b"r"[..],
        &mut replies,
    );
    assert!(matches!(
        result,
        Err(Error::Contract("invalid precompiled model output"))
    ));
    assert_eq!(replies.iter().filter(|&&b| b == b'\n').count(), 1);
    let mut output = [0; 4];
    file.read_exact_at(&mut output, info.input_bytes as u64)
        .unwrap();
    assert_eq!(output, [0; 4]);
}
