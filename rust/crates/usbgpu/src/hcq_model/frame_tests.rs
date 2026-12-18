//! Per-frame host waits and recurrent state handling on a fake device that
//! logs every operation. The graph is stood in for by writing `next_state_*`
//! (which aliases `state_*`) directly, as the real dispatcher's kernels would.
use super::{Allocation, Device, Model, Request};
use crate::{
    hcq_vm::{Function, Host, Memory},
    Error,
};
use serde_json::json;

#[derive(Debug, PartialEq, Eq)]
enum Op {
    Write(u64),
    Read(u64),
    Sync,
}

#[derive(Default)]
struct LogGpu {
    buffers: Vec<Vec<u8>>,
    log: Vec<Op>,
}

impl Host for LogGpu {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(&mut self, _: Function, _: &[u64], _: &mut Memory) -> Result<u64, Error> {
        Ok(0)
    }
}

impl Device for LogGpu {
    fn allocate(&mut self, request: Request<'_>) -> Result<Allocation, Error> {
        let key = self.buffers.len() as u64;
        self.buffers.push(vec![0; request.bytes as usize]);
        Ok(Allocation {
            key,
            device: (key + 1) << 32,
            host: 0,
            bytes: request.bytes,
        })
    }
    fn write(&mut self, buffer: Allocation, offset: u64, data: &[u8]) -> Result<(), Error> {
        self.log.push(Op::Write(buffer.key));
        let start = offset as usize;
        self.buffers[buffer.key as usize][start..start + data.len()].copy_from_slice(data);
        Ok(())
    }
    fn read(&mut self, buffer: Allocation, data: &mut [u8]) -> Result<(), Error> {
        self.log.push(Op::Read(buffer.key));
        data.copy_from_slice(&self.buffers[buffer.key as usize][..data.len()]);
        Ok(())
    }
    fn synchronize(&mut self) -> Result<(), Error> {
        self.log.push(Op::Sync);
        Ok(())
    }
}

const STATE: usize = 3;
const OUTPUTS: usize = 5;
const NEXT_STATE: usize = 6;

/// A BCM/Springbok/LS2-shaped binding list (scaled down) whose linked graph
/// addresses every slot, or every slot but the recurrent output.
fn descriptor(pickle: &[u8], next_state_linked: bool) -> Vec<u8> {
    let binding = |name: &str, bytes: u64, output: bool, alias: Option<usize>| {
        json!({"name": name, "shape": [1, bytes / 4], "bytes": bytes, "dtype": "float32",
               "output": output, "alias": alias})
    };
    let bindings = [
        binding("action_t", 8, false, None),
        binding("desire", 32, false, None),
        binding("new_img", 64, false, None),
        binding("state_feat_q", 16, false, None),
        binding("traffic_convention", 8, false, None),
        binding("outputs", 8, true, None),
        binding("next_state_feat_q", 16, true, Some(STATE)),
    ];
    let argument_values = (0..bindings.len())
        .filter(|&slot| next_state_linked || slot != NEXT_STATE)
        .map(|slot| json!({"kind": "binding", "slot": slot, "offset": 0, "space": "device"}))
        .collect::<Vec<_>>();
    serde_json::to_vec(&json!({
        "version": 2,
        "model_sha256": crate::model_delivery::sha256_bytes(pickle),
        "model_bytes": pickle.len(),
        "kernel_count": 1,
        "buffers": [],
        "patches": [],
        "arguments": [],
        "argument_values": argument_values,
        "parameters": [],
        "bindings": bindings,
        "dispatcher": [{"op": {"kind": "constant", "value": 0}, "src": [], "bits": 64,
                        "signed": false, "pointer": false}],
    }))
    .unwrap()
}

#[test]
fn verified_pkl_hashes_once_and_rejects_changes() {
    use super::{storage::FULL_HASHES, VerifiedPkl};
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("model.pkl");
    let data = b"abc";
    std::fs::write(&path, data).unwrap();
    let open = || VerifiedPkl::open(&path, 3, &crate::model_delivery::sha256_bytes(data)).unwrap();
    let load = |pkl| Model::load_verified(&descriptor(data, true), pkl, LogGpu::default());
    FULL_HASHES.with(|n| n.set(0));
    load(open()).unwrap();
    FULL_HASHES.with(|n| assert_eq!(n.get(), 1));
    assert!(Model::load_verified(&descriptor(b"xyz", true), open(), LogGpu::default()).is_err());
    let pkl = open();
    std::fs::write(&path, b"xyz").unwrap();
    assert!(load(pkl).is_err());
    assert!(VerifiedPkl::open(&path, 3, &crate::model_delivery::sha256_bytes(data)).is_err());
    std::fs::write(&path, data).unwrap();
    let pkl = open();
    let replacement = dir.path().join("replacement");
    std::fs::write(&replacement, data).unwrap();
    std::fs::rename(replacement, &path).unwrap();
    assert!(load(pkl).is_err());
}

fn load(next_state_linked: bool) -> Model<LogGpu> {
    let directory = tempfile::tempdir().unwrap();
    let pickle = b"synthetic pickle".to_vec();
    let path = directory.path().join("model.pkl");
    std::fs::write(&path, &pickle).unwrap();
    let mut model = Model::load(
        &descriptor(&pickle, next_state_linked),
        &path,
        LogGpu::default(),
    )
    .unwrap();
    model.device.log.clear();
    model
}

fn floats(values: &[f32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

/// What the graph would leave in `next_state_*` and `outputs` for this run.
fn graph_writes(model: &mut Model<LogGpu>, next_state: &[f32], outputs: &[f32]) {
    let next = model.bindings[NEXT_STATE].key as usize;
    model.device.buffers[next] = floats(next_state);
    let out = model.bindings[OUTPUTS].key as usize;
    model.device.buffers[out] = floats(outputs);
}

fn state(model: &Model<LogGpu>) -> Vec<u8> {
    model.device.buffers[model.bindings[STATE].key as usize].clone()
}

/// One frame the way `NativeRuntime::run` drives it.
fn frame(model: &mut Model<LogGpu>, next_state: &[f32], outputs: &[f32]) {
    model
        .prepare_input("new_img", |device, image| device.write(image, 0, &[1; 64]))
        .unwrap();
    model
        .write_inputs(&[
            ("desire", &[2; 32]),
            ("traffic_convention", &[3; 8]),
            ("action_t", &[4; 8]),
        ])
        .unwrap();
    model.run().unwrap();
    graph_writes(model, next_state, outputs);
    let mut output = [0; 8];
    model.read_output("outputs", &mut output).unwrap();
}

#[test]
fn steady_frames_wait_on_the_host_twice() {
    let mut model = load(true);
    // Before: prepare, three input writes, run and read each waited (6 per
    // frame, 8 with navigation). Now: once before the graph, once before the
    // output read.
    frame(&mut model, &[0.5; 4], &[1.0; 2]);
    for _ in 0..10 {
        let before = model.synchronizations();
        frame(&mut model, &[0.5; 4], &[1.0; 2]);
        assert_eq!(model.synchronizations() - before, 2);
    }
}

#[test]
fn inputs_written_after_a_run_wait_for_the_graph_first() {
    let mut model = load(true);
    frame(&mut model, &[0.5; 4], &[1.0; 2]);
    model.run().unwrap();
    model.device.log.clear();
    model.write_input("desire", &[9; 32]).unwrap();
    let desire = model.bindings[1].key;
    assert_eq!(model.device.log, [Op::Sync, Op::Write(desire)]);
}

#[test]
fn the_warp_target_is_never_rewritten_while_queued() {
    let mut model = load(true);
    model.write_input("desire", &[0; 32]).unwrap();
    model.prepare_input("new_img", |_, _| Ok(())).unwrap();
    model.device.log.clear();
    // Another binding: no wait. The warp's own binding: wait first.
    model.write_input("desire", &[1; 32]).unwrap();
    model.write_input("new_img", &[1; 64]).unwrap();
    let (desire, image) = (model.bindings[1].key, model.bindings[2].key);
    assert_eq!(
        model.device.log,
        [Op::Write(desire), Op::Sync, Op::Write(image)]
    );
}

/// 2026-12-18 drive: frame 1 ended with a separate SDMA `next_state -> state`
/// copy, and frame 2's warp upload waited 5 s on that SDMA timeline until the
/// worker watchdog fired. The recurrent output aliases the state, so the graph
/// updates it in place and frame 1 -> frame 2 queues no device work after the
/// output read.
#[test]
fn recurrent_state_is_updated_in_place_with_nothing_queued_between_frames() {
    for linked in [true, false] {
        let mut model = load(linked);
        assert_eq!(model.bindings[STATE].key, model.bindings[NEXT_STATE].key);
        frame(&mut model, &[0.25, 0.5, 0.75, 1.0], &[1.0; 2]);
        assert_eq!(state(&model), floats(&[0.25, 0.5, 0.75, 1.0]));
        let outputs = model.bindings[OUTPUTS].key;
        assert_eq!(model.device.log.last(), Some(&Op::Read(outputs)));
        // Frame 2: the warp target is idle after the output read, so the warp is
        // queued without a host wait, and the state carries frame 1's update.
        model.device.log.clear();
        let image = model.bindings[2].key;
        model
            .prepare_input("new_img", |device, image| device.write(image, 0, &[5; 64]))
            .unwrap();
        assert_eq!(model.device.log, [Op::Write(image)]);
        frame(&mut model, &[2.0; 4], &[1.0; 2]);
        assert_eq!(state(&model), floats(&[2.0; 4]));
    }
}

#[test]
fn a_bad_input_in_a_batch_writes_nothing() {
    let mut model = load(true);
    model.device.log.clear();
    let error = model.write_inputs(&[("desire", &[0; 32]), ("desire", &[0; 4])]);
    assert!(error.is_err());
    assert!(!model.device.log.iter().any(|op| matches!(op, Op::Write(_))));
}

#[test]
fn reset_clears_the_recurrent_state() {
    let mut model = load(true);
    frame(&mut model, &[0.5; 4], &[1.0; 2]);
    model.reset_recurrent().unwrap();
    assert_eq!(state(&model), vec![0; 16]);
}
