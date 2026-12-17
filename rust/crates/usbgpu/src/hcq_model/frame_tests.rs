//! Per-frame host waits and recurrent state handling on a fake device that
//! logs every operation. The graph is stood in for by writing `next_state_*`
//! directly, as the real dispatcher's kernels would.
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
    Copy(u64, u64),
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
    fn copy(&mut self, copies: &[(Allocation, Allocation)]) -> Result<(), Error> {
        for &(destination, source) in copies {
            self.log.push(Op::Copy(destination.key, source.key));
            let data = self.buffers[source.key as usize].clone();
            self.buffers[destination.key as usize] = data;
        }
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
fn frame(model: &mut Model<LogGpu>, next_state: &[f32], outputs: &[f32]) -> bool {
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
    model.read_and_commit("outputs", &mut output).unwrap()
}

#[test]
fn steady_frames_wait_on_the_host_twice() {
    let mut model = load(true);
    // Before: prepare, three input writes, run and read each waited (6 per
    // frame, 8 with navigation). Now: once before the graph, once before the
    // output read; the input writes and the warp overlap the state commit.
    frame(&mut model, &[0.5; 4], &[1.0; 2]);
    for _ in 0..10 {
        let before = model.synchronizations();
        assert!(frame(&mut model, &[0.5; 4], &[1.0; 2]));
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

#[test]
fn recurrent_outputs_get_their_own_allocation_and_commit_on_device() {
    let mut model = load(true);
    let (state_key, next_key) = (model.bindings[STATE].key, model.bindings[NEXT_STATE].key);
    assert_ne!(state_key, next_key);
    assert_ne!(
        model.bindings[STATE].device,
        model.bindings[NEXT_STATE].device
    );
    assert!(frame(&mut model, &[0.25, 0.5, 0.75, 1.0], &[1.0; 2]));
    assert_eq!(state(&model), floats(&[0.25, 0.5, 0.75, 1.0]));
    // One device copy per frame and no host read of either state buffer.
    let reads = model
        .device
        .log
        .iter()
        .filter(|op| matches!(op, Op::Read(key) if *key == state_key || *key == next_key))
        .count();
    assert_eq!(reads, 0);
    assert_eq!(
        model.device.log.last(),
        Some(&Op::Copy(state_key, next_key))
    );
}

#[test]
fn a_non_finite_run_leaves_the_state_untouched() {
    let mut model = load(true);
    assert!(frame(&mut model, &[0.5; 4], &[1.0; 2]));
    let good = state(&model);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(!frame(&mut model, &[bad; 4], &[1.0, bad]));
        assert_eq!(state(&model), good);
    }
    // The next finite run commits again.
    assert!(frame(&mut model, &[2.0; 4], &[1.0; 2]));
    assert_eq!(state(&model), floats(&[2.0; 4]));
}

#[test]
fn an_unlinked_recurrent_output_keeps_the_in_place_alias() {
    let mut model = load(false);
    assert_eq!(model.bindings[STATE].key, model.bindings[NEXT_STATE].key);
    assert!(model.recurrent.is_empty());
    assert!(frame(&mut model, &[0.5; 4], &[1.0; 2]));
    assert!(!model.device.log.iter().any(|op| matches!(op, Op::Copy(..))));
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
fn reset_clears_the_committed_state() {
    let mut model = load(true);
    assert!(frame(&mut model, &[0.5; 4], &[1.0; 2]));
    model.reset_recurrent().unwrap();
    assert_eq!(state(&model), vec![0; 16]);
}
