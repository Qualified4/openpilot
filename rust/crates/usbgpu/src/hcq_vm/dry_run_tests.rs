//! Dry run of the packaged HCQ dispatchers against owned fake memory and a
//! libusb stub: no GPU, no USB. With zeroed caches the dispatcher takes its
//! first-run path (argument caches, fence position, bridge writes); each run
//! must finish without a VM error and with the libusb call shapes intact.
//! The PM4 stream itself is load-time data (the cmdbuf blob), checked offline.
use super::{Function, Host, Memory, Program};
use crate::Error;
use std::{collections::BTreeMap, path::PathBuf};

const BCM: &str = "b6d68f7bd8e8f3c0ee3e82a785b536133a5fb0551b2bcb0febbeab0e57887c4f";
const LS2: &str = "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960";
const SPRINGBOK: &str = "165e00a350b6361bf8fb06c296fb8e5f1f5b65464b48836bb88080f32d2b1ed0";
const IMPALA_1_2: &str = "c76d619e4a06d401403cfdb35a0f868b5854dd25ea41bf75a76d61418a68314f";

#[derive(Default)]
struct Stub {
    control: usize,
    bulk: usize,
}

impl Host for Stub {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(
        &mut self,
        function: Function,
        arguments: &[u64],
        memory: &mut Memory,
    ) -> Result<u64, Error> {
        match function {
            // (handle, bmRequestType, bRequest, wValue, wIndex, data, wLength, timeout)
            Function::Control => {
                assert_eq!(arguments.len(), 8);
                self.control += 1;
                let length = (arguments[6] & 0xffff) as usize;
                memory.read(arguments[5], length)?;
                Ok(length as u64)
            }
            // (handle, endpoint, data, length, transferred, timeout)
            Function::Bulk => {
                assert_eq!(arguments.len(), 6);
                self.bulk += 1;
                let length = arguments[3] as u32;
                memory.read(arguments[2], length as usize)?;
                memory.write(arguments[4], &length.to_le_bytes())?;
                Ok(0)
            }
        }
    }
}

struct Run {
    /// Static call sites: control, bulk, clock_gettime.
    sites: [usize; 3],
    control: usize,
    bulk: usize,
    put_value: u64,
    kernel_count: u64,
}

fn dry_run(sha: &str) -> Run {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../device-inputs/usbgpu-models")
        .join(sha)
        .join("model.hcq.json");
    let manifest: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&path).unwrap_or_else(|e| panic!("{path:?}: {e}")))
            .unwrap();
    if [SPRINGBOK, IMPALA_1_2].contains(&sha) {
        let bindings = manifest["bindings"].as_array().unwrap();
        assert_eq!(bindings.len(), 11);
        assert!(bindings.iter().all(|b| b["name"] != "behavior_cond"));
    }
    let nodes = manifest["dispatcher"].as_array().unwrap();
    let mut sites = [0; 3];
    for node in nodes {
        let source = node["src"].as_array().unwrap();
        match node["op"]["kind"].as_str().unwrap() {
            "call" => {
                let function = &nodes[source[0].as_u64().unwrap() as usize]["op"]["function"];
                // The function node plus the libusb arguments.
                if function == "control" {
                    assert_eq!(source.len(), 9, "{sha}: control call arity");
                    sites[0] += 1;
                } else {
                    assert_eq!(function, "bulk", "{sha}");
                    assert_eq!(source.len(), 7, "{sha}: bulk call arity");
                    sites[1] += 1;
                }
            }
            "clock_gettime" => {
                assert_eq!(source.len(), 2, "{sha}: clock_gettime arity");
                sites[2] += 1;
            }
            _ => {}
        }
    }
    let program = Program::parse(&serde_json::to_vec(nodes).unwrap()).unwrap();
    let parameters: BTreeMap<usize, (u64, String)> = manifest["parameters"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| {
            let slot = p["slot"].as_u64().unwrap() as usize;
            let name = p["name"].as_str().unwrap().to_owned();
            (slot, (p["bytes"].as_u64().unwrap(), name))
        })
        .collect();
    // The queue hcq_gpu creates for this descriptor: the ring parameter must
    // fit in it, as Model::load checks on the device.
    let ring = crate::hcq_model::ring_bytes(&std::fs::read(&path).unwrap()).unwrap();
    let mut memory = Memory::default();
    let mut arguments = Vec::new();
    let mut put_value = None;
    for slot in 0..manifest["argument_values"].as_array().unwrap().len() {
        let (bytes, name) = parameters.get(&slot).cloned().unwrap_or((8, String::new()));
        let bytes = if name.starts_with("amd_ring_compute_0") {
            assert!(
                bytes <= ring,
                "{sha}: ring parameter {bytes} > queue {ring}"
            );
            ring
        } else {
            bytes
        };
        let mut block = vec![0u8; bytes.max(8) as usize];
        // As the loader does: the usb_host handle word is the libusb token.
        if name.starts_with("amd_usb_host") {
            block[..8].copy_from_slice(&1u64.to_le_bytes());
        }
        let address = memory.allocate(block).unwrap();
        if name.starts_with("amd_put_value_compute_0") {
            put_value = Some(address);
        }
        arguments.push(address);
    }
    let mut execution = program.bind(&mut memory, &arguments).unwrap();
    let mut stub = Stub::default();
    execution
        .run(&mut memory, &mut stub)
        .unwrap_or_else(|e| panic!("{sha}: dispatcher failed: {e}"));
    let put_value = memory
        .read(put_value.expect("put_value parameter"), 8)
        .unwrap();
    Run {
        sites,
        control: stub.control,
        bulk: stub.bulk,
        put_value: u64::from_le_bytes(put_value.try_into().unwrap()),
        kernel_count: manifest["kernel_count"].as_u64().unwrap(),
    }
}

#[test]
fn bcm_dispatcher_dry_run_completes_with_libusb_call_shapes() {
    let run = dry_run(BCM);
    assert_eq!(run.kernel_count, 471);
    assert_eq!(run.sites, [42, 5, 2]);
    assert_eq!((run.control, run.bulk), (57, 4));
    assert_eq!(run.put_value, 4);
}

#[test]
fn springbok_dispatcher_runs_without_behavior_cond() {
    let run = dry_run(SPRINGBOK);
    assert_eq!(run.kernel_count, 469);
    assert_eq!(run.sites, [40, 5, 2]);
    assert_eq!((run.control, run.bulk), (53, 4));
    assert_eq!(run.put_value, 4);
}

#[test]
fn impala_1_2_dispatcher_runs_without_behavior_cond() {
    let run = dry_run(IMPALA_1_2);
    assert_eq!(run.kernel_count, 545);
    assert_eq!(run.sites, [40, 5, 2]);
    // Two argument caches fewer than Springbok, so four fewer transfers.
    assert_eq!((run.control, run.bulk), (49, 4));
    assert_eq!(run.put_value, 4);
}

#[test]
fn ls2_dispatcher_dry_run_is_unchanged() {
    let run = dry_run(LS2);
    assert_eq!(run.kernel_count, 474);
    assert_eq!(run.sites, [40, 5, 2]);
    assert_eq!((run.control, run.bulk), (53, 4));
    assert_eq!(run.put_value, 4);
}

/// name, shape, dtype, output, alias
type Binding = (
    &'static str,
    &'static [u64],
    &'static str,
    bool,
    Option<u64>,
);

#[test]
fn bcm_bindings_match_its_pickle_specs() {
    // input_specs (sorted capture order) then output_specs of the BCM pickle.
    let expected: [Binding; 12] = [
        ("action_t", &[1, 2], "float32", false, None),
        ("behavior_cond", &[1, 1], "float32", false, None),
        ("desire", &[8], "float32", false, None),
        ("new_img", &[2, 6, 128, 256], "uint8", false, None),
        ("state_desire_q", &[132, 1, 8], "float32", false, None),
        ("state_feat_q", &[128, 1, 16384], "float32", false, None),
        ("state_img_q", &[2, 5, 6, 128, 256], "uint8", false, None),
        ("traffic_convention", &[1, 2], "float32", false, None),
        ("outputs", &[1, 18452], "float32", true, None),
        (
            "next_state_img_q",
            &[2, 5, 6, 128, 256],
            "uint8",
            true,
            Some(6),
        ),
        (
            "next_state_desire_q",
            &[132, 1, 8],
            "float32",
            true,
            Some(4),
        ),
        (
            "next_state_feat_q",
            &[128, 1, 16384],
            "float32",
            true,
            Some(5),
        ),
    ];
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../device-inputs/usbgpu-models")
        .join(BCM)
        .join("model.hcq.json");
    let manifest: serde_json::Value =
        serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let bindings = manifest["bindings"].as_array().unwrap();
    assert_eq!(bindings.len(), expected.len());
    for (binding, (name, shape, dtype, output, alias)) in bindings.iter().zip(expected) {
        let width = if dtype == "uint8" { 1 } else { 4 };
        assert_eq!(binding["name"], name);
        assert_eq!(binding["shape"], serde_json::json!(shape), "{name}");
        assert_eq!(binding["dtype"], dtype, "{name}");
        assert_eq!(
            binding["bytes"],
            shape.iter().product::<u64>() * width,
            "{name}"
        );
        assert_eq!(binding["output"], output, "{name}");
        assert_eq!(binding["alias"], serde_json::json!(alias), "{name}");
    }
    assert_eq!(
        bindings[1]["bytes"], 4,
        "behavior_cond is one float32 at slot 1"
    );
    // Every model binding the call passes resolves to one of these slots.
    for value in manifest["argument_values"].as_array().unwrap() {
        if value["kind"] == "binding" {
            assert!(value["slot"].as_u64().unwrap() < 12);
        }
    }
}

#[test]
fn each_descriptor_sizes_its_compute_ring() {
    let root =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../device-inputs/usbgpu-models");
    for entry in std::fs::read_dir(root).unwrap() {
        let path = entry.unwrap().path();
        let sha = path.file_name().unwrap().to_str().unwrap().to_owned();
        let ring =
            crate::hcq_model::ring_bytes(&std::fs::read(path.join("model.hcq.json")).unwrap())
                .unwrap();
        // tinygrad 9ae5c0bd dispatchers (BCM, Springbok, Impala 1.2) write a 16 MiB ring;
        // every earlier model 1 MiB.
        let expected = if [BCM, SPRINGBOK, IMPALA_1_2].contains(&sha.as_str()) {
            16 << 20
        } else {
            1 << 20
        };
        assert_eq!(ring, expected, "{sha}");
    }
    let mut manifest: serde_json::Value = serde_json::from_slice(
        &std::fs::read(
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../../device-inputs/usbgpu-models")
                .join(LS2)
                .join("model.hcq.json"),
        )
        .unwrap(),
    )
    .unwrap();
    for bytes in [3u64 << 20, 32 << 20, 4096] {
        for buffer in manifest["buffers"].as_array_mut().unwrap() {
            if buffer["tag"] == "ring_compute_0" {
                buffer["bytes"] = serde_json::json!(bytes);
            }
        }
        assert!(
            crate::hcq_model::ring_bytes(&serde_json::to_vec(&manifest).unwrap()).is_err(),
            "{bytes}"
        );
    }
}

/// Every libusb call of one dispatcher run, in order.
#[derive(Default)]
struct Recorder {
    calls: Vec<(Function, Vec<u64>, Vec<u8>)>,
}
impl Host for Recorder {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(&mut self, function: Function, a: &[u64], memory: &mut Memory) -> Result<u64, Error> {
        let (data, result) = match function {
            Function::Control => {
                let length = (a[6] & 0xffff) as usize;
                (memory.read(a[5], length)?.to_vec(), length as u64)
            }
            Function::Bulk => {
                let length = a[3] as u32;
                memory.write(a[4], &length.to_le_bytes())?;
                (memory.read(a[2], length as usize)?.to_vec(), 0)
            }
        };
        self.calls.push((function, a.to_vec(), data));
        Ok(result)
    }
}

/// 12-18 frame 2: the CP stopped at RPTR 595, the model's ring slot after
/// frame 1's 595-dword warp. The dispatcher streams its 4-dword
/// INDIRECT_BUFFER to the ring in a tinygrad while loop
/// (`UOp.range(UOp(Ops.NOOP).after(..))`); read as a zero-trip counted loop,
/// the IB never left the host while WPTR and the doorbell still moved to 599.
#[test]
fn springbok_dispatcher_streams_its_indirect_buffer_to_the_ring_slot() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../device-inputs/usbgpu-models")
        .join(SPRINGBOK)
        .join("model.hcq.json");
    let manifest: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    let program = Program::parse(&serde_json::to_vec(&manifest["dispatcher"]).unwrap()).unwrap();
    let names: BTreeMap<usize, (u64, String)> = manifest["parameters"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| {
            let slot = p["slot"].as_u64().unwrap() as usize;
            (
                slot,
                (
                    p["bytes"].as_u64().unwrap(),
                    p["name"].as_str().unwrap().to_owned(),
                ),
            )
        })
        .collect();
    // The packet load.rs patches into ib_compute_0: INDIRECT_BUFFER to the
    // 25611-dword cmdbuf, valid bit set.
    let ib = [0xc002_3f00u32, 0x0040_0000, 0x0000_0001, 0x0080_640b];
    let mut memory = Memory::default();
    let mut arguments = Vec::new();
    let mut put = 0;
    for slot in 0..manifest["argument_values"].as_array().unwrap().len() {
        let (bytes, name) = names.get(&slot).cloned().unwrap_or((8, String::new()));
        let mut block = vec![0u8; bytes.max(8) as usize];
        if name.starts_with("amd_usb_host") {
            block[..8].copy_from_slice(&1u64.to_le_bytes());
        }
        if name.starts_with("ib_compute_0") {
            block = ib.iter().flat_map(|w| w.to_le_bytes()).collect();
        }
        let address = memory.allocate(block).unwrap();
        if name.starts_with("amd_put_value_compute_0") {
            put = address;
        }
        arguments.push(address);
    }
    // Slots 45/46/47 carry the ring, WPTR and doorbell PCI addresses.
    let value = |slot: usize| &manifest["argument_values"][slot]["view"]["buffer"];
    assert_eq!(
        (value(45), value(46), value(47)),
        (&687.into(), &688.into(), &689.into())
    );
    let (ring, wptr, doorbell) = (arguments[45], arguments[46], arguments[47]);
    let mut execution = program.bind(&mut memory, &arguments).unwrap();
    for start in [595u64, 1194] {
        memory.write(put, &start.to_le_bytes()).unwrap();
        let mut recorder = Recorder::default();
        execution.run(&mut memory, &mut recorder).unwrap();
        let after = u64::from_le_bytes(memory.read(put, 8).unwrap().try_into().unwrap());
        assert_eq!(after, start + 4);
        let header = |address: u64, value: u64| -> Vec<u8> {
            address
                .to_le_bytes()
                .into_iter()
                .chain((value as u32).to_le_bytes())
                .collect()
        };
        let calls = &recorder.calls;
        // F0 mode 1 header at the ring slot (dword offset `start`), 4 dwords,
        // then the IB itself on bulk OUT endpoint 2.
        let at = calls
            .iter()
            .position(|(f, a, d)| {
                *f == Function::Control
                    && a[3] == 0xf60
                    && a[4] == 1
                    && *d == header(ring + start * 4, 4)
            })
            .unwrap_or_else(|| panic!("no IB stream header at ring slot {start}"));
        let (function, args, data) = &calls[at + 1];
        assert_eq!((*function, args[1], args[3]), (Function::Bulk, 2, 16));
        assert_eq!(
            *data,
            ib.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>()
        );
        // WPTR and the doorbell move past the IB only after it was sent.
        for target in [wptr, doorbell] {
            let poke = calls
                .iter()
                .position(|(f, a, d)| {
                    *f == Function::Control && a[4] == 0 && *d == header(target, start + 4)
                })
                .unwrap_or_else(|| panic!("no pointer update to {}", start + 4));
            assert!(poke > at + 1, "pointer moved before the IB was streamed");
        }
    }
}
