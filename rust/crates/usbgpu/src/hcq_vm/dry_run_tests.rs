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
    if sha == SPRINGBOK {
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
    assert_eq!((run.control, run.bulk), (53, 0));
    assert_eq!(run.put_value, 4);
}

#[test]
fn springbok_dispatcher_runs_without_behavior_cond() {
    let run = dry_run(SPRINGBOK);
    assert_eq!(run.kernel_count, 469);
    assert_eq!(run.sites, [40, 5, 2]);
    assert_eq!((run.control, run.bulk), (49, 0));
    assert_eq!(run.put_value, 4);
}

#[test]
fn ls2_dispatcher_dry_run_is_unchanged() {
    let run = dry_run(LS2);
    assert_eq!(run.kernel_count, 474);
    assert_eq!(run.sites, [40, 5, 2]);
    assert_eq!((run.control, run.bulk), (49, 0));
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
        // tinygrad 9ae5c0bd dispatchers (BCM, Springbok) write a 16 MiB ring;
        // every earlier model 1 MiB.
        let expected = if sha == BCM || sha == SPRINGBOK {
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
