//! Load a packaged descriptor against its real pickle on a fake device: the
//! pickle hash and size, every buffer range, each weight blob's offset and
//! hash, and every link patch must hold before a GPU is ever touched.
//! The pickles are not in the repository: run with
//! `HCQ_LOAD_PICKLE=<sha256>=<path>[,<sha256>=<path>] cargo test -- --ignored`.
use super::{Allocation, Device, Model, Request};
use crate::{
    hcq_vm::{Function, Host, Memory},
    Error,
};
use std::path::PathBuf;

#[derive(Default)]
struct FakeGpu {
    buffers: Vec<Vec<u8>>,
    allocations: usize,
    uploaded: u64,
}

impl Host for FakeGpu {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(&mut self, _: Function, _: &[u64], _: &mut Memory) -> Result<u64, Error> {
        Ok(0)
    }
}

impl Device for FakeGpu {
    fn scratch_waves(&self) -> Option<u64> {
        Some(32)
    }
    fn allocate(&mut self, request: Request<'_>) -> Result<Allocation, Error> {
        let key = self.buffers.len() as u64;
        // Distinct, page-aligned fake device and host apertures per buffer.
        let device = (key + 1) << 32;
        self.buffers.push(vec![0; request.bytes.max(1) as usize]);
        self.allocations += 1;
        Ok(Allocation {
            key,
            device,
            host: device | 1 << 62,
            bytes: request.bytes,
        })
    }
    fn write(&mut self, buffer: Allocation, offset: u64, data: &[u8]) -> Result<(), Error> {
        let target = &mut self.buffers[buffer.key as usize];
        let start = offset as usize;
        target
            .get_mut(start..start + data.len())
            .ok_or(Error::Contract("fake GPU write out of range"))?
            .copy_from_slice(data);
        self.uploaded += data.len() as u64;
        Ok(())
    }
    fn read(&mut self, buffer: Allocation, data: &mut [u8]) -> Result<(), Error> {
        data.copy_from_slice(&self.buffers[buffer.key as usize][..data.len()]);
        Ok(())
    }
    fn synchronize(&mut self) -> Result<(), Error> {
        Ok(())
    }
}

#[test]
#[ignore = "needs the model pickles: set HCQ_LOAD_PICKLE"]
fn packaged_descriptors_load_against_their_pickles() {
    let pickles = std::env::var("HCQ_LOAD_PICKLE").expect("HCQ_LOAD_PICKLE");
    for pair in pickles.split(',') {
        let (sha, path) = pair.split_once('=').expect("<sha256>=<path>");
        let descriptor = std::fs::read(
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../../device-inputs/usbgpu-models")
                .join(sha)
                .join("model.hcq.json"),
        )
        .unwrap();
        let manifest: serde_json::Value = serde_json::from_slice(&descriptor).unwrap();
        let weights = manifest["buffers"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|b| b["kind"] == "allocation")
            .map(|b| b["initial"]["bytes"].as_u64().unwrap())
            .sum::<u64>();
        super::storage::FULL_HASHES.with(|count| count.set(0));
        let pkl = super::VerifiedPkl::open(
            path.as_ref(),
            manifest["model_bytes"].as_u64().unwrap(),
            sha,
        )
        .unwrap_or_else(|e| panic!("{sha}: {e}"));
        let model = Model::load_verified(&descriptor, pkl, FakeGpu::default())
            .unwrap_or_else(|e| panic!("{sha}: {e}"));
        eprintln!(
            "{sha}: {} device allocations, {} weight bytes uploaded of {} patched/loaded",
            model.device.allocations, weights, model.device.uploaded
        );
        assert!(model.device.uploaded >= weights);
        super::storage::FULL_HASHES.with(|count| assert_eq!(count.get(), 1));
    }
}
