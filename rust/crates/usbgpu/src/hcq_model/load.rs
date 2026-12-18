use super::{
    manifest::{Buffer, Manifest, Patch, Space},
    storage::{self, Bound},
    Device, Model, Request,
};
use crate::{
    hcq_vm::{Memory, Program},
    Error,
};
use std::{
    path::Path,
    time::{Duration, Instant},
};

impl<D: Device> Model<D> {
    pub fn load(descriptor: &[u8], path: &Path, device: D) -> Result<Self, Error> {
        Self::load_inner(descriptor, device, |bytes, sha| {
            super::VerifiedPkl::open(path, bytes, sha)
        })
    }

    pub fn load_verified(
        descriptor: &[u8],
        pkl: super::VerifiedPkl,
        device: D,
    ) -> Result<Self, Error> {
        Self::load_inner(descriptor, device, |bytes, sha| {
            pkl.check(bytes, sha)?;
            Ok(pkl)
        })
    }

    fn load_inner(
        descriptor: &[u8],
        mut device: D,
        open: impl FnOnce(u64, &str) -> Result<super::VerifiedPkl, Error>,
    ) -> Result<Self, Error> {
        let started = Instant::now();
        let lock = device.bus_lock();
        let scratch_waves = device.scratch_waves();
        let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
        let manifest = Manifest::parse(descriptor)?;
        let program = Program::parse(&serde_json::to_vec(&manifest.dispatcher)?)?;

        let parsed = Instant::now();
        let mut pkl = open(manifest.model_bytes, &manifest.model_sha256)?;
        let verified = Instant::now();
        eprintln!(
            "eGPU worker parsed HCQ in {:?}, verified model in {:?}",
            parsed - started,
            verified - parsed
        );
        crate::worker_progress::load_stage("load_model");
        let mut write_time = Duration::ZERO;
        let mut uploaded = 0u64;
        let mut next_report = 128 << 20;
        let mut memory = Memory::default();
        let mut buffers = Vec::with_capacity(manifest.buffers.len());
        let mut total = 0u64;
        for spec in &manifest.buffers {
            let (request, initial, cpu) = match spec {
                Buffer::Allocation {
                    bytes,
                    host,
                    cpu_access,
                    uncached,
                    initial,
                } => (
                    Request {
                        bytes: *bytes,
                        host: *host,
                        cpu_access: *cpu_access,
                        uncached: *uncached,
                        tag: None,
                        elements: 0,
                    },
                    Some(initial),
                    false,
                ),
                Buffer::Placeholder {
                    tag,
                    bytes,
                    elements,
                    host,
                    cpu_access,
                    uncached,
                    device,
                } => {
                    if !["CPU", "AMD"].contains(&device.as_str()) {
                        return Err(Error::Contract("HCQ placeholder device"));
                    }
                    (
                        Request {
                            bytes: *bytes,
                            host: *host,
                            cpu_access: *cpu_access,
                            uncached: *uncached,
                            tag: Some(tag),
                            elements: *elements,
                        },
                        None,
                        device == "CPU"
                            || ["usb_host", "put_value_compute_0"].contains(&tag.as_str()),
                    )
                }
            };
            total = total
                .checked_add(request.bytes)
                .ok_or(Error::Contract("HCQ allocation total overflow"))?;
            if total > 4 << 30 {
                return Err(Error::Contract("HCQ allocation total limit"));
            }
            let bound = if cpu {
                let mut bytes = vec![
                    0;
                    usize::try_from(request.bytes)
                        .map_err(|_| Error::Contract("HCQ host allocation size"))?
                ];
                let token = match request.tag {
                    Some("libusb_control_transfer") => 1u64,
                    Some("libusb_bulk_transfer") => 2,
                    Some("usb_host") => 1,
                    _ => 0,
                };
                if token != 0 {
                    bytes
                        .get_mut(..8)
                        .ok_or(Error::Contract("HCQ host special buffer size"))?
                        .copy_from_slice(&token.to_le_bytes());
                }
                Bound::Host {
                    address: memory.allocate(bytes)?,
                    bytes: request.bytes,
                }
            } else {
                Bound::Device(device.allocate(request)?)
            };
            if let Some(blob) = initial {
                storage::load_blob(&mut pkl.file, blob, |offset, data| {
                    let before = Instant::now();
                    bound.write(offset, data, &mut memory, &mut device)?;
                    write_time += before.elapsed();
                    uploaded += data.len() as u64;
                    crate::worker_progress::mark("upload_weights");
                    if uploaded >= next_report {
                        eprintln!("eGPU worker uploaded {} MiB of weights", uploaded >> 20);
                        next_report += 128 << 20;
                    }
                    Ok(())
                })?;
            }
            buffers.push(bound);
        }
        let loaded = Instant::now();
        crate::worker_progress::duration("vram_upload", loaded - verified);
        crate::worker_progress::duration("buffer_write", write_time);
        let mib = uploaded as f64 / (1 << 20) as f64;
        let speed = if write_time.is_zero() {
            0.0
        } else {
            mib / write_time.as_secs_f64()
        };
        eprintln!("eGPU worker loaded buffers in {:?}, uploaded {uploaded} bytes ({mib:.2} MiB) in {write_time:?} ({speed:.2} MiB/s)", loaded - verified);
        crate::worker_progress::load_stage("bind_model");
        let mut bindings = Vec::with_capacity(manifest.bindings.len());
        for binding in &manifest.bindings {
            // `next_state_*` aliases its `state_*` allocation: the graph updates
            // the recurrent state in place, so no per-frame device copy is queued
            // between frames (a separate SDMA state copy stalled the next frame's
            // warp upload on device, 2026-12-18).
            let allocation = if let Some(alias) = binding.alias {
                bindings[alias]
            } else {
                let allocation = device.allocate(Request {
                    bytes: binding.bytes,
                    host: false,
                    cpu_access: true,
                    uncached: false,
                    tag: None,
                    elements: 0,
                })?;
                let zeroes = vec![
                    0;
                    usize::try_from(binding.bytes.min(256 << 10))
                        .map_err(|_| Error::Contract("HCQ tensor size overflow"))?
                ];
                let mut offset = 0;
                while offset < binding.bytes {
                    let size = usize::try_from((binding.bytes - offset).min(zeroes.len() as u64))
                        .map_err(|_| Error::Contract("HCQ tensor zero size overflow"))?;
                    device.write(allocation, offset, &zeroes[..size])?;
                    offset += size as u64;
                }
                allocation
            };
            bindings.push(allocation);
        }
        for patch in &manifest.patches {
            match patch {
                Patch::Blob { view, blob } => {
                    let bound = storage::buffer(&buffers, *view)?;
                    storage::load_blob(&mut pkl.file, blob, |offset, data| {
                        bound.write(
                            view.offset
                                .checked_add(offset)
                                .ok_or(Error::Contract("HCQ patch offset overflow"))?,
                            data,
                            &mut memory,
                            &mut device,
                        )
                    })?;
                }
                Patch::Word { view, bytes, value } => {
                    if ![1, 2, 4, 8].contains(bytes) {
                        return Err(Error::Contract("HCQ patch scalar width"));
                    }
                    let value = storage::expression(value, &buffers, &bindings, scratch_waves)?
                        .to_le_bytes();
                    storage::buffer(&buffers, *view)?.write(
                        view.offset,
                        &value[..usize::from(*bytes)],
                        &mut memory,
                        &mut device,
                    )?;
                }
            }
        }
        pkl.check(manifest.model_bytes, &manifest.model_sha256)?;
        let arguments = if let Some(values) = &manifest.argument_values {
            values
                .iter()
                .map(|value| storage::expression(value, &buffers, &bindings, scratch_waves))
                .collect::<Result<Vec<_>, _>>()?
        } else {
            manifest
                .arguments
                .iter()
                .map(|view| storage::buffer(&buffers, *view)?.address(view.offset, Space::Host))
                .collect::<Result<Vec<_>, _>>()?
        };
        for parameter in &manifest.parameters {
            if parameter.name.is_empty() {
                return Err(Error::Contract("HCQ parameter name missing"));
            }
            let address = *arguments
                .get(parameter.slot)
                .ok_or(Error::Contract("HCQ parameter missing"))?;
            if parameter.bytes == 0 {
                continue;
            }
            if let Some(values) = &manifest.argument_values {
                if let super::manifest::Expression::Address { view, .. } = &values[parameter.slot] {
                    if let Bound::Device(_) = storage::buffer(&buffers, *view)? {
                        storage::buffer(&buffers, *view)?.address(
                            view.offset
                                .checked_add(parameter.bytes)
                                .ok_or(Error::Contract("HCQ parameter extent overflow"))?,
                            Space::Host,
                        )?;
                        if address == 0 {
                            return Err(Error::Contract("HCQ remote host mapping missing"));
                        }
                        continue;
                    }
                }
            }
            memory.read(
                address,
                usize::try_from(parameter.bytes)
                    .map_err(|_| Error::Contract("HCQ parameter size overflow"))?,
            )?;
        }
        let execution = program.bind(&mut memory, &arguments)?;
        let manifest_bindings = manifest.bindings.len();
        eprintln!(
            "eGPU worker bound model in {:?}, total load {:?}",
            loaded.elapsed(),
            started.elapsed()
        );
        Ok(Self {
            manifest,
            device,
            memory,
            buffers,
            bindings,
            execution,
            // The load wrote through the device; wait once before the first use.
            busy: vec![true; manifest_bindings],
            synchronizations: 0,
            failed: false,
        })
    }
}
