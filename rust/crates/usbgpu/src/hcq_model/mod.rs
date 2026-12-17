#[cfg(test)]
mod frame_tests;
mod load;
#[cfg(test)]
mod load_tests;
mod manifest;
mod storage;
use crate::{
    hcq_vm::{Execution, Host, Memory},
    Error,
};
use manifest::Manifest;
use storage::Bound;

/// The compute ring a descriptor's dispatcher writes: its `ring_compute_0`
/// placeholder (1 MiB for every model before BCM, 16 MiB for BCM). The queue
/// must be created with exactly this size before the model loads.
pub const DEFAULT_RING_BYTES: u64 = 1 << 20;
pub fn ring_bytes(descriptor: &[u8]) -> Result<u64, Error> {
    let manifest = Manifest::parse(descriptor)?;
    let mut rings = manifest.buffers.iter().filter_map(|buffer| match buffer {
        manifest::Buffer::Placeholder { tag, bytes, .. } if tag == "ring_compute_0" => Some(*bytes),
        _ => None,
    });
    let bytes = rings.next().unwrap_or(DEFAULT_RING_BYTES);
    if rings.next().is_some()
        || !bytes.is_power_of_two()
        || !(DEFAULT_RING_BYTES..=16 << 20).contains(&bytes)
    {
        return Err(Error::Contract("HCQ compute ring size"));
    }
    Ok(bytes)
}

pub(crate) fn validate_descriptor(bytes: &[u8], sha: &str, size: u64) -> Result<(), Error> {
    let manifest = Manifest::parse(bytes)?;
    if manifest.model_sha256 != sha || manifest.model_bytes != size {
        return Err(Error::Contract("native descriptor model identity mismatch"));
    }
    crate::hcq_vm::Program::parse(&serde_json::to_vec(&manifest.dispatcher)?)?;
    ring_bytes(bytes)?;
    Ok(())
}

#[derive(Clone, Copy, Debug)]
pub struct Allocation {
    pub key: u64,
    pub device: u64,
    pub host: u64,
    pub bytes: u64,
}
pub struct Request<'a> {
    pub bytes: u64,
    pub host: bool,
    pub cpu_access: bool,
    pub uncached: bool,
    pub tag: Option<&'a str>,
    pub elements: u64,
}
pub trait Device: Host {
    fn dispatch_position(&mut self) -> Result<Option<u64>, Error> {
        Ok(None)
    }
    fn bus_lock(&self) -> Option<crate::bus_lock::BusLock> {
        None
    }
    /// tinygrad's `scratch_waves` for this GPU, for descriptors that link it.
    fn scratch_waves(&self) -> Option<u64> {
        None
    }
    fn allocate(&mut self, request: Request<'_>) -> Result<Allocation, Error>;
    fn write(&mut self, buffer: Allocation, offset: u64, data: &[u8]) -> Result<(), Error>;
    fn read(&mut self, buffer: Allocation, data: &mut [u8]) -> Result<(), Error>;
    /// Queue `(destination, source)` copies of equal size, ordered after earlier
    /// device work and visible to work after the next `synchronize`.
    fn copy(&mut self, copies: &[(Allocation, Allocation)]) -> Result<(), Error> {
        copy_through_host(self, copies)
    }
    fn synchronize(&mut self) -> Result<(), Error>;
}
/// The portable `Device::copy`: a host round trip per pair.
pub(crate) fn copy_through_host<D: Device + ?Sized>(
    device: &mut D,
    copies: &[(Allocation, Allocation)],
) -> Result<(), Error> {
    for &(destination, source) in copies {
        if destination.bytes != source.bytes {
            return Err(Error::Contract("HCQ device copy size mismatch"));
        }
        let mut data = vec![
            0;
            usize::try_from(source.bytes)
                .map_err(|_| Error::Contract("HCQ device copy size overflow"))?
        ];
        device.read(source, &mut data)?;
        device.write(destination, 0, &data)?;
    }
    Ok(())
}
/// One recurrent tensor: the graph reads `state` and writes `next`, each in its
/// own allocation, and `commit_recurrent` copies `next` into `state`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Recurrent {
    pub state: usize,
    pub next: usize,
}
pub struct Model<D: Device> {
    manifest: Manifest,
    device: D,
    memory: Memory,
    buffers: Vec<Bound>,
    bindings: Vec<Allocation>,
    execution: Execution,
    recurrent: Vec<Recurrent>,
    /// Bindings device work queued since the last `synchronize` may still read
    /// or write. The host waits only before touching one of them.
    busy: Vec<bool>,
    synchronizations: u64,
    failed: bool,
}
impl<D: Device> Model<D> {
    /// Host waits issued by this model since load (the USB round trips that
    /// `synchronize` costs), for per-frame accounting.
    pub fn synchronizations(&self) -> u64 {
        self.synchronizations
    }
    fn synchronize(&mut self) -> Result<(), Error> {
        self.device.synchronize()?;
        self.synchronizations += 1;
        self.busy.fill(false);
        Ok(())
    }
    /// Wait for queued device work only if it may touch one of `bindings`.
    fn settle(&mut self, bindings: &[usize]) -> Result<(), Error> {
        if bindings.iter().any(|&index| self.busy[index]) {
            self.synchronize()?;
        }
        Ok(())
    }
    fn settle_all(&mut self) -> Result<(), Error> {
        if self.busy.contains(&true) {
            self.synchronize()?;
        }
        Ok(())
    }
    fn attempt<T>(
        &mut self,
        action: impl FnOnce(&mut Self) -> Result<T, Error>,
    ) -> Result<T, Error> {
        if self.failed {
            return Err(Error::Contract("HCQ model stopped after failure"));
        }
        let result = action(self);
        self.failed = result.is_err();
        result
    }
    #[cfg(feature = "fixture-inspection")]
    pub fn fixture_link_snapshot(&mut self) -> Result<serde_json::Value, Error> {
        let mut rows = Vec::with_capacity(self.buffers.len());
        for (index, bound) in self.buffers.iter().copied().enumerate() {
            let bytes = match bound {
                Bound::Host { bytes, .. } => bytes,
                Bound::Device(allocation) => allocation.bytes,
            };
            let mut data = vec![
                0;
                usize::try_from(bytes)
                    .map_err(|_| Error::Contract("snapshot size overflow"))?
            ];
            match bound {
                Bound::Host { address, .. } => {
                    let size = data.len();
                    data.copy_from_slice(self.memory.read(address, size)?)
                }
                Bound::Device(allocation) => self.device.read(allocation, &mut data)?,
            }
            rows.push(serde_json::json!({"index":index, "bytes":bytes,
                "device":bound.address(0, manifest::Space::Device)?,
                "host":bound.address(0, manifest::Space::Host)?,
                "sha256":crate::model_delivery::sha256_bytes(&data)}));
        }
        Ok(serde_json::json!({"buffers":rows}))
    }
    #[cfg(feature = "fixture-inspection")]
    pub fn fixture_snapshot(&mut self) -> Result<serde_json::Value, Error> {
        let parameters = self
            .manifest
            .parameters
            .iter()
            .map(|parameter| {
                let address = if let Some(values) = &self.manifest.argument_values {
                    storage::expression(
                        &values[parameter.slot],
                        &self.buffers,
                        &self.bindings,
                        self.device.scratch_waves(),
                    )?
                } else {
                    let view = self.manifest.arguments[parameter.slot];
                    storage::buffer(&self.buffers, view)?.address(view.offset, manifest::Space::Host)?
                };
                if parameter.bytes == 0 {
                    return Ok(serde_json::json!({"slot":parameter.slot,"name":parameter.name,"value":address}));
                }
                let size = usize::try_from(parameter.bytes)
                    .map_err(|_| Error::Contract("HCQ snapshot parameter size"))?;
                let mut remote = None;
                if let Some(values) = &self.manifest.argument_values {
                    if let manifest::Expression::Address { view, .. } = &values[parameter.slot] {
                        if let Bound::Device(allocation) = storage::buffer(&self.buffers, *view)? {
                            let mut data = vec![0; allocation.bytes as usize];
                            self.device.read(allocation, &mut data)?;
                            remote = Some(data[view.offset as usize..view.offset as usize + size].to_vec());
                        }
                    }
                }
                let bytes = if let Some(data) = &remote { data.as_slice() } else { self.memory.read(address, size)? };
                Ok(serde_json::json!({
                    "slot": parameter.slot,
                    "name": parameter.name,
                    "data": bytes,
                }))
            })
            .collect::<Result<Vec<_>, Error>>()?;
        let bindings = self
            .manifest
            .bindings
            .iter()
            .zip(&self.bindings)
            .map(|(spec, allocation)| {
                serde_json::json!({"name":spec.name, "output":spec.output, "alias":spec.alias,
                "address":allocation.device, "bytes":allocation.bytes})
            })
            .collect::<Vec<_>>();
        let buffers = self
            .buffers
            .iter()
            .copied()
            .enumerate()
            .map(|(index, bound)| {
                Ok(serde_json::json!({"index":index,
                "device":bound.address(0, manifest::Space::Device)?,
                "host":bound.address(0, manifest::Space::Host)?}))
            })
            .collect::<Result<Vec<_>, Error>>()?;
        Ok(serde_json::json!({"parameters":parameters,"bindings":bindings,"buffers":buffers}))
    }
    pub fn run(&mut self) -> Result<(), Error> {
        self.attempt(Self::run_inner)
    }
    fn run_inner(&mut self) -> Result<(), Error> {
        let lock = self.device.bus_lock();
        let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
        // Always wait here: it orders queued warps, uploads and state commits
        // before the graph and renews the dispatcher's deadline.
        self.synchronize()?;
        if let Some(position) = self.device.dispatch_position()? {
            let index = self
                .manifest
                .buffers
                .iter()
                .position(|buffer| {
                    matches!(buffer,
                manifest::Buffer::Placeholder { tag, .. } if tag == "put_value_compute_0")
                })
                .ok_or(Error::Contract("HCQ compute position buffer missing"))?;
            self.buffers[index].write(
                0,
                &position.to_le_bytes(),
                &mut self.memory,
                &mut self.device,
            )?;
        }
        if let Some(table) = &self.manifest.input_table {
            let view = *self
                .manifest
                .arguments
                .get(table.argument)
                .ok_or(Error::Contract("HCQ input table argument missing"))?;
            let buffer = storage::buffer(&self.buffers, view)?;
            for (index, entry) in table.entries.iter().enumerate() {
                let binding = self.bindings[entry.slot];
                let value = binding
                    .device
                    .checked_add(entry.offset)
                    .ok_or(Error::Contract("HCQ input address overflow"))?;
                let offset = view
                    .offset
                    .checked_add(
                        u64::try_from(index)
                            .map_err(|_| Error::Contract("HCQ table offset overflow"))?
                            * 8,
                    )
                    .ok_or(Error::Contract("HCQ table offset overflow"))?;
                buffer.write(
                    offset,
                    &value.to_le_bytes(),
                    &mut self.memory,
                    &mut self.device,
                )?;
            }
        }
        self.busy.fill(true);
        self.execution.run(&mut self.memory, &mut self.device)
    }
    /// Make the last run's `next_state_*` the next run's `state_*` with one
    /// on-device copy batch. Call it only for a run whose outputs were accepted:
    /// skipping it leaves the recurrent state exactly as before that run.
    pub fn commit_recurrent(&mut self) -> Result<(), Error> {
        self.attempt(|model| {
            if model.recurrent.is_empty() {
                return Ok(());
            }
            let lock = model.device.bus_lock();
            let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
            let touched = model
                .recurrent
                .iter()
                .flat_map(|pair| [pair.state, pair.next])
                .collect::<Vec<_>>();
            model.settle(&touched)?;
            let copies = model
                .recurrent
                .iter()
                .map(|pair| (model.bindings[pair.state], model.bindings[pair.next]))
                .collect::<Vec<_>>();
            for &index in &touched {
                model.busy[index] = true;
            }
            model.device.copy(&copies)
        })
    }
    /// Clear recurrent queues after synthetic validation without reallocating
    /// GPU assets or restarting the source's USB dispatcher queue.
    pub fn reset_recurrent(&mut self) -> Result<(), Error> {
        self.attempt(|model| {
            let lock = model.device.bus_lock();
            let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
            model.settle_all()?;
            let zeroes = vec![0; 256 << 10];
            for (binding, allocation) in model.manifest.bindings.iter().zip(&model.bindings) {
                if binding.output || !binding.name.starts_with("state_") {
                    continue;
                }
                let mut offset = 0;
                while offset < binding.bytes {
                    let count = (binding.bytes - offset).min(zeroes.len() as u64) as usize;
                    model.device.write(*allocation, offset, &zeroes[..count])?;
                    offset += count as u64;
                }
            }
            Ok(())
        })
    }
    /// Feed the constant inputs this model declares (BCM `behavior_cond` =
    /// 1.0). Recurrent resets clear only `state_*`, so once is enough.
    pub fn write_constant_inputs(&mut self) -> Result<Vec<&'static str>, Error> {
        let constants = self.manifest.constant_inputs();
        for (name, bytes) in &constants {
            self.write_input(name, bytes)?;
        }
        Ok(constants.into_iter().map(|(name, _)| name).collect())
    }
    pub fn write_input(&mut self, name: &str, bytes: &[u8]) -> Result<(), Error> {
        self.write_inputs(&[(name, bytes)])
    }
    /// Write a frame's inputs under one bus lock. Every name and size is checked
    /// before any byte moves, and the host waits at most once, only if queued
    /// device work may still use one of the targets.
    pub fn write_inputs(&mut self, inputs: &[(&str, &[u8])]) -> Result<(), Error> {
        self.attempt(|model| {
            let targets = inputs
                .iter()
                .map(|(name, bytes)| model.binding(name, false, bytes.len()))
                .collect::<Result<Vec<_>, _>>()?;
            let lock = model.device.bus_lock();
            let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
            model.settle(&targets)?;
            for (&index, (_, bytes)) in targets.iter().zip(inputs) {
                model.device.write(model.bindings[index], 0, bytes)?;
            }
            Ok(())
        })
    }
    pub fn read_output(&mut self, name: &str, bytes: &mut [u8]) -> Result<(), Error> {
        self.attempt(|model| model.read_output_inner(name, bytes))
    }
    /// Read a float32 output and accept the run only if every value is finite:
    /// then its recurrent state is committed. A rejected run (never published)
    /// leaves the state as it was before that run. Returns whether it was accepted.
    pub fn read_and_commit(&mut self, name: &str, bytes: &mut [u8]) -> Result<bool, Error> {
        self.read_output(name, bytes)?;
        let finite = bytes
            .chunks_exact(4)
            .all(|value| f32::from_le_bytes([value[0], value[1], value[2], value[3]]).is_finite());
        if finite {
            self.commit_recurrent()?;
        }
        Ok(finite)
    }
    fn read_output_inner(&mut self, name: &str, bytes: &mut [u8]) -> Result<(), Error> {
        let lock = self.device.bus_lock();
        let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
        let index = self.binding(name, true, bytes.len())?;
        self.settle(&[index])?;
        self.device.read(self.bindings[index], bytes)
    }
    /// Run `action` on one input binding's allocation, such as queueing the warp
    /// that fills `new_img`. The action may queue device work on that binding
    /// only; any other access must wait for its own completion.
    pub fn prepare_input(
        &mut self,
        name: &str,
        action: impl FnOnce(&mut D, Allocation) -> Result<(), Error>,
    ) -> Result<(), Error> {
        self.attempt(|model| {
            let index = model
                .manifest
                .bindings
                .iter()
                .position(|b| b.name == name && !b.output)
                .ok_or(Error::Contract("HCQ input binding missing"))?;
            let lock = model.device.bus_lock();
            let _guard = lock.as_ref().map(|lock| lock.enter()).transpose()?;
            model.settle(&[index])?;
            // The action may queue device work on this binding (the warp).
            model.busy[index] = true;
            action(&mut model.device, model.bindings[index])
        })
    }
    pub fn output_size(&self, name: &str) -> Result<usize, Error> {
        let binding = self
            .manifest
            .bindings
            .iter()
            .find(|b| b.output && b.name == name)
            .ok_or(Error::Contract("HCQ output binding missing"))?;
        usize::try_from(binding.bytes).map_err(|_| Error::Contract("HCQ output size overflow"))
    }
    fn binding(&self, name: &str, output: bool, bytes: usize) -> Result<usize, Error> {
        self.manifest
            .bindings
            .iter()
            .position(|b| b.name == name && b.output == output && b.bytes == bytes as u64)
            .ok_or(Error::Contract("HCQ tensor name or byte size mismatch"))
    }
}
