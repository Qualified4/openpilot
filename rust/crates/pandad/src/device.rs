use crate::health::{CanHealth, Health};
use serde::{Deserialize, Serialize};

const MAX_SERIAL_READS: usize = 16;

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
pub struct Control {
    pub request: u8,
    pub value: u16,
    pub index: u16,
    #[serde(default)]
    pub timeout_ms: u32,
}

impl Control {
    pub const fn new(request: u8, value: u16, index: u16) -> Self {
        Self {
            request,
            value,
            index,
            timeout_ms: 0,
        }
    }
}

pub trait Transport {
    type Error;
    fn control_read(&self, command: Control, output: &mut [u8]) -> Result<i32, Self::Error>;
    fn control_write(&self, command: Control) -> Result<i32, Self::Error>;
}

#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("Panda transport failed: {0}")]
    Transport(E),
    #[error("Panda returned {returned} bytes for a {capacity}-byte buffer")]
    ReadLength { returned: i32, capacity: usize },
    #[error("Panda firmware out of date. Run pandad.py to update.")]
    FirmwareOutdated,
}

pub struct Device<T> {
    transport: T,
    hardware_type: u8,
    bus_offset: u32,
}

impl<T: Transport> Device<T> {
    pub fn connect(transport: T, bus_offset: u32) -> Result<Self, Error<T::Error>> {
        let mut device = Self {
            transport,
            hardware_type: 0,
            bus_offset,
        };
        let (_, hardware) = device.read::<1>(Control::new(0xc1, 0, 0))?;
        device.hardware_type = hardware[0];
        device.control(Control::new(0xc0, 0, 0))?;
        Ok(device)
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }
    pub const fn hardware_type(&self) -> u8 {
        self.hardware_type
    }
    pub const fn bus_offset(&self) -> u32 {
        self.bus_offset
    }

    pub fn control(&self, command: Control) -> Result<(), Error<T::Error>> {
        self.transport
            .control_write(command)
            .map_err(Error::Transport)?;
        Ok(())
    }

    fn read<const N: usize>(&self, command: Control) -> Result<(i32, [u8; N]), Error<T::Error>> {
        let mut bytes = [0; N];
        let count = self
            .transport
            .control_read(command, &mut bytes)
            .map_err(Error::Transport)?;
        if count > 0 && usize::try_from(count).map_or(true, |count| count > N) {
            return Err(Error::ReadLength {
                returned: count,
                capacity: N,
            });
        }
        Ok((count, bytes))
    }

    /// None also for a short reply: read on, its zeros are an ignition that is off.
    pub fn health(&self) -> Result<Option<Health>, Error<T::Error>> {
        let (count, bytes) = self.read(Control::new(0xd2, 0, 0))?;
        Ok((count == bytes.len() as i32).then(|| Health::from_packet(&bytes)))
    }

    pub fn can_health(&self, bus: u16) -> Result<Option<CanHealth>, Error<T::Error>> {
        let (count, bytes) = self.read(Control::new(0xc2, bus, 0))?;
        Ok((count == bytes.len() as i32).then(|| CanHealth::from_packet(&bytes)))
    }

    pub fn fan_speed(&self) -> Result<u16, Error<T::Error>> {
        let (_, bytes) = self.read(Control::new(0xb2, 0, 0))?;
        Ok(u16::from_le_bytes(bytes))
    }

    pub fn serial(&self) -> Result<Option<Vec<u8>>, Error<T::Error>> {
        let (count, bytes) = self.read::<16>(Control::new(0xd0, 0, 0))?;
        Ok((count >= 0).then(|| {
            let end = bytes
                .iter()
                .position(|byte| *byte == 0)
                .unwrap_or(bytes.len());
            bytes[..end].to_vec()
        }))
    }

    pub fn serial_read(&self, port: u16) -> Result<Vec<u8>, Error<T::Error>> {
        let mut result = Vec::new();
        // Bound debug draining so the periodic state and heartbeat loop can run.
        for _ in 0..MAX_SERIAL_READS {
            let (count, bytes) = self.read::<64>(Control::new(0xe0, port, 0))?;
            if count <= 0 {
                return Ok(result);
            }
            let length = usize::try_from(count).map_err(|_| Error::ReadLength {
                returned: count,
                capacity: 64,
            })?;
            result.extend_from_slice(&bytes[..length]);
        }
        Ok(result)
    }

    pub fn firmware_signature(&self) -> Result<Option<[u8; 128]>, Error<T::Error>> {
        let (first_count, first) = self.read::<64>(Control::new(0xd3, 0, 0))?;
        let (second_count, second) = self.read::<64>(Control::new(0xd4, 0, 0))?;
        if first_count != 64 || second_count != 64 {
            return Ok(None);
        }
        let mut signature = [0; 128];
        signature[..64].copy_from_slice(&first);
        signature[64..].copy_from_slice(&second);
        Ok(Some(signature))
    }

    pub fn configure(
        &self,
        loopback: bool,
        skip_firmware_check: bool,
        mut read_file: impl FnMut(&str) -> Vec<u8>,
    ) -> Result<(), Error<T::Error>> {
        if loopback {
            self.control(Control::new(0xe5, 1, 0))?;
        }
        for bus in 0..3 {
            self.control(Control::new(0xe8, bus, 1))?;
        }
        let mut matches = false;
        if let Some(signature) = self.firmware_signature()? {
            'paths: for directory in ["../../../panda/board/obj/", "../../panda/board/obj/"] {
                for filename in ["panda.bin.signed", "panda_h7.bin.signed"] {
                    let content = read_file(&format!("{directory}{filename}"));
                    if content.ends_with(&signature) {
                        matches = true;
                        break 'paths;
                    }
                }
            }
        }
        if !matches && !skip_firmware_check {
            return Err(Error::FirmwareOutdated);
        }
        Ok(())
    }
}

#[cfg(test)]
mod serial_tests {
    use super::*;
    use std::{cell::RefCell, collections::VecDeque};

    struct Serial(RefCell<VecDeque<Result<i32, &'static str>>>);

    impl Transport for Serial {
        type Error = &'static str;

        fn control_read(&self, command: Control, bytes: &mut [u8]) -> Result<i32, Self::Error> {
            assert_eq!(command, Control::new(0xe0, 0, 0));
            let mut pending = self.0.borrow_mut();
            let value = pending.pop_front().expect("unexpected debug read");
            bytes.fill(u8::try_from(pending.len()).unwrap_or(0));
            value
        }

        fn control_write(&self, _: Control) -> Result<i32, Self::Error> {
            unreachable!()
        }
    }

    fn device(counts: impl IntoIterator<Item = Result<i32, &'static str>>) -> Device<Serial> {
        Device {
            transport: Serial(RefCell::new(counts.into_iter().collect())),
            hardware_type: 0,
            bus_offset: 0,
        }
    }

    #[test]
    fn upstream_port_serial_read_drains_rest_on_next_poll() {
        let panda = device(std::iter::repeat_n(Ok(64), 17).chain([Ok(0)]));
        let first = panda.serial_read(0).unwrap();
        assert_eq!(first.len(), 0x400);
        assert_eq!(first[0], 17);
        assert_eq!(first[15 * 64], 2);
        assert_eq!(panda.serial_read(0).unwrap(), vec![1; 64]);

        for empty in [0, -1] {
            assert!(device([Ok(empty)]).serial_read(0).unwrap().is_empty());
            assert_eq!(device([Ok(4), Ok(empty)]).serial_read(0).unwrap().len(), 4);
        }
    }

    #[test]
    fn upstream_port_serial_read_keeps_transport_and_length_errors() {
        assert!(matches!(
            device([Ok(65)]).serial_read(0),
            Err(Error::ReadLength { .. })
        ));
        assert!(matches!(
            device([Ok(4), Err("read")]).serial_read(0),
            Err(Error::Transport("read"))
        ));
    }

    /// Answers every read with the first `0` bytes of a packet full of ones.
    struct Short(i32);
    impl Transport for Short {
        type Error = ();
        fn control_read(&self, _: Control, output: &mut [u8]) -> Result<i32, ()> {
            if let Ok(count) = usize::try_from(self.0) {
                output[..count].fill(1);
            }
            Ok(self.0)
        }
        fn control_write(&self, _: Control) -> Result<i32, ()> {
            unreachable!("health only reads")
        }
    }

    #[test]
    fn a_short_health_reply_is_no_ignition_that_is_off() {
        let panda = |count| Device {
            transport: Short(count),
            hardware_type: 0,
            bus_offset: 0,
        };
        for count in -1..=64 {
            if let Some(health) = panda(count.min(59)).health().unwrap() {
                assert_eq!((count.min(59), health.ignition_line), (59, 1));
            }
            assert_eq!(panda(count).can_health(0).unwrap().is_some(), count == 64);
        }
        assert!(panda(59).health().unwrap().is_some());
    }
}
