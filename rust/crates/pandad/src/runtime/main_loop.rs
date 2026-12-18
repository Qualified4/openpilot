use super::{
    effects::{Effects, PeripheralEffects},
    hwmon::Hwmon,
    platform, Error, Shared,
};
use crate::{
    can_io::BulkTransport, device::Control, inputs::Inputs, peripheral::Peripheral, safety::Safety,
    state, state_wire,
};
use openpilot_cereal::{car_capnp::car_params::SafetyModel, log_capnp::event};
use openpilot_messaging::{runtime::PubMaster, services};
use openpilot_msgq::{MultiSubscriber, Subscription};
use openpilot_params::Params;
use std::{sync::atomic::Ordering, time::Duration};

struct InputReader {
    subscriber: MultiSubscriber,
    state: Inputs,
}

impl InputReader {
    fn new(names: &[&str]) -> Result<Self, Error> {
        let specifications = names
            .iter()
            .map(|name| {
                let service =
                    services::lookup(name).ok_or(Error::Contract("missing Panda input service"))?;
                Ok(Subscription {
                    endpoint: name,
                    capacity: service.queue_size,
                    polled: true,
                })
            })
            .collect::<Result<Vec<_>, Error>>()?;
        let simulation = std::env::var_os("SIMULATION").is_some_and(|value| value == "1");
        let frequency = services::lookup("selfdriveState")
            .ok_or(Error::Contract("missing selfdriveState service"))?
            .frequency as f32;
        Ok(Self {
            subscriber: MultiSubscriber::for_runtime(&specifications)?,
            state: Inputs::new(simulation, frequency),
        })
    }

    fn update(&mut self) -> Result<u64, Error> {
        let ready = self.subscriber.poll_ready(Duration::ZERO)?;
        let now = platform::now_ns();
        let mut messages = Vec::with_capacity(ready.len());
        for index in ready {
            if let Some(bytes) = self.subscriber.receive_one(index)? {
                messages.push(bytes);
            }
        }
        self.state.update(now, &messages)?;
        Ok(now)
    }
}

fn peripheral_state(
    shared: &Shared,
    publisher: &mut PubMaster,
    hwmon: &Hwmon,
) -> Result<(), Error> {
    let Some((mut voltage, mut current)) = hwmon.sample() else {
        return Ok(());
    };
    let panda = &shared.pandas[0];
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(platform::now_ns());
    event.set_valid(panda.transport().comms_healthy());
    let mut output = event.init_peripheral_state();
    state_wire::raw_enum(
        output.reborrow().into(),
        "pandaType",
        u16::from(panda.hardware_type()),
    )?;
    if voltage == 0 && current == 0 {
        if let Some(health) = panda.health()? {
            voltage = health.voltage;
            current = health.current;
        }
    }
    output.set_voltage(voltage);
    output.set_current(current);
    output.set_fan_speed_rpm(panda.fan_speed()?);
    publisher.send(
        "peripheralState",
        &capnp::serialize::write_message_to_words(&message),
    )?;
    Ok(())
}

pub fn run(shared: &Shared, hwmon: &Hwmon, frames: Option<u64>) -> Result<(), Error> {
    let params = Params::for_runtime()?;
    let mut rate = platform::RateKeeper::new();
    let mut state_inputs = InputReader::new(&["selfdriveState"])?;
    let mut publisher = PubMaster::for_runtime(&["pandaStates", "peripheralState"])?;
    let mut safety = Safety::default();
    let mut state_publisher = state::Publisher::default();
    let mut peripheral = Peripheral::default();
    let mut peripheral_inputs = InputReader::new(&["deviceState", "driverCameraState"])?;
    let identities = shared
        .pandas
        .iter()
        .map(|panda| state::Identity {
            hardware_type: panda.hardware_type(),
            serial: panda.transport().serial().to_vec(),
        })
        .collect::<Vec<_>>();
    let mut engaged = false;
    let mut onroad = false;
    let result = (|| {
        while shared.connected() {
            if rate.frame.is_multiple_of(5) {
                peripheral_inputs.update()?;
                let input = peripheral_inputs
                    .state
                    .peripheral(platform::now_ns(), !shared.no_fan_control);
                let mut output = PeripheralEffects {
                    panda: &shared.pandas[0],
                    params: &params,
                    hardware: &shared.hardware,
                    error: None,
                };
                peripheral.update(input, &mut output)?;
                if let Some(error) = output.error {
                    return Err(error);
                }
            }
            if rate.frame.is_multiple_of(10) {
                let now = state_inputs.update()?;
                engaged = state_inputs.state.engaged(now);
                onroad = peripheral_inputs.state.started();
                shared.onroad.store(onroad, Ordering::Relaxed);
                let mut effects = Effects {
                    pandas: &shared.pandas,
                    identities: &identities,
                    factory: &shared.factory,
                    params: &params,
                    publisher: &mut publisher,
                    stop: &shared.stop,
                    logs: &shared.logs,
                    publication_ns: platform::now_ns(),
                };
                let ignition = state_publisher.update(
                    state::Input {
                        onroad,
                        engaged,
                        spoofing_started: shared.spoofing_started,
                    },
                    &mut effects,
                )?;
                safety.configure(onroad && ignition.unwrap_or(true), &mut effects)?;
            }
            if rate.frame.is_multiple_of(50) {
                peripheral_state(shared, &mut publisher, hwmon)?;
            }
            if rate.frame.is_multiple_of(10) {
                for (index, panda) in shared.pandas.iter().enumerate() {
                    let serial = panda.serial_read(0)?;
                    if !serial.is_empty() {
                        shared.logs.serial(index, &serial);
                    }
                }
            }
            rate.keep_time()?;
            if frames == Some(rate.frame) {
                shared.stop.store(true, Ordering::Relaxed);
            }
        }
        Ok(())
    })();
    result?;
    if onroad && !engaged {
        for panda in &shared.pandas {
            if panda.transport().connected() {
                panda.control(Control::new(0xdc, u16::from(SafetyModel::NoOutput), 0))?;
            }
        }
    }
    Ok(())
}
