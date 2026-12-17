use super::{
    ButtonType, CarInputs, CarSpecificEvents, CarSpecificParams, Error, GearShifter,
    BLUETOOTH_CANCEL, MAX_CTRL_SPEED, PARK_SHUTDOWN_HOLD_FRAMES,
};
use crate::{events::Catalog, state::EventType};
use openpilot_cereal::log_capnp::onroad_event::EventName;

/// The source accepts extra_gears but never reads it; it imposes no extra gear gate.
pub struct CommonOptions<'a> {
    pub extra_gears: &'a [GearShifter],
    pub pcm_enable: bool,
    pub allow_enable: bool,
    pub allow_button_cancel: bool,
}

impl Default for CommonOptions<'_> {
    fn default() -> Self {
        Self {
            extra_gears: &[],
            pcm_enable: true,
            allow_enable: true,
            allow_button_cancel: true,
        }
    }
}

impl CarSpecificEvents {
    pub(super) fn common<P: CarSpecificParams>(
        &mut self,
        input: &CarInputs,
        options: CommonOptions<'_>,
        params: &mut P,
        catalog: &Catalog,
    ) -> Result<Vec<EventName>, Error<P::Error>> {
        let cs = &input.current;
        let prev = &input.previous;
        let mut events = Vec::new();
        let gates = [
            (cs.door_open && !self.mute_door, EventName::DoorOpen),
            (
                cs.seatbelt_unlatched && !self.mute_seatbelt,
                EventName::SeatbeltNotLatched,
            ),
            (cs.gear_shifter == GearShifter::Park, EventName::WrongGear),
            (
                cs.gear_shifter == GearShifter::Neutral,
                EventName::WrongGear,
            ),
            (
                cs.gear_shifter == GearShifter::Reverse,
                EventName::ReverseGear,
            ),
            (!cs.cruise_state.available, EventName::WrongCarMode),
            (cs.esp_disabled, EventName::EspDisabled),
            (cs.esp_active, EventName::EspActive),
            (cs.stock_fcw, EventName::StockFcw),
            (cs.stock_aeb, EventName::StockAeb),
            (cs.v_ego > MAX_CTRL_SPEED, EventName::SpeedTooHigh),
            (cs.cruise_state.non_adaptive, EventName::WrongCruiseMode),
            (
                cs.brake_hold_active && self.cp.openpilot_longitudinal_control,
                EventName::BrakeHold,
            ),
            (cs.parking_brake, EventName::ParkBrake),
            (cs.acc_faulted, EventName::AccFaulted),
            (cs.steering_pressed, EventName::SteerOverride),
            (
                cs.brake_pressed && cs.standstill,
                EventName::PreEnableStandstill,
            ),
            (cs.gas_pressed, EventName::GasPressedOverride),
            (cs.vehicle_sensors_invalid, EventName::VehicleSensorsInvalid),
            (cs.invalid_lkas_setting, EventName::InvalidLkasSetting),
            (cs.low_speed_alert, EventName::BelowSteerSpeed),
            (cs.button_enable, EventName::ButtonEnable),
            (
                self.cp.pcm_cruise
                    && cs.activate_cruise == BLUETOOTH_CANCEL
                    && prev.activate_cruise != BLUETOOTH_CANCEL,
                EventName::ButtonCancel,
            ),
        ];
        events.extend(
            gates
                .into_iter()
                .filter_map(|(gate, event)| gate.then_some(event)),
        );
        for button in &cs.button_events {
            if button.kind == ButtonType::Cancel
                && (options.allow_button_cancel || !self.cp.pcm_cruise)
            {
                events.push(EventName::ButtonCancel);
                self.park_cancel_frames = button.pressed.then_some(0);
            }
        }
        // joongyu01 f56535c32: in Park, shut down only after CANCEL is held for 1 s
        // so a brief brush of the pause button does not power the device down.
        if cs.gear_shifter == GearShifter::Park {
            if let Some(frames) = self.park_cancel_frames.as_mut() {
                *frames = frames.checked_add(1).ok_or(Error::CounterOverflow)?;
                if *frames >= PARK_SHUTDOWN_HOLD_FRAMES && !self.do_shutdown {
                    self.do_shutdown = true;
                    params
                        .put_bool("DoShutdown", true)
                        .map_err(Error::Parameter)?;
                }
            }
        } else {
            self.park_cancel_frames = None;
        }
        self.steering_unpressed = if cs.steering_pressed {
            0
        } else {
            self.steering_unpressed
                .checked_add(1)
                .ok_or(Error::CounterOverflow)?
        };
        if cs.steer_fault_temporary {
            let standstill_transient = matches!(self.cp.brand, super::Brand::Tesla)
                && (cs.standstill || cs.cruise_state.standstill || cs.v_ego.abs() < 0.5);
            self.tesla_standstill_steer_fault_frames = if standstill_transient {
                self.tesla_standstill_steer_fault_frames
                    .checked_add(1)
                    .ok_or(Error::CounterOverflow)?
            } else {
                0
            };
            if !(standstill_transient && self.tesla_standstill_steer_fault_frames < 200) {
                if cs.steering_pressed && (!prev.steer_fault_temporary || self.no_steer_warning) {
                    self.no_steer_warning = true;
                } else {
                    self.no_steer_warning = false;
                    if self.silent_steer_warning > 0
                        || cs.standstill
                        || self.steering_unpressed < 150
                    {
                        self.silent_steer_warning = self
                            .silent_steer_warning
                            .checked_add(1)
                            .ok_or(Error::CounterOverflow)?;
                        if self.silent_steer_warning > 20 {
                            events.push(EventName::SteerTempUnavailableSilent);
                        }
                    } else {
                        events.push(EventName::SteerTempUnavailable);
                    }
                }
            }
        } else {
            self.tesla_standstill_steer_fault_frames = 0;
            self.no_steer_warning = false;
            self.silent_steer_warning = 0;
        }
        if cs.steer_fault_permanent {
            events.push(EventName::SteerUnavailable);
        }
        if options.pcm_enable {
            if cs.cruise_state.enabled && !prev.cruise_state.enabled && options.allow_enable {
                events.push(EventName::PcmEnable);
            } else if !cs.cruise_state.enabled {
                events.push(EventName::PcmDisable);
            }
        }
        if !self.cp.pcm_cruise {
            if cs.activate_cruise > 0 && prev.activate_cruise <= 0 {
                let no_entry = events.iter().any(|event| {
                    catalog.get(*event).is_some_and(|definition| {
                        definition
                            .definitions
                            .iter()
                            .any(|item| item.category == EventType::NoEntry)
                    })
                });
                if !no_entry {
                    events.push(EventName::ButtonEnable);
                }
            } else if cs.activate_cruise < 0 && prev.activate_cruise >= 0 {
                events.push(EventName::ButtonCancel);
            }
            if cs.soft_hold_active > 0 {
                events.push(EventName::SoftHold);
            }
        }
        Ok(events)
    }

    /// Direct source-compatible common policy, including independently callable options.
    pub fn create_common_events<P: CarSpecificParams>(
        &mut self,
        input: &CarInputs,
        params: &mut P,
        context: (&Catalog, CommonOptions<'_>),
    ) -> Result<Vec<EventName>, Error<P::Error>> {
        let mut events = self.common(input, context.1, params, context.0)?;
        events.sort_by_key(|event| u16::from(*event));
        Ok(events)
    }
}

#[cfg(test)]
mod park_cancel_shutdown_tests {
    use super::*;
    use crate::car_specific::{
        Brand, Button, CarControl, CarParams, CarState, CruiseState, NetworkLocation,
    };
    use std::collections::HashMap;

    #[derive(Default)]
    struct MemParams(HashMap<String, bool>);

    impl CarSpecificParams for MemParams {
        type Error = ();
        fn get_bool(&mut self, key: &str) -> Result<bool, ()> {
            Ok(*self.0.get(key).unwrap_or(&false))
        }
        fn put_bool(&mut self, key: &str, value: bool) -> Result<(), ()> {
            self.0.insert(key.to_owned(), value);
            Ok(())
        }
    }

    fn make() -> CarSpecificEvents {
        CarSpecificEvents::new(CarParams {
            brand: Brand::Hyundai,
            min_steer_speed: 0.,
            min_enable_speed: 0.,
            pcm_cruise: false,
            openpilot_longitudinal_control: true,
            network_location: NetworkLocation::FwdCamera,
        })
    }

    fn state(gear: GearShifter, press: Option<bool>) -> CarState {
        CarState {
            v_ego: 0.,
            v_cruise: 0.,
            carrot_cruise: 0,
            door_open: false,
            seatbelt_unlatched: false,
            gear_shifter: gear,
            cruise_state: CruiseState {
                enabled: false,
                available: true,
                standstill: true,
                non_adaptive: false,
            },
            esp_disabled: false,
            esp_active: false,
            stock_fcw: false,
            stock_aeb: false,
            brake_hold_active: false,
            parking_brake: false,
            acc_faulted: false,
            steering_pressed: false,
            brake_pressed: false,
            brake: 0.,
            standstill: true,
            gas_pressed: false,
            vehicle_sensors_invalid: false,
            invalid_lkas_setting: false,
            low_speed_alert: false,
            button_enable: false,
            activate_cruise: 0,
            button_events: press
                .map(|pressed| Button {
                    kind: ButtonType::Cancel,
                    pressed,
                })
                .into_iter()
                .collect(),
            steer_fault_temporary: false,
            steer_fault_permanent: false,
            soft_hold_active: 0,
        }
    }

    fn step(
        ev: &mut CarSpecificEvents,
        params: &mut MemParams,
        catalog: &Catalog,
        gear: GearShifter,
        press: Option<bool>,
    ) -> bool {
        let cs = state(gear, press);
        let input = CarInputs {
            current: cs.clone(),
            previous: cs,
            control: CarControl {
                enabled: false,
                accel: 0.,
            },
        };
        ev.create_common_events(&input, params, (catalog, CommonOptions::default()))
            .unwrap();
        params.get_bool("DoShutdown").unwrap()
    }

    #[test]
    fn hold_for_one_second_in_park_shuts_down() {
        let mut ev = make();
        let mut params = MemParams::default();
        let catalog = Catalog::load(false).unwrap();
        assert!(!step(
            &mut ev,
            &mut params,
            &catalog,
            GearShifter::Park,
            Some(true)
        ));
        for _ in 0..(PARK_SHUTDOWN_HOLD_FRAMES - 2) {
            assert!(!step(
                &mut ev,
                &mut params,
                &catalog,
                GearShifter::Park,
                None
            ));
        }
        assert!(step(
            &mut ev,
            &mut params,
            &catalog,
            GearShifter::Park,
            None
        ));
    }

    #[test]
    fn brush_or_short_press_does_not_shut_down() {
        let mut ev = make();
        let mut params = MemParams::default();
        let catalog = Catalog::load(false).unwrap();
        assert!(!step(
            &mut ev,
            &mut params,
            &catalog,
            GearShifter::Park,
            Some(true)
        ));
        for _ in 0..(PARK_SHUTDOWN_HOLD_FRAMES / 2) {
            assert!(!step(
                &mut ev,
                &mut params,
                &catalog,
                GearShifter::Park,
                None
            ));
        }
        assert!(!step(
            &mut ev,
            &mut params,
            &catalog,
            GearShifter::Park,
            Some(false)
        ));
        for _ in 0..(PARK_SHUTDOWN_HOLD_FRAMES * 2) {
            assert!(!step(
                &mut ev,
                &mut params,
                &catalog,
                GearShifter::Park,
                None
            ));
        }
    }

    #[test]
    fn hold_outside_park_does_not_count() {
        let mut ev = make();
        let mut params = MemParams::default();
        let catalog = Catalog::load(false).unwrap();
        assert!(!step(
            &mut ev,
            &mut params,
            &catalog,
            GearShifter::Drive,
            Some(true)
        ));
        for _ in 0..(PARK_SHUTDOWN_HOLD_FRAMES * 2) {
            assert!(!step(
                &mut ev,
                &mut params,
                &catalog,
                GearShifter::Park,
                None
            ));
        }
    }
}
