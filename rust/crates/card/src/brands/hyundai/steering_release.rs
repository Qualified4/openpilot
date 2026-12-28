//! Button-only release for Hyundai CAN-FD torque steering.
//! The panda fork does not reject steering limit violations.
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

#[derive(Default)]
enum Phase {
    #[default]
    Off,
    Active,
    Decay {
        step: f64,
        ticks: u8,
        start: u64,
    },
    Tail,
}

#[derive(Default)]
pub(super) struct Release {
    phase: Phase,
    enabled: bool,
    button: Option<(u64, u8)>,
    last: u64,
}

pub(super) struct Input<'a> {
    pub car: car_state::Reader<'a>,
    pub now: u64,
    pub ready: bool,
    pub impact: bool,
    pub template: bool,
    pub active: bool,
    pub request: bool,
}

impl Release {
    pub fn update(&mut self, i: Input<'_>, previous: f64, normal: f64) -> (f64, bool) {
        let cs = i.car;
        let continuous = matches!(i.now.checked_sub(self.last), Some(1..=30_000_000));
        self.last = i.now;
        // Only cruise button handling clears latEnabled. Consume the edge once.
        self.button = if !continuous || cs.get_lat_enabled() {
            None
        } else if self.enabled {
            Some((i.now, 0))
        } else {
            self.button
                .filter(|&(time, age)| age < 15 && i.now - time <= 150_000_000)
                .map(|(time, age)| (time, age + 1))
        };
        self.enabled = cs.get_lat_enabled();
        let phase = std::mem::take(&mut self.phase);
        if i.active {
            if i.request && normal != 0. {
                self.phase = Phase::Active;
            }
            return (normal, i.request);
        }
        let button = self.button.take().is_some();
        let off = (0., false);
        let (step, ticks, start) = match phase {
            Phase::Active if button => ((previous.abs() / 40.).ceil().clamp(3., 10.), 0, i.now),
            Phase::Decay { step, ticks, start } => (step, ticks, start),
            _ => return off,
        };
        let opposition = -previous.signum() * f64::from(cs.get_steering_torque());
        if !continuous
            || ticks >= 50
            || i.now - start >= 500_000_000
            || !i.ready
            || !i.template
            || i.impact
            || !cs.get_can_valid()
            || cs.get_steer_fault_temporary()
            || cs.get_steer_fault_permanent()
            || cs.get_standstill()
            || cs.get_gear_shifter() != Ok(GearShifter::Drive)
            || !cs.get_v_ego().is_finite()
            || cs.get_v_ego() < 8.3
            || !cs.get_steering_angle_deg().is_finite()
            || cs.get_steering_angle_deg().abs() >= 85.
            || cs.get_stock_aeb()
            || cs.get_stock_fcw()
            || !cs.get_a_ego().is_finite()
            || cs.get_a_ego() <= -4.
            || !opposition.is_finite()
            || opposition >= 600.
            || !previous.is_finite()
            || previous == 0.
            || previous.abs() > 500.
        {
            return off;
        }
        // Subtract from magnitude only. Even with custom limits never start
        // a sequence that cannot reach zero within 50 steps of at most 10.
        let amount = if opposition >= 250. { 10. } else { step };
        let remaining = (previous.abs() - amount).max(0.);
        self.phase = if remaining == 0. {
            Phase::Tail
        } else {
            Phase::Decay {
                step,
                ticks: ticks + 1,
                start,
            }
        };
        (remaining.copysign(previous), true)
    }
}

#[cfg(test)]
mod tests;
