use super::*;
use capnp::message::Builder;

const DT: u64 = 10_000_000;
struct Drive {
    car: Builder<capnp::message::HeapAllocator>,
    release: Release,
    now: u64,
    torque: f64,
}
impl Drive {
    fn new(torque: f64) -> Self {
        let mut car = Builder::new_default();
        let mut cs = car.init_root::<car_state::Builder>();
        cs.set_gear_shifter(GearShifter::Drive);
        cs.set_can_valid(true);
        cs.set_v_ego(8.3);
        cs.set_lat_enabled(true);
        let mut d = Self {
            car,
            release: Release::default(),
            now: 0,
            torque,
        };
        assert_eq!(d.tick(true, ""), (torque, true));
        d.cs().set_lat_enabled(false);
        d
    }
    fn cs(&mut self) -> car_state::Builder<'_> {
        self.car.get_root().unwrap()
    }
    fn tick(&mut self, active: bool, fault: &str) -> (f64, bool) {
        self.now += DT;
        let i = Input {
            car: self.car.get_root_as_reader().unwrap(),
            now: self.now,
            active,
            request: active && fault != "no_req",
            ready: fault != "ready",
            template: fault != "template",
            impact: fault == "impact",
        };
        let result = self
            .release
            .update(i, self.torque, if active { self.torque } else { 0. });
        self.torque = result.0;
        result
    }
}

#[test]
fn monotone_to_single_zero_tail_then_off() {
    for initial in [288_f64, 409., 100., 30., 1.] {
        for sign in [-1., 1.] {
            let mut d = Drive::new(sign * initial);
            let step = (initial / 40.).ceil().clamp(3., 10.);
            for _ in 0..50 {
                let next = sign * (d.torque.abs() - step).max(0.);
                assert_eq!(d.tick(false, ""), (next, true));
                if next == 0. {
                    break;
                }
            }
            assert_eq!(d.torque, 0.);
            assert_eq!(d.tick(false, ""), (0., false));
            assert_eq!(d.tick(false, ""), (0., false));
        }
    }
}

#[test]
fn fail_closed_before_and_during_release() {
    for fault in [
        "temporary",
        "permanent",
        "invalid",
        "impact",
        "ready",
        "template",
        "slow",
        "stop",
        "gear",
        "angle",
        "aeb",
        "fcw",
        "brake",
        "opposition",
        "gap",
    ] {
        for during in [false, true] {
            let mut d = Drive::new(-288.);
            if during {
                assert_eq!(d.tick(false, ""), (-280., true));
            }
            match fault {
                "temporary" => d.cs().set_steer_fault_temporary(true),
                "permanent" => d.cs().set_steer_fault_permanent(true),
                "invalid" => d.cs().set_can_valid(false),
                "slow" => d.cs().set_v_ego(8.29),
                "stop" => d.cs().set_standstill(true),
                "gear" => d.cs().set_gear_shifter(GearShifter::Reverse),
                "angle" => d.cs().set_steering_angle_deg(-85.),
                "aeb" => d.cs().set_stock_aeb(true),
                "fcw" => d.cs().set_stock_fcw(true),
                "brake" => d.cs().set_a_ego(-4.),
                "opposition" => d.cs().set_steering_torque(600.),
                "gap" => d.now += 2 * DT + 1,
                _ => {}
            }
            assert_eq!(d.tick(false, fault), (0., false), "{fault}");
            assert_eq!(d.tick(false, ""), (0., false));
        }
    }
}

#[test]
fn requires_recent_button_and_previous_request() {
    for age in [0, 15, 16] {
        let mut d = Drive::new(100.);
        for _ in 0..age {
            d.tick(true, "");
        }
        assert_eq!(
            d.tick(false, ""),
            if age <= 15 { (97., true) } else { (0., false) }
        );
    }
    let mut d = Drive::new(100.);
    d.cs().set_lat_enabled(true);
    assert_eq!(d.tick(false, ""), (0., false));
    let mut d = Drive::new(100.);
    d.tick(true, "no_req");
    assert_eq!(d.tick(false, ""), (0., false));
    let mut d = Drive::new(0.);
    assert_eq!(d.tick(false, ""), (0., false));
}

#[test]
fn opposition_thresholds_and_reengage() {
    let mut d = Drive::new(288.);
    for (driver, expected) in [(-249., 280.), (-250., 270.), (-599., 260.), (600., 252.)] {
        d.cs().set_steering_torque(driver);
        assert_eq!(d.tick(false, ""), (expected, true));
    }
    let limits = super::super::limits::TorqueLimits::new("", super::super::flags::CANFD);
    let normal = limits.driver_limit(-200., d.torque, 0.);
    assert_eq!(normal, 249.);
    assert_eq!(
        d.release.update(
            Input {
                car: d.car.get_root_as_reader().unwrap(),
                now: d.now + DT,
                active: true,
                request: true,
                ready: true,
                template: true,
                impact: false,
            },
            d.torque,
            normal
        ),
        (249., true)
    );
    d.now += DT;
    d.torque = normal;
    assert_eq!(d.tick(false, ""), (0., false));
}

#[test]
fn deadlines_apply_even_with_irregular_ticks() {
    let mut d = Drive::new(500.);
    for _ in 0..50 {
        assert!(d.tick(false, "").1);
    }
    assert_eq!(d.torque, 0.);
    assert_eq!(d.tick(false, ""), (0., false));
    let mut d = Drive::new(409.);
    for _ in 0..25 {
        d.now += DT;
        assert!(d.tick(false, "").1);
    }
    d.now += DT;
    assert_eq!(d.tick(false, ""), (0., false));
    let mut d = Drive::new(288.);
    // The edge is sampled on the first active tick. 7 x 20 + 10 ms is still allowed.
    for _ in 0..8 {
        d.now += DT;
        d.tick(true, "");
    }
    d.now += 1; // 150 ms + 1 ns
    assert_eq!(d.tick(false, ""), (0., false));
}
