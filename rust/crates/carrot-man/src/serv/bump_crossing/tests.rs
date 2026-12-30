use crate::serv::{
    settings::Settings, CarState, CarrotServ, Decision, GpsInput, PoseSample, TickInput,
};

const TICK: f64 = 0.05;
const START: f64 = 100.;

/// A 30 km/h approach with the owner's bump settings. Every tick reads one new `livePose`.
struct Drive {
    serv: CarrotServ,
    time: f64,
    odometer: f64,
    bump: f64,
    car: CarState,
    vision: f64,
}

impl Drive {
    fn new(distance: f64) -> Self {
        let settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 31., "bump_time": 2., "bump_end_distance": 2., "control_end": 9.,
            "rear_hold_distance": 100., "control_mode": 2, "vehicle_can_control": 1,
            "school_control": false, "camera_control_mode": 1, "safety_factor": 1.05,
            "deceleration": 0.5, "countdown_mode": 0, "turn_speed_mode": 1,
            "map_turn_factor": 1., "auto_turn_speed": 40., "auto_turn_map_change": 0,
            "auto_turn_control": 0, "auto_turn_end": 6., "curve_lower_limit": 30.,
            "is_metric": true, "road_limit_offset": -1., "curve_factor": 0.8, "language": "ko"
        }))
        .unwrap();
        let car = CarState {
            v_ego: 10.,
            v_clu_ratio: 1.,
            vehicle_navi_active: true,
            ..CarState::default()
        };
        Self {
            serv: CarrotServ::new(settings),
            time: START,
            odometer: 500.,
            bump: 500. + distance,
            car,
            vision: 250.,
        }
    }

    fn sample(&self, (acc_z, gyro_y): (f64, f64)) -> PoseSample {
        PoseSample {
            mono_ns: (self.time * 1e9).round() as u64,
            acc_z,
            gyro_y,
        }
    }

    fn input(&mut self, pose: Option<PoseSample>) -> TickInput {
        let distance = self.bump - self.odometer;
        self.car.speed_bump_distance = if distance > 0. { distance } else { 0. };
        TickInput {
            now: self.time,
            car: Some(self.car.clone()),
            selfdrive_alive: true,
            distance_traveled: self.odometer,
            vision_speed: self.vision,
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
            route_speed: 250.,
            gps: GpsInput::default(),
            nav_instruction: None,
            pose,
        }
    }

    fn step(&mut self, pose: Option<PoseSample>) -> Decision {
        let input = self.input(pose);
        let decision = self.serv.tick(input);
        self.time += TICK;
        self.odometer += self.car.v_ego * TICK;
        decision
    }

    fn run(&mut self, shakes: &[(f64, f64)]) -> Vec<Decision> {
        shakes
            .iter()
            .map(|shake| {
                let pose = self.sample(*shake);
                self.step(Some(pose))
            })
            .collect()
    }
}

const FLAT: (f64, f64) = (0.3, 0.02);
const FRONT: (f64, f64) = (3.4, 0.25);
const REAR: (f64, f64) = (-3.0, -0.35);

fn speeds(decisions: &[Decision]) -> Vec<(f64, &str)> {
    decisions
        .iter()
        .map(|d| (d.desired_speed, d.source.as_str()))
        .collect()
}

#[test]
fn front_impact_releases_and_rear_impact_ends() {
    let mut drive = Drive::new(10.);
    let approach = drive.run(&[FLAT, FLAT, FRONT]);
    assert_eq!(speeds(&approach), [(31., "hda_bump"); 3]);
    assert!(approach.iter().all(|d| d.bump_released.is_none()));
    // Second hit: 36 km/h now, so nothing asks for less any more.
    let front = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT]);
    assert_eq!(speeds(&front), [(36., "hda_bump"); 5]);
    assert!(front.iter().all(|d| d.bump_released.is_some()));
    let rear = drive.run(&[REAR, REAR]);
    assert!(rear[0].bump_released.is_some());
    assert_eq!(speeds(&rear)[1], (200., "road"));
    assert!(rear[1].bump_released.is_none() && !rear[1].vehicle_display.0);
    // 5 m of announced distance are left. They do not bring the deceleration back.
    assert!(drive.bump - drive.odometer > 4.);
    assert!(drive
        .run(&[FLAT; 10])
        .iter()
        .all(|d| d.source != "hda_bump"));
}

#[test]
fn release_rounds_up_and_never_lowers() {
    let mut drive = Drive::new(10.);
    drive.car.v_ego = 8.7; // 31.32 km/h; carrotMan would truncate it to 31.
    assert_eq!(drive.run(&[FRONT, FRONT])[1].desired_speed, 32.);
    drive.car.v_ego = 8.;
    assert_eq!(drive.run(&[FLAT])[0].desired_speed, 32.);
    let mut slow = Drive::new(10.);
    slow.car.v_ego = 5.;
    let released = slow.run(&[FRONT, FRONT]).remove(1);
    assert_eq!(
        (released.desired_speed, released.bump_released.is_some()),
        (31., true)
    );
}

#[test]
fn without_a_rear_impact_the_distance_ends_it() {
    let mut drive = Drive::new(10.);
    let mut shakes = vec![FRONT, FRONT];
    shakes.resize(30, FLAT);
    let mut undisturbed = Drive::new(10.);
    let bumps = |d: &Vec<Decision>| d.iter().filter(|d| d.source == "hda_bump").count();
    let (front_only, flat) = (drive.run(&shakes), undisturbed.run(&[FLAT; 30]));
    assert_eq!(bumps(&front_only), bumps(&flat));
    assert!(front_only.iter().skip(20).all(|d| d.source == "road"));
}

#[test]
fn without_an_impact_nothing_changes() {
    let mut drive = Drive::new(40.);
    let mut without = Drive::new(40.);
    let shakes = [(0.4, 0.3), (3., 0.07), (-1.2, -0.5), FRONT, FLAT];
    for shake in shakes.iter().cycle().take(120) {
        let pose = drive.sample(*shake);
        let (a, b) = (drive.step(Some(pose)), without.step(None));
        assert_eq!(
            serde_json::to_string(&a).unwrap(),
            serde_json::to_string(&b).unwrap()
        );
        assert!(a.bump_released.is_none());
    }
}

#[test]
fn impacts_count_only_on_the_bump() {
    // No bump, one too far, a crawl, and a user who turned bump control off.
    let mut far = Drive::new(40.);
    let mut none = Drive::new(-1.);
    let mut crawl = Drive::new(10.);
    crawl.car.v_ego = 1.9;
    let mut off = Drive::new(10.);
    off.serv.settings.control_mode = 1;
    for drive in [&mut far, &mut none, &mut crawl, &mut off] {
        let shaken = drive.run(&[FRONT, FRONT, FRONT, FLAT, FLAT, REAR, REAR]);
        assert!(shaken.iter().all(|d| d.bump_released.is_none()));
    }
    let expected = speeds(&far.run(&[FLAT]))[0].1 == "hda_bump";
    assert!(expected);
    assert_eq!(speeds(&crawl.run(&[FLAT])), [(31., "hda_bump")]);
}

#[test]
fn rear_impact_needs_its_own_time_and_distance() {
    // The front wheels still shaking is one impact, however long it lasts.
    let mut long = Drive::new(14.);
    assert!(long.run(&[FRONT; 10])[1..]
        .iter()
        .all(|d| d.bump_released.is_some()));
    // The front wheels leaving the bump come before 0.2 s.
    let mut early = Drive::new(14.);
    assert!(early.run(&[FRONT, FRONT, REAR, REAR, FLAT])[4]
        .bump_released
        .is_some());
    // A slow car has not moved its wheelbase yet.
    let mut slow = Drive::new(14.);
    slow.car.v_ego = 3.;
    assert!(
        slow.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR, FLAT])[7]
            .bump_released
            .is_some()
    );
    // After 0.9 s it is something else.
    let mut late = Drive::new(14.);
    late.car.v_ego = 4.;
    let mut shakes = vec![FRONT, FRONT];
    shakes.resize(21, FLAT);
    shakes.extend([REAR, REAR]);
    assert!(late.run(&shakes)[22].bump_released.is_some());
}

#[test]
fn broken_poses_are_no_impact() {
    let broken: [fn(&mut PoseSample); 6] = [
        |p| p.acc_z = f64::NAN,
        |p| p.gyro_y = f64::INFINITY,
        |p| p.mono_ns = 0,
        |p| p.mono_ns -= 400_000_000,
        |p| p.mono_ns += 200_000_000,
        |p| p.mono_ns = 7_000_000_000,
    ];
    for breakage in broken {
        let mut drive = Drive::new(14.);
        for _ in 0..6 {
            let mut pose = drive.sample(FRONT);
            breakage(&mut pose);
            assert!(drive.step(Some(pose)).bump_released.is_none());
        }
        // One good hit is not a pair with a broken one, two good ones are.
        let next = drive.run(&[FRONT, FRONT]);
        assert_eq!(
            (
                next[0].bump_released.is_some(),
                next[1].bump_released.is_some()
            ),
            (false, true)
        );
    }
    // The same sample read twice, and two hits 100 ms apart.
    let mut drive = Drive::new(14.);
    let pose = drive.sample(FRONT);
    assert!(drive.step(Some(pose)).bump_released.is_none());
    assert!(drive.step(Some(pose)).bump_released.is_none());
    assert!(drive.run(&[FRONT])[0].bump_released.is_none());
}

#[test]
fn lost_or_rewound_poses_leave_the_distance_in_charge() {
    let mut lost = Drive::new(10.);
    lost.run(&[FRONT, FRONT]);
    assert!((0..5).all(|_| lost.step(None).bump_released.is_some()));
    assert!((0..20).map(|_| lost.step(None)).last().unwrap().source == "road");

    let mut rewound = Drive::new(14.);
    rewound.run(&[FRONT, FRONT, FLAT, FLAT, FLAT]);
    rewound.time -= 50.;
    assert!(rewound
        .run(&[REAR, REAR, REAR, REAR])
        .iter()
        .all(|d| d.bump_released.is_some()));
}

#[test]
fn other_limits_keep_control() {
    let mut curve = Drive::new(10.);
    curve.vision = 30.;
    let over = curve.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR, FLAT]);
    assert!(speeds(&over).iter().all(|s| *s == (30., "vturn")));
    assert!(over.iter().all(|d| d.bump_released.is_none()));

    let mut camera = Drive::new(10.);
    camera.car.speed_limit = 30.;
    camera.car.speed_limit_distance = 20.;
    let over = camera.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR, FLAT]);
    assert!(speeds(&over[1..]).iter().all(|s| *s == (31.5, "hda")));
}

#[test]
fn the_next_bump_works_again() {
    let mut drive = Drive::new(8.);
    let over = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR]);
    assert_eq!(over[1].bump_released, Some(1));
    assert_ne!(over[6].source, "hda_bump");
    drive.bump += 22.;
    // The body still bounces from the last one, but this bump slows the car at once.
    assert_eq!(drive.run(&[FLAT])[0].source, "hda_bump");
    drive.odometer = drive.bump - 14.;
    let bounce = drive.run(&[FRONT; 8]);
    assert!(bounce.iter().all(|d| d.bump_released.is_none()));
    drive.time += 1.;
    drive.run(&[FLAT]);
    let again = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR]);
    assert_eq!(again[1].bump_released, Some(2));
    assert_ne!(again[6].source, "hda_bump");
}

/// Crosses a bump mapped 9 m ahead and stops right after the rear wheels' impact.
fn crossed() -> Drive {
    let mut drive = Drive::new(9.);
    let over = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR]);
    assert_eq!(over[6].source, "road");
    assert!(drive.bump - drive.odometer > 5.);
    drive
}

#[test]
fn another_bump_less_than_15_m_on_slows_the_car() {
    // 4 m is the closest that is still beyond the 2 m where the distance ends the braking.
    for spacing in [4., 5., 8., 14.9] {
        // `card` may name it while the crossed one is still ahead on the map, ...
        let mut early = crossed();
        early.bump += spacing;
        assert_eq!(early.run(&[FLAT])[0].source, "hda_bump", "{spacing}");

        // ...once the crossed one is passed, with or without a gap in between.
        for gap in [0., 2.5] {
            let mut late = crossed();
            late.odometer = late.bump;
            if gap > 0. {
                assert_eq!(late.run(&[FLAT])[0].source, "road");
                late.odometer = late.bump + gap;
            }
            late.bump += spacing;
            if late.bump - late.odometer <= 2. {
                continue;
            }
            let next = late.run(&[FLAT])[0].clone();
            assert_eq!(next.source, "hda_bump", "{spacing} after {gap}");
        }
    }
}

#[test]
fn another_bump_after_only_a_front_impact_is_full_braking() {
    let mut drive = Drive::new(9.);
    assert!(drive.run(&[FRONT, FRONT, FLAT])[2].bump_released.is_some());
    drive.bump += 8.;
    let next = drive.run(&[FLAT, REAR, REAR]);
    assert_eq!(speeds(&next), [(31., "hda_bump"); 3]);
    assert!(next.iter().all(|d| d.bump_released.is_none()));
}

#[test]
fn the_crossed_bump_stays_crossed_through_jitter_and_gaps() {
    let mut drive = crossed();
    for shift in [0.9, -0.9, 1.4, -1.4] {
        drive.bump += shift;
        assert_ne!(drive.run(&[FLAT])[0].source, "hda_bump");
    }
    let bump = std::mem::replace(&mut drive.bump, 0.);
    drive.run(&[FLAT]);
    drive.bump = bump;
    assert_ne!(drive.run(&[FLAT])[0].source, "hda_bump");
    // A new odometer is a new drive.
    drive.odometer = 0.;
    drive.bump = 10.;
    assert_eq!(drive.run(&[FLAT])[0].source, "hda_bump");
}

#[test]
fn the_crossed_bump_ends_at_the_exact_boundary() {
    for (shift, source) in [(1.499, "road"), (1.5, "hda_bump"), (-1.499, "road")] {
        let mut drive = crossed();
        drive.bump += shift;
        assert_eq!(drive.run(&[FLAT])[0].source, source, "{shift}");
    }
    // The tick that passes the crossed bump brings the next one, exactly 4 m on.
    let mut drive = crossed();
    drive.odometer = drive.bump;
    drive.bump += 4.;
    let next = drive.run(&[FLAT]);
    assert_eq!(speeds(&next), [(31., "hda_bump")]);
}

#[test]
fn one_hit_on_each_of_two_bumps_is_no_impact() {
    let mut drive = Drive::new(8.);
    assert!(drive.run(&[FRONT])[0].bump_released.is_none());
    drive.bump += 5.;
    let next = drive.run(&[FRONT, FLAT, FRONT, FRONT]);
    assert!(next[..3].iter().all(|d| d.bump_released.is_none()));
    assert_eq!(next[3].bump_released, Some(1));
    // The same hit read again while the car comes within reach.
    let mut drive = Drive::new(12.);
    let pose = drive.sample(FRONT);
    drive.step(Some(pose));
    drive.car.v_ego = 1.9;
    drive.step(Some(pose));
    drive.car.v_ego = 8.;
    drive.time = START + TICK;
    assert!(drive.run(&[FRONT])[0].bump_released.is_none());
}

#[test]
fn one_bump_is_announced_once() {
    // The bump, carState or livePose goes away for a moment: never a second crossing number, and
    // the speed stays released.
    let gaps: [fn(&mut Drive); 3] = [
        |d| {
            let bump = std::mem::replace(&mut d.bump, 0.);
            assert!(d.run(&[FRONT])[0].bump_released.is_none());
            d.bump = bump;
        },
        |d| {
            let pose = d.sample(FRONT);
            let mut input = d.input(Some(pose));
            input.car = None;
            assert!(d.serv.tick(input).bump_released.is_none());
        },
        |d| assert_eq!(d.step(None).bump_released, Some(1)),
    ];
    for gap in gaps {
        let mut drive = Drive::new(14.);
        assert_eq!(drive.run(&[FRONT, FRONT])[1].bump_released, Some(1));
        gap(&mut drive);
        let after = drive.run(&[FRONT, FRONT, FRONT]);
        assert!(after
            .iter()
            .all(|d| matches!(d.bump_released, None | Some(1))));
        assert_eq!(speeds(&after), [(36., "hda_bump"); 3]);
    }
    // Once a curve set the speed, the bump does not announce its release again.
    let mut drive = Drive::new(14.);
    assert_eq!(drive.run(&[FRONT, FRONT])[1].bump_released, Some(1));
    drive.vision = 30.;
    assert_eq!(drive.run(&[FLAT])[0].source, "vturn");
    drive.vision = 250.;
    let after = drive.run(&[FLAT, FLAT]);
    assert_eq!(speeds(&after), [(36., "hda_bump"); 2]);
    assert!(after.iter().all(|d| d.bump_released.is_none()));
    // The same when the curve was there at the impact.
    let mut drive = Drive::new(14.);
    drive.vision = 30.;
    drive.run(&[FRONT, FRONT]);
    drive.vision = 250.;
    assert!(drive.run(&[FLAT])[0].bump_released.is_none());
}

#[test]
fn a_hit_before_the_bump_is_in_reach_is_no_part_of_the_impact() {
    // Each car comes within reach between the two hits: by distance, by a new bump, by speed.
    let mut distance = Drive::new(35.4);
    let mut bump = Drive::new(0.);
    let mut speed = Drive::new(12.);
    speed.car.v_ego = 1.9;
    for drive in [&mut distance, &mut bump, &mut speed] {
        assert!(drive.run(&[FRONT])[0].bump_released.is_none());
    }
    bump.bump = bump.odometer + 12.;
    speed.car.v_ego = 8.;
    for drive in [&mut distance, &mut bump, &mut speed] {
        let next = drive.run(&[FRONT, FRONT]);
        assert!(next[0].bump_released.is_none());
        assert!(next[1].bump_released.is_some());
    }
    // A sample taken before that moment does not count when it is read after it.
    let mut drive = Drive::new(14.);
    let mut old = drive.sample(FRONT);
    old.mono_ns -= 30_000_000;
    assert!(drive.step(Some(old)).bump_released.is_none());
    let next = drive.run(&[FRONT, FRONT]);
    assert!(next[0].bump_released.is_none() && next[1].bump_released.is_some());
}

/// 80 km/h, 15 m before a bump, with the pedal just pressed over it.
fn pressed_over_the_bump(set: impl Fn(&mut Drive)) -> Drive {
    let mut drive = Drive::new(15.);
    drive.car.v_ego = 80. / 3.6;
    drive.car.v_cruise = 100.;
    set(&mut drive);
    assert_eq!(speeds(&drive.run(&[FLAT])), [(31., "hda_bump")]);
    drive.car.gas_pressed = true;
    assert_eq!(speeds(&drive.run(&[FLAT])), [(80., "gas")]);
    drive
}

fn camera(drive: &mut Drive) {
    drive.car.speed_limit = 50.;
    drive.car.speed_limit_distance = 10.;
}

#[test]
fn a_pedal_over_a_bump_leaves_a_camera_and_a_curve() {
    let mut drive = pressed_over_the_bump(camera);
    drive.car.gas_pressed = false;
    assert_eq!(speeds(&drive.run(&[FLAT])), [(52.5, "hda")]);
    drive.vision = 45.;
    assert_eq!(speeds(&drive.run(&[FLAT])), [(45., "vturn")]);
    // They end before the bump does: the pedal speed is back.
    drive.vision = 250.;
    drive.car.speed_limit_distance = 0.;
    assert_eq!(speeds(&drive.run(&[FLAT])), [(80., "gas")]);
    assert!(drive
        .run(&[FLAT; 20])
        .iter()
        .all(|d| d.source != "hda_bump"));
}

#[test]
fn a_flickering_pedal_only_alternates_between_the_driver_and_the_camera() {
    let mut drive = pressed_over_the_bump(camera);
    for _ in 0..4 {
        drive.car.gas_pressed = false;
        assert_eq!(speeds(&drive.run(&[FLAT])), [(52.5, "hda")]);
        drive.car.gas_pressed = true;
        assert_eq!(speeds(&drive.run(&[FLAT])), [(80., "gas")]);
    }
}

#[test]
fn a_pedal_over_a_bump_leaves_the_raised_section_as_it_is_without_the_bump() {
    let section = |drive: &mut Drive| {
        drive.car.vehicle_navi_section_active = true;
        drive.car.speed_limit = 60.;
        drive.car.speed_limit_distance = 1995.;
        drive.car.vehicle_navi_speed = 60.;
        drive.car.vehicle_navi_section_cap = 69.;
        drive.car.vehicle_navi_camera_points = vec![crate::serv::VehicleCameraPoint {
            speed_limit: 60.,
            distance: 1995.,
        }];
    };
    let mut drive = pressed_over_the_bump(section);
    drive.car.gas_pressed = false;
    let mut without = Drive::new(-1.);
    without.car.v_ego = drive.car.v_ego;
    without.car.v_cruise = 100.;
    section(&mut without);
    let expected = without.run(&[FLAT]);
    assert_eq!(speeds(&expected), [(69., "hda_section")]);
    assert_eq!(speeds(&drive.run(&[FLAT])), speeds(&expected));
}

#[test]
fn a_pedal_over_a_bump_does_not_lift_a_school_zone() {
    let mut drive = pressed_over_the_bump(|_| {});
    drive.serv.settings.school_control = true;
    drive.car.school_zone_active = true;
    drive.car.gas_pressed = false;
    assert_eq!(speeds(&drive.run(&[FLAT; 3])), [(30., "school"); 3]);
}

#[test]
fn a_pedal_over_a_curve_or_a_camera_keeps_independent_limits_after_release() {
    let mut curve = Drive::new(-1.);
    curve.car.v_ego = 80. / 3.6;
    curve.vision = 40.;
    camera(&mut curve);
    assert_eq!(speeds(&curve.run(&[FLAT])), [(40., "vturn")]);
    curve.car.gas_pressed = true;
    curve.run(&[FLAT]);
    curve.car.gas_pressed = false;
    // After releasing the pedal, the independent mode-1 camera limit (52.5) is not lifted by vturn's gas floor.
    assert_eq!(speeds(&curve.run(&[FLAT])), [(52.5, "hda")]);
    // Camera mode 2 lets the pedal lift a camera, and keeps it lifted when no independent limit is lower.
    let mut lifted = Drive::new(-1.);
    lifted.serv.settings.camera_control_mode = 2;
    lifted.car.v_ego = 80. / 3.6;
    lifted.vision = 250.;
    camera(&mut lifted);
    assert_eq!(speeds(&lifted.run(&[FLAT])), [(52.5, "hda")]);
    lifted.car.gas_pressed = true;
    lifted.run(&[FLAT]);
    lifted.car.gas_pressed = false;
    assert_eq!(speeds(&lifted.run(&[FLAT])), [(80., "gas")]);
}

/// Hits the bump while the navigation still shows `distance`.
fn hit_at(distance: f64) -> (Drive, Vec<Decision>) {
    let mut drive = Drive::new(distance);
    let over = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR]);
    (drive, over)
}

#[test]
fn an_impact_far_from_the_announced_place_only_releases_the_brake() {
    // Route 4fc: the wheels hit with 26 to 33 m left on the navigation.
    for distance in [26.4, 32.5, 32.7] {
        let (mut drive, over) = hit_at(distance);
        assert!(over[0].bump_released.is_none());
        assert!(over[1..].iter().all(|d| d.bump_released == Some(1)));
        // Never below the present 36 km/h, and the rear wheels do not end it.
        assert_eq!(speeds(&over[1..]), [(36., "hda_bump"); 6]);
        // The distance does.
        let rest = drive.run(&[FLAT; 80]);
        assert_eq!(rest[0].source, "hda_bump");
        assert_eq!(rest[79].source, "road");
    }
    assert_eq!(hit_at(18.).1[6].source, "road");
}

#[test]
fn the_real_bump_after_a_far_impact_is_a_new_crossing() {
    // Route 4fc, 15:29: a junction edge with 33.5 m left, then the bump itself with 6.6 m.
    let (mut drive, _) = hit_at(33.5);
    drive.run(&[FLAT; 40]);
    drive.odometer = drive.bump - 6.6;
    let over = drive.run(&[FRONT, FRONT, FLAT, FLAT, FLAT, REAR, REAR]);
    assert_eq!(over[1].bump_released, Some(2));
    assert_eq!(over[6].source, "road");
}

#[test]
fn an_impact_out_of_reach_is_ignored() {
    let (_, over) = hit_at(59.6);
    assert!(over.iter().all(|d| d.bump_released.is_none()));
}
