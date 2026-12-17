use crate::{
    lockout_duration_for, AlertLevel, DriverData, DriverMonitoring, DriverMonitoring2, DriverState,
    Input, Policy, DT_DMON, EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT, LOCKOUT_TIMES,
};
use openpilot_cereal::log_capnp::event;

fn attentive_data() -> DriverData {
    DriverData {
        face_orientation: Some(vec![0., 0., 0.]),
        face_position: Some(vec![0., 0.]),
        face_orientation_std: Some(vec![0., 0., 0.]),
        face_position_std: Some(vec![0., 0.]),
        face_prob: 1.,
        left_eye_prob: 1.,
        right_eye_prob: 1.,
        left_blink_prob: 0.,
        right_blink_prob: 0.,
        sunglasses_prob: 0.,
        phone_prob: 0.,
        sleep_prob: 0.,
    }
}

fn sleep_data() -> DriverData {
    DriverData {
        sleep_prob: 0.9,
        ..attentive_data()
    }
}

fn distracted_data() -> DriverData {
    DriverData {
        face_orientation: Some(vec![0., 1., 0.]),
        ..attentive_data()
    }
}

fn no_face_data() -> DriverData {
    DriverData {
        face_prob: 0.,
        ..attentive_data()
    }
}

fn make_input(left: DriverData, enabled: bool, lowspeed: bool) -> Input {
    Input {
        driver: DriverState {
            left,
            right: no_face_data(),
            wheel_on_right_prob: 0.,
        },
        car_speed: if lowspeed { 0. } else { 30. },
        enabled,
        wrong_gear: false,
        steering_pressed: false,
        gas_pressed: false,
        brake_disengage_prob: 1.,
        steering_angle_deg: 0.,
        calibration: vec![0., 0., 0.],
        demo: false,
    }
}

fn run_seq(inputs: &[Input]) -> (Vec<AlertLevel>, Vec<usize>, DriverMonitoring) {
    let mut dm = DriverMonitoring::new(false, false, false);
    let mut levels = Vec::with_capacity(inputs.len());
    let mut sleep_alert_frames = Vec::new();
    for (idx, input) in inputs.iter().enumerate() {
        dm.run_step(input).unwrap();
        levels.push(dm.alert_level);
        if dm.always_on_sleep.warning {
            sleep_alert_frames.push(idx);
        }
    }
    (levels, sleep_alert_frames, dm)
}

fn read_dm_packet(bytes: &[u8]) -> capnp::message::Reader<capnp::serialize::OwnedSegments> {
    capnp::serialize::read_message(
        std::io::Cursor::new(bytes),
        capnp::message::ReaderOptions::new(),
    )
    .unwrap()
}

#[test]
fn moderate_sleep_still_escalates_engaged_alerts_without_always_on_warning() {
    let data = DriverData {
        sleep_prob: 0.8,
        ..attentive_data()
    };
    let (levels, warnings, dm) = run_seq(&vec![make_input(data, true, false); 400]);
    assert!(warnings.is_empty());
    assert_eq!(dm.always_on_sleep.frames, 0);
    for level in [AlertLevel::One, AlertLevel::Two, AlertLevel::Three] {
        assert!(levels.contains(&level));
    }
}

#[test]
fn sleep_alert_timing_cooldown_lowspeed_and_engage_edge() {
    let sleep = make_input(sleep_data(), false, false);
    for (frames, expected_cooldown) in [
        (300usize, 0u32),
        (301, 1800),
        (1000, 1101),
        (2100, 1),
        (2101, 1800),
        (3000, 901),
    ] {
        let inputs = vec![sleep.clone(); frames];
        let (levels, sleep_alerts, dm) = run_seq(&inputs);
        assert!(levels.iter().all(|l| *l == AlertLevel::None));
        let expected_alerts: Vec<usize> = [300, 2100].into_iter().filter(|f| *f < frames).collect();
        assert_eq!(sleep_alerts, expected_alerts, "frames={frames}");
        assert_eq!(dm.always_on_sleep.frames, frames as u32);
        let bytes = dm.state_packet(true, 1_000_000_000).unwrap();
        let reader = read_dm_packet(&bytes);
        let event::DriverMonitoringState(pkt) =
            reader.get_root::<event::Reader>().unwrap().which().unwrap()
        else {
            panic!("expected driverMonitoringState");
        };
        let pkt = pkt.unwrap();
        let aos = pkt
            .get_vision_policy_state()
            .unwrap()
            .get_always_on_sleep()
            .unwrap();
        assert_eq!(aos.get_warning(), frames == 301 || frames == 2101);
        assert_eq!(aos.get_valid_count(), frames as u32);
        assert_eq!(aos.get_cooldown_count(), expected_cooldown);
        assert!(!pkt.get_always_on_lockout());
        assert!(!pkt.get_lockout());
        assert!(!pkt.get_no_response_force_decel());
        assert_eq!(pkt.get_alert3_count(), 0);
        assert_eq!(pkt.get_no_response_count(), 0);
    }

    // Lowspeed resets the episode; resuming high speed requires a fresh 301-frame episode.
    for resumed in [0usize, 301] {
        let mut inputs = vec![make_input(sleep_data(), false, false); 200];
        inputs.extend(vec![make_input(sleep_data(), false, true); 300]);
        inputs.extend(vec![make_input(sleep_data(), false, false); resumed]);
        let (levels, sleep_alerts, dm) = run_seq(&inputs);
        assert_eq!(sleep_alerts, if resumed > 0 { vec![800] } else { vec![] });
        assert!(levels.iter().all(|l| *l == AlertLevel::None));
        assert_eq!(dm.always_on_sleep.frames, resumed as u32);
    }

    // Engagement edge resets the episode.
    for initial_engaged in [false, true] {
        let mut inputs = vec![make_input(sleep_data(), initial_engaged, false); 200];
        inputs.extend(vec![make_input(sleep_data(), !initial_engaged, false); 301]);
        let (_, sleep_alerts, dm) = run_seq(&inputs);
        assert_eq!(sleep_alerts, vec![500]);
        assert_eq!(dm.always_on_sleep.frames, 301);
    }
}

#[test]
fn sleep_resets_require_new_episode_and_respect_max_warnings() {
    let sleep = make_input(sleep_data(), false, false);
    let reset_cases = [
        DriverData {
            sleep_prob: 0.85,
            ..sleep_data()
        },
        DriverData {
            phone_prob: 0.2,
            ..sleep_data()
        },
        DriverData {
            face_orientation: Some(vec![20.0_f64.to_radians(), 0., 0.]),
            ..sleep_data()
        },
        DriverData {
            face_prob: 0.,
            ..sleep_data()
        },
        DriverData {
            face_orientation_std: Some(vec![1., 1., 1.]),
            ..sleep_data()
        },
        DriverData {
            face_orientation: Some(vec![]),
            ..sleep_data()
        },
    ];
    for (case_idx, reset_data) in reset_cases.into_iter().enumerate() {
        let mut inputs = vec![sleep.clone(); 2100];
        inputs.push(make_input(reset_data, false, false));
        inputs.extend(vec![sleep.clone(); 401]);
        let (levels, sleep_alerts, _) = run_seq(&inputs);
        assert_eq!(sleep_alerts, vec![300, 2401], "case={case_idx}");
        assert!(levels.iter().all(|l| *l == AlertLevel::None));
    }

    // Max 3 warnings without causing lockout.
    let attentive = make_input(attentive_data(), false, false);
    let mut inputs = Vec::new();
    for _ in 0..5 {
        inputs.extend(vec![sleep.clone(); 301]);
        inputs.extend(vec![attentive.clone(); 1499]);
    }
    let (levels, sleep_alerts, dm) = run_seq(&inputs);
    assert_eq!(sleep_alerts, vec![300, 2100, 3900]);
    assert_eq!(dm.always_on_sleep.warning_count, 3);
    assert!(levels.iter().all(|l| *l == AlertLevel::None));
    assert!(!dm.too_distracted);
    assert!(!dm.lockout_until_restart());
    assert_eq!(dm.lockout_count, 0);
}

#[test]
fn wheeltouch_excludes_sleep_warning_without_resetting_frames() {
    let mut inputs = vec![make_input(no_face_data(), true, false); 600];
    inputs.extend(vec![make_input(sleep_data(), true, false); 400]);
    let (_, sleep_alerts, dm) = run_seq(&inputs);
    assert_eq!(dm.active_policy, Policy::Wheeltouch);
    assert_eq!(dm.always_on_sleep.frames, 400);
    assert!(sleep_alerts.is_empty());
}

#[test]
fn progressive_lockout_durations_and_recovery_release() {
    assert_eq!(lockout_duration_for(0), LOCKOUT_TIMES[0]);
    assert_eq!(lockout_duration_for(1), 1200);
    assert_eq!(lockout_duration_for(2), 6000);
    assert_eq!(lockout_duration_for(3), 18000);
    assert_eq!(lockout_duration_for(4), 36000);
    assert_eq!(lockout_duration_for(10), 36000);

    let distracted = make_input(distracted_data(), true, false);
    let attentive = make_input(attentive_data(), false, false);
    let mut dm = DriverMonitoring::new(false, false, false);

    for expected_count in 1..=4u32 {
        // Drive past alert 3 (13s = 260 frames) + no-response timeout (5s = 100 frames).
        for _ in 0..380 {
            dm.run_step(&distracted).unwrap();
        }
        assert!(dm.too_distracted, "lockout #{expected_count}");
        assert_eq!(dm.lockout_count, expected_count);
        assert_eq!(
            dm.lockout_duration,
            LOCKOUT_TIMES[(expected_count - 1) as usize]
        );
        assert!(dm.lockout_minutes_remaining() >= 1);
        assert!(!dm.lockout_until_restart());
        assert_eq!(dm.alert_level, AlertLevel::Three);
        assert!(dm.cnt_since_alert_3 >= 100);

        // Disengage and advance to lockout expiration -> cleanly released.
        dm.lockout_time = dm.lockout_duration;
        dm.run_step(&attentive).unwrap();
        assert!(!dm.too_distracted, "release #{expected_count}");
        assert_eq!(dm.alert_3_cnt, 0);
        assert_eq!(dm.no_response_cnt, 0);
        assert_eq!(dm.lockout_time, 0);
        assert_eq!(dm.lockout_minutes_remaining(), 0);
    }
}

#[test]
fn repeated_sleep_l1_within_thirty_seconds_counts_once() {
    let sleep = make_input(sleep_data(), true, false);
    let mut inputs = vec![sleep.clone(); 120];
    inputs.extend(vec![make_input(attentive_data(), true, false); 400]);
    inputs.extend(vec![sleep; 120]);
    let (levels, _, dm) = run_seq(&inputs);
    assert!(levels[..120].contains(&AlertLevel::One));
    assert!(levels[520..].contains(&AlertLevel::One));
    assert_eq!(dm.sleep_alert_1_cnt, 1);
}

#[test]
fn sleep_l1_lockout_until_restart_and_entries_only() {
    let sleep = make_input(sleep_data(), true, false);
    let attentive = make_input(attentive_data(), true, false);
    let mut dm = DriverMonitoring::new(false, false, false);

    for count in 1..=EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT {
        for _ in 0..120 {
            dm.run_step(&sleep).unwrap();
            if dm.alert_level == AlertLevel::One {
                assert_eq!(dm.sleep_alert_1_cnt, count);
                assert_eq!(
                    dm.too_distracted,
                    count == EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT
                );
            }
        }
        for _ in 0..600 {
            dm.run_step(&attentive).unwrap();
        }
        assert_eq!(dm.sleep_alert_1_cnt, count);
        assert_eq!(
            dm.too_distracted,
            count == EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT
        );
    }

    // Timer expiration cannot clear lockoutUntilRestart.
    dm.lockout_time = dm.lockout_duration + 1;
    for engaged in [false, true] {
        dm.run_step(&make_input(attentive_data(), engaged, true))
            .unwrap();
        assert!(dm.too_distracted);
        assert!(dm.lockout_until_restart());
        assert_eq!(dm.lockout_minutes_remaining(), 0);
        assert_eq!(dm.sleep_alert_1_cnt, EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT);
    }

    // Parked reset in DM2: continuous 50ms steps >= 1s clear normal timed lockout,
    // but must NOT bypass lockoutUntilRestart.
    let mut normal_dm2 = DriverMonitoring2::new(false, false, false);
    normal_dm2.monitor.too_distracted = true;
    normal_dm2.monitor.lockout_count = 1;
    let mut cleared = false;
    for step in 0..=25 {
        cleared |= normal_dm2.update_parked_reset(10.0 + f64::from(step) * 0.05, true);
    }
    assert!(
        cleared,
        "normal timed lockout should clear after 1s continuous park"
    );
    assert!(!normal_dm2.monitor.too_distracted);

    let mut sleep_dm2 = DriverMonitoring2::new(false, false, false);
    sleep_dm2.monitor.sleep_alert_1_cnt = EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT;
    sleep_dm2.monitor.too_distracted = true;
    for step in 0..=25 {
        assert!(!sleep_dm2.update_parked_reset(10.0 + f64::from(step) * 0.05, true));
    }
    assert!(sleep_dm2.monitor.too_distracted);
    assert!(sleep_dm2.monitor.lockout_until_restart());

    // Restart clears lockoutUntilRestart.
    let restarted = DriverMonitoring::new(false, false, false);
    assert_eq!(restarted.sleep_alert_1_cnt, 0);
    assert!(!restarted.lockout_until_restart());
    assert!(!restarted.too_distracted);

    // Entries-only checks: disengaged, pose-only, phone-only, no-face sleep must not count.
    let phone = DriverData {
        phone_prob: 0.9,
        ..attentive_data()
    };
    let no_face_sleep = DriverData {
        face_prob: 0.,
        sleep_prob: 0.9,
        ..attentive_data()
    };
    for (data, engaged, expected) in [
        (sleep_data(), true, 1u32),
        (sleep_data(), false, 0),
        (distracted_data(), true, 0),
        (phone, true, 0),
        (no_face_sleep, true, 0),
    ] {
        let inputs = vec![make_input(data, engaged, false); 240];
        let (_, _, dm) = run_seq(&inputs);
        assert_eq!(dm.sleep_alert_1_cnt, expected);
        assert!(!dm.too_distracted);
    }

    // Sleep starting during an existing L1 is not a new entry.
    let mut inputs = vec![make_input(distracted_data(), true, false); 120];
    inputs.extend(vec![make_input(sleep_data(), true, false); 40]);
    let (_, _, dm) = run_seq(&inputs);
    assert_eq!(dm.sleep_alert_1_cnt, 0);
}

#[test]
fn non_sleep_normal_driving_has_no_regression_and_disabled_packet_clears_fields() {
    let normal = make_input(attentive_data(), true, false);
    let (levels, sleep_alerts, dm) = run_seq(&vec![normal; 2000]);
    assert!(levels.iter().all(|l| *l == AlertLevel::None));
    assert!(sleep_alerts.is_empty());
    assert_eq!(dm.sleep_alert_1_cnt, 0);
    assert!(!dm.too_distracted);
    assert!(!dm.lockout_until_restart());
    assert_eq!(dm.always_on_sleep.frames, 0);
    assert!((dm.awareness - 1.0).abs() < 1e-9);
    let _ = DT_DMON;

    let mut dm2 = DriverMonitoring2::new(false, false, false);
    dm2.monitor.sleep_alert_1_cnt = EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT;
    dm2.monitor.too_distracted = true;
    dm2.monitor.lockout_count = 2;
    dm2.monitor.always_on_sleep.warning = true;
    dm2.monitor.always_on_sleep.frames = 301;
    dm2.monitor.always_on_sleep.warning_cooldown = 1800;
    // Session disabled (preserve_lockout = false) clears all lockout and sleep fields.
    let bytes = dm2
        .state_packet(true, 1_000_000_000, true, false, false, 0.)
        .unwrap();
    let reader = read_dm_packet(&bytes);
    let event::DriverMonitoringState(pkt) =
        reader.get_root::<event::Reader>().unwrap().which().unwrap()
    else {
        panic!("expected driverMonitoringState");
    };
    let pkt = pkt.unwrap();
    assert!(!pkt.get_lockout());
    assert_eq!(pkt.get_lockout_count(), 0);
    assert_eq!(pkt.get_lockout_minutes_remaining(), 0);
    assert!(!pkt.get_lockout_until_restart());
    assert_eq!(pkt.get_sleep_alert1_count(), 0);
    let aos = pkt
        .get_vision_policy_state()
        .unwrap()
        .get_always_on_sleep()
        .unwrap();
    assert!(!aos.get_warning());
    assert_eq!(aos.get_valid_count(), 0);
    assert_eq!(aos.get_cooldown_count(), 0);

    // Stationary pause (disabled = true, preserve_lockout = true) preserves lockoutUntilRestart
    // while suppressing attention alerts and alwaysOnSleep warning.
    let paused_bytes = dm2
        .state_packet(true, 1_000_000_000, true, true, false, 0.)
        .unwrap();
    let paused_reader = read_dm_packet(&paused_bytes);
    let event::DriverMonitoringState(paused_pkt) = paused_reader
        .get_root::<event::Reader>()
        .unwrap()
        .which()
        .unwrap()
    else {
        panic!("expected driverMonitoringState");
    };
    let paused_pkt = paused_pkt.unwrap();
    assert!(paused_pkt.get_dm2_disabled());
    assert!(paused_pkt.get_lockout());
    assert!(paused_pkt.get_lockout_until_restart());
    assert_eq!(
        paused_pkt.get_sleep_alert1_count(),
        EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT as i8
    );
    assert!(!paused_pkt.get_no_response_force_decel());
    assert!(!paused_pkt
        .get_vision_policy_state()
        .unwrap()
        .get_always_on_sleep()
        .unwrap()
        .get_warning());
}

#[test]
fn l3_no_response_force_decel_persists_across_lockout_expiration() {
    let distracted = make_input(distracted_data(), true, false);
    let disengaged = make_input(attentive_data(), false, false);
    let mut dm = DriverMonitoring::new(false, false, false);

    let mut force_decel_seen = false;
    let mut lockout_expired_during_l3 = false;
    let mut prev_lockout = false;

    // 260 frames to L3 + 100 frames to no-response + 1200 frames for 60s lockout + 200 extra frames.
    for tick in 0..1760 {
        dm.run_step(&distracted).unwrap();
        let bytes = dm.state_packet(true, (tick + 1) * 50_000_000).unwrap();
        let reader = read_dm_packet(&bytes);
        let event::DriverMonitoringState(pkt) =
            reader.get_root::<event::Reader>().unwrap().which().unwrap()
        else {
            panic!("expected driverMonitoringState");
        };
        let pkt = pkt.unwrap();
        if pkt.get_no_response_force_decel() {
            force_decel_seen = true;
        } else {
            assert!(
                !force_decel_seen,
                "noResponseForceDecel dropped at tick {tick} while still in L3"
            );
        }
        if prev_lockout && !pkt.get_lockout() {
            lockout_expired_during_l3 = true;
            assert!(
                pkt.get_no_response_force_decel(),
                "noResponseForceDecel must remain true when 60s lockout expires during active L3"
            );
        }
        prev_lockout = pkt.get_lockout();
    }
    assert!(force_decel_seen);
    assert!(lockout_expired_during_l3);

    // Disengaging exits L3 and cleanly clears noResponseForceDecel.
    dm.run_step(&disengaged).unwrap();
    let bytes = dm.state_packet(true, 90_000_000_000).unwrap();
    let reader = read_dm_packet(&bytes);
    let event::DriverMonitoringState(pkt) =
        reader.get_root::<event::Reader>().unwrap().which().unwrap()
    else {
        panic!("expected driverMonitoringState");
    };
    assert!(!pkt.unwrap().get_no_response_force_decel());
}

#[test]
fn nan_speed_resets_always_on_sleep_filter_and_blocks_sleep_l1_count() {
    let mut dm = DriverMonitoring::new(false, false, false);
    let sleep = make_input(sleep_data(), false, false);
    for _ in 0..200 {
        dm.run_step(&sleep).unwrap();
    }
    assert_eq!(dm.always_on_sleep.frames, 200);
    let mut nan_speed = sleep.clone();
    nan_speed.car_speed = f64::NAN;
    dm.run_step(&nan_speed).unwrap();
    assert_eq!(dm.always_on_sleep.frames, 0);
    assert!(!dm.always_on_sleep.warning);

    // Engaged sleeping driver at NaN speed still escalates normal DM alerts (fail-safe)
    // without incrementing sleep_alert_1_cnt.
    let mut engaged_nan = make_input(sleep_data(), true, false);
    engaged_nan.car_speed = f64::NAN;
    let mut dm_l1 = DriverMonitoring::new(false, false, false);
    let mut reached_alert = false;
    for _ in 0..240 {
        dm_l1.run_step(&engaged_nan).unwrap();
        if dm_l1.alert_level != AlertLevel::None {
            reached_alert = true;
        }
    }
    assert!(
        reached_alert,
        "normal DM alert must still progress at NaN speed"
    );
    assert_eq!(dm_l1.sleep_alert_1_cnt, 0);
    assert!(!dm_l1.lockout_until_restart());
}
