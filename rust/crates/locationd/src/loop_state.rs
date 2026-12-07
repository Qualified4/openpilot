use crate::{
    estimator::Estimator,
    types::{Event, HandleResult, Pose},
    wire, Error,
};
use openpilot_messaging::state::State;

const CRITICAL: [&str; 3] = ["accelerometer", "gyroscope", "cameraOdometry"];
const INPUT_INVALID_LIMIT: f64 = 2.0;
const INPUT_INVALID_RECOVERY_SECS: f64 = 10.0;
const MAX_INVALID_RECOVERY_SECS: f64 = 45.0;

pub struct LoopState {
    pub estimator: Estimator,
    pub initialized: bool,
    pub invalid: [f64; 3],
    pub sensor_valid: [bool; 2],
    pub sensor_alive: [bool; 2],
    pub sensor_received: [f64; 2],
    thresholds: [f64; 3],
    decay: [f64; 3],
    caps: [f64; 3],
    reasons: [&'static str; 3],
    last_print: f64,
    simulation: bool,
}
pub struct Output {
    pub pose: Pose,
    pub diagnostic: Option<String>,
}
impl LoopState {
    pub fn new(debug: bool, simulation: bool) -> Result<Self, Error> {
        let mut thresholds = [0.; 3];
        let mut decay = [0.; 3];
        let mut caps = [0.; 3];
        for (i, name) in CRITICAL.into_iter().enumerate() {
            let frequency = openpilot_messaging::services::lookup(name)
                .ok_or(Error::Contract("critical service"))?
                .frequency;
            let limit = (INPUT_INVALID_LIMIT * frequency / 20.).round_ties_even();
            thresholds[i] = limit - 0.5;
            decay[i] =
                (1. - 1. / (2. * limit)).powf(1. / (INPUT_INVALID_RECOVERY_SECS * frequency));
            caps[i] = thresholds[i] / decay[i].powf(MAX_INVALID_RECOVERY_SECS * frequency);
        }
        Ok(Self {
            estimator: Estimator::new(debug)?,
            initialized: false,
            invalid: [0.; 3],
            sensor_valid: [false; 2],
            sensor_alive: [false; 2],
            sensor_received: [0.; 2],
            thresholds,
            decay,
            caps,
            reasons: ["unknown"; 3],
            last_print: 0.,
            simulation,
        })
    }
    fn sensor_checks(&mut self, sensors: [&[Event]; 2], now: f64) -> bool {
        for (i, events) in sensors.into_iter().enumerate() {
            if let Some(event) = events.last() {
                self.sensor_valid[i] = event.valid;
                self.sensor_received[i] = now;
            }
            self.sensor_alive[i] = if self.simulation {
                !events.is_empty()
            } else {
                now - self.sensor_received[i] < 0.1
            };
        }
        self.sensor_alive
            .into_iter()
            .chain(self.sensor_valid)
            .all(|v| v)
    }
    pub fn step(
        &mut self,
        state: &State,
        acceleration: &[Event],
        gyroscope: &[Event],
        mut clock: impl FnMut() -> f64,
    ) -> Result<Option<Output>, Error> {
        if self.initialized {
            let mut messages: Vec<_> = acceleration.iter().chain(gyroscope).collect();
            let mut updated = Vec::new();
            for topic in state.topics() {
                if topic.updated {
                    updated.push(wire::decode_event(topic.event()?)?);
                }
            }
            messages.extend(&updated);
            messages.sort_by_key(|event| event.log_time_ns);
            for event in messages {
                if !event.valid {
                    continue;
                }
                let result = self
                    .estimator
                    .handle(event.log_time_ns as f64 * 1e-9, event.input)?;
                let Some(index) = CRITICAL.iter().position(|name| *name == event.service) else {
                    continue;
                };
                let reason = match result {
                    HandleResult::TimingInvalid => Some("timing check"),
                    HandleResult::InputInvalid => Some("sanity check"),
                    HandleResult::Success => {
                        self.invalid[index] *= self.decay[index];
                        None
                    }
                    HandleResult::SensorSourceInvalid => None,
                };
                if let Some(reason) = reason {
                    self.invalid[index] = (self.invalid[index] + 1.).min(self.caps[index]);
                    self.reasons[index] = reason;
                    self.estimator.logs.push((
                        "warning".into(),
                        format!(
                            "Observation {} ignored due to failed {reason}",
                            event.service
                        ),
                    ));
                }
            }
        } else {
            self.initialized =
                state.all_checks(&[])? && self.sensor_checks([acceleration, gyroscope], clock());
        }
        if !state.topic("cameraOdometry")?.updated {
            return Ok(None);
        }
        let inputs = state.all_valid(&[])? && (0..3).all(|i| self.invalid[i] < self.thresholds[i]);
        let sensors = self.sensor_checks([acceleration, gyroscope], clock());
        let input_reasons = self.input_reasons(state);
        let sensor_reasons = self.sensor_reasons(clock());
        let diagnostic = if inputs && sensors {
            None
        } else {
            let now = clock();
            if now - self.last_print < 1. {
                None
            } else {
                self.last_print = now;
                let mut reasons = Vec::new();
                if !inputs {
                    reasons.push(format!("inputs_valid=False: {}", input_reasons.join("; ")));
                }
                if !sensors {
                    reasons.push(format!(
                        "sensors_valid=False: {}",
                        sensor_reasons.join("; ")
                    ));
                }
                Some(format!(
                    "[locationd] livePose invalid - {}",
                    reasons.join(" | ")
                ))
            }
        };
        Ok(Some(Output {
            pose: self.estimator.pose(sensors, inputs, self.initialized)?,
            diagnostic,
        }))
    }
    fn input_reasons(&self, state: &State) -> Vec<String> {
        let invalid: Vec<_> = state
            .topics()
            .iter()
            .filter(|topic| !topic.valid && !topic.ignores_valid())
            .map(|topic| topic.service.name)
            .collect();
        let mut reasons = Vec::new();
        if !invalid.is_empty() {
            reasons.push(format!("sm invalid: {}", invalid.join(", ")));
        }
        let observations: Vec<_> = (0..3)
            .filter(|i| self.invalid[*i] >= self.thresholds[*i])
            .map(|i| {
                format!(
                    "{}={:.2}/{:.2} ({})",
                    CRITICAL[i], self.invalid[i], self.thresholds[i], self.reasons[i]
                )
            })
            .collect();
        if !observations.is_empty() {
            reasons.push(format!("observation invalid: {}", observations.join(", ")));
        }
        reasons
    }
    fn sensor_reasons(&self, now: f64) -> Vec<String> {
        let mut reasons = Vec::new();
        for (i, name) in CRITICAL[..2].iter().enumerate() {
            if !self.sensor_alive[i] {
                reasons.push(if self.simulation {
                    format!("{name} not received this cycle")
                } else {
                    format!("{name} not alive age={:.3}s", now - self.sensor_received[i])
                });
            }
            if !self.sensor_valid[i] {
                reasons.push(format!("{name} msg.valid=False"));
            }
        }
        reasons
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{Input, Sensor};
    use capnp::{message::Builder, serialize};
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::{Options, Poll};

    fn set_vec3(mut list: capnp::primitive_list::Builder<'_, f32>, values: [f32; 3]) {
        for (i, v) in values.into_iter().enumerate() {
            list.set(i as u32, v);
        }
    }

    fn encode_car_state(t_ns: u64, v_ego: f32) -> Vec<u8> {
        let mut msg = Builder::new_default();
        let mut root = msg.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        root.set_log_mono_time(t_ns);
        root.init_car_state().set_v_ego(v_ego);
        serialize::write_message_to_words(&msg)
    }

    fn encode_live_calibration(t_ns: u64) -> Vec<u8> {
        let mut msg = Builder::new_default();
        let mut root = msg.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        root.set_log_mono_time(t_ns);
        set_vec3(root.init_live_calibration().init_rpy_calib(3), [0.0; 3]);
        serialize::write_message_to_words(&msg)
    }

    fn encode_camera_odometry(
        t_ns: u64,
        rot: [f32; 3],
        rot_std: [f32; 3],
        trans: [f32; 3],
        trans_std: [f32; 3],
    ) -> Vec<u8> {
        let mut msg = Builder::new_default();
        let mut root = msg.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        root.set_log_mono_time(t_ns);
        let mut cam = root.init_camera_odometry();
        cam.set_timestamp_eof(t_ns);
        set_vec3(cam.reborrow().init_rot(3), rot);
        set_vec3(cam.reborrow().init_trans(3), trans);
        set_vec3(cam.reborrow().init_rot_std(3), rot_std);
        set_vec3(cam.reborrow().init_trans_std(3), trans_std);
        serialize::write_message_to_words(&msg)
    }

    fn sensor_event(kind: Sensor, log_t: f64, sensor_t: f64, values: [f64; 3]) -> Event {
        Event {
            log_time_ns: (log_t * 1e9).round() as u64,
            valid: true,
            service: kind.name(),
            input: Input::Sensor {
                kind,
                time: sensor_t,
                secondary: false,
                values,
            },
        }
    }

    fn valid_accel(t: f64) -> Event {
        sensor_event(Sensor::Acceleration, t, t, [0.0, 0.0, -9.81])
    }

    fn valid_gyro(t: f64) -> Event {
        sensor_event(Sensor::Gyroscope, t, t, [0.0, 0.0, 0.0])
    }

    /// Initializes a LoopState + State pair at `t0 = 10.0 s` with vEgo = 6.0 m/s
    /// (above the 5 m/s low-speed std floor) and overconfident zero-yaw cameraOdometry
    /// (`rot_std = 0.001` -> scaled `0.01`, 30σ = `0.3 rad/s`), matching incident `000004ad`.
    fn initialized_harness() -> (LoopState, State, f64) {
        let mut loop_state = LoopState::new(false, true).expect("loop state");
        let mut state = State::new(
            &["carState", "liveCalibration", "cameraOdometry"],
            Options {
                poll: Poll::One("cameraOdometry".into()),
                simulation: true,
                ..Options::default()
            },
        )
        .expect("submaster state");

        let t0 = 10.0;
        let t0_ns = (t0 * 1e9) as u64;
        state
            .update(
                t0,
                &[
                    encode_car_state(t0_ns, 6.0),
                    encode_live_calibration(t0_ns),
                    encode_camera_odometry(
                        t0_ns,
                        [0.0, 0.0, 0.0],
                        [0.001, 0.001, 0.001],
                        [6.0, 0.0, 0.0],
                        [0.1, 0.1, 0.1],
                    ),
                ],
            )
            .expect("init state update");

        let out = loop_state
            .step(&state, &[valid_accel(t0)], &[valid_gyro(t0)], || t0)
            .expect("init step")
            .expect("cameraOdometry updated");
        assert!(loop_state.initialized);
        assert!(out.pose.inputs_valid);

        // Prime estimator with car_speed = 6.0 and camodo_yawrate = [0.0, 0.01].
        let t1 = t0 + 0.05;
        let t1_ns = (t1 * 1e9) as u64;
        state
            .update(
                t1,
                &[
                    encode_car_state(t1_ns, 6.0),
                    encode_camera_odometry(
                        t1_ns,
                        [0.0, 0.0, 0.0],
                        [0.001, 0.001, 0.001],
                        [6.0, 0.0, 0.0],
                        [0.1, 0.1, 0.1],
                    ),
                ],
            )
            .expect("prime state update");
        let out = loop_state
            .step(&state, &[valid_accel(t1)], &[valid_gyro(t1)], || t1)
            .expect("prime step")
            .expect("pose output");
        assert!(out.pose.inputs_valid);
        assert_eq!(loop_state.invalid, [0.0; 3]);
        (loop_state, state, t1)
    }

    fn step_camodo(
        loop_state: &mut LoopState,
        state: &mut State,
        t: f64,
        accels: &[Event],
        gyros: &[Event],
    ) -> Output {
        let t_ns = (t * 1e9).round() as u64;
        state
            .update(
                t,
                &[encode_camera_odometry(
                    t_ns,
                    [0.0, 0.0, 0.0],
                    [0.001, 0.001, 0.001],
                    [6.0, 0.0, 0.0],
                    [0.1, 0.1, 0.1],
                )],
            )
            .expect("camodo update");
        loop_state
            .step(state, accels, gyros, || t)
            .expect("step")
            .expect("output")
    }

    #[test]
    fn gyro_half_second_glitch_caps_and_recovers_in_45s() {
        let (mut loop_state, mut state, mut t) = initialized_harness();
        let dt_gyro = 1.0 / 104.0;

        // Gyro yaw = 0.6 rad/s (measurement[2] = -v[0] = 0.6) vs camodo yaw = 0.0 with 30*std = 0.3
        // -> triggers HandleResult::InputInvalid (exact 000004ad cross-check failure mode).
        let bad_gyro = |ts: f64| sensor_event(Sensor::Gyroscope, ts, ts, [-0.6, 0.0, 0.0]);

        // Feed 9 consecutive bad gyro samples: must stay below threshold (9.0 < 9.5).
        let mut gyros = Vec::new();
        for _ in 0..9 {
            t += dt_gyro;
            gyros.push(bad_gyro(t));
        }
        let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &gyros);
        assert!((loop_state.invalid[1] - 9.0).abs() < 1e-12);
        assert!(out.pose.inputs_valid);

        // 10th consecutive failure must trigger inputsOK=false with zero delay.
        t += dt_gyro;
        let out = step_camodo(
            &mut loop_state,
            &mut state,
            t,
            &[valid_accel(t)],
            &[bad_gyro(t)],
        );
        assert!((loop_state.invalid[1] - 10.0).abs() < 1e-12);
        assert!(!out.pose.inputs_valid);

        // Remaining 40 failures -> 50 consecutive failures total (~0.48s at 104 Hz).
        for _ in 0..8 {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt_gyro;
                batch.push(bad_gyro(t));
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            assert!(!out.pose.inputs_valid);
        }

        // Counter must be clamped at caps[1] (~11.97), not 50.0.
        assert!((loop_state.invalid[1] - loop_state.caps[1]).abs() < 1e-12);
        assert!(loop_state.invalid[1] > loop_state.thresholds[1]);
        assert!(loop_state.caps[1] < 12.0);

        // Ensure diagnostic prints the capped value when the 1s print gate passes.
        t += 1.0;
        let diag_out = step_camodo(
            &mut loop_state,
            &mut state,
            t,
            &[valid_accel(t)],
            &[bad_gyro(t)],
        );
        assert!(!diag_out.pose.inputs_valid);
        let diag = diag_out.diagnostic.expect("diagnostic message");
        assert!(
            diag.contains("gyroscope=11.97/9.50 (sanity check)"),
            "unexpected diagnostic: {diag}"
        );

        // Feed clean 104 Hz gyro samples in 5-sample batches until just before recovery,
        // then step 1 sample at a time to verify the exact recovery sample count.
        let mut clean_samples = 0usize;
        let fast_batches = 4675 / 5; // 4675 valid samples (44.95s)
        for _ in 0..fast_batches {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt_gyro;
                batch.push(valid_gyro(t));
                clean_samples += 1;
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            assert!(
                !out.pose.inputs_valid,
                "recovered prematurely at {clean_samples} samples ({:.3}s)",
                clean_samples as f64 / 104.0
            );
        }

        let mut recovered_at = None;
        for _ in 0..20 {
            t += dt_gyro;
            clean_samples += 1;
            let out = step_camodo(
                &mut loop_state,
                &mut state,
                t,
                &[valid_accel(t)],
                &[valid_gyro(t)],
            );
            if out.pose.inputs_valid {
                recovered_at = Some(clean_samples);
                assert!(loop_state.invalid[1] < loop_state.thresholds[1]);
                assert!(out.diagnostic.is_none());
                break;
            }
        }
        let recovered_samples = recovered_at.expect("must recover within ~45s");
        let recovered_secs = recovered_samples as f64 / 104.0;
        assert!(
            (recovered_samples as isize - 4680).abs() <= 1,
            "expected ~4680 samples (45.0s), got {recovered_samples} ({recovered_secs:.3}s)"
        );
        assert!(
            (30.0..=60.0).contains(&recovered_secs),
            "recovery time {recovered_secs:.3}s outside 30..=60s target"
        );
    }

    #[test]
    fn sustained_and_intermittent_gyro_failure_keeps_inputs_invalid() {
        let (mut loop_state, mut state, mut t) = initialized_harness();
        let dt_gyro = 1.0 / 104.0;
        let bad_gyro = |ts: f64| sensor_event(Sensor::Gyroscope, ts, ts, [12.0, 0.0, 0.0]);

        // Continuous failure for 1200 samples (~11.5s): stays pinned at cap and inputsOK=false.
        for batch_idx in 0..240 {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt_gyro;
                batch.push(bad_gyro(t));
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            if batch_idx >= 1 {
                assert!(!out.pose.inputs_valid);
            }
            if batch_idx >= 2 {
                assert!((loop_state.invalid[1] - loop_state.caps[1]).abs() < 1e-12);
            }
        }

        // Intermittent failure: 1 bad sample every 15 seconds (1560 samples) over 75s (> 45s).
        // Because cap >= threshold + 1.0, each failure adds the full +1.0 and keeps alarm latched.
        for _ in 0..5 {
            for _ in 0..312 {
                let mut batch = Vec::with_capacity(5);
                for _ in 0..5 {
                    t += dt_gyro;
                    batch.push(valid_gyro(t));
                }
                let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
                assert!(
                    !out.pose.inputs_valid,
                    "intermittent bad gyro must not clear inputsOK=false"
                );
            }
            t += dt_gyro;
            let out = step_camodo(
                &mut loop_state,
                &mut state,
                t,
                &[valid_accel(t)],
                &[bad_gyro(t)],
            );
            assert!(!out.pose.inputs_valid);
            assert!(loop_state.invalid[1] >= loop_state.thresholds[1]);
        }
    }

    #[test]
    fn normal_operation_and_upstream_10s_threshold_behavior_preserved() {
        let (mut loop_state, mut state, mut t) = initialized_harness();
        let dt_gyro = 1.0 / 104.0;
        let bad_gyro = |ts: f64| sensor_event(Sensor::Gyroscope, ts, ts, [12.0, 0.0, 0.0]);

        // Normal clean stream stays valid with zero counters.
        for _ in 0..40 {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt_gyro;
                batch.push(valid_gyro(t));
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            assert!(out.pose.inputs_valid);
            assert!(out.diagnostic.is_none());
            assert_eq!(loop_state.invalid, [0.0; 3]);
        }

        // Exactly 10 consecutive failures -> invalid == 10.0 (< cap), preserves exact upstream 10s recovery.
        let mut burst = Vec::with_capacity(10);
        for _ in 0..10 {
            t += dt_gyro;
            burst.push(bad_gyro(t));
        }
        let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &burst);
        assert!(!out.pose.inputs_valid);
        assert!((loop_state.invalid[1] - 10.0).abs() < 1e-12);

        let mut clean_samples = 0usize;
        for _ in 0..(1035 / 5) {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt_gyro;
                batch.push(valid_gyro(t));
                clean_samples += 1;
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            assert!(!out.pose.inputs_valid);
        }

        let mut recovered_at = None;
        for _ in 0..20 {
            t += dt_gyro;
            clean_samples += 1;
            let out = step_camodo(
                &mut loop_state,
                &mut state,
                t,
                &[valid_accel(t)],
                &[valid_gyro(t)],
            );
            if out.pose.inputs_valid {
                recovered_at = Some(clean_samples);
                break;
            }
        }
        let recovered_samples = recovered_at.expect("must recover in ~10s");
        assert!(
            (recovered_samples as isize - 1041).abs() <= 1,
            "expected ~1041 samples (10.01s), got {recovered_samples}"
        );
    }

    #[test]
    fn sibling_critical_counters_cap_and_recover_uniformly() {
        // 1) Accelerometer (104 Hz): 50 consecutive ||a|| >= 100 failures clamp and recover in 45s.
        {
            let (mut loop_state, mut state, mut t) = initialized_harness();
            let dt = 1.0 / 104.0;
            let bad_accel = |ts: f64| sensor_event(Sensor::Acceleration, ts, ts, [120.0, 0.0, 0.0]);

            for _ in 0..10 {
                let mut batch = Vec::with_capacity(5);
                for _ in 0..5 {
                    t += dt;
                    batch.push(bad_accel(t));
                }
                step_camodo(&mut loop_state, &mut state, t, &batch, &[valid_gyro(t)]);
            }
            assert!((loop_state.invalid[0] - loop_state.caps[0]).abs() < 1e-12);

            let mut clean = 0usize;
            for _ in 0..(4675 / 5) {
                let mut batch = Vec::with_capacity(5);
                for _ in 0..5 {
                    t += dt;
                    batch.push(valid_accel(t));
                    clean += 1;
                }
                let out = step_camodo(&mut loop_state, &mut state, t, &batch, &[valid_gyro(t)]);
                assert!(!out.pose.inputs_valid);
            }
            let mut recovered_at = None;
            for _ in 0..20 {
                t += dt;
                clean += 1;
                let out = step_camodo(
                    &mut loop_state,
                    &mut state,
                    t,
                    &[valid_accel(t)],
                    &[valid_gyro(t)],
                );
                if out.pose.inputs_valid {
                    recovered_at = Some(clean);
                    break;
                }
            }
            let recovered = recovered_at.expect("accel recovery");
            assert!(
                (recovered as isize - 4680).abs() <= 1,
                "expected ~4680 accel samples (45.0s), got {recovered}"
            );
        }

        // 2) cameraOdometry (20 Hz): 1 bad frame tolerated, 2nd triggers immediately,
        //    20 consecutive bad frames clamp to caps[2] (~5.47) and recover in ~45s (901 frames).
        {
            let (mut loop_state, mut state, mut t) = initialized_harness();
            let dt_cam = 1.0 / 20.0;

            let step_bad_cam = |ls: &mut LoopState, st: &mut State, ts: f64| {
                let ts_ns = (ts * 1e9).round() as u64;
                st.update(
                    ts,
                    &[encode_camera_odometry(
                        ts_ns,
                        [0.0; 3],
                        [0.0; 3], // <= 1e-5 triggers InputInvalid
                        [6.0, 0.0, 0.0],
                        [0.1; 3],
                    )],
                )
                .expect("bad camodo update");
                ls.step(st, &[valid_accel(ts)], &[valid_gyro(ts)], || ts)
                    .expect("bad camodo step")
                    .expect("output")
            };

            // 1st bad frame tolerated (1.0 < 1.5).
            t += dt_cam;
            let out = step_bad_cam(&mut loop_state, &mut state, t);
            assert!((loop_state.invalid[2] - 1.0).abs() < 1e-12);
            assert!(out.pose.inputs_valid);

            // 2nd bad frame triggers immediately (2.0 >= 1.5).
            t += dt_cam;
            let out = step_bad_cam(&mut loop_state, &mut state, t);
            assert!((loop_state.invalid[2] - 2.0).abs() < 1e-12);
            assert!(!out.pose.inputs_valid);

            // 18 more bad frames -> 20 total (1.0s glitch) clamps at caps[2].
            for _ in 0..18 {
                t += dt_cam;
                let out = step_bad_cam(&mut loop_state, &mut state, t);
                assert!(!out.pose.inputs_valid);
            }
            assert!((loop_state.invalid[2] - loop_state.caps[2]).abs() < 1e-12);

            let mut clean_frames = 0usize;
            for _ in 0..898 {
                t += dt_cam;
                clean_frames += 1;
                let out = step_camodo(
                    &mut loop_state,
                    &mut state,
                    t,
                    &[valid_accel(t)],
                    &[valid_gyro(t)],
                );
                assert!(!out.pose.inputs_valid);
            }
            let mut recovered_at = None;
            for _ in 0..10 {
                t += dt_cam;
                clean_frames += 1;
                let out = step_camodo(
                    &mut loop_state,
                    &mut state,
                    t,
                    &[valid_accel(t)],
                    &[valid_gyro(t)],
                );
                if out.pose.inputs_valid {
                    recovered_at = Some(clean_frames);
                    break;
                }
            }
            let recovered = recovered_at.expect("camodo recovery");
            assert!(
                (recovered as isize - 901).abs() <= 1,
                "expected ~901 camodo frames (45.05s), got {recovered}"
            );
        }
    }

    #[test]
    fn timing_invalid_also_respects_cap_and_recovers() {
        let (mut loop_state, mut state, mut t) = initialized_harness();
        let dt = 1.0 / 104.0;
        let stale_gyro = |ts: f64| sensor_event(Sensor::Gyroscope, ts, ts - 0.5, [0.0; 3]);

        for _ in 0..10 {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt;
                batch.push(stale_gyro(t));
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            if loop_state.invalid[1] >= loop_state.thresholds[1] {
                assert!(!out.pose.inputs_valid);
            }
        }
        assert!((loop_state.invalid[1] - loop_state.caps[1]).abs() < 1e-12);
        assert_eq!(loop_state.reasons[1], "timing check");

        let mut clean = 0usize;
        for _ in 0..(4675 / 5) {
            let mut batch = Vec::with_capacity(5);
            for _ in 0..5 {
                t += dt;
                batch.push(valid_gyro(t));
                clean += 1;
            }
            let out = step_camodo(&mut loop_state, &mut state, t, &[valid_accel(t)], &batch);
            assert!(!out.pose.inputs_valid);
        }
        let mut recovered_at = None;
        for _ in 0..20 {
            t += dt;
            clean += 1;
            let out = step_camodo(
                &mut loop_state,
                &mut state,
                t,
                &[valid_accel(t)],
                &[valid_gyro(t)],
            );
            if out.pose.inputs_valid {
                recovered_at = Some(clean);
                break;
            }
        }
        let recovered = recovered_at.expect("timing check recovery");
        assert!(
            (recovered as isize - 4680).abs() <= 1,
            "expected ~4680 samples (45.0s), got {recovered}"
        );
    }
}
