//! Open-loop replay of the linear torque path: logged target and measured
//! lateral acceleration through the controller before and after the delayed
//! P·I setpoint and the target-jerk friction input.
//!
//! LATCTRL_REPLAY_INPUT lists `rlog.zst` paths in driving order, separated by
//! `,`. LATCTRL_REPLAY_DELAY is the response delay in seconds (default 0.18).
//! Gains are the LateralTorqueCustom values of the logged route: factor 2.5,
//! friction 0.10, Kp 1.0, Ki 0.10, Kf 1.0.
use capnp::message::ReaderOptions;
use openpilot_cereal::log_capnp::{controls_state::lateral_control_state, event};
use openpilot_control_policy::{
    math::interp,
    pid::{Gains, Pid, Step},
};
use openpilot_controlsd::lateral_torque::SetpointBuffer;
use std::fs::File;

const FACTOR: f64 = 2.5;
const FRICTION: f64 = 0.10;

struct Row {
    steady: bool,
    curve: bool,
    old: [f64; 5],
    new: [f64; 5],
    logged_p: f64,
}

fn friction(error: f64) -> f64 {
    interp(error, &[-0.3, 0.3], &[-FRICTION, FRICTION]).unwrap()
}

#[test]
#[ignore = "needs LATCTRL_REPLAY_INPUT"]
fn latcontrol_setpoint_replay() {
    let input = std::env::var("LATCTRL_REPLAY_INPUT").expect("LATCTRL_REPLAY_INPUT");
    let delay: f64 = std::env::var("LATCTRL_REPLAY_DELAY").map_or(0.18, |v| v.parse().unwrap());
    let mut buffer = SetpointBuffer::default();
    let mut old_pid = Pid::new(Gains::constants(1., 0.1, 1.), [-1., 1.]);
    let mut new_pid = Pid::new(Gains::constants(1., 0.1, 1.), [-1., 1.]);
    let (mut speed, mut pressed) = (0., false);
    let mut rows = Vec::new();
    let options = ReaderOptions {
        traversal_limit_in_words: None,
        nesting_limit: 64,
    };
    for path in input.split(',').filter(|p| !p.is_empty()) {
        let bytes = zstd::stream::decode_all(File::open(path).expect(path)).unwrap();
        let mut rest = bytes.as_slice();
        let mut messages = Vec::new();
        while let Ok(Some(message)) = capnp::serialize::try_read_message(&mut rest, options) {
            let time = message
                .get_root::<event::Reader<'_>>()
                .unwrap()
                .get_log_mono_time();
            messages.push((time, message));
        }
        messages.sort_by_key(|(time, _)| *time);
        for (_, message) in &messages {
            let ev = message.get_root::<event::Reader<'_>>().unwrap();
            match ev.which() {
                Ok(event::CarState(Ok(car))) => {
                    speed = f64::from(car.get_v_ego());
                    pressed = car.get_steering_pressed();
                }
                Ok(event::ControlsState(Ok(controls))) => {
                    let lateral_control_state::TorqueState(Ok(state)) =
                        controls.get_lateral_control_state().which().unwrap()
                    else {
                        continue;
                    };
                    let v2 = speed * speed;
                    let a_des = f64::from(state.get_desired_lateral_accel());
                    let a_act = f64::from(state.get_actual_lateral_accel());
                    let kappa_des = f64::from(controls.get_desired_curvature());
                    let target = buffer.update(kappa_des, speed, delay);
                    if !state.get_active() || v2 < 1. {
                        continue;
                    }
                    let low = interp(speed, &[0., 10., 20., 30.], &[15., 13., 10., 5.])
                        .unwrap()
                        .powi(2);
                    let kappa_act = a_act / v2;
                    let measurement = a_act + low * kappa_act;
                    let base = f64::from(state.get_f()) - friction(a_des - a_act);
                    let freeze = pressed || speed < 5.;
                    let run = |pid: &mut Pid, setpoint: f64, fric: f64| {
                        let error = (setpoint - measurement) / FACTOR;
                        let ff = base + friction(fric);
                        let mut step = Step::new(error, speed, ff);
                        step.freeze = freeze;
                        let out = pid.update(step).unwrap();
                        [pid.p, pid.i, pid.f, out, fric]
                    };
                    let old = run(&mut old_pid, a_des + low * kappa_des, a_des - a_act);
                    let (setpoint, fric) = target.linear(a_act, low);
                    let new = run(&mut new_pid, setpoint, fric);
                    rows.push(Row {
                        steady: !pressed && speed > 10.,
                        curve: !pressed && speed > 10. && a_des.abs() > 1.,
                        old,
                        new,
                        logged_p: f64::from(state.get_p()),
                    });
                }
                _ => {}
            }
        }
    }
    let p_err = rms(rows.iter().map(|r| r.old[0] - r.logged_p));
    println!(
        "frames {} delay {delay} old-P vs logged-P rms {p_err:.5}",
        rows.len()
    );
    type Keep = fn(&Row) -> bool;
    let sets: [(&str, Keep); 3] = [
        ("all active", |_| true),
        ("active, not pressed, >36 km/h", |r| r.steady),
        ("curve |a_des|>1", |r| r.curve),
    ];
    for (name, keep) in sets {
        let set: Vec<&Row> = rows.iter().filter(|r| keep(r)).collect();
        let column = |f: &dyn Fn(&Row) -> f64| set.iter().map(|r| f(r)).collect::<Vec<_>>();
        let old_out = column(&|r| r.old[3]);
        let new_out = column(&|r| r.new[3]);
        let sat =
            |v: &[f64]| 100. * v.iter().filter(|x| x.abs() > 0.9).count() as f64 / v.len() as f64;
        let (lag, corr) = best_lag(&old_out, &new_out);
        println!(
            "{name}: n {} | P rms {:.4}->{:.4} | I rms {:.4}->{:.4} | F rms {:.4}->{:.4} | \
             fric-in rms {:.4}->{:.4} | |torque|>0.9 {:.2}%->{:.2}% | torque rms {:.4}->{:.4} | \
             corr {corr:.4} best lag {lag} frames (+ = new later)",
            set.len(),
            rms(column(&|r| r.old[0]).into_iter()),
            rms(column(&|r| r.new[0]).into_iter()),
            rms(column(&|r| r.old[1]).into_iter()),
            rms(column(&|r| r.new[1]).into_iter()),
            rms(column(&|r| r.old[2]).into_iter()),
            rms(column(&|r| r.new[2]).into_iter()),
            rms(column(&|r| r.old[4]).into_iter()),
            rms(column(&|r| r.new[4]).into_iter()),
            sat(&old_out),
            sat(&new_out),
            rms(old_out.iter().copied()),
            rms(new_out.iter().copied()),
        );
    }
}

fn rms(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0., 0.), |(s, n), v| (s + v * v, n + 1.));
    (sum / f64::max(n, 1.)).sqrt()
}

/// Shift of `b` against `a` with the highest correlation, within ±0.5 s.
fn best_lag(a: &[f64], b: &[f64]) -> (i32, f64) {
    let corr = |lag: i32| {
        let pairs: Vec<(f64, f64)> = (0..a.len() as i32)
            .filter_map(|i| {
                let j = i + lag;
                (j >= 0 && (j as usize) < b.len()).then(|| (a[i as usize], b[j as usize]))
            })
            .collect();
        let n = pairs.len() as f64;
        let (ma, mb) = pairs
            .iter()
            .fold((0., 0.), |(x, y), (p, q)| (x + p / n, y + q / n));
        let (mut cov, mut va, mut vb) = (0., 0., 0.);
        for (p, q) in &pairs {
            cov += (p - ma) * (q - mb);
            va += (p - ma).powi(2);
            vb += (q - mb).powi(2);
        }
        cov / (va * vb).sqrt()
    };
    (-50..=50)
        .map(|lag| (lag, corr(lag)))
        .fold((0, f64::MIN), |best, x| if x.1 > best.1 { x } else { best })
}
