use super::*;
use openpilot_card::brands::hyundai::{
    canfd_acc::jerk_limit,
    limits::jerk_limits,
    stopping::{CanfdStopping, StopInput},
};
use serde::Deserialize;
use std::{collections::BTreeMap, fs::File, io::BufReader, path::PathBuf};

#[derive(Deserialize)]
struct Manifest {
    total_controller_ticks: usize,
    controller_files: Vec<ControllerFile>,
}

#[derive(Deserialize)]
struct ControllerFile {
    file: String,
    scenario: String,
    n_ticks: usize,
}

#[derive(Deserialize)]
struct Sequence {
    scenario: String,
    n_ticks: usize,
    ticks: Vec<Tick>,
}

#[derive(Deserialize)]
struct Tick {
    #[serde(rename = "in")]
    input: TickInput,
    out: serde_json::Value,
}

#[derive(Deserialize)]
struct TickInput {
    #[serde(flatten)]
    control: UnifiedLongInput,
    reset: bool,
    canfd_step_50hz: bool,
}

#[derive(Deserialize, Debug)]
struct Expected {
    a_cmd: f64,
    j_cmd: f64,
    j_u_shaped: Option<f64>,
    mode: String,
    safety_override: bool,
    precharge_latched: bool,
    hold_latched: bool,
    stop_relief_active: bool,
    launch_shaping_active: bool,
    jerk_u: f64,
    jerk_l: f64,
    canfd_stop_req: Option<u8>,
    canfd_phase: Option<String>,
    a_req_value: f64,
}

#[test]
#[ignore = "requires the pinned stage3 golden_vectors directory"]
fn controller_golden_vectors() {
    let root =
        PathBuf::from(std::env::var_os("UNIFIED_LONG_GOLDEN_DIR").expect("golden directory"));
    let read = |name: &str| BufReader::new(File::open(root.join(name)).unwrap());
    let manifest: Manifest = serde_json::from_reader(read("manifest.json")).unwrap();
    // Deltas contain fields re-evaluated by the fixed operation source on the original input stream.
    let delta_file = std::env::var_os("UNIFIED_LONG_GOLDEN_DELTA").expect("fixed operation delta");
    let mut deltas: BTreeMap<String, BTreeMap<usize, serde_json::Map<String, serde_json::Value>>> =
        serde_json::from_reader(BufReader::new(File::open(delta_file).unwrap())).unwrap();
    let mut total = 0;
    let mut changed_total = 0;
    let mut failures = 0;
    for file in manifest.controller_files {
        let sequence: Sequence = serde_json::from_reader(read(&file.file)).unwrap();
        assert_eq!(sequence.scenario, file.scenario);
        assert_eq!(sequence.n_ticks, file.n_ticks);
        assert_eq!(sequence.ticks.len(), file.n_ticks);
        let mut delta = deltas.remove(&file.scenario).expect("scenario in delta");
        let changed = delta.len();
        let mut controller = UnifiedLongController::default();
        let mut canfd = CanfdStopping::default();
        let mut previous = 0.;
        let mut maxima = BTreeMap::<&str, (f64, usize)>::new();
        let mut mismatch_ticks = 0;
        let mut mode_mismatches = 0;
        let mut stop_req_mismatches = 0;
        for (
            index,
            Tick {
                input,
                out: mut output,
            },
        ) in sequence.ticks.into_iter().enumerate()
        {
            let mut i = input.control;
            if let Some(mut fields) = delta.remove(&index) {
                if let Some(previous) = fields.remove("prev_scc_areq_val") {
                    assert!(!input.reset);
                    i.prev_scc_areq_val = previous.as_f64().unwrap();
                }
                let expected = output.as_object_mut().unwrap();
                for (field, value) in fields {
                    assert!(expected.insert(field, value).is_some());
                }
            }
            let expected: Expected = serde_json::from_value(output).unwrap();
            assert!(
                [
                    i.dt,
                    i.v_ego,
                    i.a_ego,
                    i.a_des,
                    i.a_target,
                    i.v_target_now,
                    i.j_target_now,
                    i.accel_min,
                    i.accel_max,
                    i.d_rel,
                    i.v_lead,
                    i.pitch_rad,
                    i.stopping_accel_cfg,
                    i.cp_stop_accel,
                    i.cp_stopping_decel_rate,
                    i.cp_v_starting,
                    i.cp_start_accel,
                    i.d_stop_cfg,
                    i.prev_scc_areq_val,
                ]
                .into_iter()
                .all(f64::is_finite),
                "{}:{index}: non-finite input",
                file.scenario
            );
            assert!(i.dt > 0. && i.plan_stop_dist.is_none_or(f64::is_finite));
            if input.reset {
                controller = UnifiedLongController::default();
                canfd.reset();
                previous = i.prev_scc_areq_val;
            }
            let mut bad = Vec::new();
            let mut eq = |field, actual: f64, want: f64| {
                let error = (actual - want).abs();
                let maximum = maxima.entry(field).or_default();
                if error > maximum.0 {
                    *maximum = (error, index);
                }
                if !actual.is_finite() || !want.is_finite() || error > 1e-12 {
                    bad.push(field);
                }
            };
            eq("prev_scc_areq_val", previous, i.prev_scc_areq_val);
            i.prev_scc_areq_val = previous;
            let actual = controller.update(&i);
            let [ju, jl] = jerk_limits(
                actual.a_cmd,
                actual.j_cmd,
                0.,
                actual.j_u_shaped,
                None,
                false,
            )
            .unwrap();
            let mode = match actual.mode {
                State::Off => "off",
                State::Stopping => "stopping",
                State::Starting => "starting",
                State::Pid => "pid",
            };
            let (stop_req, phase) = if input.canfd_step_50hz {
                let active = i.active && !i.brake_pressed && !i.gas_pressed;
                let limits = [ju, jl.max(2.5)];
                let stop = canfd.update(StopInput {
                    active,
                    requested: actual.mode == State::Stopping || i.should_stop || i.soft_hold,
                    speed: i.v_ego.max(0.),
                    held: i.cruise_standstill || i.v_ego <= 0.05,
                    accel: actual.a_cmd,
                    previous_value: previous,
                    jerk_u: limits[0],
                    jerk_l: limits[1],
                    pitch_rad: i.pitch_rad,
                    soft_hold: i.soft_hold,
                    close_lead: i.has_lead && i.d_rel <= 2.8,
                });
                if let Some(stop) = stop {
                    previous = stop.value;
                    (Some(stop.stop_req), Some(canfd.phase.as_str()))
                } else {
                    previous = if active {
                        jerk_limit(actual.a_cmd, previous, limits)
                    } else {
                        0.
                    };
                    (Some(0), Some("inactive"))
                }
            } else {
                (None, None)
            };
            eq("a_cmd", actual.a_cmd, expected.a_cmd);
            eq("j_cmd", actual.j_cmd, expected.j_cmd);
            eq("jerk_u", ju, expected.jerk_u);
            eq("jerk_l", jl, expected.jerk_l);
            eq("a_req_value", previous, expected.a_req_value);
            match (actual.j_u_shaped, expected.j_u_shaped) {
                (Some(actual), Some(want)) => eq("j_u_shaped", actual, want),
                (None, None) => (),
                _ => bad.push("j_u_shaped presence"),
            }
            mode_mismatches += usize::from(mode != expected.mode);
            stop_req_mismatches += usize::from(stop_req != expected.canfd_stop_req);
            for (field, same) in [
                ("mode", mode == expected.mode),
                ("canfd_stop_req", stop_req == expected.canfd_stop_req),
                ("canfd_phase", phase == expected.canfd_phase.as_deref()),
                (
                    "safety_override",
                    actual.safety_override == expected.safety_override,
                ),
                (
                    "precharge_latched",
                    actual.precharge_latched == expected.precharge_latched,
                ),
                ("hold_latched", actual.hold_latched == expected.hold_latched),
                (
                    "stop_relief_active",
                    actual.stop_relief_active == expected.stop_relief_active,
                ),
                (
                    "launch_shaping_active",
                    actual.launch_shaping_active == expected.launch_shaping_active,
                ),
            ] {
                if !same {
                    bad.push(field);
                }
            }
            if !bad.is_empty() {
                mismatch_ticks += 1;
                eprintln!("{}:{index}: {bad:?}; input={i:?}; rust={actual:?} stop_req={stop_req:?} phase={phase:?} a_req_value={previous}; expected={expected:?}; controller={controller:?}; canfd={canfd:?}", file.scenario);
            }
        }
        assert!(delta.is_empty());
        println!("{} ticks={} unchanged={} changed={changed} mismatch_ticks={mismatch_ticks} mode_mismatches={mode_mismatches} stop_req_mismatches={stop_req_mismatches} max_abs_and_tick={maxima:?}", file.scenario, file.n_ticks, file.n_ticks - changed);
        failures += mismatch_ticks;
        changed_total += changed;
        total += file.n_ticks;
    }
    assert!(deltas.is_empty());
    println!(
        "controller_ticks={total} unchanged={} changed={changed_total} mismatch_ticks={failures}",
        total - changed_total
    );
    assert_eq!(total, manifest.total_controller_ticks);
    assert_eq!(total, 34_393);
    assert_eq!(failures, 0);
}
