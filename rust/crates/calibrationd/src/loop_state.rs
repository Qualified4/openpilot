use crate::{wire, Calibrator, Error, Update};
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::state::State;

pub struct LoopOutput {
    pub update: Update,
    pub publish: bool,
    pub valid: bool,
}

/// One source main-loop iteration after SubMaster.update, including timeout frames.
pub fn step(
    calibrator: &mut Calibrator,
    state: &State,
    yaw_trim_deg: f64,
    was_frozen: &mut bool,
) -> Result<LoopOutput, Error> {
    let mut update = Update {
        rpy: None,
        persist: false,
    };
    let camera = state.topic("cameraOdometry")?;
    if camera.updated {
        let event::CarState(car) = state.topic("carState")?.event()?.which()? else {
            return Err(Error::Contract("carState topic contains another service"));
        };
        calibrator.v_ego = f64::from(car?.get_v_ego());
        let frozen = calibrator.frozen(yaw_trim_deg);
        if frozen {
            // Save the latest learned calibration even between periodic saves.
            update.persist = !*was_frozen;
        } else {
            let event::CameraOdometry(odometry) = camera.event()?.which()? else {
                return Err(Error::Contract(
                    "cameraOdometry topic contains another service",
                ));
            };
            update = calibrator.update(&wire::odometry(odometry?)?)?;
        }
        *was_frozen = frozen;
    }
    Ok(LoopOutput {
        update,
        publish: state.frame() % 5 == 0,
        valid: state.all_checks(&[])?,
    })
}

#[cfg(all(test, feature = "native-skip-miri"))]
mod tests {
    use super::*;
    use crate::{parameters::PendingWrites, Limits, Seed, Status};
    use capnp::{message::Builder, serialize};
    use openpilot_messaging::state::{Options, Poll};
    use openpilot_params::Params;

    fn seed(valid_blocks: i32) -> Seed {
        Seed {
            rpy: vec![0.0, -0.006, 0.001179],
            valid_blocks,
            ..Seed::default()
        }
    }

    #[test]
    fn saves_on_freeze_and_loads_untrimmed_calibration_after_restart() {
        let mut car = Builder::new_default();
        let mut event = car.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_car_state().set_v_ego(20.0);
        let mut camera = Builder::new_default();
        let mut event = camera.init_root::<event::Builder>();
        event.set_valid(true);
        let mut pose = event.init_camera_odometry();
        pose.reborrow().set_trans(&[20.0, 0.01, 0.0][..]).unwrap();
        pose.reborrow().set_rot(&[0.0; 3][..]).unwrap();
        pose.set_trans_std(&[0.01; 3][..]).unwrap();
        let messages = [
            serialize::write_message_to_words(&car),
            serialize::write_message_to_words(&camera),
        ];
        let mut state = State::new(
            &["cameraOdometry", "carState"],
            Options {
                poll: Poll::One("cameraOdometry".to_owned()),
                ..Options::default()
            },
        )
        .unwrap();
        let mut calibrator = Calibrator::new(Limits::standard(), seed(11)).unwrap();
        let directory = tempfile::tempdir().unwrap();
        let params = Params::open(directory.path(), "phase17").unwrap();
        let writer = PendingWrites::new(params.clone()).unwrap();
        let mut was_frozen = false;
        let cases = [
            (true, 0.5, true, false),
            (false, 0.0, false, false), // timeout leaves the previous freeze intact
            (true, 0.55, false, false),
            (true, -0.5, false, false),
            (true, 0.0, false, true),
            (true, 0.5, true, false),
        ];
        for (index, (camera_updated, trim, save, learns)) in cases.into_iter().enumerate() {
            state
                .update(
                    1.0 + index as f64 * 0.05,
                    if camera_updated { &messages } else { &[] },
                )
                .unwrap();
            let output = step(&mut calibrator, &state, trim, &mut was_frozen).unwrap();
            assert_eq!(output.update.persist, save);
            assert_eq!(output.update.rpy.is_some(), learns);
            if output.update.persist {
                writer
                    .put(wire::encode(&calibrator, 1, true).unwrap())
                    .unwrap();
            }
        }
        drop(writer);
        let bytes = params.get("CalibrationParams").unwrap().unwrap();
        let (saved, error) = wire::saved(&bytes);
        assert!(error.is_none());
        assert_eq!(saved.valid_blocks, 11);
        assert!((saved.rpy[2] - 0.001179).abs() < 1e-9);
        let restarted = Calibrator::new(Limits::standard(), saved).unwrap();
        assert_eq!(restarted.status, Status::Calibrated);

        let mut reset = Calibrator::new(Limits::standard(), Seed::default()).unwrap();
        let mut was_frozen = false;
        state.update(1.35, &messages).unwrap();
        let output = step(&mut reset, &state, 0.5, &mut was_frozen).unwrap();
        assert!(output.update.rpy.is_some());
        assert!(!output.update.persist);
        assert!(!was_frozen);
        println!(
            "freeze writes=2, resumed=1, saved blocks=11 yaw={:.9}, reset blocks={}",
            restarted.rpy[2], reset.valid_blocks
        );
    }
}
