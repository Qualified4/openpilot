use crate::{
    types::{BLOCK_SIZE, INPUTS_NEEDED},
    Calibrator, Error, Odometry, Seed, Status,
};
use capnp::{
    message::{Builder, ReaderOptions},
    serialize,
};
use openpilot_cereal::{
    car_capnp::car_params,
    log_capnp::{camera_odometry, event, live_calibration_data},
};
use std::io::Cursor;

fn values(list: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    list.iter().map(f64::from).collect()
}

pub fn odometry(message: camera_odometry::Reader<'_>) -> Result<Odometry, Error> {
    Ok(Odometry {
        trans: values(message.get_trans()?),
        rot: values(message.get_rot()?),
        trans_std: values(message.get_trans_std()?),
        wide: values(message.get_wide_from_device_euler()?),
        road: values(message.get_road_transform_trans()?),
        road_std: values(message.get_road_transform_trans_std()?),
    })
}

pub fn saved(bytes: &[u8]) -> (Seed, Option<Error>) {
    let mut seed = Seed::default();
    let result = (|| -> Result<(), Error> {
        let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
        let event = reader.get_root::<event::Reader<'_>>()?;
        let event::LiveCalibration(message) = event.which()? else {
            return Err(Error::Contract("saved Event is not liveCalibration"));
        };
        let message = message?;
        // Retain the source assignment order if a later cached field is unreadable.
        seed.rpy = values(message.get_rpy_calib()?);
        seed.valid_blocks = message.get_valid_blocks();
        seed.wide = values(message.get_wide_from_device_euler()?);
        seed.height = values(message.get_height()?);
        Ok(())
    })();
    let mut error = result.err();
    if seed.rpy.len() != 3 || !seed.rpy.iter().all(|value| value.is_finite()) {
        // The blocks count frames of these angles. Kept, they would call a
        // camera calibrated whose angles are all 0 or not three.
        seed.rpy = Seed::default().rpy;
        seed.valid_blocks = 0;
        error.get_or_insert(Error::Contract("saved angles are not three numbers"));
    }
    (seed, error)
}

fn identity(bytes: &[u8]) -> Result<(String, String), Error> {
    let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
    let cp = reader.get_root::<car_params::Reader<'_>>()?;
    let text = |value: capnp::text::Reader<'_>| {
        value
            .to_str()
            .map(str::to_owned)
            .map_err(|_| Error::Contract("CarParams text utf8"))
    };
    Ok((text(cp.get_car_fingerprint()?)?, text(cp.get_brand()?)?))
}

/// commaai #39171/#39172: a different car invalidates the saved mount calibration,
/// except when either route ran on the mock fingerprint.
pub fn car_changed(current: &[u8], previous: &[u8]) -> Result<bool, Error> {
    let (fingerprint, brand) = identity(current)?;
    let (last_fingerprint, last_brand) = identity(previous)?;
    Ok(last_fingerprint != fingerprint && brand != "mock" && last_brand != "mock")
}

pub fn not_car(bytes: &[u8]) -> Result<bool, Error> {
    let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
    Ok(reader.get_root::<car_params::Reader<'_>>()?.get_not_car())
}

fn fill(mut list: capnp::primitive_list::Builder<'_, f32>, values: &[f64]) {
    for (index, value) in (0..list.len()).zip(values) {
        // Cereal's Float32 assignment rounds f64 and preserves NaN/infinity, including overflow.
        list.set(index, *value as f32);
    }
}

pub fn encode(calibrator: &Calibrator, timestamp: u64, valid: bool) -> Result<Vec<u8>, Error> {
    let mut builder = Builder::new_default();
    let mut event = builder.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(timestamp);
    event.set_valid(valid);
    let mut message = event.init_live_calibration();
    let rpy = if calibrator.not_car {
        vec![0.0; 3]
    } else {
        calibrator.smooth_rpy()?
    };
    let blocks = if calibrator.not_car {
        5
    } else {
        i32::from(calibrator.valid_blocks)
    };
    let percent = if calibrator.not_car {
        100
    } else {
        let block_size = i32::from(BLOCK_SIZE);
        let total_blocks = 1 + i32::from(INPUTS_NEEDED);
        let numerator = (i32::from(calibrator.seeded) + i32::from(calibrator.valid_blocks))
            * block_size
            + i32::from(calibrator.idx);
        (100 * numerator / (total_blocks * block_size)).min(100)
    };
    let status = if calibrator.not_car {
        Status::Calibrated
    } else {
        calibrator.status
    };
    message.set_valid_blocks(blocks);
    message.set_cal_perc(
        i8::try_from(percent)
            .map_err(|_| Error::Contract("calibration percentage out of range"))?,
    );
    message.set_cal_status(match status {
        Status::Uncalibrated => live_calibration_data::Status::Uncalibrated,
        Status::Calibrated => live_calibration_data::Status::Calibrated,
        Status::Invalid => live_calibration_data::Status::Invalid,
        Status::Recalibrating => live_calibration_data::Status::Recalibrating,
    });
    let rpy_len = u32::try_from(rpy.len()).map_err(|_| Error::Contract("saved RPY too large"))?;
    fill(message.reborrow().init_rpy_calib(rpy_len), &rpy);
    let spread_len =
        u32::try_from(calibrator.spread.len()).map_err(|_| Error::Contract("spread too large"))?;
    fill(
        message.reborrow().init_rpy_calib_spread(spread_len),
        &calibrator.spread,
    );
    fill(
        message.reborrow().init_wide_from_device_euler(3),
        &calibrator.wide,
    );
    fill(message.init_height(1), &[calibrator.height]);
    Ok(serialize::write_message_to_words(&builder))
}

#[cfg(test)]
mod car_change_tests {
    use super::*;

    fn car(fingerprint: &str, brand: &str) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_car_fingerprint(fingerprint);
        cp.set_brand(brand);
        serialize::write_message_to_words(&message)
    }

    #[test]
    fn different_fingerprint_resets_calibration() {
        let sonata = car("HYUNDAI_SONATA_2024", "hyundai");
        let tucson = car("HYUNDAI_TUCSON_4TH_GEN", "hyundai");
        assert!(car_changed(&sonata, &tucson).unwrap());
        assert!(!car_changed(&sonata, &sonata).unwrap());
    }

    #[test]
    fn mock_fingerprint_keeps_calibration() {
        let sonata = car("HYUNDAI_SONATA_2024", "hyundai");
        let mock = car("MOCK", "mock");
        assert!(!car_changed(&sonata, &mock).unwrap());
        assert!(!car_changed(&mock, &sonata).unwrap());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Limits, Status};

    #[test]
    fn blocks_of_angles_that_are_not_usable_do_not_count() {
        for (rpy, usable) in [
            (vec![0., 0.03125, -0.015625], true),
            (vec![0., f64::NAN, 0.], false),
            (vec![0., 0., f64::INFINITY], false),
            (vec![], false),
            (vec![0., 0.], false),
        ] {
            let mut builder = Builder::new_default();
            let mut message = builder
                .init_root::<event::Builder<'_>>()
                .init_live_calibration();
            message.set_valid_blocks(20);
            fill(message.reborrow().init_rpy_calib(rpy.len() as u32), &rpy);
            fill(
                message.reborrow().init_wide_from_device_euler(3),
                &[0., 0.25, 0.],
            );
            fill(message.init_height(1), &[1.25]);
            let (seed, error) = saved(&serialize::write_message_to_words(&builder));
            assert_eq!(error.is_none(), usable, "{rpy:?}");
            let calibrator = Calibrator::new(Limits::standard(), seed).unwrap();
            assert_eq!(calibrator.status == Status::Calibrated, usable, "{rpy:?}");
            assert_eq!(calibrator.rpy, if usable { rpy } else { vec![0.; 3] });
            assert_eq!((calibrator.wide[1], calibrator.height), (0.25, 1.25));
        }
    }
}
