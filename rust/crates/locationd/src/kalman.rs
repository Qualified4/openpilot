use crate::{bridge::ffi, model, types::diagonal, Error};

pub struct PoseKalman {
    inner: cxx::UniquePtr<ffi::Filter>,
}
impl PoseKalman {
    pub fn new() -> Result<Self, Error> {
        Ok(Self {
            inner: ffi::new_filter(
                &model::INITIAL_X,
                &diagonal::<18, 324>(model::INITIAL_P),
                &diagonal::<18, 324>(model::PROCESS_NOISE),
            )?,
        })
    }
    pub fn snapshot(&self) -> Result<ffi::Snapshot, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .snapshot())
    }
    pub fn filter_time(&self) -> Result<f64, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .filter_time())
    }
    pub fn gyro_bias_z(&self) -> Result<f64, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .gyro_bias_z())
    }
    pub fn reset(&mut self, time: Option<f64>, x: &[f64], covariance: &[f64]) -> Result<(), Error> {
        Ok(self
            .inner
            .pin_mut()
            .reset(x, covariance, time.unwrap_or(f64::NAN))?)
    }
    pub fn reset_default(&mut self, time: Option<f64>) -> Result<(), Error> {
        self.reset(
            time,
            &model::INITIAL_X,
            &diagonal::<18, 324>(model::INITIAL_P),
        )
    }
    pub fn observe(
        &mut self,
        time: f64,
        kind: i32,
        values: [f64; 3],
        noise: Option<[f64; 3]>,
    ) -> Result<ffi::Estimate, Error> {
        let noise = match noise {
            Some(noise) => noise,
            None => match kind {
                4 => model::NOISE_4,
                10 => model::NOISE_10,
                13 => model::NOISE_13,
                14 => model::NOISE_14,
                _ => return Err(Error::Contract("observation kind")),
            },
        };
        Ok(self
            .inner
            .pin_mut()
            .observe(time, kind, &values, &diagonal::<3, 9>(noise))?)
    }
    #[allow(clippy::too_many_arguments)]
    pub fn observe_pair(
        &mut self,
        time: f64,
        kind1: i32,
        values1: [f64; 3],
        noise1: [f64; 3],
        kind2: i32,
        values2: [f64; 3],
        noise2: [f64; 3],
    ) -> Result<ffi::PairEstimate, Error> {
        Ok(self.inner.pin_mut().observe_pair(
            time,
            kind1,
            &values1,
            &diagonal::<3, 9>(noise1),
            kind2,
            &values2,
            &diagonal::<3, 9>(noise2),
        )?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROT: [f64; 3] = [0.04, -0.01, 0.002];
    const ROT_NOISE: [f64; 3] = [0.02, 0.01, 0.04];
    const TRANS: [f64; 3] = [17.2, 0.2, -0.1];
    const TRANS_NOISE: [f64; 3] = [0.11, 0.06, 0.07];

    fn bits(slice: &[f64]) -> Vec<u64> {
        slice.iter().map(|v| v.to_bits()).collect()
    }

    fn assert_state_identical(reference: &PoseKalman, paired: &PoseKalman) {
        let a = reference.snapshot().unwrap();
        let b = paired.snapshot().unwrap();
        assert_eq!(a.time.to_bits(), b.time.to_bits());
        assert_eq!(bits(&a.x), bits(&b.x));
        assert_eq!(bits(&a.covariance), bits(&b.covariance));
    }

    fn sensor(reference: &mut PoseKalman, paired: &mut PoseKalman, time: f64) {
        let gyro = [0.02, -0.03, 0.04];
        reference.observe(time, 4, gyro, None).unwrap();
        paired.observe(time, 4, gyro, None).unwrap();
    }

    fn compare_camera(
        reference: &mut PoseKalman,
        paired: &mut PoseKalman,
        time: f64,
        accepted: bool,
    ) {
        let first = reference
            .observe(time, 14, ROT, Some(ROT_NOISE))
            .unwrap();
        let second = reference
            .observe(time, 13, TRANS, Some(TRANS_NOISE))
            .unwrap();
        let actual = paired
            .observe_pair(time, 14, ROT, ROT_NOISE, 13, TRANS, TRANS_NOISE)
            .unwrap();
        assert_eq!(first.observed, accepted);
        assert_eq!(second.observed, accepted);
        assert_eq!(actual.observed, accepted);
        if accepted {
            assert_eq!(bits(&actual.x), bits(&second.x));
            assert_eq!(bits(&actual.covariance), bits(&second.covariance));
            assert_eq!(bits(&actual.first_residual), bits(&first.residual));
            assert_eq!(bits(&actual.second_residual), bits(&second.residual));
        }
        assert_state_identical(reference, paired);
    }

    #[test]
    fn pair_initial_same_time_and_forward_is_bit_identical() {
        let mut reference = PoseKalman::new().unwrap();
        let mut paired = PoseKalman::new().unwrap();
        for time in [1., 1., 1.1] {
            compare_camera(&mut reference, &mut paired, time, true);
        }
    }

    #[test]
    fn pair_rewind_and_replay_is_bit_identical() {
        let mut reference = PoseKalman::new().unwrap();
        let mut paired = PoseKalman::new().unwrap();
        for i in 0..121 {
            sensor(&mut reference, &mut paired, 1. + 0.005 * f64::from(i));
        }
        for time in [1.45, 1.45, 1.25, 1.52, 1.61] {
            compare_camera(&mut reference, &mut paired, time, true);
        }
        sensor(&mut reference, &mut paired, 1.62);
        assert_state_identical(&reference, &paired);
    }

    #[test]
    fn pair_respects_history_and_rewind_time_limits() {
        let mut reference = PoseKalman::new().unwrap();
        let mut paired = PoseKalman::new().unwrap();
        for i in 0..601 {
            sensor(&mut reference, &mut paired, f64::from(i) * 0.001);
        }
        compare_camera(&mut reference, &mut paired, 0.04, false);
        compare_camera(&mut reference, &mut paired, 0.09, true);
        sensor(&mut reference, &mut paired, 1.5);
        compare_camera(&mut reference, &mut paired, 0.6, false);
        compare_camera(&mut reference, &mut paired, 0.7, true);
    }

    #[test]
    fn pair_reset_drops_history() {
        let mut reference = PoseKalman::new().unwrap();
        let mut paired = PoseKalman::new().unwrap();
        compare_camera(&mut reference, &mut paired, 1., true);
        reference.reset_default(Some(2.)).unwrap();
        paired.reset_default(Some(2.)).unwrap();
        compare_camera(&mut reference, &mut paired, 1.95, false);
        compare_camera(&mut reference, &mut paired, 2., true);
    }

    #[test]
    fn pair_bad_shape_does_not_update_filter() {
        let mut reference = PoseKalman::new().unwrap();
        let mut paired = PoseKalman::new().unwrap();
        compare_camera(&mut reference, &mut paired, 1., true);
        let err = paired.inner.pin_mut().observe_pair(
            0.95,
            14,
            &ROT,
            &diagonal::<3, 9>(ROT_NOISE),
            13,
            &TRANS,
            &[1., 0., 0., 1.],
        );
        assert!(err.is_err());
        assert_state_identical(&reference, &paired);
    }
}

#[test]
fn gyro_bias_prior_survives_default_reset() {
    let mut filter = PoseKalman::new().unwrap();
    for time in [None, Some(1.)] {
        if time.is_some() {
            filter.reset_default(time).unwrap();
        }
        let p = filter.snapshot().unwrap().covariance;
        for axis in 0..3 {
            assert_eq!(p[(axis + 6) * 19], 1.);
            assert!((p[(axis + 9) * 19] - 0.01).abs() < 1e-12);
        }
    }
}
