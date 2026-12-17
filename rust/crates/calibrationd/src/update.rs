use crate::{
    orientation,
    types::{BLOCK_SIZE, INPUTS_NEEDED, INPUTS_WANTED, MIN_SPEED},
    Calibrator, Error, Odometry, Update,
};

impl Calibrator {
    pub fn update(&mut self, input: &Odometry) -> Result<Update, Error> {
        self.old_weight = (self.old_weight - 0.1).max(0.0);
        let x = *input
            .trans
            .first()
            .ok_or(Error::Contract("translation x missing"))?;
        let straight_fast = self.v_ego > MIN_SPEED
            && x > MIN_SPEED
            && input
                .rot
                .get(2)
                .ok_or(Error::Contract("rotation z missing"))?
                .abs()
                < 2.0_f64.to_radians();
        let certain_rpy = input
            .trans_std
            .get(1)
            .ok_or(Error::Contract("translation deviation y missing"))?
            .atan2(x)
            < 0.25_f64.to_radians();
        let certain_height = input.road_std.len() != 3 || input.road_std[2] < (-3.5_f64).exp();
        if !(straight_fast && (certain_rpy && certain_height || self.valid_blocks < INPUTS_NEEDED))
        {
            return Ok(Update {
                rpy: None,
                persist: false,
            });
        }
        let observed = [
            0.0,
            -input
                .trans
                .get(2)
                .ok_or(Error::Contract("translation z missing"))?
                .atan2(x),
            input
                .trans
                .get(1)
                .ok_or(Error::Contract("translation y missing"))?
                .atan2(x),
        ];
        let smooth: [f64; 3] = self
            .smooth_rpy()?
            .try_into()
            .map_err(|_| Error::Contract("RPY must contain three angles"))?;
        let rpy = self.limits.clip(orientation::compose(smooth, observed));
        let wide: [f64; 3] = input.wide.as_slice().try_into().unwrap_or([0.0; 3]);
        let height = if input.road.len() == 3 {
            input.road[2]
        } else {
            1.22
        };
        let index = usize::from(self.block_idx);
        let previous = f64::from(self.idx);
        let incoming = f64::from(BLOCK_SIZE - self.idx);
        for axis in 0..3 {
            self.rpys[index][axis] =
                (previous * self.rpys[index][axis] + incoming * rpy[axis]) / f64::from(BLOCK_SIZE);
            self.wides[index][axis] = (previous * self.wides[index][axis] + incoming * wide[axis])
                / f64::from(BLOCK_SIZE);
        }
        self.heights[index] =
            (previous * self.heights[index] + incoming * height) / f64::from(BLOCK_SIZE);
        self.idx = (self.idx + 1) % BLOCK_SIZE;
        if self.idx == 0 && !self.seeded {
            // commaai #39170: first block's RPY can be many degrees off on steep windshields;
            // only seed the warp without counting it so completion cannot trigger recalibration.
            self.seeded = true;
            self.rpy = self.rpys[0].clone();
        } else if self.idx == 0 {
            self.block_idx += 1;
            self.valid_blocks = self.block_idx.max(self.valid_blocks);
            self.block_idx %= INPUTS_WANTED;
        }
        self.update_status()?;
        Ok(Update {
            rpy: Some(rpy),
            persist: self.idx == 0 && self.block_idx % 10 == 5,
        })
    }
}

#[cfg(test)]
mod warp_seed_tests {
    use crate::{
        types::{BLOCK_SIZE, INPUTS_NEEDED, INPUTS_WANTED},
        wire, Calibrator, Limits, Odometry, Seed, Status,
    };
    use capnp::{message::ReaderOptions, serialize};
    use openpilot_cereal::log_capnp::event;
    use std::io::Cursor;

    fn odometry_for_rpy(target_rpy: [f64; 3]) -> Odometry {
        // observed = [0, -atan2(trans_z, x), atan2(trans_y, x)]
        let x = 20.0;
        let trans_y = x * target_rpy[2].tan();
        let trans_z = -x * target_rpy[1].tan();
        Odometry {
            trans: vec![x, trans_y, trans_z],
            rot: vec![0.0, 0.0, 0.0],
            trans_std: vec![0.01, 0.01, 0.01],
            wide: vec![0.0, 0.0, 0.0],
            road: vec![0.0, 0.0, 1.22],
            road_std: vec![0.01, 0.01, 0.01],
        }
    }

    fn feed(calibrator: &mut Calibrator, relative_rpy: [f64; 3], count: usize) {
        let sample = odometry_for_rpy(relative_rpy);
        for _ in 0..count {
            calibrator.v_ego = 20.0;
            calibrator.update(&sample).unwrap();
        }
    }

    fn cal_perc(calibrator: &Calibrator) -> i8 {
        let bytes = wire::encode(calibrator, 1, true).unwrap();
        let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new()).unwrap();
        let event = reader.get_root::<event::Reader<'_>>().unwrap();
        let event::LiveCalibration(msg) = event.which().unwrap() else {
            panic!("expected liveCalibration");
        };
        msg.unwrap().get_cal_perc()
    }

    #[test]
    fn first_block_only_seeds_warp_and_prevents_false_recalibration() {
        let mut c = Calibrator::new(Limits::standard(), Seed::default()).unwrap();
        assert!(!c.seeded);
        assert_eq!(c.valid_blocks, 0);
        assert_eq!(cal_perc(&c), 0);

        // Block 0: steep initial offset (>4 deg pitch spread limit) only seeds the warp.
        let steep_pitch = 5.0_f64.to_radians();
        feed(&mut c, [0.0, steep_pitch, 0.0], usize::from(BLOCK_SIZE));
        assert!(c.seeded);
        assert_eq!(c.valid_blocks, 0);
        assert_eq!(c.status, Status::Uncalibrated);
        assert_eq!(cal_perc(&c), 16);
        assert!((c.rpy[1] - steep_pitch).abs() < 1e-2);

        // Next INPUTS_NEEDED blocks observe zero residual relative to the seeded warp:
        // calibration completes cleanly without triggering recalibration.
        feed(
            &mut c,
            [0.0, 0.0, 0.0],
            usize::from(BLOCK_SIZE) * usize::from(INPUTS_NEEDED),
        );
        assert_eq!(c.valid_blocks, INPUTS_NEEDED);
        assert_eq!(c.status, Status::Calibrated);
        assert_eq!(cal_perc(&c), 100);
        assert!((c.rpy[1] - steep_pitch).abs() < 1e-2);
    }

    #[test]
    fn full_history_requires_inputs_wanted_plus_one_seed_block() {
        let mut c = Calibrator::new(Limits::standard(), Seed::default()).unwrap();
        feed(
            &mut c,
            [0.0, 0.0, 0.0],
            usize::from(BLOCK_SIZE) * (usize::from(INPUTS_WANTED) + 1),
        );
        assert!(c.seeded);
        assert_eq!(c.valid_blocks, INPUTS_WANTED);
        assert_eq!(c.status, Status::Calibrated);
        assert_eq!(cal_perc(&c), 100);
    }

    #[test]
    fn saved_calibration_starts_seeded_and_recalibration_resets_valid_blocks_to_zero() {
        let saved = Calibrator::new(
            Limits::standard(),
            Seed {
                valid_blocks: 3,
                ..Seed::default()
            },
        )
        .unwrap();
        assert!(saved.seeded);
        assert_eq!(cal_perc(&saved), 66);

        // Calibrate fresh, then inject >4 deg pitch jump to trigger auto-reset.
        let mut c = Calibrator::new(Limits::standard(), Seed::default()).unwrap();
        feed(
            &mut c,
            [0.0, 0.0, 0.0],
            usize::from(BLOCK_SIZE) * (usize::from(INPUTS_NEEDED) + 1),
        );
        assert_eq!(c.status, Status::Calibrated);

        let jump = 4.0_f64.to_radians() * 1.1;
        feed(&mut c, [0.0, jump, 0.0], usize::from(BLOCK_SIZE));
        assert!(c.seeded);
        assert_eq!(c.valid_blocks, 0);
        assert_eq!(c.status, Status::Recalibrating);
        assert_eq!(cal_perc(&c), 16);

        // Recalibration needs INPUTS_NEEDED blocks (seeded stays true).
        feed(
            &mut c,
            [0.0, 0.0, 0.0],
            usize::from(BLOCK_SIZE) * usize::from(INPUTS_NEEDED),
        );
        assert_eq!(c.valid_blocks, INPUTS_NEEDED);
        assert_eq!(c.status, Status::Calibrated);
        assert_eq!(cal_perc(&c), 100);
    }
}
