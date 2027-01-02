//! Autospeed candidates and the transient between longitudinal planners.
use crate::{model::Model, radar::Radar, types::Personality, Error};
use openpilot_control_policy::math::interp;

#[derive(Clone, Copy)]
pub(crate) struct Profile {
    pub follow: f64,
    pub jerk: f64,
    bias: f64,
    gain: f64,
}

impl From<Personality> for Profile {
    fn from(value: Personality) -> Self {
        let (follow, jerk, bias, gain) = match value {
            Personality::Aggressive => (1.25, 0.5, 0.30, 0.20),
            Personality::Standard => (1.45, 1., 0.15, 0.10),
            Personality::Relaxed | Personality::MoreRelaxed => (1.45, 1., 0., 0.),
        };
        Self {
            follow,
            jerk,
            bias,
            gain,
        }
    }
}

#[derive(Default)]
pub(crate) struct State {
    pub cruise: f64,
    pub follow: f64,
    pub stop: f64,
    pub active: bool,
    ahead: Option<f64>,
    bias: f64,
    curve: f64,
}

pub(crate) fn imminent(radar: &Radar, speed: f64) -> bool {
    [&radar.lead_one, &radar.lead_two]
        .iter()
        .any(|l| l.status && speed > l.v_lead && l.d_rel <= 2. * (speed - l.v_lead))
}

fn approach(current: f64, goal: f64, step: f64) -> f64 {
    goal.clamp(current - step, current + step)
}

impl State {
    pub fn start(
        &mut self,
        acceleration: f64,
        speed: f64,
        radar: &Radar,
        profile: Profile,
        reset: bool,
    ) {
        *self = Self {
            cruise: acceleration,
            follow: profile.follow,
            stop: 6.,
            active: !reset,
            ..Self::default()
        };
        // Only inherit spacing for a tracked, nearly steady lead. Never shrink the
        // stopping envelope for a cut-in or a slower, braking obstacle.
        if !reset && speed > 0.3 {
            if let Some(lead) = [&radar.lead_one, &radar.lead_two]
                .into_iter()
                .filter(|l| l.status)
                .min_by(|a, b| a.d_rel.total_cmp(&b.d_rel))
                .filter(|l| (speed - l.v_lead).abs() < 1. && l.a_lead_k > -1.)
            {
                self.stop = (lead.d_rel - speed * profile.follow).clamp(3.5, 6.);
                self.follow = ((lead.d_rel - self.stop) / speed).clamp(0.8, 3.);
            }
        }
    }

    pub fn advance(&mut self, profile: Profile, dt: f64) {
        self.follow = approach(self.follow, profile.follow, 0.3 * dt);
        self.stop = approach(self.stop, 6., dt);
    }

    pub fn limit(&mut self, raw: f64, previous: f64, dt: f64, danger: bool, reset: bool) -> f64 {
        if reset || !self.active {
            self.active = false;
            return raw;
        }
        let output = raw.clamp(
            if danger { -3.5 } else { previous - 3. * dt },
            previous + 1.5 * dt,
        );
        self.active = !danger && (raw - output).abs() >= 0.02;
        output
    }

    pub fn model_accel(
        &mut self,
        model: &Model,
        speed: f64,
        roll: f64,
        p: Profile,
        dt: f64,
    ) -> f64 {
        let turning = model
            .position
            .t
            .iter()
            .zip(&model.velocity.x)
            .zip(&model.orientation_rate.z)
            .any(|((&t, &v), &yaw)| t < 6. && (v * yaw - 9.81 * roll).abs() >= 2.8);
        self.curve = approach(self.curve, if turning { -0.5 } else { 0. }, 0.5 * dt);
        let ahead = model
            .position
            .x
            .last()
            .zip(model.position.t.last())
            .filter(|(_, t)| **t > 0.)
            .map(|(x, t)| x / t - speed.max(1.))
            .filter(|v| v.is_finite())
            .unwrap_or(-0.5);
        let filtered = self.ahead.get_or_insert(ahead);
        *filtered += dt / (0.3 + dt) * (ahead - *filtered);
        let gate = if self.curve == 0. {
            ((*filtered + 0.5) / 1.5).clamp(0., 1.)
        } else {
            0.
        };
        let goal = p.bias * gate;
        self.bias = self.bias.min(goal);
        self.bias += dt / (1. + dt) * (goal - self.bias);
        let a = model.action.desired_acceleration + self.curve;
        if a < 0. {
            a
        } else {
            // Fade in the stored bias over 0..0.3 m/s² with zero slope
            // at both ends so small sign changes cannot switch it all on.
            let x = (a / 0.3).min(1.);
            let fade = x * x * (3. - 2. * x);
            a + gate * p.gain * a + self.bias * fade
        }
    }
}

pub(crate) fn cruise_accel(
    set: f64,
    speed: f64,
    cruise: f64,
    previous: f64,
    dt: f64,
    floor: f64,
) -> Result<f64, Error> {
    let step = dt * interp(speed, &[0., 10., 25., 40.], &[1.6, 1.2, 0.8, 0.6])?;
    Ok((set - speed)
        .clamp(floor, 2.)
        .clamp(cruise.min(previous) - step, cruise + step))
}

pub(crate) fn plan_accel(speeds: &[f64; 17], initial: f64, action: f64) -> Result<f64, Error> {
    // Below 300 ms the linear interpolation factor cancels the action delay.
    let t = action.max(0.3);
    Ok(
        2. * (interp(t, &openpilot_control_policy::drive::TIMES[..17], speeds)? - speeds[0]) / t
            - initial,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upstream_candidates() -> Result<(), Error> {
        for (level, follow, jerk, bias, gain) in [
            (0, 1.25, 0.5, 0.3, 0.2),
            (1, 1.45, 1., 0.15, 0.1),
            (2, 1.45, 1., 0., 0.),
            (3, 1.45, 1., 0., 0.),
        ] {
            let profile = Profile::from(Personality::try_from(level)?);
            assert_eq!(
                (profile.follow, profile.jerk, profile.bias, profile.gain),
                (follow, jerk, bias, gain)
            );
            let mut state = State::default();
            let mut m = Model::default();
            m.position.t = vec![0., 10.];
            m.position.x = vec![0., 120.];
            m.velocity.x = vec![10.; 2];
            m.action.desired_acceleration = 1.;
            assert!(
                (state.model_accel(&m, 10., 0., profile, 0.05) - (1. + gain + bias / 21.)).abs()
                    < 1e-10
            );
            m.action.desired_acceleration = -1.;
            assert_eq!(state.model_accel(&m, 10., 0., profile, 0.05), -1.);
            m.orientation_rate.z = vec![0.3, 0.];
            assert_eq!(state.model_accel(&m, 10., 0., profile, 0.05), -1.025);
            assert_eq!(state.model_accel(&m, 10., 0.1, profile, 0.05), -1.);
        }
        assert!(
            (cruise_accel(10., 17., 0.4, 0.2, 0.05, -0.5)? - 0.14933333333333335).abs() < 1e-12
        );
        let speeds = std::array::from_fn(|i| 10. + 0.4 * openpilot_control_policy::drive::TIMES[i]);
        assert!((plan_accel(&speeds, 0.2, 0.2)? - 0.6).abs() < 1e-10);
        assert_eq!(cruise_accel(0., 20., -1.2, -1.2, 0.05, -1.2)?, -1.2);
        Ok(())
    }

    #[test]
    fn handover_does_not_expire_after_one_second() {
        let mut s = State {
            active: true,
            ..State::default()
        };
        assert_eq!(s.limit(-1., 0.5, 0.05, false, false), 0.35);
        assert_eq!(s.limit(0.8, -1., 0.05, false, false), -0.925);
        let mut a = 1.;
        for _ in 0..21 {
            let next = s.limit(-3.5, a, 0.05, false, false);
            assert!((next - a).abs() <= 0.150001);
            a = next;
        }
        assert!(s.active);
        assert_eq!(s.limit(-3.5, a, 0.05, true, false), -3.5);
        assert!(!s.active);
    }
}
