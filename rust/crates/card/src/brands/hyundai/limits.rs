use super::{flags as f, Error};
use openpilot_control_policy::math::{clip, interp};

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct TorqueLimits {
    pub max: f64,
    pub delta_up: f64,
    pub delta_down: f64,
    pub allowance: f64,
    pub multiplier: f64,
    pub threshold: f64,
}

impl TorqueLimits {
    pub fn new(candidate: &str, flags: u32) -> Self {
        if flags & f::CANFD != 0 {
            return Self {
                max: 270.,
                delta_up: 2.,
                delta_down: 3.,
                allowance: 250.,
                multiplier: 2.,
                threshold: 250.,
            };
        }
        let small = matches!(
            candidate,
            "GENESIS_G80"
                | "HYUNDAI_ELANTRA"
                | "HYUNDAI_ELANTRA_GT_I30"
                | "HYUNDAI_IONIQ"
                | "HYUNDAI_IONIQ_EV_LTD"
                | "HYUNDAI_SANTA_FE_PHEV_2022"
                | "HYUNDAI_SONATA_LF"
                | "KIA_FORTE"
                | "KIA_NIRO_PHEV"
                | "KIA_OPTIMA_H"
                | "KIA_OPTIMA_H_G4_FL"
                | "KIA_SORENTO"
        );
        let alt = !small && flags & f::ALT_LIMITS != 0;
        Self {
            max: if small {
                255.
            } else if alt {
                384.
            } else {
                409.
            },
            delta_up: if alt { 2. } else { 3. },
            delta_down: if alt { 3. } else { 7. },
            allowance: 50.,
            multiplier: 2.,
            threshold: 150.,
        }
    }

    pub fn driver_limit(&self, command: f64, previous: f64, driver: f64) -> f64 {
        let driver_max = self.max + (self.allowance + driver) * self.multiplier;
        let driver_min = -self.max + (-self.allowance + driver) * self.multiplier;
        let command = clip(
            command,
            (-self.max).max(driver_min).min(0.),
            self.max.min(driver_max).max(0.),
        );
        let command = if previous > 0. {
            clip(
                command,
                (previous - self.delta_down).max(-self.delta_up),
                previous + self.delta_up,
            )
        } else {
            clip(
                command,
                previous - self.delta_up,
                (previous + self.delta_down).min(self.delta_up),
            )
        };
        command.round_ties_even()
    }
}

pub fn fault_avoidance(condition: bool, request: bool, count: &mut i32, max_frames: i32) -> bool {
    *count = if request && condition { *count + 1 } else { 0 };
    let result = request && *count <= max_frames;
    if *count >= max_frames + 2 {
        *count = 0;
    }
    result
}

const CANFD_COMFORT_JERK_LOWER_GAIN: f64 = 2.0;
const CANFD_COMFORT_JERK_LOWER_MAX: f64 = 2.4;
const CANFD_HAZARD_ACCEL_THRESH: f64 = -2.5;
const CANFD_HAZARD_LEAD_ACCEL_THRESH: f64 = -2.5;
const CANFD_HAZARD_CLOSE_LEAD_ACCEL_THRESH: f64 = -1.8;
const CANFD_HAZARD_EGO_DECEL: f64 = 4.0;
const CANFD_HAZARD_LEAD_DECEL: f64 = 4.25;
const CANFD_HAZARD_REACTION: f64 = 0.6;
const CANFD_HAZARD_STOP_DIST: f64 = 3.5;
const CANFD_HAZARD_TTC_MAX: f64 = 3.5;
const CANFD_HAZARD_DEEP_DMIN_RATIO: f64 = 0.60;
const CANFD_HAZARD_STOPPED_LEAD_V: f64 = 1.0;

pub fn is_canfd_hazard_braking(
    accel: f64,
    v_ego: f64,
    lead_one: Option<&super::lead::Lead>,
    fcw: bool,
) -> bool {
    if fcw || accel <= CANFD_HAZARD_ACCEL_THRESH {
        return true;
    }
    let Some(lead) = lead_one.filter(|l| l.status) else {
        return false;
    };
    if !(lead.d_rel.is_finite() && lead.v_lead.is_finite()) {
        return false;
    }
    if lead.a_lead_k.is_finite() && lead.a_lead_k < CANFD_HAZARD_LEAD_ACCEL_THRESH {
        return true;
    }
    let v_e = if v_ego.is_finite() {
        v_ego.max(0.0)
    } else {
        0.0
    };
    let v_l = lead.v_lead.max(0.0);
    let d_min = CANFD_HAZARD_REACTION * v_e + (v_e * v_e) / (2.0 * CANFD_HAZARD_EGO_DECEL)
        - (v_l * v_l) / (2.0 * CANFD_HAZARD_LEAD_DECEL)
        + CANFD_HAZARD_STOP_DIST;
    if lead.d_rel <= d_min {
        let ttc = if lead.v_rel.is_finite() && lead.v_rel < -0.5 {
            lead.d_rel / (-lead.v_rel)
        } else {
            f64::INFINITY
        };
        if v_l <= CANFD_HAZARD_STOPPED_LEAD_V
            || ttc <= CANFD_HAZARD_TTC_MAX
            || (lead.a_lead_k.is_finite() && lead.a_lead_k <= CANFD_HAZARD_CLOSE_LEAD_ACCEL_THRESH)
            || lead.d_rel <= CANFD_HAZARD_DEEP_DMIN_RATIO * d_min
        {
            return true;
        }
    }
    false
}

pub fn jerk_limits(
    accel: f64,
    jerk: f64,
    error: f64,
    direct_upper: Option<f64>,
    direct_lower: Option<f64>,
    hazard: bool,
) -> Result<[f64; 2], Error> {
    let up = clip(direct_upper.unwrap_or(jerk * 2.), 1., 5.);
    let mpc = if hazard || accel <= CANFD_HAZARD_ACCEL_THRESH {
        clip(-jerk * 4., 1., 5.)
    } else {
        clip(
            -jerk * CANFD_COMFORT_JERK_LOWER_GAIN,
            1.,
            CANFD_COMFORT_JERK_LOWER_MAX,
        )
    };
    let ratio = if jerk <= 0.1 {
        clip((error - 0.25) / 0.5, 0., 1.)
    } else {
        0.
    };
    let feedforward = interp(
        (-accel).max(0.),
        &[0., 0.8, 1.2, 1.5, 2., 2.5, 3.2],
        &[1.2, 1.2, 1.2, 1.7, 3., 3.3, 3.7],
    )?;
    let down = mpc
        .max(1. + ratio * (feedforward - 1.))
        .max(direct_lower.unwrap_or(1.));
    Ok([up, clip(down, 1., 5.)])
}

#[derive(Clone, Copy, serde::Deserialize)]
pub struct AngleInput {
    pub desired: f64,
    pub previous: f64,
    pub speed: f64,
    pub measured: f64,
    pub active: bool,
    pub wheelbase: f64,
    pub ratio: f64,
    pub max_angle: f64,
    pub y_std: Option<f64>,
}

pub fn angle_limit(i: AngleInput) -> Result<f64, Error> {
    let y_std = i.y_std.filter(|v| v.is_finite() && *v >= 0.).unwrap_or(0.1);
    let mut sw_rate = interp(y_std, &[0.1, 0.2, 0.4], &[2., 1.5, 0.8])?;
    let speed = i.speed.max(1.);
    let target_sw = clip(i.desired, -i.max_angle, i.max_angle);
    if i.speed < 40. / 3.6 {
        sw_rate = sw_rate.min(interp(
            i.speed,
            &[0., 15. / 3.6, 40. / 3.6],
            &[0.8, 1.1, 0.8],
        )?);
    }
    let target_rw = target_sw / i.ratio;
    let last_rw = i.previous / i.ratio;
    let rw_max = ((8.5 * i.wheelbase) / (speed * speed)).atan().to_degrees();
    let mut rw_step = ((4. * i.wheelbase) / (speed * speed * 1.2) * 0.01).to_degrees();
    if (target_sw - i.previous).abs() > 20. {
        sw_rate = sw_rate.min(1.);
    }
    if i.previous.abs() >= 85. && i.previous * (target_sw - i.previous) < 0. {
        sw_rate = sw_rate.max(1.5);
    }
    rw_step = rw_step.min(sw_rate / i.ratio);
    let command = clip(
        clip(target_rw, last_rw - rw_step, last_rw + rw_step),
        -rw_max,
        rw_max,
    );
    Ok(clip(
        (if i.active {
            command
        } else {
            i.measured / i.ratio
        }) * i.ratio,
        -i.max_angle,
        i.max_angle,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::lead::Lead;

    #[test]
    fn non_hazard_comfort_jerk_lower_is_bounded() {
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 35.0,
            y_rel: 0.0,
            v_rel: -1.0,
            v_lead: 19.0,
            a_lead_k: -0.5,
        };
        assert!(!is_canfd_hazard_braking(-1.0, 20.0, Some(&lead), false));
        let [_, jl] = jerk_limits(-1.0, -1.5, 0.0, None, None, false).unwrap();
        assert!((jl - 2.4).abs() < 1e-9, "expected comfort cap 2.4, got {jl}");
    }

    #[test]
    fn hazard_braking_preserves_full_authority_on_frame_zero() {
        // Case 1: sudden hard lead braking (a_lead_k < -2.5)
        let braking_lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 2,
            d_rel: 30.0,
            y_rel: 0.0,
            v_rel: -2.0,
            v_lead: 18.0,
            a_lead_k: -3.0,
        };
        assert!(is_canfd_hazard_braking(-1.2, 20.0, Some(&braking_lead), false));
        let [_, jl1] = jerk_limits(-1.2, -1.5, 0.0, None, None, true).unwrap();
        assert!((jl1 - 5.0).abs() < 1e-9, "expected full 5.0 authority, got {jl1}");

        // Case 2: close stopped lead (d_rel <= d_min, v_lead <= 1.0) + FCW
        let stopped_lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 3,
            d_rel: 10.0,
            y_rel: 0.0,
            v_rel: -10.0,
            v_lead: 0.0,
            a_lead_k: 0.0,
        };
        assert!(is_canfd_hazard_braking(-1.0, 10.0, Some(&stopped_lead), false));
        assert!(is_canfd_hazard_braking(-0.5, 10.0, None, true));
    }
}
