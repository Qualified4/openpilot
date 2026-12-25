use crate::Error;

pub fn clip(value: f64, low: f64, high: f64) -> f64 {
    if value.is_nan() {
        return value;
    }
    if low.is_nan() {
        return low;
    }
    if high.is_nan() || low > high {
        return high;
    }
    let value = if value < low { low } else { value };
    if value > high {
        high
    } else {
        value
    }
}
pub fn maximum(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}
pub fn minimum(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
pub fn sign(value: f64) -> f64 {
    if value.is_nan() {
        f64::NAN
    } else if value > 0. {
        1.
    } else if value < 0. {
        -1.
    } else {
        0.
    }
}
pub fn divide(numerator: f64, denominator: f64) -> Result<f64, Error> {
    if denominator == 0. {
        Err(Error::Contract("division by zero"))
    } else {
        Ok(numerator / denominator)
    }
}
pub fn interp(query: f64, x: &[f64], y: &[f64]) -> Result<f64, Error> {
    if x.is_empty() || x.len() != y.len() {
        return Err(Error::Contract("interpolation dimensions"));
    }
    if x.len() == 1 || query < x[0] {
        return Ok(y[0]);
    }
    if query >= x[x.len() - 1] {
        return Ok(y[y.len() - 1]);
    }
    if query.is_nan() {
        return Ok(f64::NAN);
    }
    let next = x.partition_point(|value| *value <= query);
    if next == 0 {
        return Ok(y[0]);
    }
    if next == x.len() {
        return Ok(y[y.len() - 1]);
    }
    let i = next - 1;
    if x[i] == query {
        return Ok(y[i]);
    }
    let slope = (y[next] - y[i]) / (x[next] - x[i]);
    let mut result = slope * (query - x[i]) + y[i];
    if result.is_nan() {
        result = slope * (query - x[next]) + y[next];
        if result.is_nan() && y[i] == y[next] {
            result = y[i];
        }
    }
    Ok(result)
}
pub fn smooth(value: f64, previous: f64, tau: f64) -> f64 {
    let alpha = if tau > 0. {
        1. - (-0.01 / tau).exp()
    } else {
        1.
    };
    alpha * value + (1. - alpha) * previous
}
/// Positive uphill gravity component used by the longitudinal brake envelope.
pub fn smoothstep(value: f64) -> f64 {
    let u = value.clamp(0., 1.);
    u * u * (3. - 2. * u)
}

/// Level-road braking (m/s^2) a stop ends with. plannerd rolls out at it, controlsd eases to it and
/// card holds it until StopReq, so the request does not step where one hands over to the next.
/// At -0.30 the car had dropped its brake lamp request by the end of 13 of 38 logged stops.
pub const STOP_ACCEL: f64 = -0.38;

/// Uphill share (m/s^2) from which braking that keeps the lamps on would stop the car short, so that
/// the plan's own stop applies. The nose dips while braking, so this is a road of nearly 4 degrees.
pub const STEEP: f64 = 0.66;

/// Uphill share a stop is judged by: smoothed, and kept from 3 m/s down so that one stop does not
/// change its mind.
#[derive(Clone, Copy, Debug, Default)]
pub struct StopHill(Option<f64>);

impl StopHill {
    pub fn update(&mut self, uphill: f64, speed: f64, dt: f64) -> f64 {
        let last = self.0.unwrap_or(uphill);
        let moves = speed > 3. || speed < 0.02;
        let next = last
            + if moves {
                (uphill - last) * (dt / 3.).min(1.)
            } else {
                0.
            };
        self.0 = Some(next);
        next
    }
}

pub fn uphill_gravity(pitch_rad: f64) -> f64 {
    let pull = 9.81 * pitch_rad.sin();
    if pull.is_finite() && pull > 0. {
        // A little over the slope's share, as the pitch is not exact and the lamps need theirs.
        (pull + pull.min(0.06)).min(0.80)
    } else {
        0.
    }
}
