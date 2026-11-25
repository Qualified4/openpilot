//! Limits shared by the opt-in HDA1 corner planner and its controlsd consumer.

pub const PARAM: &str = "LatCornerCenterBlend";
pub const PLAN_MAX_AGE: f64 = 0.2;

pub fn supported(brand: &str, flags: u32) -> bool {
    const CANFD: u32 = 1 << 13;
    const CAMERA_SCC: u32 = 1 << 3;
    const HDA2: u32 = 1;
    brand == "hyundai" && flags & (CANFD | CAMERA_SCC | HDA2) == (CANFD | CAMERA_SCC)
}

pub fn fresh(now_ns: u64, sample_ns: u64) -> bool {
    sample_ns != 0
        && now_ns
            .checked_sub(sample_ns)
            .is_some_and(|age| age <= 200_000_000)
}

pub fn ramp(previous: f64, target: f64, speed: f64, dt: f64) -> f64 {
    if !(previous.is_finite() && target.is_finite() && speed.is_finite()) {
        return 0.;
    }
    let speed2 = speed.max(8.).powi(2);
    let step = 0.5 / speed2 * dt;
    let limit = 0.3 / speed2;
    target
        .clamp(previous - step, previous + step)
        .clamp(-limit, limit)
}
