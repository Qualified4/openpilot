//! Lead following as one optimisation of the next ten seconds of acceleration.
//!
//! Every tick solves for the jerk sequence `u[0..40]` (0.25 s steps) that keeps
//! one ego curve acceptable against two forecasts of each lead at once: the
//! nominal one (the lead brakes about as long again as it already has) and the
//! worst credible one (it keeps braking, harder if it is still pressing). The
//! request is the first step of that curve, so it continues from the previous
//! request without a separate output shaper, and there is no switching between
//! layers. Cruise, curves, stop lines and ATC stay with the MPC; its request is
//! the upper limit of the curve.

pub mod curve;
pub mod landing;

use crate::lead::Lead;
use curve::{Matrix, Vector, N, STEP};
use landing::Landing;
use openpilot_control_policy::math::{
    interp, smoothstep, uphill_gravity, StopHill, STEEP, STOP_ACCEL,
};

/// Cost weights and lead beliefs. Prototype values from DESIGN-V2 §3.2, changed for
/// item 1186: stronger hard floor (`hard`, `hard_base`), landing weight, launch speed
/// matching only while slower than the lead, closing weight, smoother jerk, a gentle
/// launch, and room for a lead that cut in.
#[derive(Clone, Copy, Debug)]
pub struct Tuning {
    /// Actuator delay the curve starts after (s).
    pub delay: f64,
    /// Floor margin above the stop distance (m).
    pub pad: f64,
    /// Target margin above the stop distance (m).
    pub target_margin: f64,
    /// Ego speed below which both margins and (`hard_fade`) `hard_base` fade to the stop distance.
    pub margin_speed: f64,
    pub hard_fade: f64,
    /// How far that fade already follows the speed planned for later in the curve (0..1). At 0 the
    /// curve aims short of the stop distance, brakes early for it and then crawls the difference.
    pub plan_share: f64,
    /// Jerk weight and its share below 1 m/s.
    pub jerk: f64,
    pub jerk_low: f64,
    pub accel: f64,
    /// Brake weight below the lift-off deceleration `coast`.
    pub brake: f64,
    pub coast: f64,
    /// Added to `coast` while spare room is being closed: slow down later, not longer.
    pub coast_room: f64,
    /// Speed matching while closing / opening, and while slower than the lead near rest.
    pub closing: f64,
    pub opening: f64,
    pub launch: f64,
    /// Ego speed over which the launch weight fades back to `opening` (m/s).
    pub launch_fade: f64,
    /// Weak pull to the target gap.
    pub centre: f64,
    /// Room beyond the target gap is closed at a speed this deceleration can still take off
    /// (m/s^2), easing out over the last seconds: behind a stopped lead / a moving one.
    pub approach_decel: f64,
    /// Extra pull up to that speed, so the room is driven and not crawled.
    pub approach: f64,
    /// Lead speed above which this fades out (m/s): at speed the room is worth more.
    pub approach_lead: f64,
    pub approach_ease: f64,
    pub approach_ease_moving: f64,
    /// Floor on the nominal forecast: share of the following time near 8 and 20 m/s.
    pub floor: f64,
    pub floor_low: f64,
    pub floor_high: f64,
    /// Floor on the worst credible forecast: distance at standstill, share of lead speed.
    pub hard: f64,
    pub hard_base: f64,
    /// Share of the stop distance the floors still insist on at rest when stopping at the full
    /// distance would take more than `soft_stop` (m/s^2): the car then rolls in closer instead.
    /// Only for the last metres: from `near_speed` this fades out over 3 m/s.
    pub near_stop: f64,
    pub soft_stop: f64,
    pub near_speed: f64,
    pub hard_speed: f64,
    /// Time gap from which a lead counts as far off, and the width of that fade (s). Behind a far
    /// lead that brakes, spare room is still closed as far as its worst credible braking leaves it.
    pub far_from: f64,
    pub far_width: f64,
    /// While the room beyond the target gap is worth more than `spare_from` seconds (fully after
    /// `spare_width` more), a lead's braking may first be met gently: the curve counts on braking
    /// `spare_decel` (m/s^2) harder from `spare_wait` seconds on if it comes to that. Gone by
    /// `spare_closing` m/s faster than the lead, and as the lead brakes harder than `spare_firm`
    /// (m/s^2, fades over 1).
    pub spare_decel: f64,
    pub spare_wait: f64,
    /// What deep braking costs more meanwhile, as a multiple of `brake`.
    pub spare_brake: f64,
    pub spare_from: f64,
    pub spare_width: f64,
    pub spare_closing: f64,
    pub spare_firm: f64,
    /// Lead speed from which this fades in over 4 m/s: a slow lead is about to stop.
    pub spare_lead: f64,
    /// The hard floor never asks for more than the current gap less this much (m), but always
    /// for `hard_min` (m): a close cut-in is braked for at once.
    pub hard_room: f64,
    pub hard_min: f64,
    /// Extra floor weight where the lead is forecast to be (nearly) stopped: land, do not drift.
    pub landing: f64,
    /// A held stop is released once the lead is faster than twice this speed; less is enough
    /// the harder it pulls away, down to this speed at `release_accel`.
    pub release_speed: f64,
    pub release_accel_low: f64,
    pub release_accel: f64,
    pub limit: f64,
    pub min_accel: f64,
    pub max_jerk: f64,
    /// Upward jerk limit below 3 m/s, fading to `max_jerk` by 8 m/s: move off gently.
    pub launch_jerk: f64,
    /// The most the brake eases off by when it has to be gone before the car stops.
    pub release_jerk: f64,
    /// Jerk with which a held stop tightens to its brake request.
    pub hold_jerk: f64,
    /// Below this speed (m/s) the car rolls out at `roll_accel` once that uses up the room to the
    /// stop distance within `roll_room` (m). controlsd and card end a stop at the same rate.
    pub roll_speed: f64,
    pub roll_accel: f64,
    pub roll_room: f64,
    /// Braking that keeps the lamps on may stop the car this much short (m) of the stop distance,
    /// and is let go over the next `lamp_width`.
    pub lamp_room: f64,
    pub lamp_width: f64,
    /// The brakes' share (m/s^2) that lights the lamps.
    pub lamp_on: f64,
    pub lamp_time: f64,
    /// Below this share they go out.
    pub lamp_off: f64,
    /// Below this speed the car follows the landing curve, braking at `STOP_ACCEL` plus a gain times
    /// speed. The press waits until that gain (1/s) is `late_gain`; it goes up to `late_gain_max`,
    /// less below `late_ease` (m/s).
    pub late_speed: f64,
    pub late_gain: f64,
    pub late_gain_max: f64,
    pub late_ease: f64,
    pub late_jerk: f64,
    pub late_release: f64,
    /// The curve does not press harder than this (m/s^2) on level road; the plan may.
    pub late_accel: f64,
    /// Response time of the car (s), and what a press takes on top to build.
    pub late_delay: f64,
    pub late_build: f64,
    /// Distance (m) the car may use up beyond the stop distance before the curve deepens again, and
    /// before the plan may brake harder.
    pub late_slack: f64,
    pub late_miss: f64,
    /// The curve aims this much (m) past the stop distance, and more with the fourth power of the
    /// slope's share (m/s^2), which leaves it less to ease.
    pub late_aim: f64,
    pub late_aim_slope: f64,
    /// Time (s) over which a distance to a standing lead that grows is believed.
    pub left_time: f64,
    /// A distance that jumps away this much (m) for `left_step_time` (s) is another place to stop;
    /// one that jumps this much nearer lets the plan brake harder at once.
    pub left_step: f64,
    pub left_step_time: f64,
    /// So is the place of a lead that stood and has rolled on this much (m).
    pub left_roll: f64,
    /// Uphill share (m/s^2) from which lit lamps would stop the car short, and over which the
    /// landing curve fades out for the plan's own stop.
    pub steep_from: f64,
    pub steep_width: f64,
    /// Seconds before it stands from which a braking lead counts as standing.
    pub lead_ahead: f64,
    /// Below this speed a lit brake is eased along the curve.
    pub ease_speed: f64,
    /// Uphill it starts sooner: that much (m/s) more per m/s^2 of the slope's share.
    pub ease_speed_slope: f64,
    /// Share of the way to that release (0..1) over which a hold lets go of its brake.
    pub grip_from: f64,
    pub grip_width: f64,
    /// Lead acceleration below this magnitude is treated as noise.
    pub lead_dead_zone: f64,
    /// How long a speeding-up lead is believed (s), and how much longer when it is far off in time.
    pub lead_speedup: f64,
    pub lead_speedup_far: f64,
    /// Worst credible forecast length: base and growth with braking time.
    pub worst_base: f64,
    pub worst_growth: f64,
    pub nominal_growth: f64,
    /// How slowly the nominal forecast believes a far lead easing off its brake (s); harder braking
    /// counts at once. One that eases for a moment and brakes again is followed as one brake.
    pub ease_lag: f64,
    /// A brake still being pressed harder will get harder.
    pub jerk_trust: f64,
    pub jerk_dead: f64,
    pub hard_extra: f64,
    /// A lead inside the floor that is not slower than us takes the gap back at
    /// this share of the remaining room per forecast (cut-in).
    pub cutin_share: f64,
    /// Comfort at the shortest gap setting: while the lead's speed keeps swinging, the request is
    /// drawn to a share of the lead's acceleration instead of answering each swing in full. Weight,
    /// and the time over which it leaves the curve (s).
    pub sway: f64,
    pub sway_time: f64,
    /// Share of the lead's braking / speeding up that is followed meanwhile.
    pub sway_brake: f64,
    pub sway_speedup: f64,
    /// Lead acceleration below this magnitude is not followed at all (m/s^2).
    pub sway_quiet: f64,
    /// Pull to the lead's speed (1/s) and to the target gap (1/s^2).
    pub sway_speed: f64,
    pub sway_gap: f64,
    /// Swing of the lead's speed (m/s) from which this fades in, and the width of that fade.
    pub sway_from: f64,
    pub sway_width: f64,
    /// How long one side of a swing is remembered (s).
    pub sway_memory: f64,
    /// Lead braking (m/s^2) by which a swing to one side alone no longer counts.
    pub sway_ease: f64,
    /// Lead braking (m/s^2) from which this fades out, and the width of that fade.
    pub sway_firm: f64,
    pub sway_firm_width: f64,
    /// How much of it goes when the car is both nearer than the target gap and faster than the lead.
    pub sway_close: f64,
}

impl Tuning {
    pub const DEFAULT: Self = Self {
        delay: 0.3,
        pad: 0.3,
        target_margin: 0.8,
        margin_speed: 3.,
        hard_fade: 4.,
        plan_share: 0.3,
        jerk: 18.,
        jerk_low: 0.3,
        accel: 0.5,
        brake: 16.,
        coast: 0.20,
        coast_room: 0.4,
        closing: 1.2,
        opening: 0.15,
        launch: 5.,
        launch_fade: 14.,
        centre: 0.02,
        approach_decel: 1.,
        approach_lead: 10.,
        approach: 2.,
        approach_ease: 1.,
        approach_ease_moving: 4.,
        floor: 6.,
        floor_low: 0.55,
        floor_high: 0.80,
        hard: 150.,
        hard_base: 4.5,
        near_stop: 0.6,
        soft_stop: 0.9,
        near_speed: 2.,
        hard_speed: 0.25,
        far_from: 2.7,
        far_width: 0.4,
        spare_decel: 1.2,
        spare_wait: 1.5,
        spare_brake: 3.,
        spare_from: 0.9,
        spare_width: 0.4,
        spare_closing: 10.,
        spare_firm: 1.8,
        spare_lead: 8.,
        hard_room: 0.2,
        hard_min: 2.8,
        landing: 8.,
        release_speed: 0.5,
        release_accel_low: 0.3,
        release_accel: 0.8,
        limit: 100.,
        min_accel: -4.2,
        max_jerk: 12.,
        launch_jerk: 1.1,
        release_jerk: 2.,
        hold_jerk: 0.7,
        roll_speed: 0.5,
        roll_accel: STOP_ACCEL,
        roll_room: 0.3,
        lamp_room: 1.2,
        lamp_width: 1.,
        lamp_on: 0.6,
        lamp_time: 0.3,
        lamp_off: 0.32,
        late_speed: 4.,
        late_gain: 0.25,
        late_gain_max: 0.6,
        late_jerk: 1.5,
        late_release: 0.95,
        late_accel: 1.1,
        late_delay: 0.35,
        late_miss: 0.5,
        late_aim: 0.35,
        late_aim_slope: 2.,
        left_time: 8.,
        left_step: 0.8,
        left_step_time: 0.3,
        left_roll: 0.9,
        steep_from: STEEP - 0.02,
        steep_width: 0.06,
        late_ease: 1.,
        late_slack: 0.,
        ease_speed: 6.,
        ease_speed_slope: 4.,
        lead_ahead: 4.,
        late_build: 0.2,
        grip_from: 0.15,
        grip_width: 0.3,
        lead_dead_zone: 0.4,
        lead_speedup: 0.5,
        lead_speedup_far: 2.5,
        worst_base: 2.5,
        worst_growth: 3.,
        nominal_growth: 1.,
        ease_lag: 0.5,
        jerk_trust: 0.4,
        jerk_dead: 0.5,
        hard_extra: 1.,
        cutin_share: 0.25,
        sway: 1800.,
        sway_time: 0.6,
        sway_brake: 0.85,
        sway_speedup: 0.3,
        sway_quiet: 0.2,
        sway_speed: 0.135,
        sway_gap: 0.025,
        sway_from: 0.15,
        sway_width: 0.06,
        sway_memory: 20.,
        sway_ease: 0.3,
        sway_firm: 0.9,
        sway_firm_width: 0.5,
        sway_close: 0.8,
    };
}

impl Default for Tuning {
    fn default() -> Self {
        Self::DEFAULT
    }
}

pub struct Input<'a> {
    pub leads: [&'a Lead; 2],
    pub ego_speed: f64,
    pub ego_accel: f64,
    /// Steady following time at the ego speed for the gap setting and driving mode (s).
    pub following_time: f64,
    /// The shortest gap setting is selected.
    pub shortest_gap: bool,
    pub stop: f64,
    pub dt: f64,
    /// The MPC request without leads: cruise, curves, stop lines.
    pub plan: f64,
    /// The driver is on the accelerator: follow the real car, request nothing.
    pub gas: bool,
    /// The plan itself asks for a stop this tick.
    pub plan_stops: bool,
    /// Road pitch (rad), uphill positive.
    pub pitch: f64,
}

impl Tuning {
    /// 0 where the landing curve applies, 1 on a hill too steep for it.
    fn steep(&self, uphill: f64) -> f64 {
        smoothstep((uphill - self.steep_from) / self.steep_width)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    pub accel: f64,
    /// Stopped behind a stopped lead.
    pub hold: bool,
    pub target_distance: f64,
    /// The planned curve meets a lead within five seconds.
    pub crash: bool,
}

/// What we believe about one tracked lead.
#[derive(Clone, Copy, Debug, Default)]
struct Belief {
    track: Option<i32>,
    /// How long the lead has kept braking (s), leaking away after release.
    braking: f64,
    previous_accel: f64,
    jerk: f64,
    /// Lead acceleration with its brake release lagged (`ease_lag`).
    eased: f64,
    /// Lead speed over the last second, and how far the speed is from it (m/s, noise smoothed).
    mean_speed: f64,
    offset: f64,
    /// How far it has lately been above and below; both leak away.
    above: f64,
    below: f64,
}

impl Belief {
    /// Swing of the lead's speed (m/s). One brake alone is not a swing; as long as the lead is not
    /// braking, one side is enough.
    fn swing(&self, t: &Tuning) -> f64 {
        let one_side = self.offset.abs() * smoothstep(1. + self.previous_accel / t.sway_ease);
        self.above.min(self.below).max(one_side)
    }

    fn observe(&mut self, lead: &Lead, t: &Tuning, ease_lag: f64, dt: f64) {
        let al = lead.a_lead_k;
        if self.track != Some(lead.radar_track_id) {
            *self = Self {
                track: Some(lead.radar_track_id),
                previous_accel: al,
                eased: al,
                mean_speed: lead.v_lead,
                ..Self::default()
            };
        }
        self.mean_speed += (lead.v_lead - self.mean_speed) * dt.min(1.);
        self.offset += (lead.v_lead - self.mean_speed - self.offset) * (dt / 0.6).min(1.);
        let kept = 1. - (dt / t.sway_memory).min(1.);
        self.above = (self.above * kept).max(self.offset);
        self.below = (self.below * kept).max(-self.offset);
        let w = smoothstep((-al - 0.2) / 0.4);
        self.braking += (w - (1. - w) * self.braking / 1.5) * dt;
        self.jerk += ((al - self.previous_accel) / dt.max(1e-3) - self.jerk) * (dt / 0.15).min(1.);
        self.previous_accel = al;
        let lag = ease_lag * (1. - smoothstep(al / 0.5));
        self.eased = al.min(self.eased + (al - self.eased) * (dt / lag.max(dt)).min(1.));
    }
}

/// One lead's forecasts on the curve grid, relative to the ego base curve.
struct Forecast {
    /// Gap at the start of the curve (after the actuator delay).
    gap: f64,
    lead_speed: f64,
    nominal_x: Vector,
    nominal_v: Vector,
    worst_x: Vector,
    worst_v: Vector,
}

fn grid() -> Vector {
    std::array::from_fn(|i| (i as f64 + 1.) * STEP)
}

/// Lead position and speed if it holds `accel` for `hold` seconds, then cruises.
fn lead_path(speed: f64, accel: f64, hold: f64) -> (Vector, Vector) {
    let mut x = [0.; N];
    let mut v = [0.; N];
    for (i, t) in grid().into_iter().enumerate() {
        let mut tf = t.min(hold);
        if accel < 0. {
            tf = tf.min(speed / (-accel).max(1e-3));
        }
        let vt = (speed + accel * tf).max(0.);
        x[i] = speed * tf + 0.5 * accel * tf * tf + vt * (t - tf);
        v[i] = vt;
    }
    (x, v)
}

fn usable(lead: &Lead) -> bool {
    lead.status
        && lead.d_rel.is_finite()
        && lead.v_lead.is_finite()
        && lead.a_lead_k.is_finite()
        && lead.d_rel > 0.
}

fn floor_time(lead_speed: f64, follow: f64, t: &Tuning) -> f64 {
    interp(lead_speed, &[8., 20.], &[t.floor_low, t.floor_high]).unwrap_or(t.floor_high) * follow
}

/// 0 at an ordinary time gap, 1 when the lead is far off in time.
fn far_off(lead: &Lead, speed: f64, t: &Tuning) -> f64 {
    smoothstep((lead.d_rel / speed.max(1.) - t.far_from) / t.far_width)
}

/// How much of the lead's braking may wait and see (0..1): plenty of room, hardly closing, and the
/// lead not braking firmly.
fn spare(lead: &Lead, speed: f64, target: f64, t: &Tuning) -> f64 {
    let room = (lead.d_rel - target) / speed.max(1.);
    smoothstep((room - t.spare_from) / t.spare_width)
        * (1. - smoothstep((speed - lead.v_lead) / t.spare_closing))
        * (1. - smoothstep(-lead.a_lead_k - t.spare_firm))
        * smoothstep((lead.v_lead - t.spare_lead) / 4.)
}

/// Weight and acceleration (m/s^2) the start of the curve is drawn to while the lead's speed swings.
/// Nothing is left of it when the lead brakes firmly or ever harder, is (nearly) stopping, or is
/// closer than the floor allows.
fn sway(
    lead: &Lead,
    belief: &Belief,
    lead_end: f64,
    input: &Input<'_>,
    target: f64,
    t: &Tuning,
) -> (f64, f64) {
    if !input.shortest_gap || input.plan_stops {
        return (0., 0.);
    }
    let v = input.ego_speed;
    let al = lead.a_lead_k;
    let surplus = lead.d_rel - target;
    let opening = lead.v_lead - v;
    let floor = input.stop + t.pad + floor_time(lead.v_lead, input.following_time.max(0.), t) * v;
    let share = smoothstep((v.min(lead.v_lead) - 3.) / 5.)
        * (1. - far_off(lead, v, t))
        * smoothstep((lead_end - 3.) / 5.)
        * smoothstep(lead.d_rel - floor)
        * (1. - smoothstep((surplus - 4.) / 3.))
        * smoothstep((belief.swing(t) - t.sway_from) / t.sway_width)
        * (1. - smoothstep((-al - t.sway_firm) / t.sway_firm_width))
        * (1. - smoothstep((-belief.jerk - 1.) / 1.5) * smoothstep((-al - 0.35) / 0.6))
        * (1.
            - t.sway_close
                * smoothstep((-surplus - 0.2) / 1.)
                * smoothstep((-opening - 0.1) / 0.5));
    let follow = if al < 0. {
        t.sway_brake
    } else {
        t.sway_speedup
    };
    let accel = t.sway_speed * opening
        + t.sway_gap * surplus
        + follow * al * smoothstep((al.abs() - t.sway_quiet) / 0.2);
    (t.sway * share, accel)
}

/// 0 at rest, 1 from walking pace.
fn moving(speed: f64) -> f64 {
    smoothstep((speed - 0.5) / 2.5)
}

/// Closing speed that still sheds comfortably within `room` metres.
fn approach_speed(room: f64, lead_speed: f64, t: &Tuning) -> f64 {
    let ease =
        t.approach_ease + (t.approach_ease_moving - t.approach_ease) * smoothstep(lead_speed / 6.);
    let lag = t.approach_decel * ease;
    (lag * lag + 2. * t.approach_decel * room.max(0.)).sqrt() - lag
}

fn launch_cap(speed: f64) -> f64 {
    interp(speed, &[0., 8., 20., 35.], &[1.6, 1.4, 0.9, 0.5]).unwrap_or(0.5)
}

pub struct GapControl {
    pub tuning: Tuning,
    accel: f64,
    jerk: Vector,
    hold: bool,
    /// A stop, the plan's or the hold's, has lasted since the car took it over at `roll_speed`.
    handed_over: bool,
    landing: Landing,
    /// Uphill share of the braking, smoothed.
    uphill: f64,
    hill: StopHill,
    /// The plan asked for a stop last tick.
    plan_stopped: bool,
    beliefs: [Belief; 2],
    pub crash_count: u64,
}

impl Default for GapControl {
    fn default() -> Self {
        Self::with_tuning(Tuning::DEFAULT)
    }
}

impl GapControl {
    pub fn with_tuning(tuning: Tuning) -> Self {
        Self {
            tuning,
            accel: 0.,
            jerk: [0.; N],
            hold: false,
            handed_over: false,
            landing: Landing::default(),
            uphill: 0.,
            hill: StopHill::default(),
            plan_stopped: false,
            beliefs: [Belief::default(); 2],
            crash_count: 0,
        }
    }

    /// Continue from `accel` with no lead memory (control off, no lead).
    pub fn reset(&mut self, accel: f64) {
        self.accel = if accel.is_finite() { accel } else { 0. };
        self.jerk = [0.; N];
        self.hold = false;
        self.handed_over = false;
        self.landing = Landing::default();
        self.plan_stopped = false;
        self.beliefs = [Belief::default(); 2];
        self.crash_count = 0;
    }

    /// A later stage asked for less: the next curve starts there.
    pub fn sync(&mut self, accel: f64) {
        if accel.is_finite() && accel < self.accel {
            self.accel = accel;
        }
    }

    pub fn update(&mut self, input: &Input<'_>) -> Option<Output> {
        let mut t = self.tuning;
        // Uphill the slope does part of the braking; the brakes, and with them the lamps, need
        // their own share on top.
        self.uphill += (uphill_gravity(input.pitch) - self.uphill) * (input.dt / 0.5).clamp(0., 1.);
        let level = 1. - t.steep(self.hill.update(self.uphill, input.ego_speed, input.dt));
        t.roll_accel -= self.uphill * level;
        let v = input.ego_speed;
        let dt = input.dt;
        let finite = [
            v,
            input.ego_accel,
            input.following_time,
            input.stop,
            dt,
            input.plan,
        ]
        .iter()
        .all(|x| x.is_finite());
        let leads = input.leads.map(|lead| usable(lead).then_some(lead));
        if !finite || dt <= 0. || leads.iter().all(Option::is_none) {
            self.reset(input.plan);
            return None;
        }
        let plan_stopped = std::mem::replace(&mut self.plan_stopped, input.plan_stops);
        for (belief, lead) in self.beliefs.iter_mut().zip(leads) {
            match lead {
                Some(lead) => belief.observe(lead, &t, t.ease_lag * far_off(lead, v, &t), dt),
                None => *belief = Belief::default(),
            }
        }
        if input.gas {
            // The driver sets the pace; start the next curve from what the car does.
            self.accel = input.ego_accel.min(input.plan.max(input.ego_accel));
            self.jerk = [0.; N];
            self.hold = false;
            self.handed_over = false;
            self.plan_stopped = false;
            self.crash_count = 0;
            return None;
        }
        let primary = usize::from(leads[0].is_none());
        let lead = leads[primary]?;
        let follow = input.following_time.max(0.);
        let gap_time = follow;
        let stop = input.stop;

        let vd = (v + input.ego_accel * t.delay).max(0.);
        let a0 = self.accel;
        let tg = grid();
        let base_v: Vector = std::array::from_fn(|i| vd + a0 * tg[i]);
        let mut base_x = [0.; N];
        let mut run = 0.;
        for i in 0..N {
            run += base_v[i] * STEP;
            base_x[i] = run;
        }
        // Metres and m/s that braking `spare_decel` harder from `spare_wait` seconds on would still
        // take off, granted to each lead's demands as far as its room lets them wait.
        let target = stop + t.target_margin + gap_time * v;
        let calm = leads.map(|lead| lead.map_or(0., |lead| spare(lead, v, target, &t)));
        let late: Vector = std::array::from_fn(|i| (tg[i] - t.spare_wait).max(0.));
        let reserve_x = calm.map(|c| late.map(|s| c * t.spare_decel * s * s / 2.));
        let reserve_v = late.map(|s| calm[primary] * t.spare_decel * s);
        let fc: [Option<Forecast>; 2] =
            std::array::from_fn(|k| leads[k].map(|lead| self.forecast(k, lead, v, &t)));
        let main = fc[primary].as_ref()?;

        let ka = curve::accel_kernel();
        let kv = curve::speed_kernel();
        let kx = curve::position_kernel();
        let kg = curve::combine(&kx, gap_time, &kv);
        // Near rest, match a lead that pulls away firmly; never hold back from a stopped one.
        let launch =
            (t.launch - t.opening).max(0.) * (1. - smoothstep((v - 2.) / t.launch_fade.max(0.1)));
        let cap = launch_cap(v).min(input.plan);

        let mut hq: Matrix = [[0.; N]; N];
        let jw = t.jerk * (t.jerk_low + (1. - t.jerk_low) * smoothstep((v - 1.) / 5.));
        for (i, row) in hq.iter_mut().enumerate() {
            row[i] = jw;
        }
        curve::add_gram(&mut hq, &ka, &[t.accel; N]);
        curve::add_gram(&mut hq, &kv, &[t.opening; N]);
        curve::add_gram(&mut hq, &kg, &[t.centre; N]);
        let mut gq = [0.; N];
        let (weight, drawn) = sway(
            lead,
            &self.beliefs[primary],
            main.nominal_v[N - 1],
            input,
            target,
            &t,
        );
        if weight > 0. {
            let w = tg.map(|s| weight * (-s / t.sway_time).exp());
            curve::add_gram(&mut hq, &ka, &w);
            curve::add_transpose(&mut gq, &ka, &w.map(|w| w * (drawn - a0)));
        }
        let speed_err: Vector = std::array::from_fn(|i| base_v[i] - main.nominal_v[i]);
        // The margins go as the car comes to rest: the brake eases off into the stop distance.
        let margin = smoothstep(v / t.margin_speed);
        let planned = curve::apply(&kv, &self.jerk);
        let pace: Vector = std::array::from_fn(|i| {
            let later = (base_v[i] + planned[i]).min(v).max(0.);
            v + t.plan_share * (later - v)
        });
        let margins = pace.map(|p| smoothstep(p / t.margin_speed));
        // Distance beyond the stop distance and margin on the base curve.
        let room: Vector = std::array::from_fn(|i| {
            main.gap + main.nominal_x[i] - base_x[i] - stop - t.target_margin * margins[i]
        });
        let gap_err: Vector = std::array::from_fn(|i| room[i] - gap_time * base_v[i]);
        // A braking lead is matched as it slows, unless it is far off; otherwise spare room may be
        // closed first. One that is all but stopped has nothing left to brake.
        let settled = (1. - smoothstep((-lead.a_lead_k - 0.3) / 0.5) * moving(lead.v_lead))
            * (1. - smoothstep((lead.v_lead - t.approach_lead) / 6.));
        let far = far_off(lead, v, &t);
        let coast = t.coast + t.coast_room * settled;
        // The lead that leaves the least to wait for decides.
        let calmest = (0..2)
            .filter(|&k| fc[k].is_some())
            .map(|k| calm[k])
            .fold(1., f64::min);
        let brake = t.brake * (1. + t.spare_brake * calmest);
        curve::add_transpose(&mut gq, &ka, &[-t.accel * a0; N]);
        curve::add_transpose(&mut gq, &kg, &gap_err.map(|e| t.centre * e));

        // Floors per lead: nominal (elastic) and worst credible (hard).
        let mut floors = [[0.; N]; 2];
        let mut hards = [[0.; N]; 2];
        let mut kf = [kx; 2];
        for (k, f) in fc.iter().enumerate() {
            let Some(f) = f else { continue };
            let tf = floor_time(f.lead_speed, follow, &t);
            kf[k] = curve::combine(&kx, tf, &kv);
            // Where braking gently from here would leave the car, within the allowance.
            let near = (f.gap + f.worst_x[N - 1] - vd * vd / (2. * t.soft_stop))
                .max(t.near_stop * stop + t.pad)
                .min(stop);
            let near = near + (stop - near) * smoothstep((v - t.near_speed) / 3.);
            let want = near + t.pad * margin + tf * vd;
            let room = (f.gap - 0.3 - t.cutin_share * (f.gap - near).max(0.))
                .max((near + 0.2).min(f.gap - 0.3));
            let relax = (want - room).max(0.);
            floors[k] = std::array::from_fn(|i| {
                near + t.pad * margins[i] + tf * base_v[i] - f.gap - f.nominal_x[i] + base_x[i]
                    - relax
                    - reserve_x[k][i]
            });
            let cap_gap = (f.gap - t.hard_room).max(t.hard_min);
            hards[k] = std::array::from_fn(|i| {
                let base = near.min(t.hard_base)
                    + (t.hard_base - near).max(0.) * smoothstep(pace[i] / t.hard_fade);
                (base + t.hard_speed * f.worst_v[i]).min(cap_gap) - f.gap - f.worst_x[i] + base_x[i]
                    - reserve_x[k][i]
            });
        }

        let mut u = self.jerk;
        let mut solved = false;
        for _ in 0..4 {
            let a = curve::apply(&ka, &u).map(|x| a0 + x);
            let dv = curve::apply(&kv, &u);
            let mut h = hq;
            let mut g = gq;
            let mx = curve::apply(&kx, &u);
            // Speed over the lead that the room left on this curve allows.
            let allowed: Vector = std::array::from_fn(|i| {
                let vl = main.nominal_v[i];
                let nominal = approach_speed(room[i] - mx[i] - gap_time * vl, vl, &t);
                // The same if the lead brakes on as hard as is credible.
                let worst = main.worst_v[i];
                let left = room[i] + main.worst_x[i] - main.nominal_x[i] - mx[i] - gap_time * worst;
                let sure = (worst + approach_speed(left, worst, &t) - vl).clamp(0., nominal);
                reserve_v[i] + settled * nominal + (1. - settled) * far * sure
            });
            let extra = (t.closing - t.opening).max(0.);
            let mut w = [0.; N];
            let mut y = [0.; N];
            for i in 0..N {
                let over = speed_err[i] - allowed[i];
                y[i] = -t.opening * over;
                if over + dv[i] > 0. {
                    w[i] = extra;
                    y[i] -= extra * over;
                } else if speed_err[i] + dv[i] >= 0. {
                    w[i] = t.approach;
                    y[i] -= t.approach * over;
                } else {
                    w[i] = launch;
                    y[i] -= launch * speed_err[i];
                }
            }
            curve::add_gram(&mut h, &kv, &w);
            curve::add_transpose(&mut g, &kv, &y);
            for k in 0..2 {
                if fc[k].is_none() {
                    continue;
                }
                let mf = curve::apply(&kf[k], &u);
                let nominal_v = fc[k].as_ref().map_or([0.; N], |f| f.nominal_v);
                let w: Vector = std::array::from_fn(|i| {
                    if floors[k][i] + mf[i] > 0. {
                        t.floor * (1. + t.landing * (1. - smoothstep(nominal_v[i] / 2.)))
                    } else {
                        0.
                    }
                });
                curve::add_gram(&mut h, &kf[k], &w);
                curve::add_transpose(
                    &mut g,
                    &kf[k],
                    &std::array::from_fn(|i| -w[i] * floors[k][i]),
                );
                let w: Vector =
                    std::array::from_fn(|i| if hards[k][i] + mx[i] > 0. { t.hard } else { 0. });
                curve::add_gram(&mut h, &kx, &w);
                curve::add_transpose(&mut g, &kx, &std::array::from_fn(|i| -w[i] * hards[k][i]));
            }
            let mut w = [0.; N];
            let mut y = [0.; N];
            for i in 0..N {
                if a[i] < -coast {
                    w[i] += brake;
                    y[i] -= brake * (a0 + coast);
                }
                if a[i] > cap {
                    w[i] += t.limit;
                    y[i] -= t.limit * (a0 - cap);
                }
                if a[i] < t.min_accel {
                    w[i] += t.limit;
                    y[i] -= t.limit * (a0 - t.min_accel);
                }
            }
            curve::add_gram(&mut h, &ka, &w);
            curve::add_transpose(&mut g, &ka, &y);
            match curve::solve(&mut h, &g) {
                Some(next) => {
                    u = next;
                    solved = true;
                }
                None => break,
            }
        }
        if !solved {
            u = [0.; N];
        }
        self.jerk = u;
        let rise = t.launch_jerk + (t.max_jerk - t.launch_jerk) * smoothstep((v - 3.) / 5.);
        // Below zero this rise is the brake easing off, not speeding up. Braking at `a` stops the
        // car in `v / a`, so easing at `a^2 / v` has the brake off by then, with some to spare.
        // A car at rest has no landing left to soften.
        let standing = 1. - smoothstep(v / 0.1);
        let ease = (a0 * a0 / vd.max(0.01)).min(t.release_jerk);
        let up = if a0 < 0. {
            standing * rise + (1. - standing) * rise.max(ease.min(-a0 / dt))
        } else {
            rise
        };
        let j0 = u[0].clamp(-t.max_jerk, up.min(t.max_jerk));
        let desired = stop + t.target_margin * margin + gap_time * v;
        let stopped_lead = lead.v_lead < 0.5;
        // A car already standing a little further back stays there; it does not creep up.
        let settled = v < 0.05 || self.landing.settles();
        // Nor does it drive at a car that cut in and that the radar has lost again.
        let blocked = self.landing.blocked(desired);
        let close = blocked || lead.d_rel < desired + if settled { 1.8 } else { 1. };
        let held = self.hold;
        // Well above the entry speed, so that a noisy wheel speed does not end it.
        let hold_speed = t.roll_speed + 0.2;
        // Leave only on clear evidence: the lead drives off or the gap opens well past target.
        // A lead creeping forward at walking pace is not leaving unless it pulls away firmly.
        let pull = ((lead.a_lead_k - t.release_accel_low)
            / (t.release_accel - t.release_accel_low))
            .clamp(0., 1.);
        let release = t.release_speed * (2. - pull);
        if lead.v_lead > release || v > t.late_speed {
            self.landing.clear();
        }
        self.hold = if held {
            v < hold_speed && lead.v_lead <= release && (blocked || lead.d_rel < desired + 2.)
        } else {
            let roll_out = v * v / (2. * -t.roll_accel) + t.roll_room;
            let arrived = settled || blocked || lead.d_rel - stop < roll_out;
            let starts = v < t.roll_speed && arrived && a0 + j0 * dt <= 0.05;
            // The plan's own stop may end before the hold is due. The car already owns that stop,
            // so the hold takes it over at once instead of letting it be asked for twice. That
            // includes a stop that crossed `roll_speed` since the last tick: card runs faster than
            // this and has already sent StopReq on the plan's last word.
            let takes_over = (self.handed_over || (plan_stopped && v < t.roll_speed))
                && !input.plan_stops
                && v < hold_speed
                && a0.max(a0 + j0 * dt) < 0.;
            stopped_lead && close && (starts || takes_over)
        };
        self.handed_over =
            (input.plan_stops || self.hold) && (self.handed_over || v < t.roll_speed);
        // Grip on the hold's brake: whole behind a stopped lead, gone when the lead is on its way.
        // With the car at rest that brake is not motion any more, so it is shed ahead of the start.
        let soon = (lead.v_lead + lead.a_lead_k.max(0.) * t.delay) / release;
        let grip = 1. - smoothstep((soon - t.grip_from) / t.grip_width);
        let shed = (1. - grip) * standing;
        // Held or not, the request continues from the last one and moves by a bounded jerk; a hold
        // only changes which jerk. No state change can therefore step it.
        let jerk = if self.hold {
            // Not slowing as asked (downhill, creep torque): keep tightening instead.
            let slack = smoothstep(input.ego_accel / -t.roll_accel + 1.) * (1. - standing);
            // At rest the car holds itself; the slope's share would only delay the start.
            let rest = t.roll_accel + standing * (STOP_ACCEL - t.roll_accel);
            let brake = rest + slack * (-1.5 - rest);
            let settle = ((brake - a0) / dt).clamp(-t.hold_jerk, up);
            // The brake may be gone, but a held car does not drive.
            (settle + shed * (rise - settle)).min((-a0).max(0.) / dt)
        } else {
            let left = rise.min((-a0).max(0.) / dt);
            j0 + shed * (left - j0.max(0.)).max(0.)
        };
        let there = level * self.landing.lead_stands(lead, v, dt, &t);
        let nearest = leads
            .iter()
            .flatten()
            .min_by(|a, b| a.d_rel.total_cmp(&b.d_rel))
            .map_or(lead, |l| l);
        // Where the nearer lead will stand.
        let left = leads
            .iter()
            .flatten()
            .map(|lead| {
                lead.d_rel + lead.v_lead.max(0.).powi(2) / (2. * (-lead.a_lead_k).max(0.5)) - stop
            })
            .fold(f64::INFINITY, f64::min);
        let jerk = self.landing.jerk(
            &landing::Approach {
                speed: v,
                accel: a0,
                left,
                distance: nearest.d_rel,
                moves: nearest.v_lead,
                radar: nearest.radar,
                there,
                fixed: lead.v_lead < 0.5,
                may_wait: lead.v_lead < 1.,
                jerk,
                rise,
                dt,
            },
            &t,
        );
        let next = a0 + jerk * dt;
        self.accel = next.max(t.min_accel).min(cap.max(a0 - 2. * dt));

        let crash = self.crashes(&input.leads, &fc, vd, a0, &u, &tg);
        self.crash_count = if crash { self.crash_count + 1 } else { 0 };
        Some(Output {
            accel: self.accel,
            hold: self.hold,
            target_distance: desired,
            crash,
        })
    }

    fn forecast(&self, k: usize, lead: &Lead, v: f64, t: &Tuning) -> Forecast {
        let b = &self.beliefs[k];
        let al = lead.a_lead_k;
        let vl = lead.v_lead.max(0.);
        let gap = lead.d_rel + (vl - v) * t.delay;
        let vld = (vl + al.min(0.) * t.delay).max(0.);
        let nominal_accel = b.eased * smoothstep(b.eased.abs() / t.lead_dead_zone);
        let hold = if b.eased < 0. {
            1. + t.nominal_growth * b.braking + 2. * (b.braking - 1.5).max(0.).powi(2)
        } else {
            // Far behind, a wrong guess costs nothing yet; close up it swings the request.
            t.lead_speedup + t.lead_speedup_far * smoothstep((lead.d_rel / v.max(3.) - 2.) / 2.)
        };
        let (nominal_x, nominal_v) = lead_path(vld, nominal_accel, hold);
        let mut worst = (al + t.jerk_trust * (b.jerk + t.jerk_dead).min(0.)).min(0.);
        worst -= t.hard_extra * smoothstep((-worst - 2.) / 1.);
        let (worst_x, worst_v) = lead_path(vld, worst, t.worst_base + t.worst_growth * b.braking);
        Forecast {
            gap,
            lead_speed: vld,
            nominal_x,
            nominal_v,
            worst_x,
            worst_v,
        }
    }

    /// The planned curve, with its braking cut at `min_accel`, meets a lead that keeps its
    /// current deceleration within five seconds. The curve's own floor on braking is soft, so
    /// without the cut a plan that needs more than the car gives warns only when contact is
    /// already certain.
    fn crashes(
        &self,
        leads: &[&Lead; 2],
        fc: &[Option<Forecast>; 2],
        vd: f64,
        a0: f64,
        u: &Vector,
        tg: &Vector,
    ) -> bool {
        let da = curve::apply(&curve::accel_kernel(), u);
        let floor = self.tuning.min_accel;
        let mut ego = [0.; N];
        let (mut speed, mut run) = (vd, 0.);
        for i in 0..N {
            speed = (speed + (a0 + da[i]).max(floor) * STEP).max(0.);
            run += speed * STEP;
            ego[i] = run;
        }
        leads.iter().zip(fc).any(|(lead, f)| {
            let Some(f) = f else { return false };
            if lead.model_prob <= 0.9 {
                return false;
            }
            let (x, _) = lead_path(f.lead_speed, lead.a_lead_k.min(0.), f64::INFINITY);
            (0..N).any(|i| tg[i] < 5. && f.gap + x[i] - ego[i] < 0.25)
        })
    }
}

#[cfg(test)]
mod tests;
