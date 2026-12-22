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

use crate::lead::Lead;
use curve::{Matrix, Vector, N, STEP};
use openpilot_control_policy::math::{interp, smoothstep};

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
    /// Jerk weight and its share below 1 m/s.
    pub jerk: f64,
    pub jerk_low: f64,
    pub accel: f64,
    /// Brake weight below the lift-off deceleration `coast`.
    pub brake: f64,
    pub coast: f64,
    /// Speed matching while closing / opening, and while slower than the lead near rest.
    pub closing: f64,
    pub opening: f64,
    pub launch: f64,
    /// Ego speed over which the launch weight fades back to `opening` (m/s).
    pub launch_fade: f64,
    /// Weak pull to the target gap.
    pub centre: f64,
    /// Floor on the nominal forecast: share of the following time near 8 and 20 m/s.
    pub floor: f64,
    pub floor_low: f64,
    pub floor_high: f64,
    /// Floor on the worst credible forecast: distance at standstill, share of lead speed.
    pub hard: f64,
    pub hard_base: f64,
    pub hard_speed: f64,
    /// The hard floor never asks for more than the current gap less this much (m).
    pub hard_room: f64,
    /// Extra floor weight where the lead is forecast to be (nearly) stopped: land, do not drift.
    pub landing: f64,
    /// A held stop is released once the lead is faster than twice this speed, or faster than
    /// it while still pulling away harder than `release_accel`.
    pub release_speed: f64,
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
    /// Request of a held stop while the car still rolls.
    pub roll_accel: f64,
    /// Lead acceleration below this magnitude is treated as noise.
    pub lead_dead_zone: f64,
    /// How long a speeding-up lead is believed (s).
    pub lead_speedup: f64,
    /// Worst credible forecast length: base and growth with braking time.
    pub worst_base: f64,
    pub worst_growth: f64,
    pub nominal_growth: f64,
    /// A brake still being pressed harder will get harder.
    pub jerk_trust: f64,
    pub jerk_dead: f64,
    pub hard_extra: f64,
    /// A lead inside the floor that is not slower than us takes the gap back at
    /// this share of the remaining room per forecast (cut-in).
    pub cutin_share: f64,
}

impl Tuning {
    pub const DEFAULT: Self = Self {
        delay: 0.3,
        pad: 0.3,
        target_margin: 0.8,
        jerk: 18.,
        jerk_low: 0.3,
        accel: 0.5,
        brake: 16.,
        coast: 0.20,
        closing: 1.2,
        opening: 0.15,
        launch: 5.,
        launch_fade: 14.,
        centre: 0.02,
        floor: 6.,
        floor_low: 0.55,
        floor_high: 0.80,
        hard: 150.,
        hard_base: 4.5,
        hard_speed: 0.25,
        hard_room: 0.2,
        landing: 8.,
        release_speed: 0.5,
        release_accel: 0.8,
        limit: 100.,
        min_accel: -4.2,
        max_jerk: 12.,
        launch_jerk: 0.8,
        release_jerk: 2.,
        hold_jerk: 0.7,
        roll_accel: -0.1,
        lead_dead_zone: 0.4,
        lead_speedup: 0.5,
        worst_base: 2.5,
        worst_growth: 3.,
        nominal_growth: 1.,
        jerk_trust: 0.4,
        jerk_dead: 0.5,
        hard_extra: 1.,
        cutin_share: 0.25,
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
    pub stop: f64,
    pub dt: f64,
    /// The MPC request without leads: cruise, curves, stop lines.
    pub plan: f64,
    /// The driver is on the accelerator: follow the real car, request nothing.
    pub gas: bool,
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
}

impl Belief {
    fn observe(&mut self, lead: &Lead, dt: f64) {
        let al = lead.a_lead_k;
        if self.track != Some(lead.radar_track_id) {
            *self = Self {
                track: Some(lead.radar_track_id),
                previous_accel: al,
                ..Self::default()
            };
        }
        let w = smoothstep((-al - 0.2) / 0.4);
        self.braking += (w - (1. - w) * self.braking / 1.5) * dt;
        self.jerk += ((al - self.previous_accel) / dt.max(1e-3) - self.jerk) * (dt / 0.15).min(1.);
        self.previous_accel = al;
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

fn launch_cap(speed: f64) -> f64 {
    interp(speed, &[0., 8., 20., 35.], &[1.6, 1.4, 0.9, 0.5]).unwrap_or(0.5)
}

pub struct GapControl {
    pub tuning: Tuning,
    accel: f64,
    jerk: Vector,
    hold: bool,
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
            beliefs: [Belief::default(); 2],
            crash_count: 0,
        }
    }

    /// Continue from `accel` with no lead memory (control off, no lead).
    pub fn reset(&mut self, accel: f64) {
        self.accel = if accel.is_finite() { accel } else { 0. };
        self.jerk = [0.; N];
        self.hold = false;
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
        let t = self.tuning;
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
        for (belief, lead) in self.beliefs.iter_mut().zip(leads) {
            match lead {
                Some(lead) => belief.observe(lead, dt),
                None => *belief = Belief::default(),
            }
        }
        if input.gas {
            // The driver sets the pace; start the next curve from what the car does.
            self.accel = input.ego_accel.min(input.plan.max(input.ego_accel));
            self.jerk = [0.; N];
            self.hold = false;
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
        let speed_err: Vector = std::array::from_fn(|i| base_v[i] - main.nominal_v[i]);
        let gap_err: Vector = std::array::from_fn(|i| {
            main.gap + main.nominal_x[i] - base_x[i] - stop - t.target_margin - gap_time * base_v[i]
        });
        curve::add_transpose(&mut gq, &ka, &[-t.accel * a0; N]);
        curve::add_transpose(&mut gq, &kv, &speed_err.map(|e| -t.opening * e));
        curve::add_transpose(&mut gq, &kg, &gap_err.map(|e| t.centre * e));

        // Floors per lead: nominal (elastic) and worst credible (hard).
        let mut floors = [[0.; N]; 2];
        let mut hards = [[0.; N]; 2];
        let mut kf = [kx; 2];
        for (k, f) in fc.iter().enumerate() {
            let Some(f) = f else { continue };
            let tf = floor_time(f.lead_speed, follow, &t);
            kf[k] = curve::combine(&kx, tf, &kv);
            let want = stop + t.pad + tf * vd;
            let room = (f.gap - 0.3 - t.cutin_share * (f.gap - stop).max(0.))
                .max((stop + 0.2).min(f.gap - 0.3));
            let relax = (want - room).max(0.);
            floors[k] = std::array::from_fn(|i| {
                stop + t.pad + tf * base_v[i] - f.gap - f.nominal_x[i] + base_x[i] - relax
            });
            let cap_gap = (f.gap - t.hard_room).max(1.5);
            hards[k] = std::array::from_fn(|i| {
                (t.hard_base + t.hard_speed * f.worst_v[i]).min(cap_gap) - f.gap - f.worst_x[i]
                    + base_x[i]
            });
        }

        let mut u = self.jerk;
        let mut solved = false;
        for _ in 0..4 {
            let a = curve::apply(&ka, &u).map(|x| a0 + x);
            let dv = curve::apply(&kv, &u);
            let mut h = hq;
            let mut g = gq;
            let extra = (t.closing - t.opening).max(0.);
            let w: Vector = std::array::from_fn(|i| {
                if speed_err[i] + dv[i] > 0. {
                    extra
                } else {
                    launch
                }
            });
            curve::add_gram(&mut h, &kv, &w);
            curve::add_transpose(&mut g, &kv, &std::array::from_fn(|i| -w[i] * speed_err[i]));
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
                let mx = curve::apply(&kx, &u);
                let w: Vector =
                    std::array::from_fn(|i| if hards[k][i] + mx[i] > 0. { t.hard } else { 0. });
                curve::add_gram(&mut h, &kx, &w);
                curve::add_transpose(&mut g, &kx, &std::array::from_fn(|i| -w[i] * hards[k][i]));
            }
            let mut w = [0.; N];
            let mut y = [0.; N];
            for i in 0..N {
                if a[i] < -t.coast {
                    w[i] += t.brake;
                    y[i] -= t.brake * (a0 + t.coast);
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
        let ease = (a0 * a0 / vd.max(0.01)).min(t.release_jerk);
        let up = if a0 < 0. {
            rise.max(ease.min(-a0 / dt))
        } else {
            rise
        };
        let j0 = u[0].clamp(-t.max_jerk, up.min(t.max_jerk));
        let desired = stop + t.target_margin + gap_time * v;
        let stopped_lead = lead.v_lead < 0.5;
        let close = lead.d_rel < desired + 1.;
        let held = self.hold;
        self.hold = if held {
            // Leave only on clear evidence: the lead drives off or the gap opens well past target.
            // A lead creeping forward at walking pace is not leaving unless it pulls away firmly.
            let leaving = lead.v_lead > 2. * t.release_speed
                || (lead.v_lead > t.release_speed && lead.a_lead_k > t.release_accel);
            v < 0.5 && !leaving && lead.d_rel < desired + 2.
        } else {
            v < 0.3 && stopped_lead && close && a0 + j0 * dt <= 0.05
        };
        let next = if self.hold {
            let rest = if v < 0.05 {
                -0.3
            } else if input.ego_accel > -0.05 {
                // Rolling without slowing down (downhill, creep torque): keep tightening.
                (a0 - t.hold_jerk * dt).max(-1.5)
            } else {
                t.roll_accel
            };
            a0 + (rest - a0).clamp(-t.hold_jerk * dt, up * dt)
        } else if held {
            // The hold's brake request is not motion: move off from zero.
            a0.max(0.) + j0.clamp(0., rise) * dt
        } else {
            a0 + j0 * dt
        };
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
        let nominal_accel = al * smoothstep(al.abs() / t.lead_dead_zone);
        let hold = if al < 0. {
            1. + t.nominal_growth * b.braking + 2. * (b.braking - 1.5).max(0.).powi(2)
        } else {
            t.lead_speedup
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
