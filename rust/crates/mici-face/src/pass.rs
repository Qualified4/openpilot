//! Passing-vehicle lookback math, weak-perspective 3D yaw projection, and bounded radar tracker.
//! Strictly follows the owner-approved `mici-pass-speed.html` curves, timing, and gating rules.
use super::math::{clamp, cos, lerp, sin};

pub const HEAD_CX: f32 = 268.0;
pub const HEAD_CY: f32 = 112.0;
pub const Z_FACE: f32 = 132.0;
pub const R_CURVE: f32 = 250.0;
pub const D_CAM: f32 = 1350.0;
pub const CAM_F: f32 = D_CAM - Z_FACE;

pub const CALM_STRAIGHT_SECS: f64 = 10.0;
pub const DM_LOOK_GRACE_SECS: f64 = 0.5;
pub const PASS_COOLDOWN_SECS: f64 = 30.0;

/// A literal length: rustc 1.94 crashes on closures capturing `Signals` when this is a named const.
pub type PassObsList = [PassObs; 8];
pub const MAX_PASS_TRACKS: usize = 12;
pub const TRACK_STALE_SECS: f64 = 0.35;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassSpec {
    pub pct: f32,
    pub open_h: f32,
    pub round_k: f32,
    pub lid_t: f32,
    pub t_turn: f32,
    pub hold: f32,
    pub t_return: f32,
    pub eye_look: f32,
    pub yaw_look: f32,
    pub pitch_look: f32,
    pub lift_px: f32,
}

pub const ANCHORS: [PassSpec; 4] = [
    PassSpec {
        pct: 10.0,
        open_h: 1.00,
        round_k: 0.18,
        lid_t: 0.08,
        t_turn: 0.58,
        hold: 0.64,
        t_return: 0.52,
        eye_look: 16.0,
        yaw_look: 0.11,
        pitch_look: -0.0085,
        lift_px: 1.0,
    },
    PassSpec {
        pct: 20.0,
        open_h: 1.03,
        round_k: 0.45,
        lid_t: 0.04,
        t_turn: 0.43,
        hold: 1.13,
        t_return: 0.56,
        eye_look: 18.0,
        yaw_look: 0.24,
        pitch_look: -0.0335,
        lift_px: 4.0,
    },
    PassSpec {
        pct: 30.0,
        open_h: 1.06,
        round_k: 0.72,
        lid_t: 0.01,
        t_turn: 0.32,
        hold: 1.58,
        t_return: 0.60,
        eye_look: 19.0,
        yaw_look: 0.37,
        pitch_look: -0.0590,
        lift_px: 7.0,
    },
    PassSpec {
        pct: 50.0,
        open_h: 1.10,
        round_k: 0.96,
        lid_t: 0.00,
        t_turn: 0.21,
        hold: 2.03,
        t_return: 0.64,
        eye_look: 20.0,
        yaw_look: 0.49,
        pitch_look: -0.0850,
        lift_px: 10.0,
    },
];

pub fn smoothstep(x: f32) -> f32 {
    let t = clamp(x, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn ease_out_cubic(x: f32) -> f32 {
    let t = clamp(x, 0.0, 1.0);
    1.0 - (1.0 - t).powi(3)
}

pub fn ease_in_out_cubic(x: f32) -> f32 {
    let t = clamp(x, 0.0, 1.0);
    if t < 0.5 {
        4.0 * t * t * t
    } else {
        1.0 - (-2.0 * t + 2.0).powi(3) / 2.0
    }
}

/// Single unimodal C1 pass curve: v(0)=0, v(1)=0, single acceleration->deceleration peak around p~0.43.
pub fn pass_curve(x: f32) -> f32 {
    let p = clamp(x, 0.0, 1.0);
    let s = p * p * (3.0 - 2.0 * p);
    let q = p * p * (6.0 - 8.0 * p + 3.0 * p * p);
    0.65 * s + 0.35 * q
}

/// Latter-half-only continuous upward lift arc: 0 for p<=0.38, smooth C1 rise to 1 at p=1.
pub fn lift_curve(x: f32) -> f32 {
    smoothstep(clamp((x - 0.38) / 0.62, 0.0, 1.0))
}

/// Piecewise linear interpolation across the 4 approved speed-ratio anchors (+10/+20/+30/+50%).
pub fn interp_spec(pct: f32) -> PassSpec {
    if !pct.is_finite() || pct <= ANCHORS[0].pct {
        return ANCHORS[0];
    }
    for pair in ANCHORS.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if pct <= b.pct {
            let k = (pct - a.pct) / (b.pct - a.pct);
            return PassSpec {
                pct,
                open_h: lerp(a.open_h, b.open_h, k),
                round_k: lerp(a.round_k, b.round_k, k),
                lid_t: lerp(a.lid_t, b.lid_t, k),
                t_turn: lerp(a.t_turn, b.t_turn, k),
                hold: lerp(a.hold, b.hold, k),
                t_return: lerp(a.t_return, b.t_return, k),
                eye_look: lerp(a.eye_look, b.eye_look, k),
                yaw_look: lerp(a.yaw_look, b.yaw_look, k),
                pitch_look: lerp(a.pitch_look, b.pitch_look, k),
                lift_px: lerp(a.lift_px, b.lift_px, k),
            };
        }
    }
    ANCHORS[ANCHORS.len() - 1]
}

/// Weak-perspective 3D head yaw & pitch projection around the fixed common head center.
pub fn project_head_3d(fx: f32, fy: f32, yaw: f32, pitch: f32) -> (f32, f32) {
    let z0 = Z_FACE - (fx * fx + 0.45 * fy * fy) / (2.0 * R_CURVE);
    let cy = cos(yaw);
    let sy = sin(yaw);
    let cp = cos(pitch);
    let sp = sin(pitch);
    let yp = fy * cp + z0 * sp;
    let zp = -fy * sp + z0 * cp;
    let x2 = fx * cy + zp * sy;
    let y2 = yp;
    let z2 = -fx * sy + zp * cy;
    let s = CAM_F / (D_CAM - z2).max(240.0);
    (HEAD_CX + x2 * s, HEAD_CY + y2 * s)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PassMode {
    Normal { pct: f32 },
    LowAwake,
    SleepStartle,
}

/// Look added on top of the ordinary face. `turn` bypasses the springs so the approved reach times
/// hold; the eye shape goes through them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassPose {
    pub turn: Turn,
    pub open_h: f32,
    pub round_k: f32,
    pub lid_t: f32,
    /// How much of the standstill doze shows: eyelids and head lean.
    pub doze_lid: f32,
    pub doze_lean: f32,
    pub suppress_blink: bool,
}

/// Head turn in mockup space: eye shift (px), yaw and pitch (rad).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Turn {
    pub shift: f32,
    pub yaw: f32,
    pub pitch: f32,
    /// Height (px below the head centre) that perspective keeps level between the two eyes.
    pub level: f32,
}

impl Turn {
    pub fn scaled(self, k: f32) -> Self {
        Self {
            shift: self.shift * k,
            yaw: self.yaw * k,
            pitch: self.pitch * k,
            level: self.level,
        }
    }
    pub fn is_zero(self) -> bool {
        self.shift == 0.0 && self.yaw == 0.0 && self.pitch == 0.0
    }
    /// Moves one face point by the turn. Relative to the straight-ahead projection, so a zero turn
    /// is the identity and the look starts and ends exactly on the ordinary face.
    pub fn apply(self, x: f32, y: f32) -> (f32, f32) {
        let (fx, fy) = (x - HEAD_CX, y - HEAD_CY - self.level);
        let (x1, y1) = project_head_3d(fx + self.shift, fy, self.yaw, self.pitch);
        let (x0, y0) = project_head_3d(fx, fy, 0.0, 0.0);
        (x + x1 - x0, y + y1 - y0)
    }
}

const STARTLE_TURN: f32 = 0.84;
const STARTLE_HOLD: f32 = 1.91;
const STARTLE_RETURN: f32 = 0.85;
const STARTLE_RESLEEP: f32 = 2.00;
/// When the sleep glyphs start again after a startle.
pub const RESLEEP_GLYPHS: f64 = 4.90;

/// (turn, hold, return) seconds.
fn timing(mode: PassMode) -> (f32, f32, f32) {
    match mode {
        PassMode::Normal { pct } => {
            let s = interp_spec(pct);
            (s.t_turn, s.hold, s.t_return)
        }
        PassMode::LowAwake => (0.72, 1.56, 0.64),
        PassMode::SleepStartle => (STARTLE_TURN, STARTLE_HOLD, STARTLE_RETURN),
    }
}

/// Total active duration of a pass lookback animation from trigger (`t = 0.0`).
pub fn pass_duration(mode: PassMode) -> f64 {
    let (turn, hold, back) = timing(mode);
    let resleep = if mode == PassMode::SleepStartle {
        STARTLE_RESLEEP
    } else {
        0.0
    };
    f64::from(turn + hold + back + resleep)
}

/// Samples the pose `t` seconds after the trigger. `dir`: -1.0 = LF (left), +1.0 = RF (right).
pub fn sample_pass_pose(mode: PassMode, t: f32, dir: f32) -> PassPose {
    let t = t.max(0.0);
    let dir = if dir < 0.0 { -1.0 } else { 1.0 };
    let startle = mode == PassMode::SleepStartle;
    let spec = match mode {
        PassMode::Normal { pct } => interp_spec(pct),
        _ => ANCHORS[3],
    };
    let (t_turn, hold, t_return) = timing(mode);
    let t_back = t_turn + hold;
    let t_end = t_back + t_return;
    let rest_lid = if startle { 0.32 } else { 0.12 };
    // (gaze, lift, eye opening, eyelid, doze lids, doze lean)
    let (gaze, lift, open, lid, doze_lid, doze_lean) = if t < t_turn {
        let p = t / t_turn;
        let open = match mode {
            PassMode::Normal { .. } => smoothstep(p / 0.55),
            PassMode::LowAwake => ease_out_cubic(t / 0.14),
            PassMode::SleepStartle => ease_out_cubic(t / 0.13),
        };
        (
            pass_curve(p),
            lift_curve(p),
            open,
            lerp(0.12, spec.lid_t, open),
            1.0 - open,
            1.0 - smoothstep(p / 0.50),
        )
    } else if t < t_back {
        (1.0, 1.0, 1.0, spec.lid_t, 0.0, 0.0)
    } else if t < t_end {
        let k = ease_in_out_cubic((t - t_back) / t_return);
        // A wide-awake look may run past the start of the doze: ease into it on the way back.
        let doze = if startle { 0.0 } else { k };
        let away = 1.0 - k;
        (away, away, away, lerp(spec.lid_t, rest_lid, k), doze, doze)
    } else if startle {
        let k = ease_in_out_cubic((t - t_end) / STARTLE_RESLEEP / 0.72);
        (0.0, 0.0, 0.0, lerp(rest_lid, 0.0, k), k, k)
    } else {
        (0.0, 0.0, 0.0, rest_lid, 1.0, 1.0)
    };
    PassPose {
        turn: Turn {
            shift: dir * spec.eye_look * gaze,
            yaw: dir * spec.yaw_look * gaze,
            level: 0.0,
            pitch: spec.pitch_look * lift,
        },
        open_h: lerp(1.0, spec.open_h, open),
        round_k: spec.round_k * open,
        lid_t: lid,
        doze_lid,
        doze_lean,
        suppress_blink: t < t_back + 0.65 * t_return,
    }
}

/// One adjacent-lane radar observation extracted from `radarState.leadsLeft/Right` or `liveTracks`.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PassObs {
    pub valid: bool,
    pub track_id: u64,
    /// -1 = left (LF), +1 = right (RF).
    pub side: i8,
    pub d_rel: f32,
    pub y_rel: f32,
    pub v_rel: f32,
    pub v_lat: f32,
    pub from_radar_state: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassTrigger {
    pub dir: i8,
    pub mode: PassMode,
    pub pct: f32,
    pub side_kph: f32,
}

#[derive(Clone, Copy, Debug, Default)]
struct TrackSlot {
    active: bool,
    track_id: u64,
    side: i8,
    first_seen: f64,
    last_seen: f64,
    first_d: f32,
    last_d: f32,
    first_y: f32,
    last_y: f32,
    v_rel_ema: f32,
    v_lat_ema: f32,
    samples: u16,
    triggered: bool,
}

/// Fixed-capacity tracker for near-range, same-direction adjacent-lane passing continuity.
#[derive(Clone, Copy, Debug)]
pub struct PassTracker {
    slots: [TrackSlot; MAX_PASS_TRACKS],
}

impl Default for PassTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl PassTracker {
    pub const fn new() -> Self {
        Self {
            slots: [TrackSlot {
                active: false,
                track_id: 0,
                side: 0,
                first_seen: 0.0,
                last_seen: 0.0,
                first_d: 0.0,
                last_d: 0.0,
                first_y: 0.0,
                last_y: 0.0,
                v_rel_ema: 0.0,
                v_lat_ema: 0.0,
                samples: 0,
                triggered: false,
            }; MAX_PASS_TRACKS],
        }
    }

    pub fn reset(&mut self) {
        for slot in &mut self.slots {
            slot.active = false;
        }
    }

    /// Updates track continuity and returns the highest-speed confirmed pass trigger, if any.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        now: f64,
        obs: &PassObsList,
        ego_kph: f32,
        calm_ready: bool,
        valid_road_limit_kph: Option<f32>,
        was_sleeping: bool,
        allow_trigger: bool,
    ) -> Option<PassTrigger> {
        // Expire stale tracks
        for slot in &mut self.slots {
            if slot.active && (now < slot.last_seen || now - slot.last_seen > TRACK_STALE_SECS) {
                slot.active = false;
            }
        }

        // Update / insert current observations
        for o in obs {
            if !o.valid
                || o.side == 0
                || !o.d_rel.is_finite()
                || !o.y_rel.is_finite()
                || !o.v_rel.is_finite()
                || !o.v_lat.is_finite()
            {
                continue;
            }
            if !(0.5..=28.0).contains(&o.d_rel)
                || !(1.6..=4.8).contains(&o.y_rel.abs())
                || o.v_rel < 2.5
                || o.v_lat.abs() > 1.8
            {
                continue;
            }
            if let Some(slot) = self
                .slots
                .iter_mut()
                .find(|s| s.active && s.track_id == o.track_id && s.side == o.side)
            {
                // Reject sudden teleports or sign flips
                if (o.d_rel - slot.last_d).abs() > 8.0 || (o.y_rel - slot.last_y).abs() > 2.0 {
                    continue;
                }
                slot.last_seen = now;
                slot.last_d = o.d_rel;
                slot.last_y = o.y_rel;
                slot.v_rel_ema = lerp(slot.v_rel_ema, o.v_rel, 0.35);
                slot.v_lat_ema = lerp(slot.v_lat_ema, o.v_lat, 0.35);
                slot.samples = slot.samples.saturating_add(1);
            } else {
                let idx = self
                    .slots
                    .iter()
                    .position(|s| !s.active)
                    .or_else(|| {
                        self.slots
                            .iter()
                            .enumerate()
                            .min_by(|(_, a), (_, b)| a.last_seen.total_cmp(&b.last_seen))
                            .map(|(i, _)| i)
                    })
                    .unwrap_or(0);
                self.slots[idx] = TrackSlot {
                    active: true,
                    track_id: o.track_id,
                    side: o.side,
                    first_seen: now,
                    last_seen: now,
                    first_d: o.d_rel,
                    last_d: o.d_rel,
                    first_y: o.y_rel,
                    last_y: o.y_rel,
                    v_rel_ema: o.v_rel,
                    v_lat_ema: o.v_lat,
                    samples: 1,
                    triggered: false,
                };
            }
        }

        if !allow_trigger {
            return None;
        }

        let mut best: Option<(usize, PassTrigger)> = None;
        for (idx, slot) in self.slots.iter().enumerate() {
            if !slot.active || slot.triggered {
                continue;
            }
            // Continuity: near-range emergence, forward progression, same-direction, non-crossing/merging
            let span = slot.last_seen - slot.first_seen;
            if slot.samples < 4 || span < 0.15 - 1e-6 {
                continue;
            }
            if slot.first_d > 16.0 || slot.last_d < 4.0 || (slot.last_d - slot.first_d) < 2.0 {
                continue;
            }
            if (slot.last_y - slot.first_y).abs() > 1.4
                || slot.v_lat_ema.abs() > 1.5
                || slot.last_y.signum() != slot.first_y.signum()
            {
                continue;
            }
            let diff_kph = slot.v_rel_ema * 3.6;
            let side_kph = ego_kph + diff_kph;
            if side_kph <= 9.0 || side_kph <= ego_kph + 1e-3 {
                continue;
            }

            let trigger = if ego_kph >= 50.0 {
                if !calm_ready {
                    continue;
                }
                let pct = (diff_kph / ego_kph) * 100.0;
                if diff_kph >= 10.0 - 1e-3 && pct >= 10.0 - 1e-3 {
                    Some(PassTrigger {
                        dir: slot.side,
                        mode: PassMode::Normal { pct },
                        pct,
                        side_kph,
                    })
                } else {
                    None
                }
            } else {
                // Low-speed / standstill exception: requires fresh valid road limit, >= 1.5x limit, no 15s calm wait
                let Some(limit_kph) = valid_road_limit_kph else {
                    continue;
                };
                if limit_kph < 20.0 || !limit_kph.is_finite() {
                    continue;
                }
                if side_kph >= limit_kph * 1.5 - 1e-3 && side_kph > ego_kph {
                    let mode = if was_sleeping {
                        PassMode::SleepStartle
                    } else {
                        PassMode::LowAwake
                    };
                    Some(PassTrigger {
                        dir: slot.side,
                        mode,
                        pct: (side_kph / limit_kph) * 100.0,
                        side_kph,
                    })
                } else {
                    None
                }
            };

            if let Some(trig) = trigger {
                if best.is_none_or(|(_, b)| trig.side_kph > b.side_kph) {
                    best = Some((idx, trig));
                }
            }
        }

        if let Some((idx, trig)) = best {
            self.slots[idx].triggered = true;
            Some(trig)
        } else {
            None
        }
    }
}
