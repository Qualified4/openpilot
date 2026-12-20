use super::{object::VehicleKind, selector::SIDE_FRONT_LIMIT, EngineSlot};

const PASS_BAND: f64 = 0.65;

const BSD_GRACE: f64 = 3.;
// The cluster renders 0.8 times the signed map range.
const DISPLAY_SCALE: f64 = 0.8;
const REAR_DISP_MAX: f64 = 25.5;
// A pure BSD warning stands at 9 m on the cluster (owner decision 2026-12-15).
const BSD_START_X: f64 = -11.25;
// A front car this close to the origin can still light the warning on its side.
const BSD_FRONT_REACH: f64 = 2.0;
// Sixteen metres on the cluster (0.8 * 20) for BSD-only approach/retreat animation.
const BSD_FAR_X: f64 = -20.;
// Approach at half the SideFlow speed (tau=0.4s, 3.0 m/s display = 3.75 m/s map), release hold
// (3.0s at 9 m), and exit (tau=0.65s, 4.0 m/s display = 5.0 m/s map).
const BSD_ONLY_HOLD: f64 = 3.;
const BSD_ONLY_ENTER_TAU: f64 = 0.4;
const BSD_ONLY_ENTER_SPEED: f64 = 3.75;
const BSD_ONLY_EXIT_TAU: f64 = 0.65;
const BSD_ONLY_EXIT_SPEED: f64 = 5.0;
// A rear-to-front handoff follows the map's filtered relative speed and closes the remaining
// display offset with a bounded catch-up speed and acceleration, so the icon passes the origin
// continuously instead of being pushed at a fixed speed and then stretched to the front range.
const JOIN_CATCHUP_TAU: f64 = 0.6;
const JOIN_CATCHUP_MAX: f64 = 3.0;
const JOIN_ACCEL: f64 = 5.0;
const JOIN_SETTLED_ERR: f64 = 0.05;
// Beyond this offset or duration the front object is another car, or the trajectory would be
// fiction for too long: show it as a new vehicle at its measured place.
const JOIN_MAX_ERR: f64 = 25.0;
const JOIN_MAX_TIME: f64 = 10.0;
// A published rear owner that vanished this recently while BSD stays on is the same car.
const OWNER_MEMORY: f64 = 0.5;
// Minimum cluster display separation (d_f + d_r) when both F and R are shown on the same side.
const FR_MIN_GAP_CAR_DISP: f64 = 6.5;
const FR_MIN_GAP_HEAVY_DISP: f64 = 8.5;
// Smoothly ramp gap offsets without 1-tick CAN spikes (front <= 0.8 m/tick disp, rear <= 0.52 m/tick disp).
const FR_GAP_UP_SPEED: f64 = 20.;
const FR_REAR_GAP_UP_SPEED: f64 = 13.;
const FR_GAP_DOWN_SPEED: f64 = 6.;
const FR_GAP_DOWN_TAU: f64 = 0.25;

#[derive(Default)]
pub(super) struct SideDisplay {
    blind: bool,
    warning_until: Option<f64>,
    recent_front: Option<(u64, f64)>,
    join: Option<FrontJoin>,
    bsd_only: Option<BsdOnly>,
    front_gap: Option<GapOffset>,
    rear_gap: Option<GapOffset>,
    owner: Option<RearOwner>,
    retreat: Option<Retreat>,
}

/// The vehicle this side's rear slot actually published, with its displayed range and speed.
#[derive(Clone, Copy)]
struct RearOwner {
    vid: u64,
    x: f64,
    v: f64,
    time: f64,
}

#[derive(Clone, Copy)]
struct GapOffset {
    vid: u64,
    offset: f64,
    time: f64,
}

struct Retreat {
    vid: u64,
    time: f64,
    predicted: f64,
    shown: f64,
}

struct BsdOnly {
    x: f64,
    time: f64,
    off_since: Option<f64>,
    retreating: bool,
    on_since: Option<f64>,
    /// Continues a tracked car that left the rear slot during the same warning: BSD carries no
    /// range, so it holds that car's place instead of replaying the approach as a new car.
    inherited: Option<u64>,
}

struct FrontJoin {
    vid: u64,
    start: f64,
    time: f64,
    x: f64,
    v: f64,
    start_x: f64,
    start_d: f64,
    from_bsd: bool,
    crossed: bool,
}

impl SideDisplay {
    pub(super) fn update(
        &mut self,
        now: f64,
        side: usize,
        blind: bool,
        previous: [Option<EngineSlot>; 5],
        slots: &mut [Option<EngineSlot>; 5],
    ) {
        let front = side + 1;
        let rear = side + 3;
        if blind && !self.blind {
            self.warning_until = Some(now + BSD_GRACE);
        } else if blind {
            self.warning_until = self.warning_until.map(|_| now + BSD_GRACE);
        }
        self.blind = blind;
        // Only the tracker's rear owner, never a synthetic BSD slot or a forward join.
        self.retreat_under_warning(now, slots[rear].as_mut());
        self.update_front_join(now, side, previous[front], previous[rear], slots);
        if let Some(vid) = slots[front].map(|f| f.obj_id) {
            // The car a held warning stood in for is measured ahead again.
            if self
                .bsd_only
                .as_ref()
                .is_some_and(|b| b.inherited == Some(vid))
                || self.owner.is_some_and(|o| o.vid == vid) && slots[rear].is_none()
            {
                self.bsd_only = self.bsd_only.take().filter(|b| b.inherited != Some(vid));
                self.owner = None;
            }
        }
        // A car drawn at the origin ahead is the one the warning is about: no second icon behind.
        let front_at_origin = slots[front].is_some_and(|f| f.x <= BSD_FRONT_REACH);
        self.update_bsd_only(now, side, blind, front_at_origin, &mut slots[rear]);
        self.apply_fr_min_gap(now, side, slots);
        self.owner = match slots[rear].filter(|slot| slot.obj_id != 0) {
            Some(slot) => {
                let v = self
                    .owner
                    .filter(|old| old.vid == slot.obj_id && now > old.time)
                    .map_or(slot.v_s, |old| (slot.x - old.x) / (now - old.time));
                Some(RearOwner {
                    vid: slot.obj_id,
                    x: slot.x,
                    v,
                    time: now,
                })
            }
            None => self.owner.filter(|old| now - old.time <= OWNER_MEMORY),
        };
    }

    // BSD has no range. Move only the icon, keeping the physical prediction for
    // reassociation, velocity, and expiry. Do not integrate the pair gap twice.
    fn retreat_under_warning(&mut self, now: f64, slot: Option<&mut EngineSlot>) {
        let prior = self.retreat.take();
        let Some(rear) = slot.filter(|r| r.obj_id != 0 && r.rear_animated && !r.radar_seen) else {
            return;
        };
        let predicted = rear.x;
        if let Some(old) = prior.filter(|p| p.vid == rear.obj_id) {
            if self.blind {
                let remaining = (old.shown - BSD_START_X).max(0.);
                let dt = (now - old.time).clamp(0., 0.25);
                // At least 2 m/s until braking at 4 m/s², at most 0.8 cluster metres per send.
                let speed = (-rear.v_s).max(2.).min((8. * remaining).sqrt());
                rear.x = old.shown - (speed * dt).min(1.).min(remaining);
            } else {
                // No jump to the uncorrected tracker position when the light goes out.
                rear.x = old.shown + (predicted - old.predicted);
            }
        } else if !self.blind {
            return;
        }
        self.retreat = Some(Retreat {
            vid: rear.obj_id,
            time: now,
            predicted,
            shown: rear.x,
        });
    }

    fn ramp_gap_offset(
        state: &mut Option<GapOffset>,
        now: f64,
        vid: u64,
        target: f64,
        up_speed: f64,
    ) -> f64 {
        let offset = match *state {
            Some(prev) if prev.vid == vid => {
                let dt = (now - prev.time).clamp(0., 0.25);
                if target >= prev.offset {
                    (prev.offset + up_speed * dt).min(target)
                } else if prev.offset - target <= 0.02 {
                    target
                } else {
                    let step = (prev.offset - target) * (1. - (-dt / FR_GAP_DOWN_TAU).exp());
                    (prev.offset - step.min(FR_GAP_DOWN_SPEED * dt)).max(target)
                }
            }
            _ => target,
        };
        *state = Some(GapOffset {
            vid,
            offset,
            time: now,
        });
        offset
    }

    fn apply_fr_min_gap(&mut self, now: f64, side: usize, slots: &mut [Option<EngineSlot>; 5]) {
        let front_idx = side + 1;
        let rear_idx = side + 3;
        let (target_front, target_rear, min_gap) = match (slots[front_idx], slots[rear_idx]) {
            (Some(front), Some(rear)) if rear.obj_id != front.obj_id => {
                let min_gap_disp =
                    if front.kind == VehicleKind::Heavy || rear.kind == VehicleKind::Heavy {
                        FR_MIN_GAP_HEAVY_DISP
                    } else {
                        FR_MIN_GAP_CAR_DISP
                    };
                let d_f = (DISPLAY_SCALE * front.x).max(0.);
                let d_r = (DISPLAY_SCALE * (-rear.x).max(0.)).min(REAR_DISP_MAX);
                if rear.x <= 0. && front.v_s < -0.5 {
                    // Front vehicle is actively approaching/passing ego toward the 0 m origin
                    // while rear is at or behind origin (including first origin-anchored tick):
                    // open the gap rearward so front crosses 0 m cleanly without 1-tick pushback.
                    let min_d_r = (min_gap_disp - d_f).clamp(0., REAR_DISP_MAX);
                    let target_r = ((min_d_r - d_r).max(0.)) / DISPLAY_SCALE;
                    (0., target_r, min_gap_disp)
                } else {
                    let min_x_f =
                        ((min_gap_disp - d_r).max(0.) / DISPLAY_SCALE).min(SIDE_FRONT_LIMIT);
                    ((min_x_f - front.x).max(0.), 0., min_gap_disp)
                }
            }
            _ => (0., 0., 0.),
        };
        if let Some(front) = &mut slots[front_idx] {
            let offset = Self::ramp_gap_offset(
                &mut self.front_gap,
                now,
                front.obj_id,
                target_front,
                FR_GAP_UP_SPEED,
            );
            if offset > 0. {
                front.x = (front.x + offset).min(SIDE_FRONT_LIMIT);
            }
        } else {
            self.front_gap = None;
        }
        // The ramp must never leave the two icons overlapping, including a new front
        // beside an existing rear owner. Remember the actual offset for a smooth release.
        let front = slots[front_idx];
        if let Some(rear) = &mut slots[rear_idx] {
            let mut offset = Self::ramp_gap_offset(
                &mut self.rear_gap,
                now,
                rear.obj_id,
                target_rear,
                FR_REAR_GAP_UP_SPEED,
            );
            if let Some(f) = front.filter(|_| min_gap > 0.) {
                // Enforce the bound after the two independent cereal Float32 conversions.
                let limit = f.x.min(f64::from(f.x as f32)) - min_gap / DISPLAY_SCALE;
                let mut wire_limit = limit as f32;
                if f64::from(wire_limit) > limit {
                    wire_limit = wire_limit.next_down();
                }
                offset = offset.max(rear.x - f64::from(wire_limit));
                if let Some(state) = &mut self.rear_gap {
                    state.offset = offset;
                }
            }
            if offset > 0. {
                rear.x = (rear.x - offset).max(-REAR_DISP_MAX / DISPLAY_SCALE);
            }
        } else {
            self.rear_gap = None;
        }
    }

    fn update_front_join(
        &mut self,
        now: f64,
        side: usize,
        old_front: Option<EngineSlot>,
        old_rear: Option<EngineSlot>,
        slots: &mut [Option<EngineSlot>; 5],
    ) {
        let front = side + 1;
        let rear = side + 3;
        let Some(mut candidate) = slots[front].filter(|_| slots[rear].is_none()) else {
            self.join = None;
            if let Some(slot) = slots[front] {
                self.recent_front = Some((slot.obj_id, now));
            }
            return;
        };
        if self
            .join
            .as_ref()
            .is_some_and(|join| join.vid != candidate.obj_id || candidate.s <= 0.)
        {
            self.join = None;
        }
        if self.join.is_none()
            && old_front
                .is_none_or(|old| old.obj_id != candidate.obj_id && old.s > candidate.s + 10.0)
            && (candidate.radar_seen || candidate.camera_seen)
            && candidate.v_s > 0.
        {
            let measured_rear = old_rear.filter(|old| {
                old.obj_id == candidate.obj_id && old.s < 0. && candidate.s > PASS_BAND
            });
            let bsd_active_or_hold = self.blind
                || self.bsd_only.as_ref().is_some_and(|b| {
                    !b.retreating && b.off_since.is_none_or(|t| now - t < BSD_ONLY_HOLD)
                });
            let from_bsd = old_rear.is_none_or(|old| old.obj_id == 0)
                && bsd_active_or_hold
                && self.warning_until.is_some_and(|until| now <= until)
                && (0. ..=10.).contains(&candidate.s)
                && candidate.s > 0.
                && self
                    .recent_front
                    .is_none_or(|(vid, t)| vid != candidate.obj_id || now - t > BSD_GRACE);
            if measured_rear.is_some() || from_bsd {
                let start_x = measured_rear.map_or_else(
                    || self.bsd_only.as_ref().map_or(BSD_START_X, |b| b.x),
                    |old| old.x.min(0.),
                );
                let start_d =
                    measured_rear.map_or(if side == 0 { -2.8 } else { 2.8 }, |old| old.display_d);
                let v = measured_rear
                    .and_then(|old| self.owner.filter(|o| o.vid == old.obj_id))
                    .map_or(candidate.v_s, |o| o.v.max(0.));
                self.bsd_only = None;
                self.warning_until = None;
                if candidate.x - start_x <= JOIN_MAX_ERR {
                    self.join = Some(FrontJoin {
                        vid: candidate.obj_id,
                        start: now,
                        time: now,
                        x: start_x,
                        v,
                        start_x,
                        start_d,
                        from_bsd,
                        crossed: false,
                    });
                }
            }
        }
        self.recent_front = Some((candidate.obj_id, now));
        let Some(join) = &mut self.join else { return };
        let dt = (now - join.time).clamp(0., 0.25);
        join.time = now;
        let error = candidate.x - join.x;
        let v_target =
            candidate.v_s + (error / JOIN_CATCHUP_TAU).clamp(-JOIN_CATCHUP_MAX, JOIN_CATCHUP_MAX);
        join.v += (v_target - join.v).clamp(-JOIN_ACCEL * dt, JOIN_ACCEL * dt);
        join.x += join.v * dt;
        if (candidate.x - join.x).abs() > JOIN_MAX_ERR || now - join.start > JOIN_MAX_TIME {
            self.join = None;
            return;
        }
        if join.x < 0. {
            let progress = if join.start_x < 0. {
                (1. - join.x / join.start_x).clamp(0., 1.)
            } else {
                1.
            };
            candidate.x = join.x;
            candidate.display_d = join.start_d + progress * (candidate.display_d - join.start_d);
            candidate.rear_animated = true;
            if join.from_bsd {
                candidate.v_s = 0.; // Keep the BSD car white on its way to the origin.
                candidate.kind = super::VehicleKind::Car;
            }
            slots[rear] = Some(candidate);
            slots[front] = None;
            return;
        }
        if !join.crossed {
            // Publish an exact zero on the first front tick.
            join.crossed = true;
            join.x = 0.;
        }
        // The display trails the measurement; it is done once it reaches it.
        let settled = candidate.x - join.x <= JOIN_SETTLED_ERR;
        if !settled {
            candidate.x = join.x;
        }
        slots[front] = Some(candidate);
        if settled {
            self.join = None;
        }
    }

    fn update_bsd_only(
        &mut self,
        now: f64,
        side: usize,
        blind: bool,
        front_at_origin: bool,
        rear: &mut Option<EngineSlot>,
    ) {
        if rear.is_some() {
            self.bsd_only = None;
            return;
        }
        if blind {
            self.warning_until = Some(now + BSD_GRACE);
            match &mut self.bsd_only {
                // Beside a car at 0..2 m ahead the warning is about that car: start no new icon
                // that could surface behind it later.
                None if front_at_origin => {}
                None => {
                    // Without an independent observation, a car that just left the rear slot
                    // under the same warning is not a new arrival from 16 m.
                    let inherited = self.owner.filter(|o| now - o.time <= OWNER_MEMORY);
                    self.bsd_only = Some(BsdOnly {
                        x: inherited.map_or(BSD_FAR_X, |o| o.x.clamp(BSD_FAR_X, 0.)),
                        time: now,
                        off_since: None,
                        retreating: false,
                        on_since: None,
                        inherited: inherited.map(|o| o.vid),
                    });
                }
                Some(bsd) => {
                    bsd.off_since = None;
                    let dt = (now - bsd.time).clamp(0., 0.25);
                    bsd.time = now;
                    // Use the same dwell in both directions; the warning bit remains live.
                    if bsd.retreating && now - *bsd.on_since.get_or_insert(now) >= BSD_ONLY_HOLD {
                        bsd.retreating = false;
                    }
                    let error = BSD_START_X - bsd.x;
                    let step = error * (1. - (-dt / BSD_ONLY_ENTER_TAU).exp());
                    bsd.x = if bsd.retreating || bsd.inherited.is_some() {
                        bsd.x
                    } else if error.abs() <= 0.05_f64.min(BSD_ONLY_ENTER_SPEED * dt) {
                        BSD_START_X
                    } else {
                        bsd.x + step.clamp(-BSD_ONLY_ENTER_SPEED * dt, BSD_ONLY_ENTER_SPEED * dt)
                    };
                }
            }
        } else if let Some(bsd) = &mut self.bsd_only {
            bsd.on_since = None;
            let off_since = *bsd.off_since.get_or_insert(now);
            let dt = (now - bsd.time).clamp(0., 0.25);
            bsd.time = now;
            if now - off_since >= BSD_ONLY_HOLD {
                bsd.retreating = true;
                bsd.inherited = None;
                let error = BSD_FAR_X - bsd.x;
                let step = error * (1. - (-dt / BSD_ONLY_EXIT_TAU).exp());
                bsd.x = (bsd.x + step.clamp(-BSD_ONLY_EXIT_SPEED * dt, BSD_ONLY_EXIT_SPEED * dt))
                    .max(BSD_FAR_X);
                if bsd.x <= BSD_FAR_X + 0.05 {
                    self.bsd_only = None;
                }
            }
        }
        // A car drawn at 0..2 m ahead is the one the warning is about: keep the icon's state, but
        // do not draw it behind that car.
        if let Some(bsd) = self.bsd_only.as_ref().filter(|_| !front_at_origin) {
            let lat = if side == 0 { -2.8 } else { 2.8 };
            *rear = Some(EngineSlot {
                obj_id: 0,
                s: bsd.x,
                d: lat,
                x: bsd.x,
                y: lat,
                display_d: lat,
                rear_animated: true,
                v_s: 0.,
                kind: super::VehicleKind::Car,
                existence_p: 1.,
                last_track_id: None,
                lane_u: if side == 0 { -1. } else { 1. },
                camera_seen: false,
                radar_seen: false,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pure_bsd_icon_approaches_at_half_speed_and_stands_at_nine_metres() {
        let mut display = SideDisplay::default();
        let mut last = None;
        for tick in 0..120 {
            let mut rear = None;
            display.update_bsd_only(f64::from(tick) * 0.05, 1, true, false, &mut rear);
            let x = rear.unwrap().x;
            if let Some(prev) = last {
                // At most 3.75 m/s on the map (3.0 m/s on the cluster).
                assert!(
                    (0. ..=3.75 * 0.05 + 1e-9).contains(&(x - prev)),
                    "{prev} -> {x}"
                );
            }
            last = Some(x);
        }
        assert_eq!(last, Some(-11.25));
        assert_eq!(-0.8 * last.unwrap(), 9.0);
    }

    #[test]
    fn short_relights_during_exit_hold_range_until_a_sustained_warning() {
        let mut display = SideDisplay::default();
        let mut step = |tick, blind| {
            let mut rear = None;
            display.update_bsd_only(f64::from(tick) * 0.05, 0, blind, false, &mut rear);
            rear.unwrap().x
        };
        for tick in 0..80 {
            step(tick, true);
        }
        let mut x = BSD_START_X;
        for tick in 80..160 {
            x = step(tick, false);
        }
        assert!(x < BSD_START_X - 1.);
        for tick in 160..200 {
            assert_eq!(step(tick, tick % 4 != 3), x);
        }
        for tick in 200..360 {
            let next = step(tick, true);
            assert!(next >= x && next - x <= 0.376);
            x = next;
        }
        assert_eq!(x, BSD_START_X);
    }
}
