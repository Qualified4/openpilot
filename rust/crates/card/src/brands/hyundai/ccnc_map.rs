//! Latest display snapshot; all failures return the existing Rust cluster display.

use super::wire::Values;
use ccnc_map::{
    cmap::{self, MapOut, STATUS_REAR_ANIMATED},
    input::map_events::Event,
    mode0,
    pipeline::STALE_NS,
    radar::lanes::GeometryInput,
    rear::{Number, Slot as DisplaySlot},
    slots::Slot,
    vision::kind::{KIND_BUS, KIND_MOTORCYCLE, KIND_PEDESTRIAN, KIND_TRUCK},
};
use openpilot_cereal::log_capnp::{event, model_data_v2, Desire, LaneChangeState};

const RECOVERY_NS: u64 = 2_000_000_000;
const SLOT_FIELDS: [[&str; 3]; 5] = [
    ["FF_DISTANCE", "FF_LATERAL", "FF_DETECT"],
    ["LF_DETECT_DISTANCE", "LF_DETECT_LATERAL", "LF_DETECT"],
    ["RF_DETECT_DISTANCE", "RF_DETECT_LATERAL", "RF_DETECT"],
    ["LR_DETECT_DISTANCE", "LR_DETECT_LATERAL", "LR_DETECT"],
    ["RR_DETECT_DISTANCE", "RR_DETECT_LATERAL", "RR_DETECT"],
];

#[derive(Clone, Copy, Default)]
enum RearSlot {
    #[default]
    Empty,
    Visible {
        distance: f64,
        vid: u32,
    },
}

type StampedMap = (u64, MapOut);

#[derive(Default)]
pub(super) struct MapLink {
    decoded: Option<(Vec<u8>, Option<StampedMap>)>,
    last: Option<(u64, u32)>,
    healthy_since: Option<u64>,
    recovering: bool,
    held: Option<StampedMap>,
    rear_slots: [RearSlot; 2],
}

impl MapLink {
    fn read(&mut self, bytes: &[u8]) -> Option<StampedMap> {
        if self.decoded.as_ref().is_none_or(|(last, _)| last != bytes) {
            let decoded = Event::read(bytes)
                .zip(cmap::decode(bytes))
                .filter(|(_, map)| {
                    map.valid
                        && map.ego_lane_coord.is_finite()
                        && map.lane_width.is_finite()
                        && map.slots.iter().flatten().all(|slot| {
                            slot.distance.is_finite()
                                && slot.lateral.is_finite()
                                && slot.detect <= 31
                        })
                })
                .map(|(event, map)| (event.stamp, map));
            self.decoded = Some((bytes.to_vec(), decoded));
        }
        self.decoded.as_ref().and_then(|(_, map)| *map)
    }

    pub(super) fn select(&mut self, now: u64, bytes: Option<&[u8]>) -> Option<MapOut> {
        let fresh = |stamp| now.checked_sub(stamp).is_some_and(|age| age <= STALE_NS);
        let candidate = bytes.and_then(|bytes| self.read(bytes));
        let Some((stamp, map)) = candidate.filter(|(stamp, map)| {
            fresh(*stamp)
                && self.last.is_none_or(|(last, _)| *stamp >= last)
                && map.radar_log_mono_time <= *stamp
                && fresh(map.radar_log_mono_time)
        }) else {
            if let Some((_, map)) = self.held.filter(|(stamp, _)| fresh(*stamp)) {
                return Some(map);
            }
            self.held = None;
            self.last = None;
            self.healthy_since = None;
            self.recovering = true;
            self.rear_slots = [RearSlot::Empty; 2];
            return None;
        };

        if let Some((last, generation)) = self.last {
            if stamp - last > STALE_NS {
                self.recovering = true;
                self.healthy_since = None;
            }
            if map.generation != generation {
                self.healthy_since = None;
            }
        }
        self.last = Some((stamp, map.generation));
        if self.recovering {
            let since = *self.healthy_since.get_or_insert(now);
            self.recovering = now.saturating_sub(since) < RECOVERY_NS;
        }
        self.held = (!self.recovering).then_some((stamp, map));
        if self.recovering {
            self.rear_slots = [RearSlot::Empty; 2];
        }
        self.held.map(|(_, map)| map)
    }

    fn rear_display(&mut self, map: &MapOut, side: usize, target: f64, code: u8) -> (f64, u8) {
        let state = &mut self.rear_slots[side];
        if code == 0 {
            *state = RearSlot::Empty;
            return (0., 0);
        }
        let vid = map.slots[side + 3].map_or(0, |slot| slot.vid);
        let shown = match *state {
            RearSlot::Visible { distance, vid: old } if old == vid => {
                let animated = map.status & STATUS_REAR_ANIMATED[side] != 0;
                let delta = (target - distance) * if animated { 1. } else { 0.2 };
                let shown = distance + delta.clamp(-0.8, 0.8);
                // A skipped map tick can leave the rear icon too close to the new front.
                // Only catch up outward, never extrapolate past the published target.
                if target > distance
                    && map.slots[side + 1].is_some_and(|front| {
                        let heavy =
                            |s: Slot| s.kind_confirmed && matches!(s.kind, KIND_TRUCK | KIND_BUS);
                        let gap = if heavy(front) || map.slots[side + 3].is_some_and(heavy) {
                            8.5
                        } else {
                            6.5
                        };
                        front.detect != 0 && (0.8 * f64::from(front.distance)).max(0.) + shown < gap
                    })
                {
                    target
                } else {
                    shown
                }
            }
            // A different owner starts at its own range on this frame: no slide from the old
            // icon (no ghost) and no blank frames in between.
            _ => target,
        };
        *state = RearSlot::Visible {
            distance: shown,
            vid,
        };
        (shown, code)
    }
}

fn detect_code(slot: Slot) -> u8 {
    match slot.detect {
        detect @ (1 | 2) if slot.kind_confirmed => match slot.kind {
            KIND_TRUCK | KIND_BUS => detect + 4,
            KIND_PEDESTRIAN => detect + 6,
            KIND_MOTORCYCLE => detect + 10,
            _ => detect + 2,
        },
        detect @ (1 | 2) => detect + 2,
        detect => detect,
    }
}

pub(super) fn apply(values: &mut Values, map: &MapOut, link: &mut MapLink) {
    for (index, ([distance, lateral, detect], slot)) in
        SLOT_FIELDS.into_iter().zip(map.slots).enumerate()
    {
        // The BSD warning travels in 0x161. The rear icon is whatever the map drew: a slot the
        // map left empty stays empty, and a pure warning already has its own 9 m slot.
        let empty = (0., 0., 0);
        let (x, y, code) = slot.map_or(empty, |slot| {
            let signed_y = f64::from(slot.lateral);
            let y = match index {
                0 => (-signed_y).clamp(-6.4, 6.3),
                1 | 3 => signed_y.clamp(0., 12.7),
                _ => (-signed_y).clamp(0., 12.7),
            };
            let x = f64::from(slot.distance);
            let distance = if index < 3 {
                (0.8 * x).clamp(0., 204.7)
            } else {
                (-0.8 * x).clamp(0., 25.5)
            };
            (distance, y, detect_code(slot))
        });
        let (x, code) = if index >= 3 {
            link.rear_display(map, index - 3, x, code)
        } else {
            (x, code)
        };
        values.insert(distance.into(), x);
        values.insert(lateral.into(), y);
        values.insert(detect.into(), f64::from(code));
    }
}

pub(super) fn position_motion(
    display: &crate::core::ApplyInput<'_>,
    first_lead: Option<&super::lead::Lead>,
) -> mode0::Motion {
    let yaw = (|| {
        let topic = display.subscribers?.topic("livePose").ok()?;
        if !topic.valid || !topic.alive || topic.log_mono_time > display.monotonic_ns {
            return None;
        }
        let event::Which::LivePose(pose) = topic.event().ok()?.which().ok()? else {
            return None;
        };
        let rate = pose.ok()?.get_angular_velocity_device().ok()?;
        let yaw = -f64::from(rate.get_z());
        (rate.get_valid() && yaw.is_finite()).then_some(yaw)
    })();
    let lead = first_lead
        .filter(|lead| lead.status && lead.d_rel.is_finite() && lead.y_rel.is_finite())
        .map(|lead| (lead.d_rel, lead.y_rel));
    mode0::Motion { yaw, lead }
}

pub(super) fn draw_local(
    renderer: &mut mode0::LocalDisplay,
    mode: mode0::PositionMode,
    input: mode0::Input<'_>,
    model: Option<&mode0::Model>,
    lane_positions: [f64; 2],
    original: &Values,
) -> [DisplaySlot; 5] {
    renderer.draw(
        input,
        mode,
        model,
        lane_positions,
        SLOT_FIELDS.map(|[distance, lateral, detect]| {
            let field = |name| original.get(name).copied().map(Number::Float);
            DisplaySlot {
                distance: field(distance),
                lateral: field(lateral),
                detect: field(detect),
            }
        }),
    )
}

pub(super) fn update_model(
    current: &mut Option<mode0::Model>,
    now: u64,
    input: Option<(u64, model_data_v2::Reader<'_>)>,
) {
    if input.is_none() {
        *current = None;
    }
    let fresh = |stamp| now.checked_sub(stamp).is_some_and(|age| age <= STALE_NS);
    if let Some((stamp, data)) = input
        .filter(|(stamp, _)| fresh(*stamp) && current.as_ref().is_none_or(|old| *stamp > old.stamp))
    {
        if let Ok(model) = read_model(stamp, data) {
            *current = Some(model);
        }
    }
    if current.as_ref().is_some_and(|model| !fresh(model.stamp)) {
        *current = None;
    }
}

fn read_model(stamp: u64, data: model_data_v2::Reader<'_>) -> Result<mode0::Model, capnp::Error> {
    let geometry = GeometryInput {
        lines: data
            .get_lane_lines()?
            .iter()
            .take(4)
            .map(|line| {
                Ok((
                    line.get_x()?.iter().map(f64::from).collect(),
                    line.get_y()?.iter().map(f64::from).collect(),
                ))
            })
            .collect::<Result<_, capnp::Error>>()?,
        probs: data
            .get_lane_line_probs()?
            .iter()
            .take(4)
            .map(f64::from)
            .collect(),
        edges: data
            .get_road_edges()?
            .iter()
            .take(2)
            .map(|line| {
                Ok((
                    line.get_x()?.iter().map(f64::from).collect(),
                    line.get_y()?.iter().map(f64::from).collect(),
                ))
            })
            .collect::<Result<_, capnp::Error>>()?,
    };
    let meta = data.get_meta()?;
    let state = meta.get_lane_change_state().unwrap_or(LaneChangeState::Off);
    let path = data.get_position()?;
    let path_std = path.get_y_std()?.iter().map(f64::from).collect();
    let path = (
        path.get_x()?.iter().map(f64::from).collect(),
        path.get_y()?.iter().map(f64::from).collect(),
    );
    let mut leads = Vec::new();
    let mut first_lead = None;
    for (index, lead) in data.get_leads_v3()?.iter().enumerate() {
        let x = lead
            .get_x()?
            .iter()
            .next()
            .map(f64::from)
            .filter(|v| v.is_finite());
        let y = lead
            .get_y()?
            .iter()
            .next()
            .map(f64::from)
            .filter(|v| v.is_finite());
        if let Some((x, y)) = x.zip(y) {
            let v = lead
                .get_v()?
                .iter()
                .next()
                .map(f64::from)
                .filter(|v| v.is_finite());
            leads.push((x - 1.52, -y, v, f64::from(lead.get_prob())));
            if index == 0 && lead.get_prob() >= 0.5 {
                first_lead = Some((x - 1.52, -y));
            }
        }
    }
    Ok(mode0::Model {
        stamp,
        geometry,
        path,
        path_std,
        road_edge_stds: data
            .get_road_edge_stds()?
            .iter()
            .take(2)
            .map(f64::from)
            .collect(),
        first_lead,
        yaw: data
            .get_orientation_rate()?
            .get_z()?
            .iter()
            .next()
            .map_or(f64::NAN, |z| -f64::from(z)),
        lane_change_direction: match meta.get_desire() {
            Ok(Desire::LaneChangeLeft) => Some(0),
            Ok(Desire::LaneChangeRight) => Some(1),
            _ => None,
        },
        lane_change_active: matches!(
            state,
            LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
        ),
        lane_change_pending: state != LaneChangeState::Off,
        leads,
    })
}

pub(super) fn apply_local(values: &mut Values, slots: &[DisplaySlot; 5]) {
    for (fields, slot) in SLOT_FIELDS.into_iter().zip(slots) {
        for (field, number) in fields
            .into_iter()
            .zip([slot.distance, slot.lateral, slot.detect])
        {
            if let Some(number) = number.filter(|number| number.value().is_finite()) {
                values.insert(field.into(), number.value());
            }
        }
    }
}

#[cfg(test)]
mod tests;
