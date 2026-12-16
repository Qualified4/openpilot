use super::{corner::Corner, Hyundai};
use crate::{base::Base, data::Data, Error};
use openpilot_can::Packet;

impl Hyundai {
    pub fn update(&mut self, base: &mut Base, packets: &[Packet]) -> Result<Option<Data>, Error> {
        base.frame += 1;
        if self.radar_off_can
            || (self.bosch.is_none()
                && self.rcp_tracks.is_none()
                && self.rcp_scc.is_none()
                && self.rcp_corner_objects.is_none()
                && self.rcp_corner_objects_180.is_none())
        {
            return Ok(base.fallback());
        }
        if let Some(reader) = &mut self.rcp_scc {
            reader.update(packets, &mut self.updated_scc)?;
        }
        let mut track_ready = if let Some(bosch) = self.bosch.as_mut() {
            bosch.update(base.v_ego, packets, || {
                let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
                time.tv_sec * 1_000_000_000 + time.tv_nsec
            })?
        } else {
            false
        };
        let mut layout_ready = !self.check_3a5;
        if self.radar_tracks {
            if let Some(reader) = &mut self.rcp_tracks {
                reader.update(packets, &mut self.updated_tracks)?;
                if self.check_3a5 {
                    layout_ready = layout_3a5(&reader.parser.raw);
                }
                track_ready = self.updated_tracks.contains(self.trigger_msg_tracks);
            }
        }
        let mut corner_ready = false;
        if let Some(reader) = &mut self.rcp_corner_objects {
            reader.update(packets, &mut self.updated_corner_objects)?;
            corner_ready = self
                .updated_corner_objects
                .contains(self.trigger_msg_corner_objects);
        }
        let mut corner_180_ready = false;
        if let Some(reader) = &mut self.rcp_corner_objects_180 {
            reader.update(packets, &mut self.updated_corner_objects_180)?;
            corner_180_ready = self
                .updated_corner_objects_180
                .contains(self.trigger_msg_corner_objects_180);
        }
        let scc_ready = (!self.radar_tracks || self.bosch.is_some() || !layout_ready)
            && base.frame.is_multiple_of(5)
            && self.rcp_scc.is_some();
        if track_ready && self.rcp_tracks.is_some() {
            if layout_ready {
                self.update_front(base)?;
            } else {
                // Keep the SCC cadence while waiting for a full 24-byte fingerprint.
                track_ready = false;
            }
            self.updated_tracks.clear();
        }
        if corner_ready {
            self.update_corner(base, Corner::Radar235)?;
            self.corner_object_missed_updates = 0;
            self.updated_corner_objects.clear();
        }
        if corner_180_ready {
            self.update_corner(base, Corner::Radar180)?;
            self.corner_object_180_missed_updates = 0;
            self.updated_corner_objects_180.clear();
        }
        let bosch_front_only = self.bosch.is_some() && self.radar_track_mode == 1;
        let publish_ready = if bosch_front_only {
            base.frame.is_multiple_of(5)
        } else if self.bosch.is_some() {
            scc_ready
        } else {
            track_ready || scc_ready
        };
        if !publish_ready {
            return Ok(None);
        }
        if !layout_ready {
            for id in 32..32 + u64::from(self.radar_msg_count) {
                if let Some(point) = base.pts.get_mut(&id) {
                    point.measured = false;
                    super::front::clear_front(point, base.v_ego);
                }
            }
        }
        if self.rcp_scc.is_some() {
            self.update_scc(base)?;
        }
        if self.rcp_corner_objects.is_some() {
            if !self.updated_corner_objects.is_empty() {
                self.update_corner(base, Corner::Radar235)?;
                self.corner_object_missed_updates = 0;
            } else {
                self.corner_object_missed_updates += 1;
                if self.corner_object_missed_updates > 10 {
                    self.clear_corner(base, Corner::Radar235)?;
                }
            }
        }
        if self.rcp_corner_objects_180.is_some() {
            if !self.updated_corner_objects_180.is_empty() {
                self.update_corner(base, Corner::Radar180)?;
                self.corner_object_180_missed_updates = 0;
            } else {
                self.corner_object_180_missed_updates += 1;
                if self.corner_object_180_missed_updates > 10 {
                    self.clear_corner(base, Corner::Radar180)?;
                }
            }
        }
        self.updated_scc.clear();
        self.updated_corner_objects.clear();
        self.updated_corner_objects_180.clear();
        self.updated_corner_objects_430.clear();
        let mut data = Data::default();
        data.errors.wrong_config = self.bosch.as_ref().is_some_and(|b| b.provider.wrong_config);
        let parser_error = (self.radar_tracks
            // Allow ten 20 Hz SCC publications for the initial A-CAN fingerprint.
            // Missing addresses and wrong DLC must both surface during SCC fallback.
            && (layout_ready || base.frame >= 50)
            && self
                .rcp_tracks
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid() || !layout_ready))
            || (!bosch_front_only
                && !self.corner_objects_available
                && self
                    .rcp_scc
                    .as_mut()
                    .is_some_and(|reader| !reader.parser.can_valid()))
            || self
                .rcp_corner_objects
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid())
            || self
                .rcp_corner_objects_180
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid());
        data.errors.can_error =
            self.bosch.as_ref().is_some_and(|b| b.provider.can_error) || parser_error;
        data.points_present = true;
        data.points = base
            .pts
            .values()
            .filter(|point| point.measured)
            .cloned()
            .collect();
        Ok(Some(data))
    }
}

fn layout_3a5(raw: &std::collections::BTreeMap<u32, Vec<u8>>) -> bool {
    (0x3a5..=0x3c4).all(|address| raw.get(&address).is_some_and(|frame| frame.len() == 24))
}

#[test]
fn requires_all_32_acan_addresses_at_24_bytes() {
    let mut raw = (0x3a5..=0x3c4).map(|addr| (addr, vec![0; 24])).collect();
    assert!(layout_3a5(&raw));
    raw.insert(0x3ac, vec![0; 32]);
    assert!(!layout_3a5(&raw));
    raw.remove(&0x3ac);
    assert!(!layout_3a5(&raw));
}
