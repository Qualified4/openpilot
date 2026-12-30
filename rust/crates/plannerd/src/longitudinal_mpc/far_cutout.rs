//! Watches a lead between 60 and 80 m for a sideways exit. Observation only: nothing here reaches
//! the plan. radarState's own cut-out prediction stops at 60 m.
use crate::lead::Lead;
use std::collections::VecDeque;

const NEAR: f64 = 60.;
const FAR: f64 = 80.;
const WINDOW_NS: u64 = 400_000_000;
const REPORT_NS: u64 = 500_000_000;

/// The first condition that would keep an exit from being trusted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Block {
    None,
    SlowCar,
    SlowLead,
    HardBraking,
    ShortHistory,
    Centered,
    NotLeaving,
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    stamp: u64,
    path: f64,
}

#[derive(Default)]
pub(super) struct FarCutout {
    track: i32,
    history: VecDeque<Sample>,
    reported: Option<(u64, i32, Block)>,
}

impl FarCutout {
    /// A line for the log when the verdict changes.
    pub fn update(&mut self, lead: &Lead, stamp: u64, speed: f64) -> Option<String> {
        if !lead.status || !lead.radar || !(NEAR..=FAR).contains(&lead.d_rel) {
            self.history.clear();
            return None;
        }
        let last = self.history.back().map_or(0, |sample| sample.stamp);
        if stamp <= last && self.track == lead.radar_track_id {
            return None;
        }
        if self.track != lead.radar_track_id || stamp - last > WINDOW_NS {
            self.history.clear();
            self.track = lead.radar_track_id;
        }
        self.history.push_back(Sample {
            stamp,
            path: lead.d_path,
        });
        while self
            .history
            .front()
            .is_some_and(|sample| stamp - sample.stamp > WINDOW_NS)
        {
            self.history.pop_front();
        }
        let count = self.history.len() as f64;
        let mean = self.history.iter().map(|s| s.path).sum::<f64>() / count;
        let variance = self
            .history
            .iter()
            .map(|s| (s.path - mean).powi(2))
            .sum::<f64>()
            / count;
        let span = self.history.front().map_or(0, |s| stamp - s.stamp) as f64 * 1e-9;
        let rate = self.history.front().map_or(0., |s| {
            lead.d_path.signum() * (lead.d_path - s.path) / span.max(0.05)
        });
        let block = if speed < 5. {
            Block::SlowCar
        } else if lead.v_lead <= 4. {
            Block::SlowLead
        } else if lead.a_lead_k < -2.5 {
            Block::HardBraking
        } else if self.history.len() < 5 || span < 0.25 {
            Block::ShortHistory
        } else if lead.d_path.abs() < 0.35 {
            Block::Centered
        } else if rate < 0.35 {
            Block::NotLeaving
        } else {
            Block::None
        };
        if self.reported.is_some_and(|(at, track, before)| {
            track == self.track && (before == block || stamp.saturating_sub(at) < REPORT_NS)
        }) {
            return None;
        }
        self.reported = Some((stamp, self.track, block));
        Some(format!(
            "far cutout: track {} d {:.1} dPath {:.2} var {variance:.4} rate {rate:.2} aLead {:.2} leaving {} block {block:?}",
            self.track,
            lead.d_rel,
            lead.d_path,
            lead.a_lead_k,
            block == Block::None,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(distance: f64, accel: f64, side: f64) -> Vec<String> {
        let mut watch = FarCutout::default();
        (1..40_u32)
            .filter_map(|tick| {
                let lead = Lead {
                    status: true,
                    radar: true,
                    radar_track_id: 58,
                    d_rel: distance,
                    d_path: side * (0.5 + 0.04 * f64::from(tick)),
                    v_lead: 15.,
                    a_lead_k: accel,
                    ..Lead::default()
                };
                watch.update(&lead, u64::from(tick) * 50_000_000, 20.)
            })
            .collect()
    }

    #[test]
    fn exits_to_either_side_are_noted_and_braking_blocks_them() {
        for side in [-1., 1.] {
            let lines = run(66., -0.5, side);
            assert_eq!(lines.len(), 2, "{lines:?}");
            assert!(lines[1].contains("leaving true"));
        }
        assert!(run(66., -2.6, 1.)
            .iter()
            .all(|line| line.contains("HardBraking")));
    }

    #[test]
    fn leads_outside_the_range_are_not_watched() {
        assert!(run(59., 0., 1.).is_empty());
        assert!(run(81., 0., 1.).is_empty());
    }
}
