use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct SyncData {
    pub timestamp: u64,
    pub frame_id_offset: u64,
    pub staggered: bool,
    /// commaai #39378: this frame came one frame period after the camera's previous one.
    pub settled: bool,
}

const FRAME_PERIOD_NS: u64 = 50_000_000;
const SYNC_TOLERANCE_NS: u64 = 200_000;

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct SyncTransition {
    pub synchronized: bool,
    pub timed_out: bool,
}

#[derive(Debug, Serialize)]
pub struct FrameSync {
    enabled_camera_count: usize,
    synced: bool,
    cameras: BTreeMap<i32, SyncData>,
    transition: SyncTransition,
}

impl FrameSync {
    pub fn new(enabled_camera_count: usize) -> Self {
        Self {
            enabled_camera_count,
            synced: false,
            cameras: BTreeMap::new(),
            transition: SyncTransition::default(),
        }
    }

    pub fn observe(&mut self, camera: i32, raw_id: u64, timestamp: u64, staggered: bool) -> bool {
        self.transition = SyncTransition::default();
        if self.synced {
            return true;
        }
        // The frame that first lands on FSIN is not settled yet; syncing on it can leave
        // the camera's frame IDs off by one for the whole session.
        let settled = self.cameras.get(&camera).is_some_and(|previous| {
            raw_id == previous.frame_id_offset
                && timestamp > previous.timestamp
                && (timestamp - previous.timestamp).abs_diff(FRAME_PERIOD_NS) <= SYNC_TOLERANCE_NS
        });
        self.cameras.insert(
            camera,
            SyncData {
                timestamp,
                frame_id_offset: raw_id.wrapping_add(1),
                staggered,
                settled,
            },
        );
        let aligned = self.cameras.iter().all(|(id, data)| {
            let expected = if staggered != data.staggered {
                FRAME_PERIOD_NS / 2
            } else {
                0
            };
            data.settled
                && (*id == camera
                    || timestamp.abs_diff(data.timestamp).abs_diff(expected) <= SYNC_TOLERANCE_NS)
        });
        if self.cameras.len() == self.enabled_camera_count && aligned {
            self.synced = true;
            self.transition.synchronized = true;
        }
        if raw_id > 40 {
            self.synced = true;
            self.transition.timed_out = true;
        }
        false
    }

    pub fn frame_id(&mut self, camera: i32, raw_id: u64) -> u32 {
        raw_id.wrapping_sub(self.cameras.entry(camera).or_default().frame_id_offset) as u32
    }

    pub fn is_synced(&self) -> bool {
        self.synced
    }

    pub fn enabled_camera_count(&self) -> usize {
        self.enabled_camera_count
    }

    pub fn cameras(&self) -> &BTreeMap<i32, SyncData> {
        &self.cameras
    }

    pub fn transition(&self) -> SyncTransition {
        self.transition
    }
}

#[cfg(test)]
mod settle_tests {
    use super::*;

    const MS: u64 = 1_000_000;

    #[test]
    fn landing_frame_does_not_sync() {
        let mut sync = FrameSync::new(2);
        // Both cameras free-run, then land on FSIN at the same time.
        sync.observe(0, 5, 1_000 * MS, false);
        sync.observe(1, 5, 1_000 * MS, false);
        assert!(!sync.is_synced(), "landing frames are not settled");
        // One period later both cameras are settled and aligned.
        sync.observe(0, 6, 1_050 * MS, false);
        assert!(!sync.is_synced(), "camera 1 has not settled yet");
        sync.observe(1, 6, 1_050 * MS, false);
        assert!(sync.is_synced());
        assert!(sync.transition().synchronized);
        assert_eq!(sync.frame_id(0, 7), 0);
    }

    #[test]
    fn slipped_frame_restarts_settling() {
        let mut sync = FrameSync::new(1);
        sync.observe(0, 5, 1_000 * MS, false);
        // A stray frame start 30 ms later is not one period after the previous frame.
        sync.observe(0, 6, 1_030 * MS, false);
        assert!(!sync.is_synced());
        sync.observe(0, 7, 1_080 * MS, false);
        assert!(sync.is_synced());
    }

    #[test]
    fn timeout_still_syncs_without_settling() {
        let mut sync = FrameSync::new(1);
        sync.observe(0, 41, 1_000 * MS, false);
        assert!(sync.is_synced());
        assert!(sync.transition().timed_out);
    }
}
