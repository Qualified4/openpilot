mod events;
mod limits;
pub mod navi_turn;
pub mod policy;
mod profile;
mod pv5;
pub mod section_average;
pub mod speedcam;
use super::{parameters::setting_int, wire::Values, Error};
use openpilot_params::Params;
pub use profile::{EventType, Profile};

const STATUS_MATCH_METERS: f64 = 40.;
const POSITION_TIMEOUT_NS: u64 = 1_000_000_000;

#[derive(Clone, Debug)]
pub struct Event {
    pub id: u64,
    pub kind: EventType,
    pub speed: f64,
    pub subtype: u8,
    pub target: f64,
    pub path: u8,
    pub cancelled: bool,
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Output {
    pub speed_limit: f64,
    pub speed_limit_distance: f64,
    pub bump_distance: f64,
    /// School control owns the limit. The display uses Navigation::school_active instead.
    pub school_zone: bool,
    pub active: bool,
    pub section_active: bool,
    pub available: bool,
    pub speed: f64,
}

pub struct Input<'a> {
    pub hda: Option<&'a Values>,
    pub position: Option<&'a Values>,
    pub segment: Option<&'a Values>,
    /// Received legacy 0x4B9 length. EV4 carries these signals in a wrapper.
    pub segment_size: usize,
    pub profile: Option<&'a Values>,
    pub status: Option<&'a Values>,
    pub profile_timestamp: u64,
    pub position_timestamp: u64,
    pub segment_timestamp: u64,
    pub hda_timestamp: u64,
    pub status_timestamp: u64,
    pub last_update: u64,
    pub pt_timeout: bool,
    pub forward_motion: bool,
    pub alt_timeout: bool,
    pub hda_size: usize,
    pub status_size: usize,
    pub metric: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SectionWarning {
    Idle,
    Active,
    FirstZero(u64),
    Passed,
}

pub struct Navigation {
    section_warning: SectionWarning,
    pub stock_section: section_average::StockSection,
    pub camera_policy: speedcam::SpeedcamPolicy,
    /// KIA_PV5: wrapped 0x364/0x093 with the 0x380 section status.
    pub wrapped: bool,
    /// KIA_EV4 (carrot 693efb885/e48fff204): wrapped 0x364/0x099/0x093;
    /// position stays on 0x4B4.
    pub ev4: bool,
    pub total_distance: f64,
    pub speed_limit_distance: f64,
    pub virtual_1m_floor: bool,
    pub distance_time: f64,
    pub mode: i32,
    pub school_control: bool,
    pub params_counter: u32,
    pub events: Vec<Event>,
    pub segment_timestamp: u64,
    pub profile_timestamp: u64,
    pub available: bool,
    pub route_reset_timestamp: u64,
    pub route_state: u8,
    pub route_path: Option<u8>,
    pub road_class: u8,
    road_path: Option<u8>,
    road_segments: Vec<(f64, u8)>,
    road_progress: Option<(u64, f64)>,
    pub camera_target: Option<f64>,
    pub camera_event: Option<Event>,
    pub camera_speed: f64,
    pub camera_status_target: Option<f64>,
    pub speed_zone_active: bool,
    pub speed_zone_speed: f64,
    pub school_active: bool,
    pub school_start_distance: f64,
    school_profile_timestamp: u64,
    pub pv5_section_previous: bool,
    pub pv5_completed_speed: f64,
    next_event: u64,
    /// State discarded by a `0x4B9 route=2` that a same-path return can restore.
    reroute: Option<profile::Reroute>,
    /// Set for one cycle when a same-path re-search was restored.
    pub reroute_restored: bool,
    /// Why the last raise cap was not published, if any.
    pub raise_block: Option<&'static str>,
    pub raise_block_logged: Option<&'static str>,
}

impl Navigation {
    pub fn new(wrapped: bool, ev4: bool, settings: &Params) -> Result<Self, Error> {
        Ok(Self::with(
            wrapped,
            ev4,
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.,
            setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3),
            settings.get_bool("VehicleNaviSchoolZoneControl")?,
        ))
    }

    fn with(wrapped: bool, ev4: bool, distance_time: f64, mode: i32, school_control: bool) -> Self {
        Self {
            section_warning: SectionWarning::Idle,
            stock_section: Default::default(),
            camera_policy: speedcam::SpeedcamPolicy::default(),
            wrapped,
            ev4,
            total_distance: 0.,
            speed_limit_distance: 0.,
            virtual_1m_floor: false,
            distance_time,
            mode,
            school_control,
            params_counter: 0,
            events: Vec::with_capacity(32),
            segment_timestamp: 0,
            profile_timestamp: 0,
            available: false,
            route_reset_timestamp: 0,
            route_state: 0,
            route_path: None,
            road_class: 7,
            road_path: None,
            road_segments: Vec::new(),
            road_progress: None,
            camera_target: None,
            camera_event: None,
            camera_speed: 0.,
            camera_status_target: None,
            speed_zone_active: false,
            speed_zone_speed: 0.,
            school_active: false,
            school_start_distance: 0.,
            school_profile_timestamp: 0,
            pv5_section_previous: false,
            pv5_completed_speed: 0.,
            next_event: 0,
            reroute: None,
            reroute_restored: false,
            raise_block: None,
            raise_block_logged: None,
        }
    }

    pub fn controlled_access(&self, input: &Input<'_>) -> bool {
        let link = input
            .hda
            .and_then(|data| data.get("LinkClass"))
            .copied()
            .unwrap_or(0.);
        [1., 2., 3.].contains(&link) || [1, 2].contains(&self.road_class)
    }

    /// Valid forward camera points on the confirmed current driving path: `(speed_limit_kph, distance_m)`.
    pub fn forward_camera_points(&self, controlled: bool) -> Vec<(f64, f64)> {
        self.forward_cameras(controlled)
            .map(|e| (e.speed, e.target - self.total_distance))
            .collect()
    }

    fn forward_cameras(&self, controlled: bool) -> impl Iterator<Item = &Event> {
        self.events.iter().filter(move |e| {
            !self.wrapped
                && !self.ev4
                && self.mode != 0
                && self.route_state == 1
                && e.kind == EventType::Camera
                && !e.cancelled
                && Some(e.path) == self.route_path
                && !(controlled && e.speed == 30.)
                && e.speed > 0.
                && e.speed < 255.
                && e.target.is_finite()
                && e.target > self.total_distance
        })
    }

    pub fn clear_events(&mut self) {
        let controlled = [1, 2].contains(&self.road_class);
        self.clear_events_with_controlled(controlled);
    }

    pub(super) fn clear_events_with_controlled(&mut self, controlled: bool) {
        let mut stock = std::mem::take(&mut self.stock_section);
        stock.note_pre_clear_hazards(self, controlled);
        self.stock_section = stock;
        self.section_warning = SectionWarning::Idle;
        self.camera_policy.clear();
        self.events.clear();
        self.camera_target = None;
        self.camera_event = None;
    }
    pub fn clear_school(&mut self) {
        self.school_active = false;
        self.school_start_distance = self.total_distance;
    }
    pub fn clear_speed_zone(&mut self) {
        self.speed_zone_active = false;
        self.speed_zone_speed = 0.;
    }
    pub fn clear_route_filtered(&mut self) {
        if self.mode < 2 {
            return;
        }
        self.section_warning = SectionWarning::Idle;
        self.events.retain(|event| match event.kind {
            EventType::Camera => self.mode == 2,
            EventType::Bump => false,
            EventType::SpeedZone => true,
        });
        if self
            .camera_event
            .as_ref()
            .is_some_and(|cached| !self.events.iter().any(|event| event.id == cached.id))
        {
            self.camera_event = None;
            self.camera_target = None;
        }
        if self.mode == 3 {
            self.clear_speed_zone();
        }
    }

    pub fn refresh(&mut self, settings: &Params) -> Result<bool, Error> {
        self.params_counter += 1;
        if self.params_counter < 100 {
            return Ok(false);
        }
        self.params_counter = 0;
        let distance_time =
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.;
        let changed = distance_time != self.distance_time;
        self.distance_time = distance_time;
        if changed && self.camera_status_target.is_some() {
            self.camera_status_target =
                Some(self.total_distance + self.camera_speed * distance_time);
        }
        let mode = setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3);
        if mode != self.mode {
            self.mode = mode;
            if mode == 0 {
                self.clear_events();
                self.clear_speed_zone();
            } else if mode >= 2 {
                self.clear_route_filtered();
            }
        }
        self.school_control = settings.get_bool("VehicleNaviSchoolZoneControl")?;
        Ok(changed)
    }
}

#[cfg(test)]
mod ev4_tests {
    use super::{Input, Navigation, Output, Values};

    fn input<'a>(segment: Option<&'a Values>, segment_ts: u64, hda_ts: u64) -> Input<'a> {
        Input {
            hda: None,
            position: None,
            segment,
            segment_size: 8,
            profile: None,
            status: None,
            profile_timestamp: 0,
            position_timestamp: 0,
            segment_timestamp: segment_ts,
            hda_timestamp: hda_ts,
            status_timestamp: 0,
            last_update: segment_ts.max(hda_ts),
            pt_timeout: false,
            forward_motion: true,
            alt_timeout: false,
            hda_size: 0,
            status_size: 0,
            metric: true,
        }
    }

    fn segment(bytes: [u8; 8]) -> Values {
        (1..=8)
            .map(|i| (format!("BYTE_{i}").into(), f64::from(bytes[i - 1])))
            .collect()
    }

    #[test]
    fn ev4_stock_navigation_is_available_from_its_hda_info() {
        for (ev4, expected) in [(true, true), (false, false)] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            let mut output = Output::default();
            navigation
                .update_events(&input(None, 0, 1_000), &mut output, false, false)
                .expect("update");
            assert_eq!(output.available, expected, "ev4 {ev4}");
        }
    }

    #[test]
    fn segment_padding_preserves_route_events_without_renewing_the_route() {
        // BYTE_3 bit 6 is route state 1 (on route).
        let route = segment([0, 0, 0x40, 0, 0, 0, 0, 0]);
        let padding = segment([0xff; 8]);
        for ev4 in [false, true] {
            let mut navigation = Navigation::with(false, ev4, 3., 3, false);
            navigation
                .update_route(&input(Some(&route), 100, 0))
                .expect("route");
            assert_eq!(navigation.route_state, 1);
            navigation.add_event(super::EventType::Bump, 0., 6, 100);
            navigation
                .update_route(&input(Some(&padding), 200, 0))
                .expect("padding");
            assert_eq!(navigation.segment_timestamp, 100);
            assert_eq!(navigation.route_state, 1);
            assert_eq!(navigation.events.len(), 1);
            navigation
                .update_route(&input(Some(&padding), 2_000_000_101, 0))
                .expect("expired");
            assert_eq!(navigation.route_state, 0);
            assert!(navigation.events.is_empty());
        }
    }

    #[test]
    fn legacy_route_end_requires_a_complete_nonpadding_segment() {
        let route = segment([0, 0, 0x40, 0, 0, 0, 0, 0]);
        // A short CAN payload can decode to these same DBC values (missing byte = 0).
        let end = segment([255, 255, 255, 255, 255, 255, 255, 0]);
        let mut navigation = Navigation::with(false, false, 3., 3, false);
        navigation
            .update_route(&input(Some(&route), 100, 0))
            .unwrap();
        navigation.add_event(super::EventType::Bump, 0., 6, 100);
        for size in [0, 7, 12] {
            let mut malformed = input(Some(&end), 200, 0);
            malformed.segment_size = size;
            navigation.update_route(&malformed).unwrap();
            assert_eq!(
                (navigation.route_state, navigation.segment_timestamp),
                (1, 100)
            );
            assert_eq!(navigation.events.len(), 1);
        }
        navigation.update_route(&input(Some(&end), 300, 0)).unwrap();
        assert_eq!(
            (navigation.route_state, navigation.segment_timestamp),
            (3, 300)
        );
        assert!(navigation.events.is_empty());
    }
}
