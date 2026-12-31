mod bump_crossing;
mod detection;
mod gas;
mod gps;
mod projection;
#[cfg(test)]
mod section_replay;
pub mod settings;
mod speed;
mod tick;
mod turn;
pub mod types;
mod vehicle_turn;
pub use bump_crossing::PoseSample;
pub use projection::TrafficAction;
pub use tick::Decision;
pub use turn::turn_mapping;
mod description;
use crate::navigation::Projected;
use serde::Serialize;
use std::collections::VecDeque;
pub use types::*;

#[derive(Clone, Debug, Serialize)]
pub struct CarrotServ {
    pub nav: NavigationState,
    pub speed: SpeedState,
    pub gps: GpsState,
    pub command: CommandState,
    pub settings: settings::Settings,
    pub projected: Option<Projected>,
    pub sequences: [u64; 6],
    pub session_id: String,
    pub off_route: bool,
    pub navi_active: bool,
    pub has_control: bool,
    pub road_limit_valid: bool,
    pub traffic_active: bool,
    pub disabled_safety: Option<(
        crate::sources::Source,
        String,
        Option<crate::sources::SafetyItem>,
        Option<crate::sources::SafetyItem>,
    )>,
    pub detection: VecDeque<Detection>,
    pub traffic_light_count: i64,
    pub traffic_state: i64,
    #[serde(skip)]
    corner_peak: f64,
    #[serde(skip)]
    corner_exit_direction: Option<f64>,
    #[serde(skip)]
    navi_corner_exit_direction: Option<f64>,
    /// The next curve of the stock navigation route, for plannerd's approach by distance.
    #[serde(skip)]
    pub curve_ahead: Option<crate::navi_curve::CurveAhead>,
    #[serde(skip)]
    navi_curve_emitted: Option<(f64, f64, f64)>,
    #[serde(skip)]
    gas_lifted_limits: u8,
    #[serde(skip)]
    corner_last_tick: Option<f64>,
    #[serde(skip)]
    pub main_text_python_json: Option<String>,
    #[serde(skip)]
    vehicle_turn: vehicle_turn::VehicleTurn,
    #[serde(skip)]
    bump_crossing: bump_crossing::BumpCrossing,
}

impl CarrotServ {
    pub fn new(settings: settings::Settings) -> Self {
        Self {
            nav: NavigationState::default(),
            speed: SpeedState::default(),
            gps: GpsState {
                position_source: "none",
                ..GpsState::default()
            },
            command: CommandState::default(),
            settings,
            projected: None,
            sequences: [0; 6],
            session_id: String::new(),
            off_route: false,
            navi_active: false,
            has_control: false,
            road_limit_valid: false,
            traffic_active: false,
            disabled_safety: None,
            detection: VecDeque::new(),
            traffic_light_count: -1,
            traffic_state: 0,
            corner_peak: 0.,
            corner_exit_direction: None,
            navi_corner_exit_direction: None,
            curve_ahead: None,
            navi_curve_emitted: None,
            gas_lifted_limits: 0,
            corner_last_tick: None,
            main_text_python_json: None,
            vehicle_turn: vehicle_turn::VehicleTurn::default(),
            bump_crossing: bump_crossing::BumpCrossing::default(),
        }
    }

    pub fn safety_identity(
        &self,
    ) -> Option<(
        crate::sources::Source,
        String,
        Option<crate::sources::SafetyItem>,
        Option<crate::sources::SafetyItem>,
    )> {
        self.projected
            .as_ref()?
            .selection
            .snapshot
            .as_ref()
            .map(|s| {
                (
                    s.source,
                    s.session_id.clone(),
                    s.control.safety.clone(),
                    s.control.secondary_safety.clone(),
                )
            })
    }
}

pub mod gps_sources;
