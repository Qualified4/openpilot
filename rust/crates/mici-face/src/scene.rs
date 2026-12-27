//! The 66 situations of the approved mockup (`mockup.html` SIT table) and their priority layers.

/// Priority layer, highest first: P0 safety warning > P1 driver-monitoring / wheel warning >
/// P2 one-shot driving reaction > P3 driving state > P4 idle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Layer {
    P0,
    P1,
    P2,
    P3,
    P4,
}

macro_rules! scenes {
    ($($variant:ident => ($id:literal, $layer:ident)),+ $(,)?) => {
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum Scene {
            $($variant),+
        }
        impl Scene {
            pub const ALL: [Scene; scenes!(@count $($variant)+)] = [$(Scene::$variant),+];
            /// The mockup id (`mockup.html?s=<id>`).
            pub const fn id(self) -> &'static str {
                match self {
                    $(Scene::$variant => $id),+
                }
            }
            pub const fn layer(self) -> Layer {
                match self {
                    $(Scene::$variant => Layer::$layer),+
                }
            }
        }
    };
    (@count) => { 0 };
    (@count $head:ident $($tail:ident)*) => { 1 + scenes!(@count $($tail)*) };
}

scenes! {
    Sleep => ("sleep", P4),
    Update => ("update", P4),
    Wake => ("wake", P2),
    EgpuLoading => ("egpu_loading", P3),
    EgpuOn => ("egpu_on", P2),
    EgpuFail => ("egpu_fail", P2),
    Boot => ("boot", P4),
    PEgpu => ("p_egpu", P3),
    GearP => ("gear_p", P2),
    Hazard => ("hazard", P3),
    GearD => ("gear_d", P2),
    GearR => ("gear_r", P3),
    Ready => ("ready", P4),
    Engage => ("engage", P2),
    Disengage => ("disengage", P2),
    Cruise => ("cruise", P3),
    Speedup => ("speedup", P2),
    Limit => ("limit", P3),
    Atc => ("atc", P3),
    Curve => ("curve", P3),
    Cam => ("cam", P3),
    Bump => ("bump", P3),
    School => ("school", P3),
    HardAccel => ("hardaccel", P2),
    HardBrake => ("hardbrake", P2),
    LeadBrake => ("lead_brake", P2),
    BrakeRelief => ("brake_relief", P2),
    Lead => ("lead", P3),
    Stop => ("stop", P3),
    TrafficLight => ("tlight", P3),
    Go => ("go", P2),
    BlinkOnly => ("blink_only", P3),
    BlinkTurn => ("blink_turn", P3),
    Lane => ("lane", P3),
    Bsd => ("bsd", P3),
    DmLook => ("dmlook", P3),
    Phone => ("phone", P1),
    Distracted => ("distracted", P1),
    Hands => ("hands", P1),
    GasOverride => ("gas_override", P3),
    SteerOverride => ("steer_override", P3),
    Cutin => ("cutin", P2),
    LaneBlocked => ("lane_blocked", P2),
    Hold => ("hold", P3),
    Resume => ("resume", P2),
    StatLead => ("stat_lead", P2),
    Personality => ("personality", P2),
    Bookmark => ("bookmark", P2),
    Unresp => ("unresp", P1),
    Ldw => ("ldw", P2),
    SteerSat => ("steer_sat", P0),
    Aeb => ("aeb", P0),
    Impact => ("impact", P0),
    NoEngage => ("noengage", P2),
    RebootReq => ("reboot_req", P4),
    Device => ("device", P0),
    Calib => ("calib", P4),
    Recalib => ("recalib", P4),
    CalibFail => ("calib_fail", P0),
    HoldRefuse => ("hold_refuse", P2),
    DmSearch => ("dm_search", P3),
    DmFound => ("dm_found", P2),
    DmLost => ("dm_lost", P1),
    Lockout => ("lockout", P1),
    Fcw => ("fcw", P0),
    Takeover => ("takeover", P0),
    Fault => ("fault", P0),
    PassLook => ("pass_look", P2),
    ParkWake => ("park_wake", P2),
    TouchWake => ("touch_wake", P2),
    TunnelEntry => ("tunnel_entry", P3),
    TunnelExit => ("tunnel_exit", P3),
    ParkProximity => ("park_proximity", P2),
    // no longer played: clear sensors let the eyes settle inside the same motion (`ultra`)
    ParkClear => ("park_clear", P2),
    Greeting => ("greeting", P2),
    TapReact => ("tap_react", P3),
    Pet => ("pet", P2),
    Tickle => ("tickle", P2),
    GazeMatch => ("gaze_match", P3),
    DriveBreak => ("drive_break", P3),
    GapBand => ("gap_band", P3),
}

impl Scene {
    /// Scenes during which openpilot is engaged (mockup `ENGAGED`): the set speed rests in the corner.
    pub const fn engaged_scene(self) -> bool {
        matches!(
            self,
            Scene::Atc
                | Scene::DmLost
                | Scene::GasOverride
                | Scene::SteerOverride
                | Scene::Cutin
                | Scene::LaneBlocked
                | Scene::Hold
                | Scene::Resume
                | Scene::StatLead
                | Scene::Personality
                | Scene::Bookmark
                | Scene::Unresp
                | Scene::Ldw
                | Scene::SteerSat
                | Scene::Aeb
                | Scene::LeadBrake
                | Scene::BlinkOnly
                | Scene::BlinkTurn
                | Scene::Fcw
                | Scene::HardBrake
                | Scene::BrakeRelief
                | Scene::HardAccel
                | Scene::TrafficLight
                | Scene::Phone
                | Scene::Cruise
                | Scene::Speedup
                | Scene::Limit
                | Scene::Curve
                | Scene::Lead
                | Scene::Stop
                | Scene::Go
                | Scene::Lane
                | Scene::Bsd
                | Scene::DmLook
                | Scene::Distracted
                | Scene::Hands
                | Scene::Cam
                | Scene::Bump
                | Scene::School
                | Scene::PassLook
                | Scene::TunnelEntry
                | Scene::TunnelExit
                | Scene::TapReact
                | Scene::Pet
                | Scene::Tickle
                | Scene::GazeMatch
                | Scene::DriveBreak
                | Scene::GapBand
        )
    }
}
