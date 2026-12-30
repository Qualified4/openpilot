//! carrot PR580 `CcncClusterDisplay` / `CcncTrafficBackground` (hyundaicanfd.py):
//! make the stock CCNC cluster (0x161 / 0x162) show openpilot's state the way
//! the stock HDA2 display does. Both keys default to 0, which turns off only
//! the items gated on them. Evidence and per-value cluster tests are in
//! carrot's comments; the values below are copied unchanged.
use super::{wire::Values, Error};

/// 0x161 LANELINE_*: draws nothing on the IONIQ 5 PE cluster (not a DBC value).
pub const LANE_LINE_UNSEEN: f64 = 14.;
/// model laneLineProbs at low speed: parking 0.01..0.04, city stops 0.13..0.22.
const LANE_HIDE_PROB: f64 = 0.08;
const LANE_SHOW_PROB: f64 = 0.12;
const LANE_HIDE_FRAMES: u32 = 100;
/// 0x162 bit 188 (no DBC name): the HDP icon. Stock never sets it.
pub const HDP_ICON_BIT: usize = 188;
/// ALERTS_5 19 "always be ready to drive", 21 "HDP released".
const ENGAGE_POPUP: f64 = 19.;
const DISENGAGE_POPUP: f64 = 21.;
const ENGAGE_POPUP_FRAMES: u32 = 200;
/// Stock pairs CHECK_SURROUNDINGS with SOUNDS_4 2 (double chime) for ~1 s.
const CHIME_TEXT: (&str, f64) = ("ALERTS_3", 18.);
const CHIME_FRAMES: u32 = 100;

/// openpilot alert -> cluster text, keyed by event name. Cruise released and
/// the R-gear disengage are not mirrored: the cluster shows its own text.
fn alert_text(alert_type: &str) -> Option<(&'static str, f64)> {
    let name = alert_type.split('/').next().unwrap_or_default();
    Some(match name {
        "speedTooHigh" => ("ALERTS_4", 83.),
        "steerUnavailable" => ("ALERTS_5", 9.),
        "accFaulted" => ("ALERTS_5", 4.),
        "steerSaturated" => ("ALERTS_3", 18.),
        "controlsMismatch"
        | "canError"
        | "canBusMissing"
        | "vehicleSensorsInvalid"
        | "relayMalfunction"
        | "locationdPermanentError"
        | "paramsdPermanentError" => ("ALERTS_4", 147.),
        _ => return None,
    })
}

/// Of the texts above only ALERTS_5 9 is missing from the shared CAN-FD DBC.
fn dbc_listed(text: (&str, f64)) -> bool {
    text != ("ALERTS_5", 9.)
}

/// Clusters seen to draw values the DBC does not name (ALERTS_5 9, 0x162
/// bit 188, dashed lane codes 8/10): IONIQ 5 PE, GN7, EV4.
pub fn non_dbc_car(candidate: &str) -> bool {
    matches!(
        candidate,
        "HYUNDAI_IONIQ_5_PE" | "HYUNDAI_AZERA_7TH_GEN" | "KIA_EV4"
    )
}

/// IONIQ 9 / EV9 drew no line for a non-DBC lane code: they keep the
/// previous lane values instead of the unseen code 14.
pub fn lane_wip_car(candidate: &str) -> bool {
    matches!(candidate, "HYUNDAI_IONIQ_9" | "KIA_EV9")
}

/// The dashed codes seen on the IONIQ 5 PE cluster: 8 white, 10 green.
pub fn dashed_lane_line(color: f64, lane_line: i16, non_dbc: bool) -> f64 {
    if non_dbc && lane_line.div_euclid(10) > 0 && matches!(lane_line.rem_euclid(10), 0 | 5) {
        if color == 2. {
            return 8.;
        }
        if color == 6. {
            return 10.;
        }
    }
    color
}

/// Stop is steady red (5), departure is steady green (8).
pub fn traffic_background(traffic_state: i16) -> Option<f64> {
    match traffic_state {
        1 => Some(5.),
        2 => Some(8.),
        _ => None,
    }
}

/// hudControl.latHudState -> 0x161 LANE_HIGHLIGHT: laneless green, lane mode
/// sky blue, steer warning yellow, saturated red.
fn lane_highlight(lat_hud: u8) -> Option<f64> {
    match lat_hud {
        1 => Some(1.),
        2 => Some(3.),
        3 => Some(4.),
        4 => Some(5.),
        _ => None,
    }
}

/// Stop/go dwell uses the 100 Hz controller clock.
#[derive(Debug, Default)]
pub(super) struct StopGoBackground {
    shown: i16,
    shown_at: Option<u32>,
    want_since: Option<u32>,
    clear_since: Option<u32>,
    move_since: Option<u32>,
    stopped: bool,
    lead_only: bool,
}

impl StopGoBackground {
    pub(super) fn update(
        &mut self,
        frame: u32,
        stop_intent: bool,
        standstill: bool,
        speed: f64,
    ) -> i16 {
        let want = stop_intent || standstill;
        let since = |previous: Option<u32>| previous.unwrap_or(frame);
        self.want_since = want.then(|| since(self.want_since));
        self.clear_since = (!want).then(|| since(self.clear_since));
        self.move_since = (!want && speed > 0.3).then(|| since(self.move_since));
        self.stopped |= standstill && self.shown == 1;

        let ready = |since: Option<u32>, duration| {
            since.is_some_and(|since| frame.wrapping_sub(since) >= duration)
        };
        let dwell = self.shown_at.is_none() || ready(self.shown_at, 150);
        let next = match self.shown {
            1 if dwell && self.stopped && ready(self.move_since, 20) => 2,
            1 if dwell && ready(self.clear_since, 100) => 0,
            1 => 1,
            _ if dwell && ready(self.want_since, 50) => 1,
            2 if ready(self.shown_at, 250) => 0,
            _ => self.shown,
        };
        if next != self.shown {
            self.shown = next;
            self.shown_at = Some(frame);
            self.stopped = false;
        }
        next
    }
}

/// The extended lane display latches a start-up or model-outage popup for
/// 100 sends, even when other alerts occupy the field during that window.
pub(super) struct ModelWarning {
    pending: bool,
    armed: bool,
    sends_left: u8,
}

impl Default for ModelWarning {
    fn default() -> Self {
        Self {
            pending: true,
            armed: false,
            sends_left: 0,
        }
    }
}

impl ModelWarning {
    pub(super) fn update(&mut self, model_present: bool) -> bool {
        if self.pending || (!model_present && self.armed) {
            self.pending = false;
            self.sends_left = 100;
        }
        self.armed = model_present;
        let show = self.sends_left > 0;
        self.sends_left = self.sends_left.saturating_sub(1);
        show
    }
}

/// What one 0x161 frame reads for the display options.
#[derive(Clone, Debug, Default)]
pub struct CcncInput {
    pub display: bool,
    pub traffic_background: bool,
    pub desired_distance: f64,
    pub alert_type: String,
    pub lat_hud: u8,
    /// laneLineProbs[1], [2] when the model has them.
    pub lane_probs: Option<[f64; 2]>,
    pub non_dbc_car: bool,
    pub lane_wip_car: bool,
}

/// The state carrot keeps on `create_ccnc_messages` and its helpers.
#[derive(Debug, Default)]
pub struct CcncDisplay {
    lane_unseen: [(bool, Option<u32>); 2],
    traffic: StopGoBackground,
    was_enabled: Option<bool>,
    popup: (f64, u32),
    chime_shown: Option<(&'static str, f64)>,
    chime_until: u32,
    gap_bars: Option<f64>,
    gap_popup_until: u32,
    speed_limit_since: Option<u32>,
}

impl CcncDisplay {
    /// `_lane_unseen`: hide a line after 1 s below 0.08, show again from 0.12.
    pub fn lane_unseen(&mut self, index: usize, prob: f64, frame: u32) -> bool {
        let (mut hidden, mut low_since) = self.lane_unseen[index];
        if prob >= LANE_SHOW_PROB {
            hidden = false;
            low_since = None;
        } else if prob < LANE_HIDE_PROB {
            let since = *low_since.get_or_insert(frame);
            hidden = hidden || frame.wrapping_sub(since) >= LANE_HIDE_FRAMES;
        } else {
            low_since = None;
        }
        self.lane_unseen[index] = (hidden, low_since);
        hidden
    }

    pub(super) fn stop_go(
        &mut self,
        hud: &super::cluster_hud::HudInput,
        stopped_ff: bool,
        speed: f64,
    ) -> i16 {
        if !hud.ccnc.traffic_background {
            self.traffic = StopGoBackground::default();
            return 0;
        }
        let turning = hud.steering_angle.abs() >= 30. || matches!(hud.desire, 1 | 2);
        let lead = stopped_ff && !turning;
        // An adjacent stopped vehicle can enter the lead slot in a bend.
        // Bypass the red dwell only if no actual stop has backed that red.
        let actual_stop = hud.stop_intent || hud.standstill;
        if turning && self.traffic.lead_only && !actual_stop {
            self.traffic = StopGoBackground::default();
        }
        let was_red = self.traffic.shown == 1;
        let shown = self
            .traffic
            .update(hud.frame, hud.stop_intent || lead, hud.standstill, speed);
        self.traffic.lead_only = shown == 1 && !actual_stop && (!was_red || self.traffic.lead_only);
        shown
    }

    /// Engage/disengage popups and stock texts for openpilot alerts
    /// (CcncClusterDisplay), after the stock alert/sound filter.
    pub fn alerts(
        &mut self,
        data: &mut Values,
        input: &CcncInput,
        enabled: bool,
        frame: u32,
    ) -> Result<(), Error> {
        let get = |data: &Values, key: &str| super::wire::get(data, key);
        if self.was_enabled.is_some_and(|was| was != enabled) {
            self.popup = (
                if enabled {
                    ENGAGE_POPUP
                } else {
                    DISENGAGE_POPUP
                },
                frame + ENGAGE_POPUP_FRAMES,
            );
        }
        self.was_enabled = Some(enabled);
        let (popup, popup_until) = self.popup;
        if frame < popup_until && get(data, "ALERTS_5")? == 0. {
            data.insert("ALERTS_5".into(), popup);
        }
        // The alert's own text beats the generic disengage popup; a stock
        // text still wins.
        let text = alert_text(&input.alert_type).filter(|t| input.non_dbc_car || dbc_listed(*t));
        let mut shown = None;
        if let Some((field, value)) = text {
            let current = get(data, field)?;
            if current == 0. || (field == "ALERTS_5" && current == popup && frame < popup_until) {
                data.insert(field.into(), value);
                shown = Some((field, value));
            }
        }
        if shown == Some(CHIME_TEXT) && self.chime_shown != shown {
            self.chime_until = frame + CHIME_FRAMES;
        }
        self.chime_shown = shown;
        if shown == Some(CHIME_TEXT)
            && frame < self.chime_until
            && get(data, "SOUNDS_4")? == 0.
            && get(data, "ALERTS_1")? == 0.
        {
            data.insert("SOUNDS_4".into(), 2.);
        }
        Ok(())
    }

    /// With HDP on, a gap change shows the stock "distance N" popup
    /// (ALERTS_3 7..10) for 2 s; an alert text beats it. Not gated.
    pub fn gap_popup(
        &mut self,
        data: &mut Values,
        hdp: bool,
        bars: f64,
        frame: u32,
    ) -> Result<(), Error> {
        if !hdp {
            self.gap_popup_until = 0;
            self.gap_bars = None;
            return Ok(());
        }
        if self.gap_bars.is_some_and(|previous| previous != bars) {
            self.gap_popup_until = frame + 200;
        }
        self.gap_bars = Some(bars);
        if frame < self.gap_popup_until
            && super::wire::get(data, "ALERTS_3")? == 0.
            && (1. ..=4.).contains(&bars)
        {
            data.insert("ALERTS_3".into(), 6. + bars);
        }
        Ok(())
    }

    /// ccnc-hda1 `update_speed_limit`: engaged below the driver's set speed
    /// (camera, curve, map), the set speed turns green (2) and the limit
    /// icon shows 2 s in every 3.5 s. Otherwise a lit stock limit icon says
    /// whether the road limit is above (3) or below (4) the set speed.
    pub fn speed_limit(
        &mut self,
        data: &mut Values,
        enabled: bool,
        cruise_cluster: f64,
        stock_limit: Option<f64>,
        frame: u32,
    ) -> Result<(), Error> {
        if enabled && cruise_cluster > super::wire::get(data, "vSetDis")? {
            let since = *self.speed_limit_since.get_or_insert(frame);
            let seconds = f64::from(frame.wrapping_sub(since)) / 100.;
            data.insert("SETSPEED".into(), 2.);
            data.insert("SETSPEED_HUD".into(), 2.);
            data.insert("SLA_ICON".into(), if seconds % 3.5 < 2. { 2. } else { 0. });
            return Ok(());
        }
        self.speed_limit_since = None;
        if let Some(limit) = stock_limit.filter(|_| enabled) {
            if super::wire::get(data, "SLA_ICON")? > 0. {
                let icon = if limit > cruise_cluster {
                    3.
                } else if limit < cruise_cluster {
                    4.
                } else {
                    0.
                };
                data.insert("SLA_ICON".into(), icon);
            }
        }
        Ok(())
    }
}

/// Lane highlight after the lane lines are decided (CcncClusterDisplay).
pub fn highlight(data: &mut Values, lat_hud: u8, desire: u16) -> Result<(), Error> {
    let mut lat_hud = lat_hud;
    if lat_hud != 0 && matches!(desire, 3 | 4) {
        // Lane change first: stock lights the lane green only while changing.
        lat_hud = 1;
    }
    if super::wire::get(data, "LANELINE_LEFT")? == LANE_LINE_UNSEEN
        || super::wire::get(data, "LANELINE_RIGHT")? == LANE_LINE_UNSEEN
    {
        lat_hud = 0;
    }
    if let Some(value) = lane_highlight(lat_hud) {
        data.insert("LANE_HIGHLIGHT".into(), value);
        // 0: only the patch around the car (stock lane change uses 150 m).
        data.insert("LANE_HIGHLIGHT_DISTANCE".into(), 0.);
    }
    Ok(())
}

/// Set 0x162 bits the DBC does not name, then refresh the CAN-FD checksum.
pub fn set_raw_bits(frame: &mut openpilot_can::Frame, bits: &[usize], value: u32) {
    for (i, bit) in bits.iter().enumerate() {
        let (byte, offset) = (bit / 8, bit % 8);
        if let Some(target) = frame.data.get_mut(byte) {
            *target = (*target & !(1 << offset)) | ((((value >> i) & 1) as u8) << offset);
        }
    }
    if frame.data.len() >= 2 {
        let crc = super::cluster_buttons::checksum(frame.address, &frame.data).to_le_bytes();
        frame.data[..2].copy_from_slice(&crc);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_hides_after_a_second_below_the_low_probability() {
        let mut d = CcncDisplay::default();
        assert!(!d.lane_unseen(0, 0.05, 0));
        assert!(!d.lane_unseen(0, 0.05, 99));
        assert!(d.lane_unseen(0, 0.05, 100));
        assert!(d.lane_unseen(0, 0.10, 150), "in between keeps hidden");
        assert!(!d.lane_unseen(0, 0.12, 151));
    }

    #[test]
    fn ccnc_stop_go_dwell_rejects_flicker_and_resets_when_disabled() {
        let mut d = CcncDisplay::default();
        let mut update = |enabled, frame, stop_intent, standstill, speed| {
            let hud = super::super::cluster_hud::HudInput {
                frame,
                stop_intent,
                standstill,
                ccnc: CcncInput {
                    traffic_background: enabled,
                    ..Default::default()
                },
                ..Default::default()
            };
            d.stop_go(&hud, false, speed)
        };
        assert_eq!(update(true, 0, true, false, 1.), 0);
        assert_eq!(update(true, 20, false, false, 1.), 0);
        assert_eq!(update(true, 30, true, false, 1.), 0);
        assert_eq!(update(true, 79, true, false, 0.4), 0);
        assert_eq!(update(true, 80, true, false, 0.4), 1);
        assert_eq!(update(true, 90, false, true, 0.), 1);
        assert_eq!(update(true, 190, false, false, 0.5), 1);
        assert_eq!(update(true, 220, false, false, 0.6), 1);
        assert_eq!(update(true, 230, false, false, 0.7), 2);
        assert_eq!(update(true, 479, false, false, 1.), 2);
        assert_eq!(update(true, 480, false, false, 1.), 0);
        assert_eq!(update(true, 600, true, false, 1.), 0);
        assert_eq!(update(true, 650, true, false, 1.), 1);
        assert_eq!(update(false, 655, true, false, 1.), 0);
        assert_eq!(update(true, 700, true, false, 1.), 0);
    }

    #[test]
    fn turning_immediately_clears_only_lead_red() {
        for (angle, desire) in [(30., 0), (-30., 0), (0., 1), (0., 2)] {
            let mut d = CcncDisplay::default();
            let mut hud = super::super::cluster_hud::HudInput::default();
            hud.ccnc.traffic_background = true;
            hud.steering_angle = 29.9;
            assert_eq!(d.stop_go(&hud, true, 3.), 0);
            hud.frame = 50;
            assert_eq!(d.stop_go(&hud, true, 3.), 1);
            hud.steering_angle = angle;
            hud.desire = desire;
            for frame in [55, 105, 155] {
                hud.frame = frame;
                assert_eq!(d.stop_go(&hud, true, 3.), 0);
            }
            hud.standstill = true;
            for (frame, expected) in [(160, 0), (209, 0), (210, 1)] {
                hud.frame = frame;
                assert_eq!(d.stop_go(&hud, true, 0.), expected);
            }
        }
    }

    fn values(pairs: &[(&str, f64)]) -> Values {
        pairs
            .iter()
            .map(|(k, v)| (std::sync::Arc::<str>::from(*k), *v))
            .collect()
    }

    /// Values from ccnc-hda1 drive 00000488 seg 17 (sendcan 0x161): set 80,
    /// applied 73-78 -> SETSPEED/SETSPEED_HUD 2, SLA_ICON 2 for 2 s then 0.
    #[test]
    fn engaged_below_the_set_speed_turns_the_set_speed_green_as_ccnc_hda1() {
        let mut d = CcncDisplay::default();
        let fields = |set: f64, sla: f64| {
            values(&[
                ("SETSPEED", 3.),
                ("SETSPEED_HUD", 3.),
                ("vSetDis", set),
                ("SLA_ICON", sla),
            ])
        };
        let mut data = fields(75., 0.);
        d.speed_limit(&mut data, true, 80., Some(80.), 1000)
            .unwrap();
        assert_eq!(
            (data["SETSPEED"], data["SETSPEED_HUD"], data["SLA_ICON"]),
            (2., 2., 2.)
        );
        let mut data = fields(74., 0.);
        d.speed_limit(&mut data, true, 80., Some(80.), 1199)
            .unwrap();
        assert_eq!(data["SLA_ICON"], 2.);
        d.speed_limit(&mut data, true, 80., Some(80.), 1200)
            .unwrap();
        assert_eq!((data["SETSPEED"], data["SLA_ICON"]), (2., 0.));
        d.speed_limit(&mut data, true, 80., Some(80.), 1350)
            .unwrap();
        assert_eq!(data["SLA_ICON"], 2., "blinks again after 3.5 s");

        // Back at the set speed: the colour stays as built, the stock icon
        // compares the road limit with the set speed (00000488: 4 below).
        let mut data = fields(80., 4.);
        d.speed_limit(&mut data, true, 80., Some(60.), 1400)
            .unwrap();
        assert_eq!((data["SETSPEED"], data["SLA_ICON"]), (3., 4.));
        let mut data = fields(80., 1.);
        d.speed_limit(&mut data, true, 80., Some(100.), 1401)
            .unwrap();
        assert_eq!(data["SLA_ICON"], 3.);
        // The blink restarts with the next slowdown.
        let mut data = fields(70., 0.);
        d.speed_limit(&mut data, true, 80., None, 5000).unwrap();
        assert_eq!(data["SLA_ICON"], 2.);

        // Not engaged: nothing changes.
        let mut data = fields(70., 4.);
        d.speed_limit(&mut data, false, 80., Some(60.), 6000)
            .unwrap();
        assert_eq!(
            (data["SETSPEED"], data["SETSPEED_HUD"], data["SLA_ICON"]),
            (3., 3., 4.)
        );
    }

    #[test]
    fn engage_popup_then_alert_text_and_chime() {
        let mut d = CcncDisplay::default();
        let input = CcncInput {
            display: true,
            ..CcncInput::default()
        };
        let mut data = values(&[
            ("ALERTS_1", 0.),
            ("ALERTS_3", 0.),
            ("ALERTS_5", 0.),
            ("SOUNDS_4", 0.),
        ]);
        d.alerts(&mut data, &input, false, 0).unwrap();
        d.alerts(&mut data, &input, true, 1).unwrap();
        assert_eq!(data["ALERTS_5"], ENGAGE_POPUP);
        let input = CcncInput {
            alert_type: "steerSaturated/warning".into(),
            ..input
        };
        let mut data = values(&[
            ("ALERTS_1", 0.),
            ("ALERTS_3", 0.),
            ("ALERTS_5", 0.),
            ("SOUNDS_4", 0.),
        ]);
        d.alerts(&mut data, &input, true, 300).unwrap();
        assert_eq!(data["ALERTS_3"], 18.);
        assert_eq!(data["SOUNDS_4"], 2.);
        // ALERTS_5 9 is not a DBC value: only checked clusters show it.
        let input = CcncInput {
            alert_type: "steerUnavailable/permanent".into(),
            ..input
        };
        let mut data = values(&[
            ("ALERTS_1", 0.),
            ("ALERTS_3", 0.),
            ("ALERTS_5", 0.),
            ("SOUNDS_4", 0.),
        ]);
        d.alerts(&mut data, &input, true, 400).unwrap();
        assert_eq!(data["ALERTS_5"], 0.);
    }

    #[test]
    fn dashed_codes_only_on_checked_clusters() {
        assert_eq!(dashed_lane_line(2., 10, true), 8.);
        assert_eq!(dashed_lane_line(6., 15, true), 10.);
        assert_eq!(dashed_lane_line(2., 11, true), 2.);
        assert_eq!(dashed_lane_line(2., 10, false), 2.);
    }
}
