use crate::lane_marking::{Conditions, Display, LaneMarking};

use super::{
    ccnc_display::{self, CcncDisplay, CcncInput, ModelWarning, LANE_LINE_UNSEEN},
    ccnc_lanes::LaneOutput,
    cluster_fields::{self, MonitoringSound},
    wire::{get, set, Values},
    Error,
};

#[derive(Default)]
pub struct HudInput {
    pub frame: u32,
    pub dm_alert: u8,
    pub enabled: bool,
    pub active: bool,
    pub main_enabled: bool,
    pub lat_enabled: bool,
    pub steering_pressed: bool,
    pub nav_active: bool,
    pub navi_available: bool,
    pub hdp_use: i32,
    pub set_speed: f64,
    /// CarState.vCruiseCluster: the driver's set speed.
    pub cruise_cluster: f64,
    /// Stock CCNC_0x162 SPEEDLIMIT, when that message is captured.
    pub stock_speed_limit: Option<f64>,
    pub gap: f64,
    pub lead_visible: bool,
    pub lead_distance: f64,
    pub paddle: bool,
    pub paddle_mode: i32,
    pub hda_mode: f64,
    pub steering_angle: f64,
    pub soft_hold: u8,
    pub trailer: bool,
    pub reverse: bool,
    pub lane_check: i32,
    pub lane_lines: [i16; 2],
    pub lane_visible: [bool; 2],
    pub lane_depart: [bool; 2],
    pub change_available: [bool; 2],
    pub blindspot: [bool; 2],
    pub blinker: [bool; 2],
    pub desire: u16,
    /// The turn desire belongs to an ATC turn (`controller_hud::AtcTurn`).
    pub atc_turn: bool,
    pub standstill: bool,
    /// CarState.aEgo (m/s^2).
    pub accel: f64,
    /// MyDrivingMode while in drive (ccnc-hda1 reads it only in drive).
    pub drive_mode: Option<i32>,
    pub stop_intent: bool,
    pub lane_marking: Option<LaneMarking>,
    pub lane_marking_now: u64,
    pub model_lane_changing: bool,
    /// CcncClusterDisplay / CcncTrafficBackground inputs (carrot PR580).
    pub ccnc: CcncInput,
}

#[derive(Default)]
pub(super) struct ExtendedHud {
    model_warning: ModelWarning,
    markings: Display,
    drive_lane_color: i64,
}

impl ExtendedHud {
    /// ccnc-hda1 `lane_positions::draw`: in drive, the lane patch shows the
    /// driving mode and hard acceleration or braking (MyDrivingMode < 3: sky
    /// blue 3, mode 4 or > 10 km/h/s: red 5, < -10 km/h/s: 4), its length
    /// growing with speed.
    fn drive_highlight(&mut self, data: &mut Values, mode: i32, accel: f64, speed: f64) {
        let (accel, speed, mode) = (accel * 3.6, speed * 3.6, i64::from(mode));
        let previous = self.drive_lane_color;
        self.drive_lane_color = if (previous == 4 && accel < -1. && speed > 1.)
            || (previous == 5 && mode != 4 && accel > 5.)
        {
            previous
        } else if accel < -10. {
            4
        } else if mode == 4 || accel > 10. {
            5
        } else if mode < 3 {
            3
        } else {
            0
        };
        let scaled = (speed / 80.).clamp(0., 1.);
        set(
            data,
            &[
                ("LANE_HIGHLIGHT_DISTANCE", (3. + 57. * scaled.powf(1.5)).trunc()),
                ("LANE_HIGHLIGHT", self.drive_lane_color as f64),
            ],
        );
    }

    fn alerts(
        &mut self,
        data: &mut Values,
        stock: &Values,
        input: &HudInput,
        display: &mut CcncDisplay,
        hdp: bool,
        lanes: LaneOutput,
    ) -> Result<(), Error> {
        const FIELDS: [&str; 5] = ["ALERTS_1", "ALERTS_3", "ALERTS_4", "ALERTS_5", "SOUNDS_4"];
        let mut overlay = Values::new();
        let mut before = [0.; 5];
        if input.ccnc.display {
            // The optional stock overlay reads the filtered camera alerts,
            // before gap, trailer, model and driver-monitoring changes.
            for (index, key) in FIELDS.into_iter().enumerate() {
                before[index] = get(data, key)?;
                overlay.insert(key.into(), before[index]);
            }
            display.alerts(&mut overlay, &input.ccnc, input.enabled, input.frame)?;
        }
        display.gap_popup(data, hdp, input.gap, input.frame)?;
        if input.trailer && get(data, "ALERTS_5")? == 6. {
            data.insert("ALERTS_5".into(), 0.);
        }
        let sound = cluster_fields::driver_monitoring_alert(data, input.dm_alert, stock)?;
        if !input.trailer
            && self.model_warning.update(lanes.model_lanes_present)
            && get(data, "ALERTS_5")? == 0.
        {
            data.insert("ALERTS_5".into(), 19.);
        }
        for (key, filtered) in FIELDS.into_iter().zip(before).skip(1) {
            if let Some(&value) = overlay.get(key) {
                if value == filtered || (key == "SOUNDS_4" && matches!(sound, MonitoringSound::Oem))
                {
                    continue;
                }
                data.insert(key.into(), value);
                if key == "SOUNDS_4" && matches!(sound, MonitoringSound::Chime) {
                    data.insert("SOUNDS_2".into(), 0.);
                }
            }
        }
        Ok(())
    }
}

pub(super) fn hud(
    data: &mut Values,
    i: &HudInput,
    display: &mut CcncDisplay,
    speed: f64,
    stopped_ff: bool,
    extension: &mut ExtendedHud,
    lanes: Option<LaneOutput>,
) -> Result<(), Error> {
    let extended = lanes.is_some();
    let stock = data.clone();
    let hdp = match i.hdp_use {
        1 => i.enabled && i.nav_active,
        2 => i.enabled,
        _ => false,
    };
    let ccnc = &i.ccnc;
    // Steering pauses at standstill; keep the steering/lane-change icons as if
    // it were active.
    let lat_icon = i.active || (i.enabled && i.lat_enabled && i.standstill);
    let traffic_state = display.stop_go(
        ccnc.traffic_background,
        i.frame,
        i.stop_intent || stopped_ff,
        i.standstill,
        speed,
    );
    set(
        data,
        &[
            (
                "SETSPEED",
                if i.main_enabled {
                    if hdp {
                        6.
                    } else if i.enabled {
                        3.
                    } else {
                        1.
                    }
                } else {
                    0.
                },
            ),
            (
                "SETSPEED_HUD",
                if i.main_enabled {
                    if hdp {
                        5.
                    } else if i.enabled {
                        3.
                    } else {
                        1.
                    }
                } else {
                    0.
                },
            ),
            ("vSetDis", (i.set_speed + 0.5).trunc()),
            // Real gap bars under the HDP colors too.
            ("DISTANCE", i.gap),
            (
                "DISTANCE_LEAD",
                if i.lead_visible {
                    if i.enabled {
                        2.
                    } else if i.main_enabled || ccnc.display {
                        1.
                    } else {
                        0.
                    }
                } else {
                    0.
                },
            ),
            (
                "DISTANCE_CAR",
                if hdp {
                    3.
                } else if i.enabled {
                    2.
                } else if i.main_enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "DISTANCE_SPACING",
                if hdp && i.gap != 4. {
                    // HDP spacing style for gaps 1-3.
                    3.
                } else if hdp {
                    5.
                } else if i.enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "BACKGROUND",
                ccnc_display::traffic_background(traffic_state).unwrap_or_else(|| {
                    background(
                        i.enabled,
                        i.active,
                        i.paddle,
                        i.paddle_mode,
                        [1, 2].contains(&i.desire) && !i.atc_turn,
                    )
                }),
            ),
            ("CENTERLINE", if i.hda_mode > 0. { 1. } else { 0. }),
            (
                "CAR_CIRCLE",
                if hdp {
                    2.
                } else if i.enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "NAV_ICON",
                if i.nav_active || i.navi_available {
                    if i.enabled {
                        2.
                    } else if i.main_enabled {
                        1.
                    } else {
                        0.
                    }
                } else {
                    0.
                },
            ),
            (
                "HDA_ICON",
                if hdp {
                    5.
                } else if i.enabled {
                    2.
                } else if i.main_enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LFA_ICON",
                if extended {
                    if !i.lat_enabled {
                        0.
                    } else if !i.active {
                        1.
                    } else if i.steering_pressed {
                        3.
                    } else if hdp {
                        5.
                    } else {
                        2.
                    }
                } else if hdp {
                    5.
                } else if lat_icon {
                    2.
                } else if i.lat_enabled {
                    1.
                } else {
                    0.
                },
            ),
            ("FCA_ALT_ICON", 0.),
        ],
    );
    // The extended display keeps the camera's LKA icon: ccnc-hda1's
    // draw_161 never writes it.
    if !extended {
        data.insert(
            "LKA_ICON".into(),
            if lat_icon {
                4.
            } else if i.lat_enabled {
                3.
            } else {
                0.
            },
        );
    }
    display.speed_limit(
        data,
        i.enabled,
        i.cruise_cluster,
        i.stock_speed_limit,
        i.frame,
    )?;
    if ccnc.display {
        // Blue when engaged, white otherwise; the ring marks the gap
        // openpilot keeps while engaged, else the stock value stays.
        data.insert(
            "TARGET".into(),
            if i.lead_visible {
                if i.enabled {
                    1.
                } else {
                    3.
                }
            } else {
                0.
            },
        );
        if i.enabled && ccnc.desired_distance > 0. {
            data.insert(
                "TARGET_DISTANCE".into(),
                ccnc.desired_distance.clamp(0.1, 204.5),
            );
        }
    } else {
        data.insert(
            "TARGET".into(),
            if i.lead_visible && i.enabled { 1. } else { 0. },
        );
        data.insert("TARGET_DISTANCE".into(), i.lead_distance);
    }
    cluster_fields::hide_alerts(data, true, i.soft_hold, i.trailer && !extended)?;
    let marking_codes = extension.markings.update(
        i.lane_marking.filter(|_| !i.trailer && !i.reverse),
        i.lane_marking_now,
        &Conditions {
            frame: i.frame,
            speed,
            available: i.change_available,
            probs: ccnc.lane_probs,
            changing: i.model_lane_changing
                || matches!(i.desire, 3 | 4)
                || i.blinker.contains(&true),
            lat_active: i.active,
        },
    );
    if let Some(lanes) = lanes {
        if let Some(mode) = i.drive_mode.filter(|_| !i.trailer) {
            extension.drive_highlight(data, mode, i.accel, speed);
        }
        extension.alerts(data, &stock, i, display, hdp, lanes)?;
    } else {
        if ccnc.display {
            display.alerts(data, ccnc, i.enabled, i.frame)?;
        }
        display.gap_popup(data, hdp, i.gap, i.frame)?;
        cluster_fields::driver_monitoring_alert(data, i.dm_alert, &stock)?;
    }
    // An unseen line is drawn as nothing (14), a dashed camera line dashed.
    let lane_display = ccnc.display && !ccnc.lane_wip_car;
    let mut seen = i.lane_visible;
    if lane_display {
        for (index, seen) in seen.iter_mut().enumerate() {
            // Hide only when both miss: the model drops all lines for 2-3 s
            // mid lane change, the camera drops them in 26% of stops.
            let unseen = ccnc
                .lane_probs
                .is_some_and(|probs| display.lane_unseen(index, probs[index], i.frame));
            *seen = *seen && (!unseen || i.lane_lines[index].div_euclid(10) > 0);
        }
    }
    cluster_fields::lane_lines(data, (i.steering_angle, i.active, 0));
    if let Some(curve) = lanes.and_then(|lane| lane.curvature) {
        set(
            data,
            &[
                (
                    "LANELINE_CURVATURE",
                    curve.abs().min(15.) - f64::from(u8::from(curve < 0.)),
                ),
                (
                    "LANELINE_CURVATURE_DIRECTION",
                    f64::from(u8::from(curve < 0.)),
                ),
            ],
        );
    }
    let mut marking_overlay = [None; 2];
    const LANE_FIELDS: [&str; 2] = ["LANELINE_LEFT", "LANELINE_RIGHT"];
    for (side, index) in [("LEFT", 0), ("RIGHT", 1)] {
        let warn = if i.lane_check >= 1 {
            !matches!(i.lane_lines[index].rem_euclid(10), 0 | 5)
        } else {
            i.lane_lines[index].div_euclid(10) == 2
        };
        // Orange is the camera's lane warning only: ccnc-hda1 dropped the
        // blind-spot orange (73bb59219); the blind spot shows on LCA_*_ICON.
        // With a live extended overlay, resolve each side after the normal D highlight.
        let unseen = extended && marking_codes.is_none();
        let color = if warn {
            4.
        } else if i.reverse || unseen {
            LANE_LINE_UNSEEN
        } else if i.change_available[index] {
            6.
        } else {
            2.
        };
        let lane = if lanes.is_some_and(|lane| lane.parked) {
            LANE_LINE_UNSEEN
        } else if i.trailer {
            if i.reverse {
                LANE_LINE_UNSEEN
            } else if i.lane_visible[index] {
                2.
            } else {
                0.
            }
        } else if i.lane_depart[index] {
            if (i.frame / 50).is_multiple_of(2) {
                4.
            } else {
                1.
            }
        } else if lane_display {
            // An orange warning line stays.
            if seen[index] || color == 4. {
                ccnc_display::dashed_lane_line(color, i.lane_lines[index], ccnc.non_dbc_car)
            } else {
                LANE_LINE_UNSEEN
            }
        } else if i.lane_visible[index] {
            color
        } else {
            0.
        };
        data.insert(LANE_FIELDS[index].into(), lane);
        if lanes.is_some_and(|lane| !lane.parked) && !i.trailer && !i.lane_depart[index] && !warn {
            marking_overlay[index] = marking_codes.map(|codes| {
                if i.lane_visible[index] {
                    f64::from(codes[index])
                } else {
                    0.
                }
            });
        }
        if let Some(positions) = lanes.and_then(|lane| lane.positions) {
            data.insert(
                std::sync::Arc::<str>::from(format!("LANELINE_{side}_POSITION")),
                (positions[index].clamp(0., 3.) * 10.).round_ties_even(),
            );
        }
        data.insert(
            std::sync::Arc::<str>::from(format!("LCA_{side}_ARROW")),
            if i.blinker[index] { 2. } else { 0. },
        );
        let icon = if i.trailer {
            Some(if lat_icon { 1. } else { 0. })
        } else if let Some(lanes) = lanes {
            (i.lat_enabled && lanes.model_lanes_present).then(|| {
                if i.blindspot[index] {
                    1.
                } else if i.blinker[1 - index] || !i.change_available[index] {
                    4.
                } else {
                    2.
                }
            })
        } else if lat_icon {
            Some(if i.blindspot[index] { 1. } else { 2. })
        } else {
            Some(0.)
        };
        if let Some(icon) = icon {
            data.insert(format!("LCA_{side}_ICON").into(), icon);
        }
        if i.trailer {
            data.insert(format!("LANE_{side}").into(), 0.);
        } else if let Some(lanes) = lanes {
            if !lanes.crossed && lanes.auto_side == Some(index) {
                data.insert(format!("LANE_{side}").into(), 1.);
            }
        } else {
            let desire = if index == 0 { [1, 3] } else { [2, 4] };
            data.insert(
                format!("LANE_{side}").into(),
                if desire.contains(&i.desire) { 1. } else { 0. },
            );
        }
    }
    if lanes.is_some_and(|lane| lane.crossed && lane.auto_side.is_some()) {
        set(
            data,
            &[("LANE_HIGHLIGHT", 1.), ("LANE_HIGHLIGHT_DISTANCE", 60.)],
        );
    }
    if ccnc.display {
        ccnc_display::highlight(data, ccnc.lat_hud, i.desire)?;
    }
    // Preserve the existing highlight decision and every field outside LANELINE_*.
    for (key, value) in LANE_FIELDS.into_iter().zip(marking_overlay) {
        if let Some(value) = value {
            data.insert(key.into(), value);
        }
    }
    Ok(())
}

pub fn background(
    enabled: bool,
    active: bool,
    paddle: bool,
    paddle_mode: i32,
    turning: bool,
) -> f64 {
    if (active && turning) || (paddle_mode > 0 && paddle) {
        6.
    } else if enabled {
        1.
    } else if active {
        3.
    } else {
        7.
    }
}
