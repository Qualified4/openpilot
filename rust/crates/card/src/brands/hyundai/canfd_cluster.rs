use super::{
    bus::CanBus,
    camera_sync::{CameraSync, SyncInput},
    cluster_fields,
    cluster_hud::{self, HudInput},
    flags as f,
    lead::Lead,
    wire::{get, remove_counter, set, CanWriter, Values},
    Error,
};
use ccnc_map::{
    cmap::MapOut,
    mode0::{self, PositionMode},
};
use openpilot_can::Frame;
use openpilot_cereal::log_capnp::model_data_v2;

#[derive(Default)]
pub struct ClusterMessages<'a> {
    pub lfahda: Option<&'a Values>,
    pub adrv161: Option<&'a Values>,
    pub adrv200: Option<&'a Values>,
    pub adrv1ea: Option<&'a Values>,
    pub ccnc162: Option<&'a Values>,
    pub buttons: Option<&'a Values>,
    pub buttons_alt2: Option<&'a Values>,
    pub scc: Option<&'a Values>,
}

/// Cluster state carrot keeps on `create_ccnc_messages`.
#[derive(Default)]
pub struct ClusterState {
    pub sync: CameraSync,
    pub display: super::ccnc_display::CcncDisplay,
    pub(super) extended: bool,
    position_mode: PositionMode,
    map_enabled: bool,
    map_link: super::ccnc_map::MapLink,
    last_display_ns: Option<u64>,
    local: Option<Box<mode0::LocalDisplay>>,
    lane_panel: super::ccnc_lanes::LanePanel,
    extended_hud: cluster_hud::ExtendedHud,
    lane_model: Option<mode0::Model>,
}

impl ClusterState {
    pub fn configure_position(&mut self, mode: i32, map_process: bool) {
        self.position_mode = mode.into();
        self.map_enabled = map_process && ccnc_map::activation::position_mode_uses_map(mode);
        if !self.map_enabled {
            self.map_link = Default::default();
        }
    }

    pub fn select_map(
        &mut self,
        now: u64,
        cameras_ready: bool,
        bytes: Option<&[u8]>,
    ) -> Option<MapOut> {
        if self
            .last_display_ns
            .is_some_and(|last| !cameras_ready || now < last)
        {
            self.map_link = Default::default();
            self.local = None;
            self.lane_model = None;
            self.lane_panel = Default::default();
            self.extended_hud = Default::default();
        }
        self.last_display_ns = cameras_ready.then_some(now);
        if cameras_ready && self.map_enabled {
            self.map_link.select(now, bytes)
        } else {
            None
        }
    }

    pub(super) fn local_mode(&self) -> PositionMode {
        if self.map_enabled {
            PositionMode::Precise
        } else {
            self.position_mode
        }
    }

    pub fn draw_extended(
        &mut self,
        input: mode0::Input<'_>,
        model: Option<(u64, model_data_v2::Reader<'_>)>,
        template: &Values,
        map: Option<MapOut>,
        hud: &HudInput,
    ) -> (
        Option<super::ccnc_lanes::LaneOutput>,
        Option<[ccnc_map::rear::Slot; 5]>,
    ) {
        super::ccnc_map::update_model(&mut self.lane_model, input.now, model);
        let model = self.lane_model.as_ref();
        let lanes = if hud.trailer {
            super::ccnc_lanes::LaneOutput::default()
        } else {
            self.lane_panel.update(
                input.now,
                model,
                input.car,
                hud.steering_angle,
                map.as_ref(),
            )
        };
        let mode = self.local_mode();
        // While mapd owns the five slots, local tracking is paused. Its pose
        // clock will reset the local generation if the gap exceeds 250 ms.
        let slots = map.is_none().then(|| {
            super::ccnc_map::draw_local(
                self.local.get_or_insert_with(Default::default),
                mode,
                input,
                model,
                self.lane_panel.positions(),
                template,
            )
        });
        (Some(lanes), slots)
    }
}

pub struct ClusterInput<'a> {
    pub bus: CanBus,
    pub flags: u32,
    pub hud: HudInput,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub speed: f64,
    pub stopping: bool,
    pub interlock: bool,
    pub button_name: &'a str,
    pub lane_changing: u8,
    pub corner_radar: i32,
    pub debug: i32,
    pub leads: &'a [Lead],
    pub path: (&'a [f64], &'a [f64]),
    pub hud_lateral: Option<f64>,
    pub lane_warnings: [bool; 2],
    pub scc_main_ready: bool,
    /// For the camera set-speed/gap sync (carrot PR580).
    pub set_kph: f64,
    pub v_ego_cluster: f64,
    pub metric: bool,
    pub map: Option<MapOut>,
    pub local_slots: Option<[ccnc_map::rear::Slot; 5]>,
    pub lanes: Option<super::ccnc_lanes::LaneOutput>,
}

/// The camera's SCC output is replaced only with openpilot longitudinal control.
/// Keep its MAIN available for OEM display objects independently of engagement.
pub(super) fn keep_stock_scc_main(i: &ClusterInput<'_>, source: &ClusterMessages<'_>) -> bool {
    i.corner_radar > 0
        && source.scc.is_some()
        && source.lfahda.is_some()
        && i.scc_main_ready
        && i.speed.is_finite()
        && i.speed > 3.
        && !i.interlock
}

pub use super::cluster_buttons::alt2_request;

pub fn messages(
    writer: &mut CanWriter,
    state: &mut ClusterState,
    i: &ClusterInput<'_>,
    source: &ClusterMessages<'_>,
) -> Result<Vec<Frame>, Error> {
    if i.flags & f::CAMERA_SCC == 0 {
        return Ok(Vec::new());
    }
    let frame = i.hud.frame;
    let hda = match source.lfahda {
        Some(data) => get(data, "HDA_CntrlModSta")?,
        None => 0.,
    };
    let lfa = match source.lfahda {
        Some(data) => get(data, "HDA_LFA_SymSta")?,
        None => 0.,
    };
    let mut result = Vec::with_capacity(6);
    if frame.is_multiple_of(2) {
        if source.buttons_alt2.is_some() {
            result.push(alt2_request(writer, i, source)?);
        } else if let Some(original) = source.buttons {
            let mut data = original.clone();
            let driver_pressed = get(original, "LFA_BTN")? != 0.
                || get(original, "CRUISE_BUTTONS")? != 0.
                || original
                    .get("ADAPTIVE_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.
                || original
                    .get("NORMAL_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.;
            data.insert("NORMAL_CRUISE_MAIN_BTN".into(), 0.);
            state.sync.note_driver(frame, driver_pressed);
            if keep_stock_scc_main(i, source)
                && !i.hud.enabled
                && !i.main_mode
                && !driver_pressed
                && frame % 200 > 10
                && frame % 200 <= 16
            {
                data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
            }
            if lfa == 0. && !driver_pressed && !frame.is_multiple_of(200) && frame % 200 < 12 {
                data.insert("LFA_BTN".into(), 1.);
            }
            // What the driver presses goes to the camera as it is: no SET over a cancel.
            if i.hud.enabled && !i.interlock && !driver_pressed {
                if !i.main_mode {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                    }
                } else if [0., 4.].contains(&i.acc_mode) {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if source
                    .scc
                    .is_some_and(|data| data.get("InfoDisplay") == Some(&4.))
                {
                    if frame % 30 > 10 && frame % 30 <= 16 && !i.stopping {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if let Some(button) = source
                    .scc
                    .map(|scc| {
                        Ok::<_, Error>(state.sync.button(
                            &SyncInput {
                                camera_set: get(scc, "VSetDis")?,
                                camera_gap: get(scc, "DISTANCE_SETTING")?,
                                acc_mode: i.acc_mode,
                                set_kph: i.set_kph,
                                v_ego: i.speed,
                                v_ego_cluster: i.v_ego_cluster,
                                metric: i.metric,
                                bars: i.hud.gap,
                            },
                            frame,
                        ))
                    })
                    .transpose()?
                    .filter(|button| *button != 0)
                {
                    // carrot PR580: keep the camera's stock SCC set speed and
                    // gap in step for a drop-out hand-over.
                    data.insert("CRUISE_BUTTONS".into(), f64::from(button));
                } else if source
                    .adrv1ea
                    .is_some_and(|data| data.get("HDA_MODE2") == Some(&0.))
                    && frame % 1000 > 10
                    && frame % 1000 <= 16
                    && i.speed > 3.
                {
                    data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                }
            }
            result.push(writer.frame(i.button_name, i.bus.cam, &data, None)?);
        }
    }
    if frame.is_multiple_of(5) {
        if let Some(original) = source.adrv161 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            let ff = match i.map {
                Some(map) => {
                    map.slots[0].map(|slot| (f64::from(slot.distance), f64::from(slot.v_rel)))
                }
                None if i.lanes.is_some() && state.local_mode() == PositionMode::Precise => {
                    super::lead::nearest(i.leads).map(|lead| (lead.d_rel, lead.v_rel))
                }
                None => None,
            };
            let stopped_ff = ff.is_some_and(|(distance, relative_speed)| {
                distance > 0. && distance <= 60. && (i.speed + relative_speed).abs() <= 0.8
            });
            cluster_hud::hud(
                &mut data,
                &i.hud,
                &mut state.display,
                i.speed,
                stopped_ff,
                &mut state.extended_hud,
                i.lanes,
            )?;
            result.push(writer.frame("ADRV_0x161", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv200 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            data.insert("TauGapSet".into(), i.hud.gap);
            result.push(writer.frame("ADRV_0x200", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv1ea {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            set(
                &mut data,
                &[
                    (
                        "LEFT_BLINK_HOLD",
                        if i.lane_changing == 3 { 1. } else { 0. },
                    ),
                    (
                        "RIGHT_BLINK_HOLD",
                        if i.lane_changing == 4 { 1. } else { 0. },
                    ),
                ],
            );
            cluster_fields::lane_lines(
                &mut data,
                (i.hud.steering_angle, i.hud.active, i.hud.desire),
            );
            cluster_fields::normalize_corner(&mut data, false)?;
            result.push(writer.frame("ADRV_0x1ea", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.ccnc162 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            cluster_fields::normalize_corner(&mut data, true)?;
            let front = get(&data, "FF_DETECT")?;
            if [1., 2.].contains(&front) {
                data.insert("FF_DETECT".into(), front + 2.);
            }
            cluster_fields::front_lead(&mut data, (i.leads, i.path, i.hud.enabled, i.hud_lateral))?;
            if let Some(map) = &i.map {
                super::ccnc_map::apply(&mut data, map, &mut state.map_link);
            } else if let Some(slots) = &i.local_slots {
                super::ccnc_map::apply_local(&mut data, slots);
            }
            if (i.lane_warnings[0] && !i.hud.blinker[0])
                || (i.lane_warnings[1] && !i.hud.blinker[1])
            {
                data.insert("VIBRATE".into(), 1.);
            }
            cluster_fields::hide_service_warning(&mut data);
            if i.debug > 0 {
                set(&mut data, &[("FAULT_LSS", 0.), ("FAULT_DAS", 0.)]);
            }
            let mut message = writer.frame("CCNC_0x162", i.bus.ecan, &data, counter)?;
            // CcncClusterDisplay: HDP icon while cruise or steering is engaged;
            // bit 188 has no DBC name, so checked clusters only.
            if i.hud.ccnc.display && i.hud.ccnc.non_dbc_car && (i.hud.enabled || i.hud.active) {
                super::ccnc_display::set_raw_bits(
                    &mut message,
                    &[super::ccnc_display::HDP_ICON_BIT],
                    1,
                );
            }
            result.push(message);
        }
    }
    if i.corner_radar > 0 && hda == 0. {
        let bytes = match frame % 500 {
            10 | 20 | 30 => Some([0., 0., 128., 138., 50., 48., 1., 0.]),
            40 | 50 | 60 => Some([255.; 8]),
            _ => None,
        };
        if let Some(bytes) = bytes {
            let data = bytes
                .into_iter()
                .enumerate()
                .map(|(index, value)| (format!("BYTE_{}", index + 1), value))
                .map(|(k, v)| (std::sync::Arc::<str>::from(k), v))
                .collect();
            result.push(writer.frame("NEW_MSG_4B9", i.bus.cam, &data, None)?);
        }
    }
    Ok(result)
}

pub struct LfaClusterAlert<'a> {
    pub dm_alert: u8,
    pub suppress: bool,
    pub lfa: Option<&'a Values>,
    pub mdps: Option<&'a Values>,
    pub scc: Option<&'a Values>,
}

pub fn lfa_cluster(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    alert: &LfaClusterAlert<'_>,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            ("HDA_CntrlModSta", if active[0] { 2. } else { 0. }),
            ("HDA_LFA_SymSta", if active[1] { 2. } else { 0. }),
        ],
    );
    if alert.suppress
        && active[1]
        && data.get("HDA_InfoPUDis") == Some(&3.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
        && data.get("HDA_LFA_WrnSnd") == Some(&0.)
        && alert
            .lfa
            .is_some_and(|v| v.get("FCA_SYSWARN") == Some(&1.) && v.get("VALUE63") == Some(&15.))
        && alert
            .mdps
            .is_some_and(|v| v.get("LKA_FAULT") == Some(&0.) && v.get("LFA2_FAULT") == Some(&0.))
        && alert
            .scc
            .is_some_and(|v| v.get("SysFailState") == Some(&0.))
    {
        data.insert("HDA_InfoPUDis".into(), 0.);
    }
    if (1..=3).contains(&alert.dm_alert)
        && data.get("HDA_InfoPUDis") == Some(&0.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
    {
        data.insert("HDA_InfoPUDis".into(), 5.);
    }
    Ok(vec![writer.frame(
        "LFAHDA_CLUSTER",
        bus.ecan,
        &data,
        counter,
    )?])
}

pub fn lfa_icon(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    dm_alert: u8,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            (
                "LFA_ICON",
                if active[0] {
                    2.
                } else if active[1] {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LKA_ICON",
                if active[0] {
                    4.
                } else if active[1] {
                    3.
                } else {
                    0.
                },
            ),
        ],
    );
    cluster_fields::hide_alerts(&mut data, false, 0, false)?;
    cluster_fields::driver_monitoring_alert(&mut data, dm_alert, original)?;
    Ok(vec![writer.frame(
        "ADRV_0x161",
        bus.ecan,
        &data,
        counter,
    )?])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn the_camera_gets_what_the_driver_presses_and_no_set_in_its_place() {
        let dbc_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let dbc = openpilot_can::dbc::Dbc::load(&dbc_path).unwrap();
        let mut writer = CanWriter::new(&dbc_path).unwrap();
        let bus = CanBus::with_offset(0, false, 1);
        let msg_def = dbc.message("CRUISE_BUTTONS").unwrap();
        let read_sig = |frame: &Frame, name: &str| {
            let sig = msg_def.signals.iter().find(|s| s.name == name).unwrap();
            sig.physical(&sig.raw(&frame.data).unwrap()).unwrap()
        };
        let mut lfahda = Values::new();
        lfahda.insert("HDA_CntrlModSta".into(), 0.);
        lfahda.insert("HDA_LFA_SymSta".into(), 0.);

        for button in [0., 1., 2., 3., 4.] {
            let mut state = ClusterState::default();
            let mut buttons = Values::new();
            buttons.insert("LFA_BTN".into(), 0.);
            buttons.insert("CRUISE_BUTTONS".into(), button);
            buttons.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 0.);
            buttons.insert("NORMAL_CRUISE_MAIN_BTN".into(), 0.);
            let source = ClusterMessages {
                lfahda: Some(&lfahda),
                buttons: Some(&buttons),
                ..ClusterMessages::default()
            };
            let mut injected = 0usize;
            for frame in (2..=400).step_by(2) {
                let input = ClusterInput {
                    bus,
                    flags: f::CAMERA_SCC,
                    hud: HudInput {
                        enabled: true,
                        frame,
                        ..HudInput::default()
                    },
                    main_mode: true,
                    acc_mode: 0.,
                    speed: 10.,
                    stopping: false,
                    interlock: false,
                    button_name: "CRUISE_BUTTONS",
                    lane_changing: 0,
                    corner_radar: 0,
                    debug: 0,
                    leads: &[],
                    path: (&[], &[]),
                    hud_lateral: None,
                    lane_warnings: [false; 2],
                    scc_main_ready: false,
                    set_kph: 60.,
                    v_ego_cluster: 10.,
                    metric: true,
                    map: None,
                    local_slots: None,
                    lanes: None,
                };
                let out = messages(&mut writer, &mut state, &input, &source).unwrap();
                let copy = out
                    .iter()
                    .find(|fr| fr.address == msg_def.address && fr.bus == bus.cam)
                    .unwrap();
                let vals = [read_sig(copy, "CRUISE_BUTTONS"), read_sig(copy, "LFA_BTN")];
                if vals != [button, 0.] {
                    injected += 1;
                }
            }
            assert_eq!(injected > 0, button == 0., "button={button}");
        }
    }
}
