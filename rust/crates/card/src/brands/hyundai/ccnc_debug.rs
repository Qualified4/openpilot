//! Local consumer of the existing volatile CCNC debug file contract.

use super::{
    canfd_cluster::ClusterMessages, cluster_hud::HudInput, flags, parser_inputs::Channel,
    state::State, Error,
};
use crate::core::ApplyInput;
use num_traits::ToPrimitive;
use openpilot_can::{
    checksum::Kind,
    dbc::{Dbc, Message},
    packer::Packer,
    signal::Signal,
    Frame,
};
use openpilot_cereal::{
    car_capnp::{
        car_control,
        car_state::{self, GearShifter},
    },
    log_capnp::event,
};
use serde::Deserialize;
use serde_json::json;
use std::{
    fs::{self, OpenOptions},
    io::{self, Read},
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::{Path, PathBuf},
    sync::Arc,
};

const LEASE: f64 = 0.6;
const RX_MAX_AGE_NS: u64 = 499_999_999;
const MAX_COMMAND: usize = 16_384;
const NAMES: [&str; 2] = ["ADRV_0x161", "CCNC_0x162"];
const ADDRESSES: [u32; 2] = [0x161, 0x162];

struct Field(&'static str, usize, usize, f64, bool);

const LANES: [Field; 6] = [
    Field("LANELINE_LEFT", 80, 4, 1., true),
    Field("LANELINE_LEFT_POSITION", 84, 6, 1., true),
    Field("LANELINE_RIGHT", 90, 4, 1., true),
    Field("LANELINE_RIGHT_POSITION", 94, 6, 1., true),
    Field("LANELINE_CURVATURE", 100, 4, 1., true),
    Field("LANELINE_CURVATURE_DIRECTION", 104, 1, 1., false),
];
const VEHICLES: [Field; 15] = [
    Field("LF_DETECT", 112, 5, 1., true),
    Field("LF_DETECT_DISTANCE", 117, 11, 0.1, true),
    Field("LF_DETECT_LATERAL", 128, 7, 0.1, true),
    Field("FF_DETECT", 64, 5, 1., true),
    Field("FF_DISTANCE", 69, 11, 0.1, true),
    Field("FF_LATERAL", 80, 7, 0.1, true),
    Field("RF_DETECT", 136, 5, 1., true),
    Field("RF_DETECT_DISTANCE", 141, 11, 0.1, true),
    Field("RF_DETECT_LATERAL", 152, 7, 0.1, true),
    Field("LR_DETECT", 163, 5, 1., true),
    Field("LR_DETECT_DISTANCE", 175, 8, 0.1, false),
    Field("LR_DETECT_LATERAL", 176, 7, 0.1, true),
    Field("RR_DETECT", 192, 5, 1., true),
    Field("RR_DETECT_DISTANCE", 197, 8, 0.1, true),
    Field("RR_DETECT_LATERAL", 205, 7, 0.1, true),
];

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Command {
    session: String,
    updated_at: f64,
    config: Config,
}

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Config {
    transmit: bool,
    vehicles_enabled: bool,
    lanes_enabled: bool,
    vehicles: Vehicles,
    lanes: Lanes,
    curve_enabled: bool,
    curvature: f64,
    direction: f64,
}

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields, rename_all = "UPPERCASE")]
struct Vehicles {
    lf: Vehicle,
    ff: Vehicle,
    rf: Vehicle,
    lr: Vehicle,
    rr: Vehicle,
}

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Vehicle {
    enabled: bool,
    detect: f64,
    distance: f64,
    lateral: f64,
}

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Lanes {
    left: Lane,
    right: Lane,
}

#[derive(Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Lane {
    enabled: bool,
    display: f64,
    position: f64,
}

fn on_grid(value: f64, min: f64, max: f64, scale: f64) -> bool {
    let raw = value * scale;
    (min..=max).contains(&value) && (raw - raw.round()).abs() <= 1e-7
}

type Selected = [Vec<(&'static Field, f64)>; 2];

impl Config {
    fn selected(&self) -> Option<Selected> {
        let mut lanes = Vec::new();
        for (index, lane) in [&self.lanes.left, &self.lanes.right]
            .into_iter()
            .enumerate()
        {
            if ![1., 2., 4., 6., 8., 10., 14.].contains(&lane.display)
                || !on_grid(lane.position, 0., 63., 1.)
            {
                return None;
            }
            if self.lanes_enabled && lane.enabled {
                lanes.extend([
                    (&LANES[index * 2], lane.display),
                    (&LANES[index * 2 + 1], lane.position),
                ]);
            }
        }
        if !on_grid(self.curvature, 0., 15., 1.) || !on_grid(self.direction, 0., 1., 1.) {
            return None;
        }
        if self.lanes_enabled && self.curve_enabled {
            lanes.extend([(&LANES[4], self.curvature), (&LANES[5], self.direction)]);
        }

        let v = &self.vehicles;
        let mut vehicles = Vec::new();
        for (index, vehicle) in [&v.lf, &v.ff, &v.rf, &v.lr, &v.rr].into_iter().enumerate() {
            let (min, max) = if index == 1 { (-6.4, 6.3) } else { (0., 12.7) };
            if !on_grid(vehicle.detect, 0., 31., 1.)
                || !on_grid(
                    vehicle.distance,
                    0.,
                    if index >= 3 { 25.5 } else { 204.7 },
                    10.,
                )
                || !on_grid(vehicle.lateral, min, max, 10.)
            {
                return None;
            }
            if self.vehicles_enabled && vehicle.enabled {
                vehicles.extend(VEHICLES[3 * index..3 * index + 3].iter().zip([
                    vehicle.detect,
                    vehicle.distance,
                    vehicle.lateral,
                ]));
            }
        }
        Some([lanes, vehicles])
    }
}

fn read_private_json<T: serde::de::DeserializeOwned>(path: &Path) -> io::Result<T> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)?;
    let metadata = file.metadata()?;
    if !metadata.is_file()
        || metadata.mode() & 0o7777 != 0o600
        || metadata.uid() != rustix::process::geteuid().as_raw()
        // A concurrent atomic replacement can unlink this open inode.
        || metadata.nlink() > 1
    {
        return Err(io::ErrorKind::PermissionDenied.into());
    }
    let mut data = Vec::new();
    file.take((MAX_COMMAND + 1) as u64).read_to_end(&mut data)?;
    if data.len() > MAX_COMMAND {
        return Err(io::ErrorKind::InvalidData.into());
    }
    Ok(serde_json::from_slice(&data)?)
}

fn read_command(path: &Path) -> io::Result<Command> {
    let command: Command = read_private_json(path)?;
    if command.session.is_empty() || command.session.len() > 128 {
        return Err(io::ErrorKind::InvalidData.into());
    }
    Ok(command)
}

#[derive(Debug, Deserialize)]
pub struct ObservedStatus {
    session: String,
    updated_at: f64,
    pub active: bool,
    pub reason: String,
    pub disarmed: bool,
    pub paused: bool,
}

/// Read an owned status snapshot for offline diagnostics. Use the captured
/// monotonic clock alongside the captured file; never infer current vehicle
/// readiness from a returned snapshot.
pub fn read_status(path: &Path, session: &str, now: f64) -> io::Result<Option<ObservedStatus>> {
    if session.is_empty() || session.len() > 128 || !now.is_finite() || now < 0. {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    let status: ObservedStatus = match read_private_json(path) {
        Ok(value) => value,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error),
    };
    let age = now - status.updated_at;
    if status.session != session || !(0. ..LEASE).contains(&age) || status.updated_at < 0. {
        return Ok(None);
    }
    if status.active && (status.disarmed || status.paused) {
        return Err(io::ErrorKind::InvalidData.into());
    }
    Ok(Some(status))
}

#[derive(Clone, Copy)]
struct Interlock {
    reason: &'static str,
    hard_stop: bool,
}

fn safety(
    state: &State,
    input: &ApplyInput<'_>,
    hud: &HudInput,
    lane_warnings: [bool; 2],
    source: &ClusterMessages<'_>,
) -> Result<Option<Interlock>, Error> {
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    let raw_control = input
        .subscribers
        .and_then(|state| state.topic("carControl").ok())
        .filter(|topic| {
            topic.alive
                && topic.valid
                && (0. ..0.35).contains(&(input.now_ns as f64 / 1e9 - topic.receive_time))
        })
        .and_then(|topic| match topic.event().ok()?.which().ok()? {
            event::Which::CarControl(control) => control.ok(),
            _ => None,
        });
    let wheel = cs.get_wheel_speeds()?;
    let unsafe_control = |cc: car_control::Reader<'_>| {
        cc.get_enabled() || cc.get_lat_active() || cc.get_long_active()
    };
    let supported = flags::CANFD | flags::CAMERA_SCC;
    let flags = state.config.flags;
    let (reason, hard_stop) = if flags & (supported | flags::HDA2) != supported {
        ("HDA1 CAMERA_SCC required", false)
    } else if flags & flags::CLUSTER_DIRECT_TX != 0 {
        ("RX-based cluster forwarding required", false)
    } else if !input.initialized
        || !cs.get_can_valid()
        || cs.get_can_timeout()
        || raw_control.is_none()
    {
        ("CAN or control state unavailable", false)
    } else if unsafe_control(input.control) || raw_control.is_some_and(unsafe_control) {
        ("controls active", true)
    } else if !cs.get_standstill()
        || !cs.has_wheel_speeds()
        || [
            cs.get_v_ego(),
            cs.get_v_ego_raw(),
            wheel.get_fl(),
            wheel.get_fr(),
            wheel.get_rl(),
            wheel.get_rr(),
        ]
        .into_iter()
        .any(|speed| !speed.is_finite() || f64::from(speed).abs() > 0.001)
    {
        ("vehicle moving", true)
    } else if !(cs.get_gear_shifter()? == GearShifter::Park
        || (cs.get_gear_shifter()? == GearShifter::Neutral && cs.get_brake_pressed()))
    {
        ("select P, or N with brake held", true)
    } else if cs.get_gas_pressed()
        || cs.get_left_blindspot()
        || cs.get_right_blindspot()
        || state.trailer_connected
    {
        ("pedal, blind spot or trailer warning", false)
    } else if source.adrv161.is_none()
        || source.ccnc162.is_none()
        || NAMES.iter().zip(ADDRESSES).any(|(name, address)| {
            !state
                .inputs
                .message_fresh(Channel::Cam, name, 32, input.now_ns, RX_MAX_AGE_NS)
                || !state.inputs.cam.states.get(&address).is_some_and(|rx| {
                    !rx.ignore_checksum && !rx.ignore_counter && rx.counter_fail == 0
                })
        })
    {
        ("CCNC RX stale", false)
    } else if lane_warnings.into_iter().any(|value| value)
        || hud.lane_depart.into_iter().any(|value| value)
        || hud.dm_alert != 0
        || !hud.ccnc.alert_type.is_empty()
        || hud.lane_lines.into_iter().any(|line| {
            if hud.lane_check >= 1 {
                !matches!(line.rem_euclid(10), 0 | 5)
            } else {
                line.div_euclid(10) == 2
            }
        })
        || [source.adrv161, source.ccnc162]
            .into_iter()
            .flatten()
            .any(|data| {
                data.iter()
                    .any(|(key, value)| warning_field(key) && *value != 0.)
            })
    {
        ("warning active", false)
    } else {
        return Ok(None);
    };
    Ok(Some(Interlock { reason, hard_stop }))
}

fn warning_field(key: &str) -> bool {
    key.starts_with("ALERTS_")
        || key.starts_with("SOUNDS_")
        || matches!(key, "VIBRATE" | "BCA_LEFT" | "BCA_RIGHT")
}

fn signal<'a>(message: &'a Message, field: &Field) -> Result<&'a Signal, Error> {
    message
        .signals
        .iter()
        .find(|s| {
            s.name == field.0
                && (
                    s.start_bit,
                    s.size,
                    s.factor,
                    s.offset,
                    s.signed,
                    s.little_endian,
                ) == (field.1, field.2, field.3, 0., false, field.4)
        })
        .ok_or_else(|| Error::Signal(field.0.into()))
}

fn prepare(
    dbc: &Arc<Dbc>,
    frames: &[Frame],
    selected: &Selected,
) -> Result<Option<[(usize, Vec<u8>); 2]>, Error> {
    let mut packer = Packer::new(Arc::clone(dbc));
    let mut output = [(0, Vec::new()), (0, Vec::new())];
    for (group, layout) in [&LANES[..], &VEHICLES[..]].into_iter().enumerate() {
        let name = NAMES[group];
        let address = ADDRESSES[group];
        let message = dbc.message(name)?;
        let checksum = signal(message, &Field("CHECKSUM", 0, 16, 1., true))?;
        let counter = signal(message, &Field("COUNTER", 16, 8, 1., true))?;
        if message.address != address
            || message.size != 32
            || checksum.kind != Kind::HyundaiFd
            || counter.kind != Kind::Counter
        {
            return Err(Error::Signal(name.into()));
        }
        for field in layout {
            signal(message, field)?;
        }
        let mut matching = frames
            .iter()
            .enumerate()
            .filter(|(_, frame)| frame.address == address);
        let Some((index, original)) = matching.next() else {
            return Err(Error::Signal(name.into()));
        };
        if original.data.len() != message.size || matching.next().is_some() {
            return Err(Error::Signal(name.into()));
        }
        for warning in message.signals.iter().filter(|s| warning_field(&s.name)) {
            if warning.raw(&original.data)? != 0.into() {
                return Ok(None);
            }
        }
        let values: Vec<_> = selected[group]
            .iter()
            .map(|(field, value)| (field.0, *value))
            .collect();
        let preview = packer.pack(name, &values, None)?;
        let mut data = original.data.clone();
        for (field, value) in &selected[group] {
            let signal = signal(message, field)?;
            let raw = signal.raw(&preview)?;
            let physical_raw = raw.to_i32().ok_or(Error::Numeric)?;
            let physical_raw = if field.0 == "FF_LATERAL" && physical_raw >= 64 {
                physical_raw - 128
            } else {
                physical_raw
            };
            if (f64::from(physical_raw) * field.3 - value).abs() > 1e-7 {
                return Err(Error::Signal(field.0.into()));
            }
            // Carry over only the packed allowlist. Keep the normal frame and its TX counter.
            signal.set(&mut data, &raw)?;
        }
        let crc = checksum.kind.compute(address, checksum, &mut data)?;
        checksum.set(&mut data, &crc.into())?;
        output[group] = (index, data);
    }
    Ok(Some(output))
}

pub(super) struct DebugOverride {
    command_path: PathBuf,
    status_path: PathBuf,
    last: Option<Command>,
    blocked: Option<&'static str>,
    rejected_session: Option<String>,
    released: bool,
    unsafe_since: Option<f64>,
}

impl Default for DebugOverride {
    fn default() -> Self {
        Self {
            command_path: "/dev/shm/carrot-ccnc-debug.json".into(),
            status_path: "/dev/shm/carrot-ccnc-debug-status.json".into(),
            last: None,
            blocked: None,
            rejected_session: None,
            released: false,
            unsafe_since: None,
        }
    }
}

impl DebugOverride {
    pub(super) fn apply(
        &mut self,
        state: &State,
        input: &ApplyInput<'_>,
        hud: &HudInput,
        lane_warnings: [bool; 2],
        source: &ClusterMessages<'_>,
        dbc: &Arc<Dbc>,
        frames: &mut [Frame],
    ) {
        let now = input.monotonic_ns as f64 / 1e9;
        match read_command(&self.command_path) {
            Ok(command) => self.update(
                command,
                now,
                || safety(state, input, hud, lane_warnings, source),
                dbc,
                frames,
            ),
            Err(error) => {
                let missing = error.kind() == io::ErrorKind::NotFound;
                let reason = if missing {
                    "command removed"
                } else {
                    "invalid command"
                };
                if let Some(last) = self.last.as_ref() {
                    if self.blocked != Some(reason) {
                        let _ = self.status(&last.session, now, reason, true, false, None);
                    }
                    self.blocked = Some(reason);
                    self.unsafe_since = None;
                    self.released |= missing;
                }
            }
        }
    }

    fn update(
        &mut self,
        command: Command,
        now: f64,
        safety: impl FnOnce() -> Result<Option<Interlock>, Error>,
        dbc: &Arc<Dbc>,
        frames: &mut [Frame],
    ) {
        let previous = self.last.as_ref();
        let expired = now >= command.updated_at + LEASE;
        let same_session = previous.is_some_and(|last| last.session == command.session);
        let owned = previous.is_some_and(|last| {
            last.config.transmit && !self.released && now < last.updated_at + LEASE
        });
        if owned && !same_session {
            let _ = self.status(
                &command.session,
                now,
                "session already owned",
                true,
                false,
                None,
            );
            return;
        }
        let conflict = previous.is_some_and(|last| {
            command.updated_at < last.updated_at
                || (command.updated_at == last.updated_at && command != *last)
        });
        let selected = command.config.selected().filter(|_| {
            command.updated_at <= now
                && !conflict
                && self.rejected_session.as_deref() != Some(command.session.as_str())
        });
        let Some(selected) = selected else {
            let reason = "invalid configuration or lease timestamp";
            if same_session {
                self.blocked = Some(reason);
            } else {
                self.rejected_session = Some(command.session.clone());
            }
            let _ = self.status(&command.session, now, reason, true, false, None);
            return;
        };
        if !same_session && expired {
            let _ = self.status(&command.session, now, "settings expired", false, true, None);
            return;
        }
        if !same_session {
            self.blocked = None;
            self.unsafe_since = None;
            self.released = false;
        }
        let transmit = command.config.transmit;
        if !transmit {
            self.released = true;
            self.blocked = Some("preview");
        }
        let session = command.session.clone();
        self.last = Some(command);

        let (mut reason, mut paused, mut prepared) = ("preview", false, None);
        if transmit && self.blocked.is_none() {
            match safety() {
                Err(_) => self.blocked = Some("invalid vehicle state"),
                Ok(interlock) => {
                    if let Some(Interlock {
                        reason,
                        hard_stop: true,
                    }) = interlock
                    {
                        let start = *self.unsafe_since.get_or_insert(now);
                        if now >= start + 0.5 {
                            self.blocked = Some(reason);
                        }
                    } else {
                        self.unsafe_since = None;
                    }
                    if let Some(interlock) = interlock {
                        (reason, paused) = (interlock.reason, true);
                    } else if expired {
                        (reason, paused) = ("settings expired", true);
                    } else if selected.iter().all(Vec::is_empty) {
                        reason = "no field selected";
                    } else {
                        match prepare(dbc, frames, &selected) {
                            Ok(Some(output)) => {
                                reason = "transmitting";
                                prepared = Some(output);
                            }
                            Ok(None) => (reason, paused) = ("warning active", true),
                            Err(_) => self.blocked = Some("unsupported CCNC layout or pack error"),
                        }
                    }
                }
            }
        }
        if self
            .status(
                &session,
                now,
                self.blocked.unwrap_or(reason),
                transmit && self.blocked.is_some(),
                self.blocked.is_none() && paused,
                prepared.as_ref().map(|_| &selected),
            )
            .is_err()
        {
            self.blocked = Some("status unavailable");
            return;
        }
        if let Some(output) = prepared {
            for (index, data) in output {
                frames[index].data = data;
            }
        }
    }

    fn status(
        &self,
        session: &str,
        now: f64,
        reason: &str,
        disarmed: bool,
        paused: bool,
        selected: Option<&Selected>,
    ) -> io::Result<()> {
        let mut fields = serde_json::Map::new();
        if let Some(selected) = selected {
            for (name, values) in NAMES.into_iter().zip(selected) {
                fields.insert(
                    name.into(),
                    serde_json::Value::Object(
                        values
                            .iter()
                            .map(|(field, value)| (field.0.into(), json!(value)))
                            .collect(),
                    ),
                );
            }
        }
        let status = json!({
            "session": session, "updated_at": now, "active": selected.is_some(),
            "reason": reason, "disarmed": disarmed, "paused": paused, "fields": fields,
        });
        let mut file = tempfile::NamedTempFile::new_in(
            self.status_path
                .parent()
                .ok_or(io::ErrorKind::InvalidInput)?,
        )?;
        serde_json::to_writer(file.as_file_mut(), &status)?;
        file.persist(&self.status_path)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
