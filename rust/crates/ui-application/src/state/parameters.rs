use crate::{params::Read, Error};
use serde::{Deserialize, Serialize};
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RealtimeParams {
    pub record_audio: bool,
    pub is_metric: bool,
    pub always_on_dm: bool,
}
impl RealtimeParams {
    pub fn read(params: &impl Read) -> Result<Self, Error> {
        Ok(Self {
            record_audio: params.boolean("RecordAudio")?,
            is_metric: params.boolean("IsMetric")?,
            always_on_dm: params.boolean("AlwaysOnDM")?,
        })
    }
}
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct CarConfig {
    pub alpha_longitudinal_available: bool,
    pub max_lateral_accel: f64,
    pub openpilot_longitudinal_control: bool,
}
impl CarConfig {
    pub fn decode(bytes: &[u8]) -> Result<Self, Error> {
        let reader =
            capnp::serialize::read_message(&mut std::io::Cursor::new(bytes), Default::default())?;
        let cp = reader.get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()?;
        Ok(Self {
            alpha_longitudinal_available: cp.get_alpha_longitudinal_available(),
            max_lateral_accel: f64::from(cp.get_max_lateral_accel()),
            openpilot_longitudinal_control: cp.get_openpilot_longitudinal_control(),
        })
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl From<openpilot_jetlink::status::Badge> for Badge {
    fn from(value: openpilot_jetlink::status::Badge) -> Self {
        Self {
            text: value.text,
            style: value.style,
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ModelStatus {
    pub compiled: bool,
    pub compile_pending: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
}
#[derive(Clone, Debug, Default, Serialize)]
pub struct SlowParams {
    pub car: Option<CarConfig>,
    pub has_longitudinal_control: bool,
    pub show_debug_ui: i32,
    pub show_date_time: i32,
    pub show_radar_info: i32,
    pub show_brightness_ratio: f64,
    pub onroad_auto_brightness_min: i32,
    pub show_model_view: i32,
    pub share_data: bool,
    pub show_camera_with_cluster: bool,
    pub show_mici_face: bool,
    pub usbgpu_present: bool,
    pub usbgpu_compiled: bool,
    pub usbgpu_compile_pending: bool,
    pub usbgpu_loading: bool,
    pub usbgpu_active: bool,
    pub usbgpu_startup_failed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
    /// A non-default internal model running (white) or chosen but not loaded
    /// (red); none for CD210.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub internal_model_badge: Option<Badge>,
}

/// The badge for drivingd's InternalDrivingModelStatus (ids such as cheddar
/// or popv2; the badge shows the id in capitals).
fn internal_model_badge(bytes: Option<&[u8]>) -> Option<Badge> {
    let status: serde_json::Value = serde_json::from_slice(bytes?).ok()?;
    let badge = |text: String, style: &str| Badge {
        text,
        style: style.into(),
    };
    let selected = status["selected"].as_str().unwrap_or("cd210");
    let running = status["running"].as_str().unwrap_or("cd210");
    if running != selected && selected != "cd210" {
        Some(badge(format!("{} ERROR", selected.to_uppercase()), "error"))
    } else if running != "cd210" {
        Some(badge(running.to_uppercase(), "ready"))
    } else {
        None
    }
}

impl SlowParams {
    pub fn refresh(&mut self, params: &impl Read, models: ModelStatus) -> Result<(), Error> {
        if let Some(bytes) = params.bytes("CarParamsPersistent")? {
            let car = CarConfig::decode(&bytes)?;
            self.has_longitudinal_control = if car.alpha_longitudinal_available {
                params.boolean("AlphaLongitudinalEnabled")?
            } else {
                car.openpilot_longitudinal_control
            };
            self.car = Some(car);
        }
        self.show_debug_ui = params.integer("ShowDebugUI")?;
        self.show_date_time = params.integer("ShowDateTime")?;
        self.show_radar_info = params.integer("ShowRadarInfo")?;
        self.show_brightness_ratio = f64::from(params.integer("ShowCustomBrightness")?) / 100.0;
        self.onroad_auto_brightness_min = params.integer("OnroadAutoBrightnessMin")?;
        self.show_model_view = params.integer("ShowModelView")?;
        self.share_data = params.boolean("ShareData")?;
        self.show_camera_with_cluster = params.integer("ShowCameraWithCluster")? == 1;
        self.show_mici_face = show_mici_face(params)?;
        self.usbgpu_present = params.boolean("UsbGpuPresent")?;
        self.usbgpu_compiled = models.compiled;
        self.usbgpu_compile_pending = models.compile_pending;
        self.delivery_badge = models.delivery_badge;
        self.recovery_badge = models.recovery_badge;
        self.jetlink_badge = models.jetlink_badge;
        self.usbgpu_loading = params.boolean("UsbGpuLoading")?;
        self.usbgpu_active = params.boolean("UsbGpuActive")?;
        self.usbgpu_startup_failed = params.boolean("UsbGpuStartupFailed")?;
        self.internal_model_badge =
            internal_model_badge(params.bytes("InternalDrivingModelStatus")?.as_deref());
        Ok(())
    }
}

pub fn show_mici_face(params: &dyn Read) -> Result<bool, Error> {
    Ok(crate::params::typed::integer(params, "ShowMiciFace", true)?.unwrap_or(1) != 0)
}

#[cfg(test)]
mod show_mici_face_tests {
    use super::show_mici_face;
    use openpilot_params::{
        Params, CLEAR_ON_IGNITION_ON, CLEAR_ON_MANAGER_START, CLEAR_ON_OFFROAD_TRANSITION,
        CLEAR_ON_ONROAD_TRANSITION, PERSISTENT,
    };

    #[test]
    fn missing_defaults_to_mici_and_explicit_values_persist() {
        let info = openpilot_params::metadata("ShowMiciFace").expect("ShowMiciFace registered");
        assert_eq!(info.flags, PERSISTENT);
        assert_eq!(info.default, Some("1"));

        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        assert_eq!(params.get("ShowMiciFace").unwrap(), None);
        assert!(
            show_mici_face(&params).unwrap(),
            "missing key defaults to mici"
        );

        params.put("ShowMiciFace", b"0").unwrap();
        assert!(
            !show_mici_face(&params).unwrap(),
            "explicit 0 selects camera"
        );

        for flag in [
            CLEAR_ON_MANAGER_START,
            CLEAR_ON_ONROAD_TRANSITION,
            CLEAR_ON_OFFROAD_TRANSITION,
            CLEAR_ON_IGNITION_ON,
        ] {
            params.clear(flag).unwrap();
        }
        let reopened = Params::open(root.path(), "d").unwrap();
        assert_eq!(
            reopened.get("ShowMiciFace").unwrap().as_deref(),
            Some(&b"0"[..])
        );
        assert!(
            !show_mici_face(&reopened).unwrap(),
            "0 persists across clears"
        );

        reopened.put("ShowMiciFace", b"1").unwrap();
        reopened.clear(CLEAR_ON_MANAGER_START).unwrap();
        let reopened2 = Params::open(root.path(), "d").unwrap();
        assert_eq!(
            reopened2.get("ShowMiciFace").unwrap().as_deref(),
            Some(&b"1"[..])
        );
        assert!(
            show_mici_face(&reopened2).unwrap(),
            "explicit 1 selects mici and persists"
        );
    }
}

#[cfg(test)]
mod internal_model_badge_tests {
    use super::internal_model_badge;

    fn badge(json: &str) -> Option<(String, String)> {
        internal_model_badge(Some(json.as_bytes())).map(|badge| (badge.text, badge.style))
    }

    #[test]
    fn shows_cheddar_and_a_failed_choice_but_not_cd210() {
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cheddar","error":null}"#),
            Some(("CHEDDAR".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cd210","error":"load: x"}"#),
            Some(("CHEDDAR ERROR".into(), "error".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cd210","running":"cd210","error":null}"#),
            None
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"popv2","error":null}"#),
            Some(("POPV2".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"cd210","error":"model files: x"}"#),
            Some(("POPV2 ERROR".into(), "error".into()))
        );
        assert_eq!(internal_model_badge(None).map(|badge| badge.text), None);
    }
}
