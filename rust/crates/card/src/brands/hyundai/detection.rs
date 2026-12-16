//! Native translation of Hyundai `_get_params` capability and safety detection.
use super::{
    bus::{contains, size, CanBus, Fingerprints},
    flags::{self as f, ext, safety},
};
use openpilot_cereal::car_capnp::car_params::SafetyModel;

pub struct DetectionInput<'a> {
    pub candidate: &'a str,
    pub fingerprints: &'a Fingerprints,
    pub flags: u32,
    pub has_radar_dbc: bool,
    pub camera_scc: i32,
    pub hda2: i32,
    pub radar_tracks: i32,
    pub alpha_long: bool,
}

#[derive(Debug)]
pub struct Detection {
    pub flags: u32,
    pub ext_flags: u32,
    pub bsm: bool,
    pub radar_unavailable: bool,
    pub longitudinal: bool,
    pub safety_model: SafetyModel,
    pub safety_param: u16,
    pub bus: CanBus,
}

pub fn bosch_mrrevo14f_bus(
    candidate: &str,
    flags: u32,
    fingerprints: &Fingerprints,
    buses: &[u8],
) -> Option<u8> {
    if flags & f::CANFD != 0
        || !matches!(
            candidate,
            "HYUNDAI_ELANTRA"
                | "HYUNDAI_ELANTRA_GT_I30"
                | "HYUNDAI_KONA"
                | "HYUNDAI_KONA_EV"
                | "HYUNDAI_KONA_EV_2022"
                | "KIA_FORTE"
        )
    {
        return None;
    }
    buses
        .iter()
        .copied()
        .find(|bus| (0x601..0x613).all(|address| size(fingerprints, *bus, address) == Some(8)))
}

pub fn detect(input: DetectionInput<'_>) -> Detection {
    let DetectionInput {
        candidate,
        fingerprints: fp,
        mut flags,
        has_radar_dbc,
        camera_scc,
        hda2,
        radar_tracks,
        alpha_long,
    } = input;
    if camera_scc > 0 {
        flags |= f::CAMERA_SCC;
    }
    let bus = CanBus::fingerprint(fp, hda2 > 0, camera_scc);
    let mut ext_flags = if candidate == "KIA_SORENTO" {
        ext::RADAR_GROUP4
    } else {
        0
    };
    if let Some(observed) = bosch_mrrevo14f_bus(candidate, flags, fp, &[bus.cam, bus.acan]) {
        ext_flags |= ext::BOSCH_RADAR;
        if observed == bus.acan {
            ext_flags |= ext::BOSCH_RADAR_BUS1;
        }
    }
    let mut safety_param = 0;
    let (bsm, safety_model) = if flags & f::CANFD != 0 {
        if [0x161, 0x162]
            .iter()
            .all(|&address| size(fp, bus.cam, address) == Some(32))
        {
            ext_flags |= ccnc_map::activation::CLUSTER_RX;
        }
        if contains(fp, bus.ecan, 0x105) {
            flags |= f::HYBRID;
        }
        if size(fp, bus.ecan, 0xfa) == Some(32) && size(fp, bus.ecan, 0x230) == Some(32) {
            ext_flags |= ext::EV_MODE_230;
        }
        if candidate != "HYUNDAI_TUCSON_4TH_GEN" && contains(fp, bus.cam, 0xcb) {
            flags |= f::ANGLE_CONTROL;
        }
        if contains(fp, bus.acan, 0x210) {
            ext_flags |= ext::RADAR_GROUP1;
        } else if contains(fp, bus.acan, 0x400) && contains(fp, bus.acan, 0x41d) {
            ext_flags |= ext::RADAR_GROUP3;
        }
        if (0x235..0x249).all(|address| size(fp, bus.acan, address) == Some(32)) {
            ext_flags |= ext::CORNER_235;
        }
        if (0x180..0x185).all(|address| size(fp, bus.acan, address) == Some(32)) {
            ext_flags |= ext::CORNER_180;
        }
        if hda2 > 0 {
            flags |= f::HDA2;
            let alt = if camera_scc > 0 {
                contains(fp, bus.acan, 0x110)
            } else {
                contains(fp, bus.cam, 0x110) || !contains(fp, bus.cam, 0x2a4)
            };
            if alt {
                flags |= f::ALT_STEERING;
            }
        }
        if !contains(fp, bus.ecan, 0x1cf) {
            flags |= f::ALT_BUTTONS;
        }
        if contains(fp, bus.ecan, 0x40) {
            flags |= f::ALT_GEARS;
        } else if contains(fp, bus.ecan, 69) {
            ext_flags |= ext::GEARS_69;
        } else if contains(fp, bus.ecan, 112) {
            flags |= f::ALT_GEARS_2;
        } else if !contains(fp, bus.ecan, 0x130) {
            ext_flags |= ext::GEARS_NONE;
        }
        if flags & f::HDA2 != 0 {
            safety_param |= safety::LKA_STEERING;
            if flags & f::ALT_STEERING != 0 {
                safety_param |= safety::ALT_STEERING;
            }
        }
        if flags & f::ALT_BUTTONS != 0 {
            safety_param |= safety::ALT_BUTTONS;
        }
        if flags & f::CAMERA_SCC != 0 {
            safety_param |= safety::CAMERA_SCC;
        }
        if contains(fp, bus.ecan, 0x1fa) {
            ext_flags |= ext::NAVI_CLUSTER;
        }
        let bsm = [bus.ecan, bus.cam].into_iter().any(|channel| {
            size(fp, channel, 0x1ba) == Some(24) || size(fp, channel, 0x1e5) == Some(16)
        });
        (bsm, SafetyModel::HyundaiCanfd)
    } else {
        if contains(fp, 2, 0x485) {
            flags |= f::SEND_LFA;
        }
        if contains(fp, 0, 0x38d) || contains(fp, 2, 0x38d) {
            flags |= f::USE_FCA;
        }
        if flags & f::CAMERA_SCC != 0 {
            safety_param |= safety::CAMERA_SCC;
        }
        if contains(fp, 0, 1348) {
            ext_flags |= ext::NAVI_CLUSTER;
        }
        if contains(fp, 0, 1157) || contains(fp, 2, 1157) {
            ext_flags |= ext::HAS_LFAHDA;
        }
        (
            contains(fp, 0, 0x58b),
            if flags & f::LEGACY != 0 {
                SafetyModel::HyundaiLegacy
            } else {
                SafetyModel::Hyundai
            },
        )
    };
    if flags & f::ALT_LIMITS != 0 {
        safety_param |= safety::ALT_LIMITS;
    }
    let mut radar_unavailable = !contains(fp, 1, 0x500) || !has_radar_dbc;
    let mut longitudinal = alpha_long;
    if flags & f::CAMERA_SCC != 0 || radar_tracks > 0 || radar_tracks == -2 {
        radar_unavailable = false;
        longitudinal = camera_scc < 3;
    }
    if longitudinal {
        safety_param |= safety::LONG;
    }
    if flags & f::HYBRID != 0 {
        safety_param |= safety::HYBRID_GAS;
    } else if flags & f::EV != 0 {
        safety_param |= safety::EV_GAS;
    } else if flags & f::FCEV != 0 {
        safety_param |= safety::FCEV_GAS;
    }
    Detection {
        flags,
        ext_flags,
        bsm,
        radar_unavailable,
        longitudinal,
        safety_model,
        safety_param,
        bus,
    }
}

/// Camera SCC platforms with the 24-byte, positive-left 0x3a5 layout.
/// A skipped ECU query still requires the live A-CAN layout check in radarcan.
pub fn supports_3a5(candidate: &str, radar_fw: Option<&[u8]>) -> bool {
    matches!(
        candidate,
        "HYUNDAI_SONATA_2024"
            | "HYUNDAI_KONA_2ND_GEN"
            | "KIA_CARNIVAL_4TH_GEN"
            | "KIA_K4_2025"
            | "KIA_K5_2025"
            | "KIA_NIRO_EV_2ND_GEN"
            | "KIA_NIRO_HEV_2ND_GEN"
            | "KIA_SORENTO_2024"
    ) && radar_fw.is_none_or(|fw| {
        let Some(version) = fw.strip_prefix(b"\xf1\x00") else {
            return false;
        };
        let mut tokens = version
            .split(u8::is_ascii_whitespace)
            .filter(|v| !v.is_empty());
        let platform = tokens.next();
        tokens.next() == Some(b"RDR".as_slice())
            && (candidate != "HYUNDAI_SONATA_2024" || platform == Some(b"DN8_".as_slice()))
    })
}

#[test]
fn radar_layout_checks_model_and_observed_firmware() {
    let car = "HYUNDAI_SONATA_2024";
    assert!(supports_3a5(car, None));
    assert!(supports_3a5(car, Some(b"\xf1\x00DN8_ RDR -----")));
    assert!(!supports_3a5(car, Some(b"\xf1\x00NX4__ RDR")));
    assert!(!supports_3a5(car, Some(b"unknown")));
    assert!(!supports_3a5("HYUNDAI_TUCSON_4TH_GEN", None));
}
