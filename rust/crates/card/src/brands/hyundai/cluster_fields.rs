use super::{
    lead::{self, Lead},
    wire::{get, set, Values},
    Error,
};
use openpilot_control_policy::math::clip;

pub fn lane_desire(data: &mut Values, desire: u16) {
    match desire {
        1 | 2 => set(
            data,
            &[
                ("LANE_CHANGING", f64::from(desire)),
                ("LANELINE_CURVATURE", 15.),
                ("LANELINE_CURVATURE_DIRECTION", f64::from(desire - 1)),
            ],
        ),
        3 | 4 => {
            data.insert("LANE_CHANGING".into(), f64::from(desire));
        }
        _ => {}
    }
}

pub fn lane_lines(data: &mut Values, input: (f64, bool, u16)) {
    let (angle, active, desire) = input;
    let curvature = (angle / 3.).round_ties_even();
    set(
        data,
        &[
            (
                "LANELINE_CURVATURE",
                if active {
                    curvature.abs().min(15.) + if curvature < 0. { -1. } else { 0. }
                } else {
                    0.
                },
            ),
            (
                "LANELINE_CURVATURE_DIRECTION",
                if active && curvature < 0. { 1. } else { 0. },
            ),
        ],
    );
    if desire != 0 {
        lane_desire(data, desire);
    }
}

pub fn normalize_corner(data: &mut Values, ccnc: bool) -> Result<(), Error> {
    for side in ["LF", "RF", "LR", "RR"] {
        let distance = format!("{side}_DETECT_DISTANCE");
        let detect = format!("{side}_DETECT");
        if get(data, &distance)? != 0. && (ccnc || get(data, &detect)? >= 4.) {
            data.insert(
                std::sync::Arc::<str>::from(detect),
                if ccnc { 3. } else { 1. },
            );
        } else if ccnc && matches!(get(data, &detect)?, 1. | 2.) {
            // carrot PR580: stock flicks a box with distance 0 between car
            // frames; keep the grey car.
            data.insert(std::sync::Arc::<str>::from(detect), 3.);
        }
    }
    Ok(())
}

pub type LeadDisplayInput<'a> = (&'a [Lead], (&'a [f64], &'a [f64]), bool, Option<f64>);

pub fn front_lead(data: &mut Values, input: LeadDisplayInput<'_>) -> Result<(), Error> {
    let (leads, path, enabled, hud) = input;
    let Some(lead) = lead::nearest(leads) else {
        set(
            data,
            &[
                ("FF_DETECT", 0.),
                ("FF_DISTANCE", 204.6),
                ("FF_LATERAL", 0.),
            ],
        );
        return Ok(());
    };
    second_front_lead(data, leads, path, lead.d_rel)?;
    let stock = get(data, "FF_LATERAL")?;
    let stock = if stock >= 6.4 { stock - 12.8 } else { stock };
    let lateral = lead::lateral(lead, path)?;
    let same = get(data, "FF_DETECT")? != 0.
        && (get(data, "FF_DISTANCE")? - lead.d_rel).abs() <= 3.
        && (stock - lateral).abs() <= 1.;
    if !same {
        data.insert("FF_DETECT".into(), if enabled { 4. } else { 3. });
    }
    set(
        data,
        &[
            ("FF_DISTANCE", clip(lead.d_rel, 0.1, 204.5)),
            ("FF_LATERAL", clip(hud.unwrap_or(lateral), -6.4, 6.3)),
        ],
    );
    Ok(())
}

// Each 0x162 starts from a fresh camera snapshot. Leaving an empty OEM slot
// untouched clears the previous overlay and preserves any stock cone or box.
fn second_front_lead(
    data: &mut Values,
    leads: &[Lead],
    path: (&[f64], &[f64]),
    nearest_distance: f64,
) -> Result<(), Error> {
    if data.get("FF_DETECT_ALT") != Some(&0.) {
        return Ok(());
    }
    // Only leadOne and leadTwo are supplied, so at most one can be farther.
    let Some(second) = leads.iter().find(|candidate| {
        candidate.d_rel - nearest_distance >= 5.
            && lead::nearest(std::slice::from_ref(candidate)).is_some()
    }) else {
        return Ok(());
    };
    let lateral = lead::lateral(second, path)?;
    if !lateral.is_finite() || lateral.abs() > 1.8 {
        return Ok(());
    }

    // Reuse decoded keys. The packer wraps negative offsets into seven bits
    // for both FF_LATERAL fields.
    for (name, value) in [
        ("FF_DISTANCE_ALT", clip(second.d_rel, 0.1, 204.5)),
        ("FF_LATERAL_ALT", clip(lateral, -6.4, 6.3)),
        ("FF_DETECT_ALT", 2.),
    ] {
        if let Some(field) = data.get_mut(name) {
            *field = value;
        } else {
            return Ok(());
        }
    }
    Ok(())
}

pub fn hide_service_warning(data: &mut Values) {
    let mut hidden = false;
    for name in ["FAULT_LCA", "FAULT_HDA"] {
        if data.get(name) == Some(&1.) {
            data.insert(name.into(), 0.);
            hidden = true;
        }
    }
    if hidden && data.get("FAULT_DAS") == Some(&1.) {
        data.insert("FAULT_DAS".into(), 0.);
    }
}

pub fn hide_alerts(
    data: &mut Values,
    extended: bool,
    soft_hold: u8,
    trailer: bool,
) -> Result<(), Error> {
    if [1., 2., 5., 6., 10., 21., 22.].contains(&get(data, "ALERTS_2")?) {
        set(data, &[("ALERTS_2", 0.), ("DAW_ICON", 0.)]);
    }
    if get(data, "ALERTS_1")? == 0. {
        set(
            data,
            &[("SOUNDS_1", 0.), ("SOUNDS_2", 0.), ("SOUNDS_4", 0.)],
        );
    }
    let alert = get(data, "ALERTS_3")?;
    if [3., 4., 11., 12., 13., 14., 17., 19., 26., 7., 8., 9., 10.].contains(&alert)
        || (extended && [20., 27., 28.].contains(&alert))
    {
        set(data, &[("ALERTS_3", 0.), ("SOUNDS_3", 0.)]);
    }
    let alert = get(data, "ALERTS_5")?;
    if [1., 2., 3., 4., 5.].contains(&alert)
        || (extended && ((alert == 11. && soft_hold == 0) || (trailer && alert == 6.)))
    {
        data.insert("ALERTS_5".into(), 0.);
    }
    Ok(())
}

/// Preserve OEM popup/sound precedence before adding the source DM hands-on warning.
pub enum MonitoringSound {
    None,
    Oem,
    Chime,
}

pub fn driver_monitoring_alert(
    data: &mut Values,
    level: u8,
    stock: &Values,
) -> Result<MonitoringSound, Error> {
    if !(1..=3).contains(&level) {
        return Ok(MonitoringSound::None);
    }
    let stock_alert = get(stock, "ALERTS_2")?;
    if [7., 8., 9., 10., 14., 21.].contains(&stock_alert) {
        data.insert("ALERTS_2".into(), stock_alert);
        for index in 1..=4 {
            let name = format!("SOUNDS_{index}");
            data.insert(
                std::sync::Arc::<str>::from(name.clone()),
                get(stock, &name)?,
            );
        }
        return Ok(MonitoringSound::Oem);
    }
    if get(data, "ALERTS_2")? == 0. {
        data.insert("ALERTS_2".into(), if level == 3 { 2. } else { 1. });
        if level == 3 {
            let silent = (1..=4)
                .map(|index| get(data, &format!("SOUNDS_{index}")))
                .collect::<Result<Vec<_>, _>>()?
                .into_iter()
                .all(|sound| sound == 0.);
            if silent {
                data.insert("SOUNDS_2".into(), 3.);
                return Ok(MonitoringSound::Chime);
            }
        }
    }
    Ok(MonitoringSound::None)
}

#[cfg(test)]
mod tests {
    use super::super::wire::{values, CanWriter};
    use super::*;
    use std::path::Path;

    fn camera() -> Values {
        values(&[
            ("FF_DETECT", 0.),
            ("FF_DISTANCE", 0.),
            ("FF_LATERAL", 0.),
            ("FF_DETECT_ALT", 0.),
            ("FF_DISTANCE_ALT", 204.6),
            ("FF_LATERAL_ALT", 0.),
        ])
    }

    fn car(d_rel: f64, y_rel: f64) -> Lead {
        Lead {
            status: true,
            d_rel,
            y_rel,
            ..Lead::default()
        }
    }

    fn display(stock: &Values, leads: &[Lead]) -> Values {
        let mut frame = stock.clone();
        front_lead(&mut frame, (leads, (&[0., 40.], &[0., 2.]), true, None)).unwrap();
        frame
    }

    #[test]
    fn second_car_uses_path_and_inclusive_thresholds_in_either_order() {
        let near = car(15., 0.);
        let far = car(20., 0.8);
        for leads in [[far, near], [near, far]] {
            let data = display(&camera(), &leads);
            assert_eq!(data["FF_DISTANCE"], 15.);
            assert_eq!(data["FF_DETECT_ALT"], 2.);
            assert_eq!(data["FF_DISTANCE_ALT"], 20.);
            assert_eq!(data["FF_LATERAL_ALT"], -1.8);
        }
        let data = display(&camera(), &[near, car(210., -2.)]);
        assert_eq!(data["FF_DISTANCE_ALT"], 204.5);
        assert_eq!(data["FF_LATERAL_ALT"], 0.);
    }

    #[test]
    fn empty_camera_clears_overlay_when_second_car_is_missing_or_invalid() {
        let stock = camera();
        let near = car(15., 0.);
        assert_eq!(display(&stock, &[near, car(20., 0.)])["FF_DETECT_ALT"], 2.);
        for second in [
            car(19.99, 0.),
            car(20., 0.81),
            car(20., -2.81),
            car(f64::NAN, 0.),
            car(f64::INFINITY, 0.),
            car(20., f64::NAN),
            Lead {
                v_rel: f64::INFINITY,
                ..car(20., 0.)
            },
            Lead {
                status: false,
                ..car(20., 0.)
            },
        ] {
            assert_eq!(display(&stock, &[near, second])["FF_DETECT_ALT"], 0.);
        }
        assert_eq!(display(&stock, &[near])["FF_DETECT_ALT"], 0.);
        assert_eq!(display(&stock, &[])["FF_DETECT_ALT"], 0.);
    }

    #[test]
    fn stock_cone_keeps_all_three_fields() {
        let mut stock = camera();
        set(
            &mut stock,
            &[
                ("FF_DETECT_ALT", 4.),
                ("FF_DISTANCE_ALT", 12.),
                ("FF_LATERAL_ALT", 12.7),
            ],
        );
        let data = display(&stock, &[car(15., 0.), car(20., 0.)]);
        for field in ["FF_DETECT_ALT", "FF_DISTANCE_ALT", "FF_LATERAL_ALT"] {
            assert_eq!(data[field], stock[field]);
        }
    }

    #[test]
    fn negative_offsets_wrap_identically_in_ccnc_frame() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut writer = CanWriter::new(&path).unwrap();
        let data = display(&camera(), &[car(10., 0.7), car(20., 0.2)]);
        let frame = writer.frame("CCNC_0x162", 0, &data, None).unwrap();
        assert_eq!(frame.address, 0x162);
        assert_eq!(frame.data[10] & 0x7f, 128 - 12);
        assert_eq!(frame.data[13] & 0x7f, frame.data[10] & 0x7f);
        assert_eq!(frame.data[11] & 0x1f, 2);
        assert_eq!(
            u16::from_le_bytes([frame.data[11], frame.data[12]]) >> 5,
            200
        );
    }
}
