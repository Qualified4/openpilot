//! Replay of the section target over card's section replay (ignored; driven by
//! CARROT_SECTION_IN=<tsv from card section_replay>, CARROT_SECTION_PARAMS=<params
//! dir> and CARROT_SECTION_OUT=<tsv>). Builds the carState fields that carrot-man
//! reads for the section and point limits and records desiredSpeed and its source.

use std::io::{BufRead, Write};

use super::{settings::Settings, CarState, CarrotServ, TickInput, VehicleCameraPoint};

#[test]
#[ignore]
fn carrot_section_replay() {
    let Ok(input) = std::env::var("CARROT_SECTION_IN") else {
        return;
    };
    let params = openpilot_params::Params::open(
        std::path::Path::new(&std::env::var("CARROT_SECTION_PARAMS").unwrap()),
        "d",
    )
    .unwrap();
    let mut serv = CarrotServ::new(Settings::read(&params).unwrap());
    let mut out = std::io::BufWriter::new(
        std::fs::File::create(std::env::var("CARROT_SECTION_OUT").unwrap()).unwrap(),
    );
    let mut lines = std::io::BufReader::new(std::fs::File::open(input).unwrap()).lines();
    let header: Vec<String> = lines
        .next()
        .unwrap()
        .unwrap()
        .split('\t')
        .map(str::to_owned)
        .collect();
    writeln!(out, "{}\tdesired\tsource", header.join("\t")).unwrap();
    let mut distance = 0.;
    let mut previous: Option<f64> = None;
    for line in lines {
        let line = line.unwrap();
        let row: std::collections::HashMap<&str, &str> = header
            .iter()
            .map(String::as_str)
            .zip(line.split('\t'))
            .collect();
        let f = |k: &str| row[k].parse::<f64>().unwrap();
        let now = f("mono") * 1e-9;
        let v_ego = f("v_ego");
        if let Some(previous) = previous {
            distance += v_ego * (now - previous).clamp(0., 1.);
        }
        previous = Some(now);
        let points = row["points"]
            .split(';')
            .filter(|p| !p.is_empty())
            .map(|p| {
                let (speed, distance) = p.split_once(':').unwrap();
                VehicleCameraPoint {
                    speed_limit: speed.parse().unwrap(),
                    distance: distance.parse().unwrap(),
                }
            })
            .collect();
        let car = CarState {
            v_ego,
            v_clu_ratio: f("v_clu_ratio"),
            v_cruise: f("v_cruise"),
            speed_limit: f("speed_limit"),
            speed_limit_distance: f("sld"),
            school_zone_active: row["school"] == "1",
            vehicle_navi_active: row["navi_active"] == "1",
            vehicle_navi_speed: f("navi_speed"),
            vehicle_navi_section_active: row["section_active"] == "1",
            vehicle_navi_section_cap: f("cap"),
            vehicle_navi_camera_points: points,
            vehicle_navi_exclude_virtual_1m: row["exclude1m"] == "1",
            vehicle_navi_available: true,
            gas_pressed: row["gas"] == "1",
            can_valid: true,
            ..CarState::default()
        };
        let d = serv.tick(TickInput {
            now,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: distance,
            vision_speed: 250.,
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        });
        writeln!(out, "{line}\t{}\t{}", d.desired_speed, d.source).unwrap();
    }
}
