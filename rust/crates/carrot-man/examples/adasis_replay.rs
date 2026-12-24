//! Offline replay of carState rows through `CarrotServ::tick`, one JSON line per tick.
//!
//! Input CSV header: `t,odo,v,info,dist,src,lb,rb,sp,tq,angle,link`.
//! Usage: `adasis_replay <rows.csv> <AutoTurnControl> [TurnSpeedControlMode=0] [AutoNaviCountDownMode]`

use openpilot_carrot_man::serv::{settings::Settings, CarState, CarrotServ, TickInput};
use std::io::{BufRead, BufReader, Write};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, default: i64| args.get(i).map_or(Ok(default), |s| s.parse());
    let settings: Settings = serde_json::from_value(serde_json::json!({
        "bump_speed": 35., "bump_time": 1., "bump_end_distance": 2., "control_end": 9.,
        "rear_hold_distance": 100., "control_mode": 2, "vehicle_can_control": 1,
        "school_control": false, "camera_control_mode": 1, "safety_factor": 1.,
        "deceleration": 0.5, "countdown_mode": arg(4, 0)?, "turn_speed_mode": arg(3, 0)?,
        "map_turn_factor": 1., "auto_turn_speed": 40., "auto_turn_map_change": 0,
        "auto_turn_control": arg(2, 2)?, "auto_turn_end": 6., "curve_lower_limit": 30.,
        "is_metric": true, "road_limit_offset": -1., "curve_factor": 0.8, "language": "ko"
    }))?;
    let mut serv = CarrotServ::new(settings);
    let rows = BufReader::new(std::fs::File::open(&args[1])?);
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    for line in rows.lines().skip(1) {
        let line = line?;
        let f: Vec<&str> = line.split(',').collect();
        let num = |i: usize| f[i].parse::<f64>();
        let flag = |i: usize| f[i] == "1";
        // Built through serde so the same replay also compiles against older `CarState`s.
        let car: CarState = serde_json::from_value(serde_json::json!({
            "vEgo": num(2)?,
            "vehicleNaviTurnInfo": f[3].parse::<i8>()?,
            "vehicleNaviTurnDistance": num(4)?,
            "vehicleNaviTurnSource": f[5].parse::<u8>()?,
            "leftBlinker": flag(6),
            "rightBlinker": flag(7),
            "steeringPressed": flag(8),
            "steeringTorque": num(9)?,
            "steeringAngleDeg": num(10)?,
        }))?;
        let decision = serv.tick(TickInput {
            now: num(0)?,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: num(1)?,
            vision_speed: 0.,
            navi_curve_speed: openpilot_carrot_man::curve::NO_LIMIT_KPH,
            route_speed: 0.,
            gps: Default::default(),
            // Recorded navInstruction is `valid=false`, which `bus::fallback` drops.
            nav_instruction: None,
            pose: None,
        });
        writeln!(
            out,
            "{}",
            serde_json::json!({
                "t": num(0)?,
                "decision": decision,
                "turn_info": serv.nav.turn_info,
                "x_turn_distance": serv.nav.x_turn_distance,
                "left_turn_seconds": serv.speed.left_turn_seconds,
                "atc_activate_count": serv.speed.atc_activate_count,
            })
        )?;
    }
    Ok(())
}
