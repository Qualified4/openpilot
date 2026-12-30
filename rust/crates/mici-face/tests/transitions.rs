use openpilot_mici_face::{
    director::Output,
    rig::F,
    scene::Scene,
    signals::{Events, Gear, Source},
    targets::p,
    FacePlayer, Signals,
};

struct Drive {
    player: FacePlayer,
    frame: u32,
    s: Signals,
}

impl Drive {
    fn new(enabled: bool) -> Self {
        let mut drive = Self {
            player: FacePlayer::new(),
            frame: 0,
            s: Signals {
                car_seen: true,
                car_fresh: true,
                started: true,
                enabled,
                engageable: true,
                lat_active: enabled,
                long_active: enabled,
                gear: Gear::Drive,
                v_ego: 15.,
                v_cruise: 80.,
                set_kph: 80.,
                face_detected: true,
                local_hour: Some(12),
                ..Signals::NEUTRAL
            },
        };
        drive.run(120);
        drive
    }

    fn run(&mut self, frames: u32) -> Output {
        let mut step = || {
            self.frame += 1;
            self.player.step_at(f64::from(self.frame) / 20., &self.s)
        };
        for _ in 1..frames {
            step();
        }
        step()
    }

    fn asleep() -> Self {
        let mut d = Self::new(false);
        d.s.standstill = true;
        d.s.v_ego = 0.;
        d.run(820);
        assert_eq!(d.pose(), (1., 1.));
        d
    }

    fn pose(&self) -> (f32, f32) {
        let pose = self.player.rig.targets.sleep.unwrap_or_default();
        (pose.closure, pose.pitch)
    }
}

#[test]
fn blocked_keeps_its_side_and_cannot_debut_after_clear() {
    for masked in [false, true] {
        let mut d = Drive::new(true);
        d.s.left_blinker = true;
        d.s.left_blindspot = true;
        d.s.events = Events(Events::LANE_BLOCKED);
        d.s.dm_level = u8::from(masked);
        d.run(10);
        d.s.left_blinker = false;
        d.s.left_blindspot = false;
        d.s.events = Events(0);
        for frame in 0..38 {
            if frame == 8 {
                d.s.dm_level = 0;
            }
            let scene = d.run(1).scene;
            if masked {
                assert_ne!(scene, Scene::LaneBlocked);
            } else {
                assert_eq!(scene, Scene::LaneBlocked);
                assert_eq!(d.player.rig.targets.chev_side, -1);
                assert_eq!(d.player.rig.targets.bsd, (true, false));
            }
        }
    }
}

#[test]
fn missing_direction_never_invents_a_side() {
    let mut d = Drive::new(true);
    d.s.lane_change = true;
    assert_eq!(d.run(1).scene, Scene::Lane);
    assert_eq!(d.player.rig.targets.face[F::Gx as usize], 0.);
    d.s.events = Events(Events::LANE_BLOCKED);
    assert_eq!(d.run(1).scene, Scene::LaneBlocked);
    assert_eq!(d.player.rig.targets.face[F::Gx as usize], 0.);
    assert_eq!(d.player.rig.targets.props[p::CHEV], 0.);
    assert_eq!(d.player.rig.targets.props[p::BSD], 0.);
}

#[test]
fn lane_finishes_on_the_original_side() {
    let mut d = Drive::new(true);
    d.s.lane_change = true;
    d.s.right_blinker = true;
    d.run(20);
    d.s.right_blinker = false;
    for _ in 0..15 {
        d.run(1);
        assert!(d.player.rig.v(F::Gx) > 19.);
        assert_eq!(d.player.rig.targets.face[F::Gx as usize], 20.);
        assert_eq!(d.player.rig.prop(p::CHEV), 0.);
    }
    d.s.lane_change = false;
    d.run(20);
    assert!(d.player.rig.v(F::Gx).abs() < 1.);
}

#[test]
fn latest_engagement_edge_wins() {
    for enabled in [true, false] {
        let mut d = Drive::new(!enabled);
        for (state, n) in [(enabled, 12), (!enabled, 8), (enabled, 6)] {
            d.s.enabled = state;
            d.s.long_active = state;
            d.s.lat_active = state;
            let out = d.run(n);
            assert_eq!(
                out.scene,
                if state {
                    Scene::Engage
                } else {
                    Scene::Disengage
                }
            );
        }
    }
}

#[test]
fn urgent_warning_cuts_celebration_immediately() {
    let mut d = Drive::new(false);
    d.s.enabled = true;
    d.run(16);
    assert!(d.player.rig.v(F::Star) > 0.8);
    d.s.fcw = true;
    assert_eq!(d.run(1).scene, Scene::Fcw);
    for _ in 0..6 {
        assert_eq!(d.player.rig.v(F::Star), 0.);
        assert_eq!(d.player.rig.prop(p::SPARK), 0.);
        d.run(1);
    }
}

#[test]
fn unchanged_number_stays_up_when_the_sign_changes() {
    let mut d = Drive::new(true);
    d.s.source = Source::Hda;
    d.s.camera_limit = 30;
    d.s.desired_speed = 31.;
    assert_eq!(d.run(20).scene, Scene::Cam);
    d.s.source = Source::School;
    for _ in 0..3 {
        assert_eq!(d.run(1).scene, Scene::School);
        let r = &d.player.rig;
        assert_eq!(r.targets.val, 31);
        assert!(r.v(F::Nm) > 0.99 && r.number_age > 0.1);
        assert!(r.targets.props[p::I_SCHOOL] > 0.);
    }
}

#[test]
fn engagement_blends_out_of_and_back_into_doze() {
    let mut d = Drive::asleep();
    d.s.enabled = true;
    let mut previous = d.pose();
    for i in 0..40 {
        d.run(1);
        let pose = d.pose();
        assert!((pose.0 - previous.0).abs() < 0.4 && (pose.1 - previous.1).abs() < 0.4);
        if i == 12 {
            assert_eq!(pose, (0., 0.));
            assert!(d.player.rig.targets.zzz_age.is_none());
        }
        previous = pose;
    }
    assert_eq!(d.pose(), (1., 1.));
}

#[test]
fn brief_creep_does_not_wake_or_launch() {
    let mut d = Drive::asleep();
    d.s.standstill = false;
    d.s.v_ego = 0.3;
    let first = d.run(1);
    d.s.standstill = true;
    d.s.v_ego = 0.;
    let back = d.run(1);
    assert_eq!((first.scene, back.scene), (Scene::Stop, Scene::Stop));
    assert_eq!(d.pose(), (1., 1.));
    d.s.standstill = false;
    d.s.v_ego = 0.3;
    assert_eq!(d.run(6).scene, Scene::Stop);
    assert_eq!(d.run(1).scene, Scene::Go);
}

#[test]
fn missed_red_observation_does_not_restart_light() {
    let mut d = Drive::new(true);
    d.s.standstill = true;
    d.s.v_ego = 0.;
    d.s.traffic = 1;
    d.run(30);
    d.s.traffic = 0;
    let missed = d.run(1);
    assert_eq!(missed.scene, Scene::TrafficLight);
    assert!(d.player.rig.prop(p::I_LIGHT) > 0.99);
    d.s.traffic = 1;
    d.run(1);
    assert!(d.player.rig.prop(p::I_LIGHT) > 0.99);
    d.s.traffic = 0;
    assert_eq!(d.run(7).scene, Scene::Stop);
    d.s.traffic = 1;
    d.run(1);
    d.s.traffic = 2;
    d.run(1);
    assert!(d.player.rig.targets.light_green);
    d.s.traffic = 0;
    assert_eq!(d.run(1).scene, Scene::Stop);
}

#[test]
fn interrupted_gaze_does_not_resume_after_looking_away() {
    use openpilot_mici_face::signals::SeatGaze;
    let mut d = Drive::new(true);
    d.s.lead = true;
    d.s.lead_d = 8.;
    d.s.dm_gaze_fresh = true;
    d.run(10);
    d.s.dm_driver_gaze = SeatGaze {
        face_prob: 0.95,
        pitch: 0.02,
        yaw: 0.05,
        pitch_std: 0.08,
        yaw_std: 0.08,
    };
    let gaze = d.run(22);
    assert_eq!(gaze.scene, Scene::GazeMatch);
    d.s.left_blinker = true;
    d.run(4);
    d.s.dm_driver_gaze = SeatGaze::default();
    d.run(8);
    d.s.left_blinker = false;
    let out = d.run(1);
    assert_eq!(out.scene, Scene::Lead);
    assert_eq!(d.player.rig.targets.face[F::Sx as usize], 0.);
    for _ in 0..40 {
        assert_eq!(d.run(1).scene, Scene::Lead);
    }
}

#[test]
fn tap_opens_the_eyes_before_the_head_rises() {
    let mut d = Drive::asleep();
    assert!(d.player.director.on_tap(f64::from(d.frame) / 20.));
    assert_eq!(d.run(1).scene, Scene::TouchWake);
    assert_eq!(d.pose().0, 0.);
    assert!(d.pose().1 > 0.8);
    d.run(3);
    assert!((0.1..0.9).contains(&d.pose().1));
    d.run(5);
    assert_eq!(d.pose().1, 0.);
}

#[test]
fn recovered_face_icon_shrinks_in_its_original_colour() {
    use openpilot_mici_face::targets::FaceIcon;
    let mut d = Drive::new(true);
    d.s.face_detected = false;
    assert_eq!(d.run(24).scene, Scene::DmLost);
    let mut k = d.player.rig.prop(p::I_FACE);
    assert!(k > 0.1);
    d.s.face_detected = true;
    for _ in 0..12 {
        d.run(1);
        let r = &d.player.rig;
        let next = r.prop(p::I_FACE);
        if next > 0.01 {
            assert_eq!(r.targets.face_icon, FaceIcon::Lost);
        }
        assert!(next.max(0.) <= k.max(0.));
        k = next;
    }
    assert!(k < 0.01);
}

#[test]
fn warning_dropouts_keep_the_clock_and_escalation_is_immediate() {
    use openpilot_mici_face::targets::EYE;
    let mut d = Drive::new(true);
    d.s.dm_level = 1;
    let before = d.run(30);
    assert_eq!(before.scene, Scene::Distracted);
    let amber = d.player.rig.colors[EYE];
    d.s.dm_level = 0;
    let gap = d.run(1);
    let colour = d.player.rig.colors[EYE];
    assert_eq!(gap.signals.dm_level, 0);
    assert_eq!(d.player.rig.targets.dm_m, 0.);
    d.s.dm_level = 1;
    let back = d.run(1);
    assert_eq!(gap.scene, Scene::Distracted);
    assert!(back.t >= before.t + 0.09);
    assert!((colour[0] - amber[0]).abs() < 1.);
    d.s.dm_level = 0;
    d.run(1);
    d.s.dm_level = 2;
    assert_eq!(d.run(1).signals.dm_level, 2);
    d.s.dm_level = 0;
    assert_eq!(d.run(4).scene, Scene::Cruise);
}

#[test]
fn interrupted_greeting_never_replays_its_tail() {
    let mut d = Drive::new(false);
    d.player.restart();
    d.frame = 0;
    d.s.gear = Gear::Park;
    d.s.standstill = true;
    d.s.v_ego = 0.;
    d.s.face_detected = false;
    assert_eq!(d.run(16).scene, Scene::Greeting);
    d.s.events = Events(Events::FAULT);
    assert_eq!(d.run(8).scene, Scene::Fault);
    d.s.events = Events(0);
    for _ in 0..32 {
        assert_ne!(d.run(1).scene, Scene::Greeting);
    }
}

#[test]
fn light_joins_the_driving_face_and_yields_to_warnings() {
    let lit = |d: &Drive| {
        let t = &d.player.rig.targets;
        (d.player.rig.prop(p::I_LIGHT) > 0.99, t.light_green)
    };
    let mut d = Drive::new(true);
    d.s.v_ego = 8.;
    let face = d.run(1).scene;
    d.s.traffic = 1;
    assert_eq!(d.run(20).scene, face);
    assert_eq!(lit(&d), (true, false));

    // a blind spot keeps its own scene, the light only sits above it
    d.s.left_blindspot = true;
    assert_eq!(d.run(20).scene, Scene::Bsd);
    assert_eq!(lit(&d), (true, false));
    d.s.left_blindspot = false;

    // the sign that holds the speed keeps the slot
    let plain = d.s;
    d.s.source = Source::Hda;
    d.s.desired_speed = 30.;
    d.s.camera_limit = 30;
    d.run(100);
    assert!(d.s.camera_braking());
    assert_eq!(d.player.rig.prop(p::I_LIGHT), 0.);
    d.s = plain;
    d.run(20);

    // a turn that is only announced leaves the slot to the light, one that slows the car keeps it
    d.s.atc_active = true;
    d.s.turn_dir = 1;
    d.s.turn_dist = 200;
    assert_eq!(d.run(20).scene, Scene::Atc);
    assert_eq!(lit(&d), (true, false));
    d.s.source = Source::Atc;
    d.s.desired_speed = 30.;
    d.run(100);
    assert_eq!(d.player.rig.prop(p::I_LIGHT), 0.);
    d.s = plain;
    d.run(20);

    // the driver slows the car: no reason to explain
    d.s.long_active = false;
    d.run(5);
    assert_eq!(d.player.rig.prop(p::I_LIGHT), 0.);
    d.s = plain;
    d.run(20);

    // a warning takes the light away in the same frame, red or green
    for traffic in [1, 2] {
        d.s.traffic = traffic;
        d.run(20);
        assert_eq!(lit(&d), (true, traffic == 2));
        d.s.fcw = true;
        assert_eq!(d.run(1).scene, Scene::Fcw);
        assert_eq!(d.player.rig.prop(p::I_LIGHT), 0.);
        d.s.fcw = false;
        d.run(200);
    }

    // green stays through the departure and leaves in its own colour
    d.s.traffic = 1;
    d.s.standstill = true;
    d.s.v_ego = 0.;
    assert_eq!(d.run(20).scene, Scene::TrafficLight);
    d.s.traffic = 2;
    d.run(20);
    d.s.standstill = false;
    d.s.v_ego = 2.;
    let mut scenes = Vec::new();
    for _ in 0..20 {
        scenes.push(d.run(1).scene);
        assert_eq!(lit(&d), (true, true), "{scenes:?}");
    }
    assert!(scenes.contains(&Scene::Go));
    d.s.traffic = 0;
    d.run(1);
    let left = d.player.rig.prop(p::I_LIGHT);
    assert!(left > 0. && left < 1. && d.player.rig.targets.light_green);
    d.run(20);
    assert_eq!(d.player.rig.prop(p::I_LIGHT), 0.);
}

#[test]
fn stopped_red_cannot_survive_a_gear_or_control_change() {
    for (gear, long_active) in [
        (Gear::Park, true),
        (Gear::Neutral, true),
        (Gear::Reverse, true),
        (Gear::Drive, false),
    ] {
        let mut d = Drive::new(true);
        d.s.standstill = true;
        d.s.v_ego = 0.;
        d.s.traffic = 1;
        assert_eq!(d.run(20).scene, Scene::TrafficLight);
        d.s.gear = gear;
        d.s.long_active = long_active;
        d.s.traffic = 0;
        assert_ne!(d.run(1).scene, Scene::TrafficLight);
        d.s.traffic = 1;
        assert_ne!(d.run(1).scene, Scene::TrafficLight);
    }
}
