use crate::Error;
use num_traits::ToPrimitive;
use openpilot_runtime_core::filters::FirstOrderFilter;
use serde::{Deserialize, Serialize};

pub struct Sound {
    pub alert: u16,
    pub samples: Vec<f32>,
    pub loops: Option<usize>,
}
const MAX_FRAMES: usize = 8 * 48_000;

// Our cereal ordinal 11 is longDisengaged. Use the existing event identity
// instead of changing the wire enum or stealing a Carrot sound number.
fn driver_warning(alert: u16, kind: &str) -> bool {
    matches!(
        (alert, kind),
        (
            5,
            "driverDistracted3/permanent"
                | "driverUnresponsive3/permanent"
                | "reverseGear/userDisable"
        ) | (
            4 | 5,
            "doorOpen/softDisable" | "seatbeltNotLatched/softDisable" | "reverseGear/softDisable"
        )
    )
}

struct Critical {
    driver: Vec<f32>,
    driver_max: Vec<f32>,
    system_max: Vec<f32>,
}

pub struct Playback {
    critical: Option<Critical>,
    pub sounds: Vec<Sound>,
    pub alert: u16,
    pub alert_type: String,
    pub frame: usize,
    pub volume: f64,
}
impl Playback {
    pub fn new(sounds: Vec<Sound>) -> Self {
        Self {
            critical: None,
            sounds,
            alert: 0,
            alert_type: String::new(),
            frame: 0,
            volume: 0.1,
        }
    }
    pub(crate) fn load_critical(&mut self) -> Result<(), Error> {
        use crate::wave::decode_wave;
        self.critical = Some(Critical {
            driver: decode_wave(include_bytes!("../assets/dm_critical.wav"), 1.)?,
            driver_max: decode_wave(include_bytes!("../assets/dm_critical_max.wav"), 1.)?,
            system_max: decode_wave(include_bytes!("../assets/critical_max.wav"), 1.)?,
        });
        Ok(())
    }

    fn samples<'a>(&'a self, sound: &'a Sound) -> (&'a [f32], usize) {
        let driver = driver_warning(self.alert, &self.alert_type);
        if let Some(critical) = &self.critical {
            if matches!(self.alert, 4 | 5) && self.frame >= MAX_FRAMES {
                return (
                    if driver {
                        &critical.driver_max
                    } else {
                        &critical.system_max
                    },
                    self.frame - MAX_FRAMES,
                );
            }
            if driver {
                return (&critical.driver, self.frame);
            }
        }
        (&sound.samples, self.frame)
    }

    pub fn update_alert(&mut self, alert: u16) -> Option<u16> {
        self.update_alert_with_type(alert, "")
    }
    pub fn update_alert_with_type(&mut self, alert: u16, alert_type: &str) -> Option<u16> {
        let unsupported = alert != 0 && !self.sounds.iter().any(|sound| sound.alert == alert);
        let new_alert = if unsupported { 0 } else { alert };
        let played = self.alert == 0
            || self
                .sounds
                .iter()
                .find(|sound| sound.alert == self.alert)
                .is_none_or(|sound| {
                    let (samples, frame) = self.samples(sound);
                    frame >= samples.len()
                });
        let was_driver = driver_warning(self.alert, &self.alert_type);
        let driver = driver_warning(new_alert, alert_type);
        let changed = self.alert != new_alert || was_driver != driver;
        if changed && (new_alert != 0 || played) {
            self.alert = new_alert;
            // A user soft-disable escalates from 4 to 5 in our schema. Keep
            // the same driver clip playing without restarting its gain ramp.
            if !(was_driver && driver) {
                self.frame = 0;
            }
        }
        if self.alert == new_alert && self.alert_type != alert_type {
            alert_type.clone_into(&mut self.alert_type);
        }
        unsupported.then_some(alert)
    }
    pub fn render(&mut self, output: &mut [f32]) -> Result<(), Error> {
        output.fill(0.);
        if self.alert == 0 {
            return Ok(());
        }
        let sound = self
            .sounds
            .iter()
            .find(|sound| sound.alert == self.alert)
            .ok_or(Error::Contract("active sound disappeared"))?;
        let (samples, playhead) = self.samples(sound);
        let len = samples.len();
        if len == 0 {
            return Err(Error::Contract("empty active sound"));
        }
        // NumPy multiplies the float32 array by its scalar cast to float32.
        let gain = match (self.alert, self.alert_type.as_str()) {
            (5, "driverDistracted3/permanent" | "driverUnresponsive3/permanent") => 1.,
            (8, "driverDistracted2/permanent" | "driverUnresponsive2/permanent") => {
                self.volume.max(0.7)
            }
            _ => self.volume,
        };
        let volume = gain.to_f32().ok_or(Error::Contract("volume conversion"))?;
        // A callback can contain the end of one pass and the start of the next.
        // Only advance the playhead for real samples. The unused tail stays silent.
        let mut written = 0;
        let mut cursor = playhead;
        let block = if matches!(self.alert, 4 | 5) && self.frame < MAX_FRAMES {
            output.len().min(MAX_FRAMES - self.frame)
        } else {
            output.len()
        };
        while written < block {
            if sound.loops.is_some_and(|limit| cursor / len >= limit) {
                break;
            }
            let offset = cursor % len;
            let count = (len - offset).min(block - written);
            let next = cursor
                .checked_add(count)
                .ok_or(Error::Contract("sample counter overflow"))?;
            let chunk = &mut output[written..written + count];
            for (dst, &src) in chunk.iter_mut().zip(&samples[offset..]) {
                *dst = src * volume;
            }
            cursor = next;
            written += count;
        }
        self.frame = self
            .frame
            .checked_add(written)
            .ok_or(Error::Contract("sample counter overflow"))?;
        if block < output.len() && written == block {
            return self.render(&mut output[block..]);
        }
        Ok(())
    }
}
#[derive(Default, Deserialize)]
#[serde(default)]
pub struct Input {
    pub now: f64,
    pub updated_selfdrive: bool,
    pub updated_carrot: bool,
    pub selfdrive_received: f64,
    pub enabled: bool,
    pub alert: u16,
    pub alert_type: String,
    pub countdown: i32,
    pub pressure: Option<f64>,
    pub main_buttons: Vec<bool>,
}
#[derive(Serialize)]
pub struct Snapshot {
    pub alert: u16,
    pub alert_type: String,
    pub frame: usize,
    pub volume: f64,
    pub adjust: f64,
    pub countdown: i32,
    pub timeout: bool,
    pub filter: f64,
}
pub struct Policy {
    pub playback: Playback,
    pub adjust: f64,
    pub countdown: i32,
    pub timeout: bool,
    filter: FirstOrderFilter,
    immediate_ramp: Option<(f64, f64)>,
    pressed_at: Option<f64>,
    triggered: bool,
    tizi: bool,
}
impl Policy {
    pub fn new(sounds: Vec<Sound>, tizi: bool) -> Self {
        Self {
            playback: Playback::new(sounds),
            adjust: 1.,
            countdown: 0,
            timeout: false,
            filter: FirstOrderFilter::new(0., 2.5, 0.1, false),
            immediate_ramp: None,
            pressed_at: None,
            triggered: false,
            tizi,
        }
    }
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            alert: self.playback.alert,
            alert_type: self.playback.alert_type.clone(),
            frame: self.playback.frame,
            volume: self.playback.volume,
            adjust: self.adjust,
            countdown: self.countdown,
            timeout: self.timeout,
            filter: self.filter.value(),
        }
    }
    pub fn step(&mut self, input: &Input) -> Option<u16> {
        if let Some(db) = input.pressure {
            let filtered = self.filter.update(db);
            let ambient = if self.tizi { 30. } else { 22. };
            let base: f64 = if self.tizi { 10. } else { 20. };
            // Keep tracking ambient level during alerts, but freeze the volume
            // so the speaker cannot feed back into the microphone.
            if self.playback.alert == 0 {
                let volume = ((filtered - ambient) / 30.) * 0.9 + 0.1;
                self.playback.volume = base.powf(volume.clamp(0.1, 1.) - 1.) * self.adjust;
            }
        }
        let unsupported = self.select_alert(input);
        if matches!(self.playback.alert, 4 | 5) {
            let (start, volume) = *self
                .immediate_ramp
                .get_or_insert((input.now, self.playback.volume));
            let progress = ((input.now - start) / 4.).clamp(0., 1.);
            self.playback.volume = self.playback.volume.max(volume + (1. - volume) * progress);
        } else {
            self.immediate_ramp = None;
        }
        unsupported
    }
    fn select_alert(&mut self, input: &Input) -> Option<u16> {
        for pressed in &input.main_buttons {
            if *pressed {
                if self.pressed_at.is_none() {
                    self.pressed_at = Some(input.now);
                    self.triggered = false;
                }
            } else {
                self.pressed_at = None;
                self.triggered = false;
            }
        }
        if self.pressed_at.is_some_and(|at| input.now - at >= 2.)
            && !self.triggered
            && !input.enabled
        {
            self.triggered = true;
            return self.playback.update_alert(6);
        }
        // carrotMan goes on at 20 Hz when selfdrived has stopped. It must neither hide the
        // call to take over nor keep the last alert alive.
        let missing = input.now - input.selfdrive_received;
        let stale = !input.updated_selfdrive && missing > 5.;
        self.timeout = stale && input.enabled && missing - 5. < 10.;
        if self.timeout {
            return self.playback.update_alert(5);
        }
        let sent = if stale { 0 } else { input.alert };
        if input.updated_selfdrive || input.updated_carrot {
            let mut alert = sent;
            if alert == 0 && self.countdown != input.countdown {
                self.countdown = input.countdown;
                alert = match input.countdown {
                    0 => 11,
                    1..=10 => u16::try_from(input.countdown + 23).unwrap_or(0),
                    11 => 21, // SDI pre-alert, distinct from driver distraction
                    _ => 0,
                };
            }
            return self
                .playback
                .update_alert_with_type(alert, if sent == 0 { "" } else { &input.alert_type });
        }
        if stale {
            self.playback.update_alert(0);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::{Input, Playback, Policy, Sound};

    #[test]
    fn navigation_does_not_hide_that_selfdrived_stopped() {
        for updated_carrot in [false, true] {
            let sounds = [5, 8, 28].map(|alert| Sound {
                alert,
                samples: vec![1.; 4],
                loops: None,
            });
            let mut policy = Policy::new(sounds.into(), false);
            let mut heard = |now: f64, enabled, updated_selfdrive| {
                policy.step(&Input {
                    now,
                    selfdrive_received: if updated_selfdrive { now } else { 100. },
                    enabled,
                    updated_selfdrive,
                    updated_carrot,
                    alert: 8,
                    alert_type: "driverDistracted2/permanent".into(),
                    countdown: 5,
                    ..Input::default()
                });
                policy.playback.render(&mut [0.; 4]).unwrap();
                policy.playback.alert
            };
            assert_eq!(heard(100., true, true), 8);
            assert_eq!(heard(105., true, false), 8);
            for now in [105.05, 105.1, 114.95] {
                assert_eq!(heard(now, true, false), 5);
            }
            // After 10 s the call ends; the count of the navigation goes on.
            let after = heard(115., true, false);
            assert_eq!(after, if updated_carrot { 28 } else { 0 });
            assert_eq!(heard(115.05, true, true), 8);
            // Nothing was driving: nobody to call, and no old alert either.
            assert_eq!(heard(125., false, false), 0);
        }
    }

    #[test]
    fn critical_ramp_freezes_volume_and_restarts_after_alert() {
        let sounds = [4, 5].map(|alert| Sound {
            alert,
            samples: vec![1.],
            loops: None,
        });
        let mut policy = Policy::new(sounds.into(), false);
        let mut input = Input {
            now: 12.,
            updated_selfdrive: true,
            alert: 5,
            pressure: Some(24.),
            ..Input::default()
        };
        policy.step(&input);
        let start = policy.playback.volume;
        assert!(start < 0.1);
        input.now += 2.;
        input.pressure = Some(80.);
        policy.step(&input);
        assert!(policy.snapshot().filter > 24.);
        assert!((policy.playback.volume - (start + 1.) / 2.).abs() < 1e-10);
        input.now += 2.;
        input.updated_selfdrive = false;
        input.pressure = None;
        policy.step(&input);
        assert_eq!(policy.playback.volume, 1.);
        input.updated_selfdrive = true;
        input.alert = 4;
        policy.step(&input);
        assert_eq!(policy.playback.alert, 4);
        assert_eq!(policy.playback.volume, 1.);
        policy.playback.render(&mut [0.; 1]).unwrap();
        input.alert = 0;
        input.pressure = Some(24.);
        policy.step(&input);
        assert_eq!(policy.playback.alert, 0);
        policy.step(&input);
        let quiet = policy.playback.volume;
        assert!(quiet < 0.2);
        input.pressure = None;
        input.alert = 5;
        policy.step(&input);
        assert!((policy.playback.volume - quiet).abs() < 1e-10);
        input.now += 4.;
        policy.step(&input);
        assert_eq!(policy.playback.volume, 1.);
    }

    #[test]
    fn timeout_ramps_the_actual_warning_clip_to_full_gain() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/assets/sounds/warning_immediate.wav");
        let samples = crate::wave::load(&path, 1.).unwrap();
        let mut output = vec![0.; samples.len()];
        let mut policy = Policy::new(
            vec![Sound {
                alert: 5,
                samples,
                loops: None,
            }],
            false,
        );
        for now in [6., 10.] {
            policy.step(&Input {
                now,
                enabled: true,
                ..Input::default()
            });
            policy.playback.render(&mut output).unwrap();
            let gain = if now == 6. { 0.1 } else { 1. };
            assert!(output.iter().any(|x| *x != 0.));
            assert!(output
                .iter()
                .zip(&policy.playback.sounds[0].samples)
                .all(|(actual, source)| *actual == source * gain));
        }
    }

    #[test]
    fn critical_samples_follow_event_and_escalate_at_eight_seconds() {
        let mut player = playback(None);
        player.sounds[0].alert = 5;
        player.load_critical().unwrap();
        player.update_alert_with_type(5, "driverDistracted3/permanent");
        let mut block = [0.; 1024];
        player.render(&mut block).unwrap();
        assert_eq!(block, player.critical.as_ref().unwrap().driver[..1024]);
        player.frame = super::MAX_FRAMES - 1;
        player.render(&mut block).unwrap();
        assert_eq!(
            block[1..],
            player.critical.as_ref().unwrap().driver_max[..1023]
        );
        player.update_alert(5);
        assert_eq!(player.frame, 0);
        player.volume = 1.;
        player.frame = super::MAX_FRAMES;
        player.render(&mut block).unwrap();
        assert_eq!(block, player.critical.as_ref().unwrap().system_max[..1024]);
    }

    #[test]
    fn soft_disable_escalation_keeps_driver_playhead() {
        let mut player = Playback::new(vec![
            Sound {
                alert: 4,
                samples: vec![0.],
                loops: None,
            },
            Sound {
                alert: 5,
                samples: vec![0.],
                loops: None,
            },
        ]);
        player.load_critical().unwrap();
        player.update_alert_with_type(4, "doorOpen/softDisable");
        let mut out = [0.; 1024];
        player.render(&mut out).unwrap();
        assert!(out.iter().any(|&sample| sample != 0.));
        player.update_alert_with_type(5, "doorOpen/softDisable");
        assert_eq!(player.frame, 1024);
        player.update_alert(5);
        assert_eq!(player.frame, 0);
    }

    #[test]
    fn volume_is_frozen_until_warning_finishes() {
        let mut policy = super::Policy::new(
            vec![Sound {
                alert: 4,
                samples: vec![1.; 4],
                loops: None,
            }],
            false,
        );
        let mut input = super::Input {
            updated_selfdrive: true,
            alert: 4,
            pressure: Some(22.),
            ..Default::default()
        };
        policy.step(&input);
        let start = policy.playback.volume;
        assert!((start - 20_f64.powf(-0.9)).abs() < 1e-9);
        input.pressure = Some(90.);
        policy.step(&input);
        assert_eq!(policy.playback.volume, start);
        input.now = 4.;
        policy.step(&input);
        let mut output = [0.; 4];
        policy.playback.render(&mut output).unwrap();
        assert_eq!(output, [1.; 4]);
        input.alert = 0;
        policy.step(&input);
        assert_eq!(policy.playback.alert, 0);
        policy.step(&input);
        assert!(policy.playback.volume > start);
    }

    fn playback(loops: Option<usize>) -> Playback {
        let mut player = Playback::new(vec![Sound {
            alert: 1,
            samples: vec![1., 2., 3., 4.],
            loops,
        }]);
        player.volume = 1.;
        assert_eq!(player.update_alert(1), None);
        player
    }

    #[test]
    fn callback_respects_each_clip_boundary() {
        for (loops, expected, frame) in [
            (Some(0), [0., 0., 0., 0., 0., 0., 0.], 2),
            (Some(1), [3., 4., 0., 0., 0., 0., 0.], 4),
            (Some(2), [3., 4., 1., 2., 3., 4., 0.], 8),
            (None, [3., 4., 1., 2., 3., 4., 1.], 9),
        ] {
            let mut player = playback(loops);
            player.frame = 2;
            let mut output = [99.; 7];
            player.render(&mut output).unwrap();
            assert_eq!(output, expected);
            assert_eq!(player.frame, frame);
        }
    }

    #[test]
    fn one_shot_stays_silent_after_the_last_partial_block() {
        let mut player = playback(Some(1));
        player.sounds[0].samples = vec![1.; 24_000];
        player.volume = 0.25;
        let mut block = [0.; 4096];
        for _ in 0..6 {
            player.render(&mut block).unwrap();
        }
        assert_eq!(player.frame, 24_000);
        assert!(block[..3520].iter().all(|&v| v == 0.25));
        assert!(block[3520..].iter().all(|&v| v == 0.));
        player.render(&mut block).unwrap();
        assert_eq!(player.frame, 24_000);
        assert!(block.iter().all(|&v| v == 0.));
    }

    #[test]
    fn driver_alert_gain_is_preserved_across_wraps() {
        for (id, kind, gain) in [
            (8, "driverDistracted2/permanent", 0.7_f32),
            (5, "driverUnresponsive3/permanent", 1.),
        ] {
            let mut player = playback(None);
            player.sounds[0].alert = id;
            assert_eq!(player.update_alert_with_type(id, kind), None);
            player.volume = 0.1;
            player.frame = 3;
            let mut output = [0.; 3];
            player.render(&mut output).unwrap();
            assert_eq!(output, [4. * gain, gain, 2. * gain]);
        }
    }
}
