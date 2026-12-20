use crate::{settings, wave, Error, Sound};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use std::path::{Path, PathBuf};
// Keep cereal ordinals stable. Only warnings and repeated prompts loop.
const SOUNDS: &[(u16, &str, Option<usize>)] = &[
    (1, "engage.wav", Some(1)),
    (2, "disengage.wav", Some(1)),
    (3, "refuse.wav", Some(1)),
    (4, "warning_soft.wav", None),
    (5, "warning_immediate.wav", None),
    (6, "prompt.wav", Some(1)),
    (7, "prompt.wav", None),
    (8, "prompt_distracted.wav", None),
    (9, "prompt.wav", Some(1)),
    (10, "engage.wav", Some(1)),
    (11, "disengage.wav", Some(1)),
    (12, "cue_green.wav", Some(1)),
    (13, "cue_signal.wav", Some(1)),
    (14, "prompt.wav", Some(1)),
    (15, "cue_stopping.wav", Some(1)),
    (16, "prompt.wav", Some(1)),
    (17, "engage.wav", Some(1)),
    (18, "disengage.wav", Some(1)),
    (19, "warning_soft.wav", None),
    (20, "warning_soft.wav", None),
    (21, "cue_speed_down.wav", Some(1)),
    (22, "warning_immediate.wav", None),
    (23, "cue_reverse.wav", Some(1)),
    (24, "cue_count_1.wav", Some(1)),
    (25, "cue_count_2.wav", Some(1)),
    (26, "cue_count_3.wav", Some(1)),
    (27, "cue_count_4.wav", Some(1)),
    (28, "cue_count_5.wav", Some(1)),
    (29, "cue_count_6.wav", Some(1)),
    (30, "cue_count_7.wav", Some(1)),
    (31, "cue_count_8.wav", Some(1)),
    (32, "cue_count_9.wav", Some(1)),
    (33, "cue_count_10.wav", Some(1)),
    (35, "prompt.wav", Some(1)),
    (37, "prompt.wav", Some(1)),
];
pub struct Assets {
    pub root: PathBuf,
    pub engage_volume: f64,
}
impl Assets {
    pub fn load(&self, language: &str, logger: &mut Logger) -> Result<Vec<Sound>, Error> {
        let folder = self.root.join(settings::directory(language));
        let fallback = self.root.join("sounds_eng");
        SOUNDS
            .iter()
            .map(|&(alert, filename, loops)| {
                // Non-verbal cues live once in the shared sounds_eng fallback.
                let path = resolve(&folder, &fallback, filename)?;
                if path.file_name().is_some_and(|name| name == "prompt.wav")
                    && filename != "prompt.wav"
                {
                    logger.emit(
                        log_site!(),
                        Record::text(
                            Level::Error,
                            format!("soundd missing asset {filename}, using prompt.wav"),
                        ),
                    )?;
                }
                let volume = if matches!(alert, 1 | 2 | 23) {
                    self.engage_volume
                } else {
                    1.
                };
                Ok(Sound {
                    alert,
                    samples: wave::load(&path, volume)?,
                    loops,
                })
            })
            .collect()
    }
}
pub fn resolve(folder: &Path, fallback: &Path, filename: &str) -> Result<PathBuf, Error> {
    for path in [
        folder.join(filename),
        fallback.join(filename),
        fallback.join("prompt.wav"),
    ] {
        if path.exists() {
            return Ok(path);
        }
    }
    Err(Error::MissingAsset(filename.into()))
}

#[test]
fn lane_change_selects_one_prompt_chime() {
    let &(alert, name, loops) = SOUNDS.iter().find(|entry| entry.0 == 14).unwrap();
    assert_eq!((name, loops), ("prompt.wav", Some(1)));
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/assets/sounds")
        .join(name);
    let samples = wave::load(&path, 1.).unwrap();
    let mut policy = crate::Policy::new(
        vec![Sound {
            alert,
            samples,
            loops,
        }],
        false,
    );
    policy.step(&crate::Input {
        updated_selfdrive: true,
        alert: 14,
        alert_type: "audioLaneChange/warning".into(),
        ..Default::default()
    });
    let mut playback = policy.playback;
    assert_eq!(playback.alert, 14);
    let mut out = vec![0.; playback.sounds[0].samples.len()];
    playback.render(&mut out).unwrap();
    assert!(out.iter().any(|x| *x != 0.));
    playback.render(&mut out).unwrap();
    assert!(out.iter().all(|x| *x == 0.));
}

#[test]
fn every_language_resolves_the_expected_wav_without_prompt_substitution() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
    for language in ["ko", "zh-CHS", "en"] {
        let folder = root.join(settings::directory(language));
        for &(_, filename, _) in SOUNDS {
            let path = resolve(&folder, &root.join("sounds_eng"), filename).unwrap();
            assert_eq!(path.file_name().unwrap(), filename);
            let samples = wave::load(&path, 1.).unwrap();
            assert!(samples.iter().any(|&sample| sample != 0.));
        }
    }
}

#[test]
fn countdown_uses_one_shot_cues_and_yields_to_collision_warnings() {
    let sounds = SOUNDS
        .iter()
        .map(|&(alert, _, loops)| Sound {
            alert,
            samples: vec![1.],
            loops,
        })
        .collect();
    let mut policy = crate::Policy::new(sounds, false);
    let mut input = crate::Input {
        updated_carrot: true,
        countdown: 11,
        ..Default::default()
    };
    for expected in [21, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 11] {
        assert_eq!(policy.step(&input), None);
        assert_eq!(policy.playback.alert, expected);
        let mut out = [0.; 2];
        policy.playback.render(&mut out).unwrap();
        assert!(out[0] > 0. && out[1] == 0.);
        input.countdown -= 1;
    }
    input.countdown = 11;
    input.alert = 5;
    policy.step(&input);
    assert_eq!(policy.playback.alert, 5);
}
