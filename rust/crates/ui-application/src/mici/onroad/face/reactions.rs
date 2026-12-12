//! Brief eye-only responses to the release of a visible motion cue.
use super::{
    director::Output,
    math::{ease, lerp},
    rig::F,
    scene::Scene,
    signals::Gear,
};
use std::hash::{BuildHasher, RandomState};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Look {
    Squint,
    Raised,
    Twice,
    Suspicious,
    Relax,
    Smile,
    Exhale,
    Blink,
    Frown,
    Press,
    Crooked,
    DoubleFrown,
}
use Look::*;
pub(super) const LOOKS: [[Look; 4]; 3] = [
    [Squint, Raised, Twice, Suspicious],
    [Relax, Smile, Exhale, Blink],
    [Frown, Press, Crooked, DoubleFrown],
];

#[derive(Clone, Default)]
pub(super) struct Reactions {
    random: RandomState,
    last: [Option<usize>; 3],
    active: Option<(Look, f64)>,
}

impl Reactions {
    // Hash the monotonic edge time once. Keep the brake coin flip independent
    // of the choice within its group, even after excluding a repeat.
    pub(super) fn choose(&mut self, scene: Scene, now: f64) -> Option<Look> {
        let roll = self.random.hash_one(now.to_bits());
        let group = match scene {
            Scene::HardAccel if roll.is_multiple_of(3) => 0,
            Scene::HardBrake | Scene::LeadBrake => 1 + (roll & 1) as usize,
            _ => return None,
        };
        let draw = (roll >> 32) as usize;
        let index = match self.last[group] {
            Some(last) => (last + 1 + draw % 3) % 4,
            None => draw % 4,
        };
        self.last[group] = Some(index);
        Some(LOOKS[group][index])
    }

    pub(super) fn update(
        &mut self,
        now: f64,
        gap: f64,
        prev: Option<&Output>,
        out: &Output,
    ) -> Option<Pose> {
        let s = &out.signals;
        let ov = &out.overlays;
        // The director always selects an active highlight before Cruise/Ready.
        // Only the immediately preceding, actually displayed cue may trigger.
        // A hidden face (road view), stale data or any competing cue consumes it.
        if !(0.0..=0.125).contains(&gap)
            || !matches!(out.scene, Scene::Cruise | Scene::Ready)
            || !s.started
            || !s.car_fresh
            || s.gear != Gear::Drive
            || s.standstill
            || s.v_ego <= 0.5
            || s.camera_braking()
            || s.bump_braking()
            || s.dm_pose
            || !s.face_detected
            || s.dm_level != 0
            || ov.react.is_some()
            || ov.focus
            || ov.wake_age.is_some()
            || ov.bsd_left
            || ov.bsd_right
            || ov.blinker != 0
        {
            self.active = None;
            return None;
        }
        if let Some(p) = prev.filter(|p| {
            matches!(
                p.scene,
                Scene::HardAccel | Scene::HardBrake | Scene::LeadBrake
            ) && p.signals.gear == Gear::Drive
                && !p.signals.standstill
        }) {
            self.active = self.choose(p.scene, now).map(|look| (look, now));
        }
        let (look, start) = self.active?;
        let age = (now - start) as f32;
        if !(0.0..1.1).contains(&age) {
            self.active = None;
            return None;
        }
        Some(look.pose(age))
    }
}

// Interpolate only at paint time. The normal rig keeps moving underneath,
// so preemption never leaves a spring tail or alters a speed digit.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Pose {
    mix: f32,
    gx: f32,
    gy: f32,
    height: f32,
    top: f32,
    bottom: f32,
    tilt: f32,
    asym: f32,
    bend: f32,
}

impl Pose {
    pub(super) fn value(self, key: F, base: f32) -> f32 {
        let target = match key {
            F::Gx => self.gx,
            F::Gy => self.gy,
            F::Eh => self.height,
            F::LidT => self.top,
            F::LidB => self.bottom,
            F::Tilt => self.tilt,
            F::Asym => self.asym,
            F::Bend => self.bend,
            _ => return base,
        };
        lerp(base, target, self.mix)
    }
}

impl Look {
    pub(super) fn pose(self, t: f32) -> Pose {
        let rise = |start: f32, duration: f32| ease((t - start) / duration);
        let mut p = Pose {
            mix: rise(0., 0.2) * (1. - rise(0.78, 0.32)),
            height: 74.,
            ..Pose::default()
        };
        match self {
            // Negative yaw is screen left, towards the LHD driver.
            Squint => {
                p.gx = -34.;
                p.gy = -6.;
                p.height = 52.;
                p.top = 0.62;
                p.tilt = 0.28;
            }
            Raised => {
                p.gx = -28.;
                p.gy = -5.;
                p.asym = -1.25;
                p.top = 0.36;
                p.tilt = -0.34;
            }
            Twice => {
                let back = rise(0.29, 0.17) - rise(0.49, 0.16);
                p.gx = -31. + 28. * back;
                p.top = 0.48 - 0.3 * back;
                p.gy = -7.;
            }
            Suspicious => {
                let turn = rise(0.06, 0.58);
                p.gx = -36. * turn;
                p.asym = 0.9 * turn;
                p.gy = -9. * turn;
                p.top = 0.18 + 0.49 * turn;
                p.tilt = 0.32 * turn;
            }
            Relax => {
                let relax = rise(0.22, 0.4);
                p.height = 100. - 38. * relax;
                p.bottom = 0.58 * relax;
                p.gy = -6. + 10. * relax;
            }
            Smile => {
                p.bottom = 0.98;
                p.gy = -3.;
            }
            Exhale => {
                let sink = rise(0.15, 0.58);
                p.gy = -8. + 17. * sink;
                p.top = 0.45 + 0.48 * sink;
                p.bend = 1.2;
            }
            Blink => {
                p.top = rise(0.06, 0.36) - rise(0.56, 0.4);
                p.height = 56.;
            }
            Frown => {
                p.tilt = 0.92;
                p.top = 0.4;
                p.gy = -6.;
            }
            Press => {
                let open = rise(0.34, 0.18);
                p.top = 0.98 - 0.66 * open;
                p.tilt = 0.8 * open;
                p.gy = -8. * open;
                p.height = 86.;
            }
            Crooked => {
                p.asym = 1.15;
                p.top = 0.54;
                p.tilt = 0.72;
                p.gx = -12.;
                p.gy = -7.;
            }
            DoubleFrown => {
                let tense = 1. - rise(0.25, 0.18) + rise(0.46, 0.16);
                p.top = 0.16 + 0.48 * tense;
                p.tilt = 0.78 * tense;
                p.gy = -10. * tense;
            }
        }
        p
    }
}
