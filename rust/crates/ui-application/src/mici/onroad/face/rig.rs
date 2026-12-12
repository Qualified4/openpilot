//! Spring rig (mockup `Sp`/`stepSp`/`update`): every face parameter chases its target through a damped
//! spring. Semi-implicit Euler with sub-steps ≤ 1/240 s keeps the mockup's 60 fps stiffness stable at the
//! device's 20 fps. Fixed arrays only: no allocation per frame.
use super::{
    math::{clamp, exp},
    targets::{p, Targets, NUM, PROPS},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    pub x: f32,
    pub v: f32,
    pub t: f32,
    pub k: f32,
    pub c: f32,
}
impl Spring {
    pub fn new(x: f32, k: f32, zeta: f32) -> Self {
        Self {
            x,
            v: 0.0,
            t: x,
            k,
            c: 2.0 * k.sqrt() * zeta,
        }
    }
    pub fn tune(&mut self, k: f32, zeta: f32) {
        self.k = k;
        self.c = 2.0 * k.sqrt() * zeta;
    }
    fn step(&mut self, dt: f32) {
        let a = self.k * (self.t - self.x) - self.c * self.v;
        self.v += a * dt;
        self.x += self.v * dt;
        if !(self.x.is_finite() && self.v.is_finite()) {
            self.x = if self.t.is_finite() { self.t } else { 0.0 };
            self.v = 0.0;
        }
    }
}

/// Face parameters (mockup `FACE`, mouth dropped: the face speaks with its eyes only).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum F {
    Ew,
    Eh,
    Er,
    Asym,
    LidT,
    Tilt,
    LidB,
    Bend,
    Star,
    Swirl,
    Xx,
    Gx,
    Gy,
    Sx,
    Rot,
    Hop,
    Nm,
    Wh,
    Nlen,
    GpuS,
    Wrot,
    /// Lead car closeness 0 (far / none) … 1 (at the bumper), smoothed so radar noise does not jitter it.
    Lead,
    BodyX,
    BodyY,
}
pub const FACE_COUNT: usize = 24;
/// (rest value, stiffness, damping ratio) from mockup `FACE`.
const FACE: [(f32, f32, f32); FACE_COUNT] = [
    (66.0, 200.0, 0.5),
    (78.0, 200.0, 0.45),
    (31.0, 200.0, 0.7),
    (0.0, 150.0, 0.6),
    (0.0, 170.0, 0.7),
    (0.0, 150.0, 0.7),
    (0.0, 170.0, 0.7),
    (0.0, 120.0, 0.8),
    (0.0, 150.0, 0.55),
    (0.0, 90.0, 1.0),
    (0.0, 150.0, 0.55),
    (0.0, 90.0, 0.62),
    (0.0, 90.0, 0.62),
    (0.0, 40.0, 0.7),
    (0.0, 70.0, 0.55),
    (0.0, 90.0, 1.0),
    (0.0, 110.0, 0.58),
    (0.0, 120.0, 0.6),
    (2.0, 160.0, 0.8),
    (1.0, 260.0, 0.35),
    (0.0, 140.0, 0.45),
    (0.0, 40.0, 1.0),
    (0.0, 52.0, 0.54),
    (0.0, 52.0, 0.54),
];

pub type Rgb = [f32; 3];

#[derive(Clone, Copy, Default)]
pub struct Digit {
    pub previous: Option<u8>,
    pub current: Option<u8>,
    pub age: f32,
    pub direction: f32,
}

/// One timed impulse per change of state. Negative travel drives the joining rebound;
/// travel past one compresses the separated tips. Sample in seconds, not frames.
#[derive(Clone, Copy)]
pub struct GaugeGap {
    from: f32,
    open: bool,
    pub local_join: bool,
    elapsed: f32,
}

impl GaugeGap {
    fn settled(open: bool) -> Self {
        Self {
            from: u8::from(open) as f32,
            local_join: false,
            open,
            elapsed: 1.0,
        }
    }

    pub fn phase(self) -> f32 {
        let goal = u8::from(self.open) as f32;
        let t = (self.elapsed / (4.0 / 30.0)).min(1.0);
        // Cross the target after 39 ms, rebound once and stop with zero velocity.
        goal + (self.from - goal) * (1.0 - t).powi(2) * (1.0 - 3.4 * t)
    }

    fn advance(&mut self, open: bool, dt: f32, reset: bool, within_amber: bool) {
        if reset {
            *self = Self::settled(open);
        } else {
            if self.open != open {
                self.from = self.phase();
                self.open = open;
                self.local_join = !open && within_amber;
                self.elapsed = 0.0;
            }
            self.elapsed = (self.elapsed + dt).min(1.0);
        }
    }
}

pub struct Rig {
    pub face: [Spring; FACE_COUNT],
    pub props: [Spring; PROPS],
    /// eye, number, wheel, eGPU badge, corner speed
    pub colors: [Rgb; 5],
    pub t: f32,
    pub targets: Targets,
    /// Five gauge boundaries, from joined (0) to fully separated (1).
    pub dm_gaps: [GaugeGap; 5],
    pub wind_dir: f32,
    pub grip_time: f32,
    /// Seconds since the number started handing back to the eyes (drives the small confirm sparkle).
    pub confirm_time: f32,
    /// Three decimal places, each with independent glyph offsets measured in cell heights.
    pub digits: [Digit; 3],
    inited: bool,
}

impl Default for Rig {
    fn default() -> Self {
        Self::new()
    }
}

impl Rig {
    pub fn new() -> Self {
        let mut face = [Spring::new(0.0, 1.0, 1.0); FACE_COUNT];
        for (spring, (x, k, z)) in face.iter_mut().zip(FACE) {
            *spring = Spring::new(x, k, z);
        }
        Self {
            face,
            // softer than the mockup's (150, 0.58): every icon and overlay visibly grows / slides in
            // and out over ~0.5 s instead of popping (owner 2026-12-11)
            props: [Spring::new(0.0, 70.0, 0.7); PROPS],
            colors: [[1.0; 3]; 5],
            t: 0.0,
            targets: Targets::default(),
            dm_gaps: [GaugeGap::settled(true); 5],
            wind_dir: 1.0,
            grip_time: 0.0,
            confirm_time: 9.0,
            digits: [Digit::default(); 3],
            inited: false,
        }
    }

    pub fn v(&self, key: F) -> f32 {
        self.face.get(key as usize).map_or(0.0, |s| s.x)
    }
    pub fn spring(&self, key: F) -> Spring {
        self.face
            .get(key as usize)
            .copied()
            .unwrap_or(Spring::new(0.0, 1.0, 1.0))
    }
    pub fn prop(&self, index: usize) -> f32 {
        self.props.get(index).map_or(0.0, |s| s.x)
    }

    fn update_digits(&mut self, value: i32, dt: f32) {
        let direction = if value >= self.targets.val { 1.0 } else { -1.0 };
        for (place, cell) in self.digits.iter_mut().enumerate() {
            let div = 10_i32.pow(place as u32);
            let next = (place == 0 || value >= div).then_some((value / div % 10) as u8);
            if cell.current != next {
                cell.previous = cell.current;
                cell.current = next;
                cell.age = if self.inited {
                    -(place as f32) * 0.08
                } else {
                    9.0
                };
                cell.direction = direction;
            }
            cell.age = (cell.age + dt).min(9.0);
        }
    }

    /// Advances the rig by `dt` seconds towards `targets` (dt is clamped: NaN, negative or huge gaps are safe).
    pub fn update(&mut self, dt: f32, t: f32, targets: Targets) {
        let dt = if dt.is_finite() {
            clamp(dt, 0.0, 0.25)
        } else {
            0.0
        };
        for (spring, target) in self.face.iter_mut().zip(targets.face) {
            spring.t = if target.is_finite() { target } else { spring.t };
        }
        for (spring, target) in self.props.iter_mut().zip(targets.props) {
            spring.t = if target.is_finite() { target } else { 0.0 };
        }
        // These props encode a current observation/direction. A fading spring would
        // draw the next scene's default colour or direction after the evidence ends.
        for index in [p::I_CURVE, p::I_TURN, p::I_LIGHT, p::WIND] {
            let spring = &mut self.props[index];
            if spring.t == 0. {
                spring.x = 0.;
                spring.v = 0.;
            }
        }
        // Only geometry has memory. A warning changes the palette on this very frame.
        // Move along the same curve in either direction, including mid-transition reversals.
        let orange = targets.dm_orange.unwrap_or(0.0);
        let reset =
            !self.inited || self.targets.props[p::DMG] == 0.0 || targets.props[p::DMG] == 0.0;
        let within_amber = self.targets.dm_orange.is_some() && targets.dm_orange.is_some();
        for (i, gap) in self.dm_gaps.iter_mut().enumerate() {
            // Snap once per cell. Hysteresis lies between adjacent integer awareness
            // samples, so rounding noise cannot keep restarting the same impulse.
            let threshold = if gap.open && !reset { 0.18 } else { 0.25 };
            let open = targets.dm_m == 0.0 || orange - i as f32 >= threshold;
            gap.advance(open, dt, reset, within_amber);
        }
        self.update_digits(targets.val, dt);
        let leaving = self.inited
            && self.targets.face[F::Nm as usize] >= 0.5
            && targets.face[F::Nm as usize] < 0.5;
        self.confirm_time = if leaving {
            0.0
        } else {
            (self.confirm_time + dt).min(9.0)
        };
        self.face[F::Nlen as usize].t = if targets.val >= 100 {
            3.0
        } else if targets.val >= 10 {
            2.0
        } else {
            1.0
        };
        if targets.face[F::Wh as usize] > 0.0 {
            self.grip_time = if self.targets.face[F::Wh as usize] > 0.0 {
                (self.grip_time + dt).min(0.9)
            } else {
                0.0
            };
        }
        if !targets.body_active {
            for axis in [F::BodyX, F::BodyY] {
                self.face[axis as usize].x = 0.0;
                self.face[axis as usize].v = 0.0;
            }
        }
        let wrot = if targets.face[F::Wh as usize] > 0.0 {
            -(targets.steer * 0.25).clamp(-40.0, 40.0).to_radians()
        } else {
            0.0
        };
        if let Some(s) = self.face.get_mut(F::Wrot as usize) {
            s.t = wrot;
        }
        let (gk, gz) = if targets.slow_gaze {
            (22.0, 0.92)
        } else if targets.scan_gaze {
            (14.0, 0.88)
        } else {
            (90.0, 0.62)
        };
        for key in [F::Gx, F::Gy] {
            if let Some(s) = self.face.get_mut(key as usize) {
                s.tune(gk, gz);
            }
        }
        // eyes → number is snappy; number → corner is a slower, readable glide
        if let Some(s) = self.face.get_mut(F::Nm as usize) {
            if targets.face[F::Nm as usize] < 0.5 {
                s.tune(18.0, 0.95);
            } else {
                s.tune(110.0, 0.58);
            }
        }
        if targets.wind_dir != 0.0 {
            self.wind_dir = targets.wind_dir;
        }
        let k = 1.0 - exp(-dt * 8.0);
        // a number shrinking back into the eyes keeps the colour it was shown in (the scene's colour
        // target falls back to white as soon as the number is released)
        let num_leaving = targets.face[F::Nm as usize] < 0.5;
        for (i, (color, target)) in self.colors.iter_mut().zip(targets.colors).enumerate() {
            if self.inited && num_leaving && i == NUM {
                continue;
            }
            for (c, t) in color.iter_mut().zip(target) {
                *c = if self.inited { *c + (t - *c) * k } else { t };
                if !c.is_finite() {
                    *c = t;
                }
            }
        }
        if self.inited {
            let n = ((dt * 240.0).ceil() as usize).clamp(1, 60);
            let h = dt / n as f32;
            for _ in 0..n {
                for spring in self.face.iter_mut().chain(self.props.iter_mut()) {
                    spring.step(h);
                }
            }
        } else {
            for spring in self.face.iter_mut().chain(self.props.iter_mut()) {
                spring.x = spring.t;
                spring.v = 0.0;
            }
            self.inited = true;
        }
        let wheel = &mut self.face[F::Wrot as usize];
        let bounded = wheel.x.clamp(-40_f32.to_radians(), 40_f32.to_radians());
        if wheel.x != bounded {
            wheel.x = bounded;
            wheel.v = 0.0;
        }
        self.t = t;
        self.targets = targets;
    }
}
