use serde::Serialize;

#[derive(Serialize)]
pub struct Ratekeeper {
    pub frame: u64,
    pub remaining: f64,
    pub last_monitor_time: f64,
    pub next_frame_time: f64,
    buffer: Vec<f64>,
    index: usize,
    count: usize,
    sum: f64,
}
impl Default for Ratekeeper {
    fn default() -> Self {
        let mut buffer = vec![0.0; 100];
        buffer[0] = 0.01;
        Self {
            frame: 0,
            remaining: 0.0,
            last_monitor_time: -1.0,
            next_frame_time: -1.0,
            buffer,
            index: 1,
            count: 1,
            sum: 0.01,
        }
    }
}
impl Ratekeeper {
    pub fn lagging(&self) -> bool {
        self.sum / self.count as f64 > 0.01 * (1.0 / 0.9)
    }
    pub fn monitor_time(&mut self, mut now: impl FnMut() -> f64) -> bool {
        if self.last_monitor_time < 0.0 {
            self.next_frame_time = now() + 0.01;
            self.last_monitor_time = now();
        }
        let previous = self.last_monitor_time;
        self.last_monitor_time = now();
        self.sum -= self.buffer[self.index];
        self.buffer[self.index] = self.last_monitor_time - previous;
        self.sum += self.buffer[self.index];
        self.index = (self.index + 1) % 100;
        self.count = (self.count + 1).min(100);
        let current = now();
        self.remaining = self.next_frame_time - current;
        self.next_frame_time = if self.remaining < -0.01 {
            current + 0.01
        } else {
            self.next_frame_time + 0.01
        };
        self.frame += 1;
        false
    }
}

#[test]
fn jitter_keeps_phase_and_stalls_rebase_without_hiding_lag() {
    let mut rate = Ratekeeper::default();
    rate.monitor_time(|| 0.);
    rate.monitor_time(|| 0.022);
    assert!((rate.next_frame_time - 0.03).abs() < 1e-9);
    rate.monitor_time(|| 1.);
    assert_eq!(rate.next_frame_time, 1.01);
    assert!(rate.remaining < -0.9 && rate.lagging());
}
