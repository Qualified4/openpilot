//! Bounded eGPU retry policy while native publications remain healthy.
use serde::{Deserialize, Serialize};
pub const DELAYS: [f64; 3] = [10., 30., 60.];
pub const HEALTH_SECONDS: f64 = 3.;
pub const MAX_PUBLICATION_GAP: f64 = 0.1;
pub const MAX_INTERNAL_WORK: f64 = 0.05;
/// Allow one native load plus preparation and cleanup.
pub const TASK_SECONDS: f64 = openpilot_usbgpu::client::MAX_LOAD.as_secs() as f64 + 40.;
pub const READY_SECONDS: f64 = 30.;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Idle,
    Waiting,
    Recovering,
    Ready,
    Stopped,
}
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Budget {
    pub attempts: usize,
    pub stopped: bool,
}
impl Budget {
    /// Damaged persisted state must never create another retry budget.
    pub fn parse(bytes: &[u8]) -> Self {
        serde_json::from_slice::<Self>(bytes)
            .ok()
            .filter(|v| v.attempts <= DELAYS.len())
            .unwrap_or(Self {
                attempts: DELAYS.len(),
                stopped: true,
            })
    }
}
pub struct Policy {
    pub state: State,
    pub reason: &'static str,
    pub budget: Budget,
    pub next_attempt: f64,
    first_start: bool,
    healthy_since: Option<f64>,
    last_publication: Option<f64>,
}
impl Policy {
    pub fn new(budget: Budget) -> Self {
        Self {
            state: State::Idle,
            reason: "",
            budget,
            next_attempt: 0.,
            first_start: false,
            healthy_since: None,
            last_publication: None,
        }
    }
    pub fn startup(&mut self) {
        if self.budget.stopped || self.budget.attempts >= DELAYS.len() {
            self.stop("attempts_exhausted");
        } else {
            self.first_start = true;
            self.state = State::Waiting;
        }
    }
    /// The next attempt is the drive's first eGPU start, not a recovery retry.
    pub fn starting(&self) -> bool {
        self.first_start
    }
    pub fn stop(&mut self, reason: &'static str) {
        if self.state == State::Stopped {
            return;
        }
        self.state = State::Stopped;
        self.reason = reason;
        self.budget.stopped = true;
    }
    pub fn failed(&mut self, now: f64, retryable: bool, rejected: bool, generic: bool) {
        self.healthy_since = None;
        self.last_publication = None;
        if self.budget.stopped || self.budget.attempts >= DELAYS.len() || !retryable {
            self.stop(if !retryable {
                "not_retryable"
            } else {
                "attempts_exhausted"
            });
        } else if rejected || !generic {
            self.stop("not_retryable");
        } else {
            self.state = State::Waiting;
            self.reason = "";
            self.next_attempt = now + DELAYS[self.budget.attempts];
        }
    }
    pub fn last_publication(&self) -> Option<f64> {
        self.last_publication
    }
    pub fn healthy(&self, now: f64) -> bool {
        self.last_publication
            .is_some_and(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)))
    }
    /// Caller cancels any in-flight preparation when this returns true.
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
        task: bool,
    ) -> bool {
        let good = published
            && (0. ..=MAX_INTERNAL_WORK).contains(&work)
            && !dropped
            && self
                .last_publication
                .is_none_or(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)));
        self.last_publication = published.then_some(now);
        if !good {
            self.healthy_since = None;
            if task {
                self.stop("internal_delayed");
                return true;
            }
        } else if self.healthy_since.is_none() {
            self.healthy_since = Some(now);
        }
        false
    }
    pub fn healthy_for_preparation(&self, now: f64) -> bool {
        self.healthy(now)
            && self
                .healthy_since
                .is_some_and(|start| now - start >= HEALTH_SECONDS)
    }
    /// Persist the resulting budget before spawning the candidate worker.
    /// The drive's first start waits only for the USB device, as carrot loads it
    /// before the internal model runs; a recovery retry waits for 3 s of healthy
    /// internal output and its backoff delay.
    pub fn begin(&mut self, now: f64, present: bool, task: bool) -> bool {
        if self.state != State::Waiting || task || !present {
            return false;
        }
        if !self.first_start && (!self.healthy_for_preparation(now) || now < self.next_attempt) {
            return false;
        }
        if !std::mem::take(&mut self.first_start) {
            self.budget.attempts += 1;
        }
        self.state = State::Recovering;
        true
    }
    pub fn completed(&mut self, now: f64, retryable: bool) {
        if self.state == State::Stopped {
            return;
        }
        if self.budget.attempts >= DELAYS.len() || !retryable {
            self.stop(if self.budget.attempts >= DELAYS.len() {
                "attempts_exhausted"
            } else {
                "probe_failed"
            });
        } else {
            self.state = State::Waiting;
            self.next_attempt = now + DELAYS[self.budget.attempts];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Budget, Policy, State};

    /// Drive 00000452 (03c33e4f2, 11-30 night): the first eGPU start began while
    /// the internal model was still settling; camera drops and late internal
    /// frames during the 16.3 s worker load stopped eGPU for the whole boot.
    /// The first start is judged only by its own load, as carrot loads it before
    /// the internal model runs.
    #[test]
    fn late_internal_frames_during_the_first_load_do_not_stop_it() {
        let mut policy = Policy::new(Budget::default());
        policy.startup();
        assert!(policy.starting());
        // The first internal frame: no 3 s health is needed for the first start.
        policy.observe(0.0, true, 0.03, true, false);
        assert!(policy.begin(0.0, true, false));
        assert_eq!(policy.state, State::Recovering);
        assert_eq!(policy.budget.attempts, 0, "the first start is not a retry");
        let mut now: f64 = 0.0;
        while now < 16.4 {
            now += 0.05;
            let frame = (now * 20.0).round() as u64;
            // Every 7th frame 80 ms late, every 30th dropped, one 300 ms gap.
            let published = !(5.0..5.3).contains(&now);
            let work = if frame.is_multiple_of(7) { 0.08 } else { 0.03 };
            let stopped = policy.observe(now, published, work, frame.is_multiple_of(30), false);
            assert!(!stopped, "stopped at {now:.2}");
        }
        assert_eq!(policy.state, State::Recovering);
        assert!(!policy.budget.stopped);
    }

    #[test]
    fn startup_before_first_publication_is_single_and_free() {
        let mut policy = Policy::new(Budget::default());
        policy.startup();
        assert!(!policy.begin(0., false, false));
        assert!(policy.begin(0.1, true, false));
        assert!(!policy.begin(0.2, true, true));
        assert_eq!(policy.budget.attempts, 0);
        policy.completed(1., true);
        assert!(!policy.begin(60., true, false));
    }

    /// After a handover failure, a retry behaves as carrot's EgpuRecovery: it
    /// starts after its backoff and 3 s of healthy internal output, and a late
    /// internal frame while it loads stops eGPU for the boot.
    #[test]
    fn a_retry_after_a_runtime_failure_still_yields_to_the_internal_model() {
        let mut policy = Policy::new(Budget::default());
        policy.startup();
        policy.observe(0.0, true, 0.03, false, false);
        assert!(policy.begin(0.0, true, false));
        policy.state = State::Idle; // handed over
        policy.failed(100.0, true, false, true);
        assert_eq!(policy.state, State::Waiting);
        assert_eq!(policy.next_attempt, 110.0);
        // Healthy internal output during the backoff counts toward the 3 s.
        let mut now: f64 = 100.0;
        while now < 109.9 {
            now += 0.05;
            policy.observe(now, true, 0.03, false, false);
            assert!(!policy.begin(now, true, false), "began at {now:.2}");
        }
        while !policy.begin(now, true, false) {
            now += 0.05;
            policy.observe(now, true, 0.03, false, false);
            assert!(now < 110.2);
        }
        assert_eq!(policy.budget.attempts, 1);
        now += 0.05;
        assert!(policy.observe(now, true, 0.08, false, true));
        assert_eq!(policy.state, State::Stopped);
        assert_eq!(policy.reason, "internal_delayed");
        assert!(policy.budget.stopped);
    }
}
