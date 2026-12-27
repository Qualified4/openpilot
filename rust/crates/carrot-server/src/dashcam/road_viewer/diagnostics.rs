//! Fixed-size record of failed upload PUTs for one run.
//!
//! Counters saturate, at most `LOG_LIMIT` detail lines are emitted per run,
//! and only the PUT slots currently recovering are kept, so the cost does not
//! grow with the number of failures. Lines carry fixed codes, sizes, timings
//! and the server `host[:port]`, never tokens, headers, session IDs or paths.

use super::{
    client::{Cause, Failure, Fault},
    transfer::PARALLEL,
};
use serde_json::{json, Map, Value};
use std::{sync::Mutex, time::Duration};
use url::Url;

pub(super) const LOG_LIMIT: u8 = 20;

const KINDS: [&str; 12] = [
    "timeout",
    "connect",
    "dns",
    "tls",
    "body_read",
    "http",
    "upload_busy",
    "offset_conflict",
    "chunk_window_exceeded",
    "invalid_response",
    "offset_mismatch",
    "other",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Outcome {
    /// The status GET shows the server stored the whole chunk.
    ResponseLost,
    /// The server kept nothing of the chunk.
    NotDelivered,
    /// The server stored part of the chunk.
    Partial,
    /// The status GET itself failed.
    Unknown,
}

const OUTCOMES: [&str; 4] = ["response_lost", "not_delivered", "partial", "unknown"];

impl Outcome {
    pub(super) fn classify(received: u64, offset: u64, end: u64) -> Self {
        if received >= end {
            Self::ResponseLost
        } else if received <= offset {
            Self::NotDelivered
        } else {
            Self::Partial
        }
    }

    fn name(self) -> &'static str {
        OUTCOMES[self as usize]
    }
}

/// Fixed diagnostic code for a failure. Server codes that drive retries come
/// first, then the transport cause.
pub(super) fn kind(failure: Failure) -> &'static str {
    match (failure.fault, failure.cause) {
        (Fault("upload_busy"), _) => "upload_busy",
        (Fault("offset_conflict"), _) => "offset_conflict",
        (Fault("chunk_window_exceeded"), _) => "chunk_window_exceeded",
        (_, Cause::Timeout) => "timeout",
        (_, Cause::Connect) => "connect",
        (_, Cause::Dns) => "dns",
        (_, Cause::Tls) => "tls",
        (_, Cause::BodyRead) => "body_read",
        (_, Cause::Http(_)) => "http",
        (Fault("invalid_response"), Cause::Other) => "invalid_response",
        _ => "other",
    }
}

pub(super) fn file_label(name: &str) -> &'static str {
    match name.split('.').next().unwrap_or_default() {
        "rlog" => "rlog",
        "qlog" => "qlog",
        "qcamera" => "qcamera",
        "fcamera" => "fcamera",
        "ecamera" => "ecamera",
        "dcamera" => "dcamera",
        _ => "other",
    }
}

/// `host[:port]` of the configured server for log lines, or `-`.
pub(super) fn host_label(url: &str) -> String {
    let Ok(url) = Url::parse(url) else {
        return "-".into();
    };
    match (url.host_str(), url.port()) {
        (Some(host), Some(port)) => format!("{host}:{port}"),
        (Some(host), None) => host.into(),
        _ => "-".into(),
    }
}

/// One failed PUT, ready to count and print.
pub(super) struct Report {
    pub kind: &'static str,
    pub status: Option<u16>,
    pub file: &'static str,
    pub chunk: usize,
    pub offset: u64,
    pub elapsed: Duration,
    pub backoff: Option<Duration>,
    /// `None` for a failure that ends the file without a status GET.
    pub recovery: Option<(Outcome, Duration)>,
}

#[derive(Clone, Copy)]
struct SlotRetry {
    attempt: u8,
    kind: &'static str,
    backoff_ms: u64,
    order: u64,
}

#[derive(Default)]
pub(super) struct Diagnostics {
    counts: [u32; KINDS.len()],
    outcomes: [u32; OUTCOMES.len()],
    total: u32,
    logged: u8,
    slots: [Option<SlotRetry>; PARALLEL],
    entered: u64,
}

impl Diagnostics {
    /// Counts the failure and returns its detail line while under the limit.
    pub(super) fn record(&mut self, report: &Report, host: &str) -> Option<String> {
        let index = KINDS
            .iter()
            .position(|kind| *kind == report.kind)
            .unwrap_or(KINDS.len() - 1);
        self.counts[index] = self.counts[index].saturating_add(1);
        self.total = self.total.saturating_add(1);
        if let Some((outcome, _)) = report.recovery {
            let slot = &mut self.outcomes[outcome as usize];
            *slot = slot.saturating_add(1);
        }
        if self.logged >= LOG_LIMIT {
            return None;
        }
        self.logged += 1;
        let ms = |duration: Duration| duration.as_millis().min(u128::from(u32::MAX));
        let (recovery, recovery_ms) = report
            .recovery
            .map_or(("-", "-".into()), |(o, d)| (o.name(), ms(d).to_string()));
        Some(format!(
            "road_viewer put_fail kind={} status={} file={} chunk={} offset={} elapsed_ms={} backoff_ms={} recovery={recovery} recovery_ms={recovery_ms} host={host}",
            KINDS[index],
            report.status.map_or("-".into(), |status| status.to_string()),
            report.file,
            report.chunk,
            report.offset,
            ms(report.elapsed),
            report.backoff.map_or("-".into(), |delay| ms(delay).to_string()),
        ))
    }

    /// End-of-run line when some failures were not printed in detail.
    pub(super) fn summary(&self, host: &str) -> Option<String> {
        if self.total == 0 {
            return None;
        }
        let counts: Vec<_> = KINDS
            .iter()
            .zip(self.counts)
            .filter(|(_, count)| *count > 0)
            .map(|(kind, count)| format!("{kind}={count}"))
            .collect();
        Some(format!(
            "road_viewer put_fail_summary total={} logged={} {} host={host}",
            self.total,
            self.logged,
            counts.join(" ")
        ))
    }

    /// Fixed-key totals for the job result.
    pub(super) fn totals(&self) -> Value {
        let table = |names: &[&str], values: &[u32]| {
            Value::Object(
                names
                    .iter()
                    .zip(values)
                    .map(|(name, value)| ((*name).to_owned(), json!(value)))
                    .collect::<Map<_, _>>(),
            )
        };
        json!({"counts":table(&KINDS, &self.counts),"outcomes":table(&OUTCOMES, &self.outcomes)})
    }

    /// Snapshot of the slowest recovering PUT: the highest retry count, and
    /// on a tie the slot that started recovering first.
    pub(super) fn upload_retry(&self) -> Option<Value> {
        let retry = self
            .slots
            .iter()
            .flatten()
            .max_by_key(|slot| (slot.attempt, std::cmp::Reverse(slot.order)))?;
        Some(json!({
            "active":true,"attempt":retry.attempt,"reason":retry.kind,"backoff_ms":retry.backoff_ms,
        }))
    }
}

/// Marks one PUT slot as recovering until dropped. Drop runs on success,
/// error returns and when the upload future itself is dropped, so a slot is
/// never left active.
pub(super) struct RecoveryGuard<'a> {
    diagnostics: &'a Mutex<Diagnostics>,
    slot: Option<usize>,
    order: u64,
}

fn lock(diagnostics: &Mutex<Diagnostics>) -> std::sync::MutexGuard<'_, Diagnostics> {
    diagnostics
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

impl<'a> RecoveryGuard<'a> {
    pub(super) fn enter(diagnostics: &'a Mutex<Diagnostics>) -> Self {
        let mut state = lock(diagnostics);
        let slot = state.slots.iter().position(Option::is_none);
        state.entered += 1;
        let order = state.entered;
        drop(state);
        Self {
            diagnostics,
            slot,
            order,
        }
    }

    pub(super) fn update(&self, attempt: usize, kind: &'static str, backoff: Duration) {
        let Some(slot) = self.slot else { return };
        lock(self.diagnostics).slots[slot] = Some(SlotRetry {
            attempt: attempt.min(usize::from(u8::MAX)) as u8,
            kind,
            backoff_ms: backoff.as_millis() as u64,
            order: self.order,
        });
    }
}

impl Drop for RecoveryGuard<'_> {
    fn drop(&mut self) {
        if let Some(slot) = self.slot {
            lock(self.diagnostics).slots[slot] = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use futures_util::FutureExt;

    fn report(kind: &'static str, recovery: Option<(Outcome, Duration)>) -> Report {
        Report {
            kind,
            status: Some(502),
            file: file_label("rlog.zst"),
            chunk: 1024 * 1024,
            offset: 3 * 1024 * 1024,
            elapsed: Duration::from_millis(120_004),
            backoff: Some(Duration::from_millis(1000)),
            recovery,
        }
    }

    #[test]
    fn recovery_outcome_compares_the_server_offset_with_the_chunk() {
        assert_eq!(Outcome::classify(200, 100, 200), Outcome::ResponseLost);
        assert_eq!(Outcome::classify(250, 100, 200), Outcome::ResponseLost);
        assert_eq!(Outcome::classify(100, 100, 200), Outcome::NotDelivered);
        assert_eq!(Outcome::classify(150, 100, 200), Outcome::Partial);
    }

    #[test]
    fn kinds_keep_server_codes_before_transport_causes() {
        let failure = |fault, cause| kind(Failure { fault, cause });
        assert_eq!(
            failure(Fault("upload_busy"), Cause::Http(409)),
            "upload_busy"
        );
        assert_eq!(
            failure(Fault("offset_conflict"), Cause::Http(409)),
            "offset_conflict"
        );
        assert_eq!(
            failure(Fault("chunk_window_exceeded"), Cause::Http(409)),
            "chunk_window_exceeded"
        );
        assert_eq!(failure(Fault("invalid_response"), Cause::Http(502)), "http");
        assert_eq!(failure(Fault("unreachable"), Cause::Connect), "connect");
        assert_eq!(failure(Fault("unreachable"), Cause::Timeout), "timeout");
        assert_eq!(
            failure(Fault("invalid_response"), Cause::Other),
            "invalid_response"
        );
        assert_eq!(failure(Fault("unreachable"), Cause::Other), "other");
    }

    #[test]
    fn lines_are_masked_and_capped_per_run() {
        let host = host_label("https://harv.example:8443");
        assert_eq!(host, "harv.example:8443");
        assert_eq!(host_label("https://[::1]:443"), "[::1]");
        assert_eq!(host_label("https://[::1]:8443"), "[::1]:8443");
        assert_eq!(host_label("not a url"), "-");
        let mut diagnostics = Diagnostics::default();
        let line = diagnostics
            .record(
                &report(
                    "timeout",
                    Some((Outcome::ResponseLost, Duration::from_millis(812))),
                ),
                &host,
            )
            .unwrap();
        assert_eq!(
            line,
            "road_viewer put_fail kind=timeout status=502 file=rlog chunk=1048576 offset=3145728 elapsed_ms=120004 backoff_ms=1000 recovery=response_lost recovery_ms=812 host=harv.example:8443"
        );
        for secret in [
            "https://",
            "/data",
            "token",
            "X-RV-",
            "device_secret",
            "fixture",
            "Bearer",
        ] {
            assert!(!line.contains(secret), "{secret} in {line}");
        }
        let fatal = diagnostics.record(&report("http", None), &host).unwrap();
        assert!(fatal.contains("recovery=- recovery_ms=- "), "{fatal}");
        let mut lines = 2;
        for _ in 0..100 {
            lines += usize::from(diagnostics.record(&report("http", None), &host).is_some());
        }
        assert_eq!(lines, usize::from(LOG_LIMIT));
        assert_eq!(diagnostics.totals()["counts"]["http"], 101);
        assert_eq!(diagnostics.totals()["outcomes"]["response_lost"], 1);
        let summary = diagnostics.summary(&host).unwrap();
        assert_eq!(
            summary,
            "road_viewer put_fail_summary total=102 logged=20 timeout=1 http=101 host=harv.example:8443"
        );
    }

    #[test]
    fn serialized_size_does_not_grow_with_failures() {
        let sizes = |count: usize| {
            let diagnostics = Mutex::new(Diagnostics::default());
            let guard = RecoveryGuard::enter(&diagnostics);
            guard.update(RETRIES_FOR_TEST, "timeout", Duration::from_secs(30));
            let mut state = lock(&diagnostics);
            for _ in 0..count {
                state.record(
                    &report("timeout", Some((Outcome::Unknown, Duration::ZERO))),
                    "h",
                );
            }
            (
                state.totals().to_string().len(),
                state.upload_retry().unwrap().to_string().len(),
                state.summary("h").unwrap().len(),
            )
        };
        let (one, many) = (sizes(1), sizes(10_000));
        // Only the digits of the two touched counters may grow (1 -> 10000).
        assert!(many.0 <= one.0 + 2 * 4, "{one:?} {many:?}");
        assert_eq!(many.1, one.1);
        assert!(many.2 <= one.2 + 3 * 4, "{one:?} {many:?}");
        assert!(std::mem::size_of::<Diagnostics>() < 256);
    }

    const RETRIES_FOR_TEST: usize = 6;

    #[test]
    fn retry_snapshot_follows_the_slowest_active_slot() {
        let diagnostics = Mutex::new(Diagnostics::default());
        assert!(lock(&diagnostics).upload_retry().is_none());
        let first = RecoveryGuard::enter(&diagnostics);
        first.update(1, "timeout", Duration::from_millis(500));
        let second = RecoveryGuard::enter(&diagnostics);
        second.update(1, "connect", Duration::from_millis(500));
        // Tie: the slot that started recovering first wins.
        assert_eq!(
            lock(&diagnostics).upload_retry().unwrap()["reason"],
            "timeout"
        );
        second.update(3, "http", Duration::from_millis(2000));
        assert_eq!(
            lock(&diagnostics).upload_retry().unwrap(),
            json!({"active":true,"attempt":3,"reason":"http","backoff_ms":2000})
        );
        drop(second);
        assert_eq!(
            lock(&diagnostics).upload_retry().unwrap(),
            json!({"active":true,"attempt":1,"reason":"timeout","backoff_ms":500})
        );
        drop(first);
        assert!(lock(&diagnostics).upload_retry().is_none());
    }

    #[test]
    fn dropping_a_recovering_upload_future_frees_its_slot() {
        let diagnostics = Mutex::new(Diagnostics::default());
        let mut upload = Box::pin(async {
            let guard = RecoveryGuard::enter(&diagnostics);
            guard.update(2, "body_read", Duration::from_secs(1));
            // Stands in for the backoff sleep or status GET in progress.
            std::future::pending::<()>().await;
            drop(guard);
        });
        assert!((&mut upload).now_or_never().is_none());
        assert_eq!(lock(&diagnostics).upload_retry().unwrap()["attempt"], 2);
        drop(upload);
        assert!(lock(&diagnostics).upload_retry().is_none());
        // Every slot is reusable afterwards.
        let guards: Vec<_> = (0..PARALLEL)
            .map(|_| RecoveryGuard::enter(&diagnostics))
            .collect();
        assert!(guards.iter().all(|guard| guard.slot.is_some()));
    }
}
