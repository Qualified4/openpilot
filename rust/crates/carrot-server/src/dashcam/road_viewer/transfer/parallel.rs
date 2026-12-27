//! Sends the files of one batch in chunks over several connections, in any
//! order, to a server that accepted `X-RV-Parallel`.

use super::{
    lanes::{Entry, Exhausted, Lane, Ranges, Seat, Span, Terms, Ticket, Trouble, CHUNK_LIMIT},
    offsets, validate_result, Cause, Fault, Fingerprint, Plan, Result, Retry, Run, Sent, Session,
    Staged, Summary, CANCELED, CHANGED, FINISH_DEADLINE, INVALID, PROGRESS_TICK, STREAM,
};
use crate::dashcam::road_viewer::{
    client::{Failure, CONTROL_DEADLINE},
    diagnostics::{self, RecoveryGuard, Report},
};
use futures_util::{stream::FuturesUnordered, StreamExt};
use reqwest::Method;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    sync::Arc,
    time::{Duration, Instant},
};

/// Times a batch may ask the server where it stands without storing more.
const RESYNCS: usize = 5;

/// What a batch has used up over all of its sessions in this run.
#[derive(Default)]
pub(super) struct Recovery {
    resyncs: usize,
    stored: u64,
    restarted: bool,
    /// A begin that failed ahead of its turn. Its attempts count.
    pub begin: Retry,
}

/// The limits of a parallel session, or `None` for a sequential one.
pub(super) fn terms(reply: &Value) -> Result<Option<Terms>> {
    if reply["parallel_chunks"] != true {
        return Ok(None);
    }
    // `as_u64` is `None` for strings and for floats like 4.0.
    let field = |name: &str| {
        reply[name]
            .as_u64()
            .filter(|value| *value >= 1)
            .ok_or(INVALID)
    };
    let (window, min_chunk) = (field("chunk_window")?, field("min_chunk_size")?);
    let chunk = field("chunk_size")?.min(window).min(CHUNK_LIMIT);
    let connections = usize::try_from(field("max_parallel_chunks")?).map_err(|_| INVALID)?;
    if min_chunk > chunk {
        return Err(INVALID);
    }
    Ok(Some(Terms {
        chunk,
        connections,
        window,
        min_chunk,
    }))
}

/// The stored ranges of every file, checked against the manifest.
pub(super) fn ranges(reply: &Value, summary: &Summary) -> Result<Vec<Ranges>> {
    let received = offsets(reply, summary)?;
    let files = reply["files"].as_array().ok_or(INVALID)?;
    files
        .iter()
        .zip(&summary.files)
        .zip(received)
        .map(|((remote, local), received)| {
            let rows = remote["ranges"].as_array().ok_or(INVALID)?;
            let rows = rows
                .iter()
                .map(|row| match row.as_array().map(Vec::as_slice) {
                    Some([start, end]) => Some((start.as_u64()?, end.as_u64()?)),
                    _ => None,
                })
                .collect::<Option<Vec<Span>>>()
                .ok_or(INVALID)?;
            Ranges::parse(rows, local.size)
                .filter(|ranges| ranges.prefix() == received)
                .ok_or(INVALID)
        })
        .collect()
}

/// Why no new chunk goes out. The gravest one of the PUTs in flight counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Halt {
    /// Ask the session what it has.
    Resync,
    /// Create the batch again: the token or the session is gone.
    Reopen,
    /// Start over as a new batch.
    Restart,
    /// The server could not store a chunk and drops the session.
    Full,
}

enum Verdict {
    Again(Trouble),
    Halt(Halt),
    Stop(Fault),
}

/// Codes of the application come first, then the HTTP status. A 404 without
/// the application's code is a proxy's and says nothing about the session.
fn verdict(failure: Failure) -> Verdict {
    match (failure.fault.0, failure.cause) {
        ("upload_busy", _) => Verdict::Again(Trouble::Busy),
        ("invalid_chunk", _) => Verdict::Again(Trouble::Rejected),
        ("chunk_window_exceeded" | "session_completed", _) => Verdict::Halt(Halt::Resync),
        ("invalid_upload_token" | "session_not_found", _) => Verdict::Halt(Halt::Reopen),
        ("session_expired", _) => Verdict::Halt(Halt::Restart),
        ("storage_limit_exceeded" | "insufficient_disk_space" | "no_deletable_logs", _) => {
            Verdict::Halt(Halt::Full)
        }
        // Stored bytes differ from ours, so the source is not what it was.
        ("offset_conflict", _) => Verdict::Stop(CHANGED),
        ("unreachable", Cause::Timeout) => Verdict::Again(Trouble::TimedOut),
        ("unreachable" | "dns_error", _) => Verdict::Again(Trouble::Lost),
        ("invalid_response" | "upload_failed", Cause::Http(500 | 507)) => Verdict::Halt(Halt::Full),
        ("invalid_response", Cause::Other | Cause::Http(200..=299)) => {
            Verdict::Again(Trouble::Lost)
        }
        _ if failure.passing() => Verdict::Again(Trouble::Lost),
        _ => Verdict::Stop(failure.fault),
    }
}

struct Source {
    file: Arc<File>,
    /// `None` for a staged copy, which nobody else can change.
    expected: Option<Fingerprint>,
    size: u64,
    name: String,
}

struct Put {
    ticket: Ticket,
    elapsed: Duration,
    sent: std::result::Result<Value, Failure>,
}

enum Next {
    Resume(Option<Terms>, Vec<Ranges>),
    Sent(Sent),
}

impl Run {
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn send_parallel(
        &self,
        index: usize,
        plan: &Plan,
        mut session: Session,
        terms: Terms,
        stored: Vec<Ranges>,
        staged: Option<&Staged>,
    ) -> Result<Sent> {
        let summary = &self.checkpoint.summaries[index];
        let sources = self.sources(index, plan, staged)?;
        let sizes = sources.iter().map(|source| source.size);
        let lane = self
            .arbiter
            .enter(index, Lane::new(terms, self.busy_limit, sizes.zip(stored)));
        self.note_stored(index, &lane);
        self.progress("uploading", &summary.segment);
        let digests = self.digests(index, plan, &sources);
        tokio::pin!(digests);
        let mut hashes = None;
        let mut puts = FuturesUnordered::new();
        let mut halt: Option<(Halt, Fault)> = None;
        let mut recovery: Option<RecoveryGuard<'_>> = None;
        let mut changed = self.arbiter.subscribe();
        loop {
            changed.borrow_and_update();
            self.check_io(summary.stale)?;
            if halt.is_none() {
                // Also when no connection has been free for the retry.
                let until = lane.read(Lane::busy_until);
                if until.is_some_and(|until| until <= Instant::now()) {
                    return Err(Failure::BUSY.fault);
                }
            }
            while halt.is_none() {
                let Some((ticket, seat)) = lane.take() else {
                    break;
                };
                let source = &sources[ticket.file];
                puts.push(self.put(summary.stale, ticket, seat, source, session.clone()));
            }
            if puts.is_empty() {
                if let Some(cause) = halt.take() {
                    match self.recover(index, plan, &mut session, cause).await? {
                        Next::Resume(terms, stored) => {
                            lane.with(|lane| lane.reconcile(terms, stored));
                            self.note_stored(index, &lane);
                            self.recovering(&lane, &mut recovery);
                            continue;
                        }
                        Next::Sent(sent) => return Ok(sent),
                    }
                }
                if hashes.is_some() && lane.read(Lane::complete) {
                    break;
                }
            }
            let now = Instant::now();
            let wake = lane
                .read(|lane| [lane.next_due(), lane.busy_until()])
                .into_iter()
                .flatten()
                .filter(|at| *at > now)
                .fold(now + PROGRESS_TICK, Instant::min);
            tokio::select! {
                Some(put) = puts.next(), if !puts.is_empty() => {
                    let put = put?;
                    if let Some(cause) = self.settle(index, &lane, &sources, put)? {
                        lane.with(Lane::pause);
                        halt = Some(halt.map_or(cause, |old| if old.0 >= cause.0 { old } else { cause }));
                    }
                    self.recovering(&lane, &mut recovery);
                }
                result = &mut digests, if hashes.is_none() => hashes = Some(result?),
                _ = changed.changed() => {}
                () = tokio::time::sleep_until(wake.into()) => self.tick(),
            }
        }
        self.finish_with(index, plan, session, hashes.unwrap_or_default(), true)
    }

    fn sources(&self, index: usize, plan: &Plan, staged: Option<&Staged>) -> Result<Vec<Source>> {
        let summary = &self.checkpoint.summaries[index];
        let files = summary.files.iter().zip(&plan.payload.files);
        files
            .zip(&plan.sources)
            .map(|((original, item), expected)| {
                let (file, _) = self.open_original(summary, original, Some(*expected))?;
                let staged = staged.filter(|_| item.name == "rlog.zst");
                Ok(Source {
                    file: Arc::new(staged.map_or(Ok(file), Staged::reopen)?),
                    expected: staged.is_none().then_some(*expected),
                    size: item.size,
                    name: item.name.clone(),
                })
            })
            .collect()
    }

    /// Hashes each file once from start to end, apart from the PUTs: a chunk
    /// that is sent again, or that the server had before, changes nothing.
    async fn digests(&self, index: usize, plan: &Plan, sources: &[Source]) -> Result<Vec<String>> {
        if !plan.streaming {
            return plan
                .hashes
                .iter()
                .cloned()
                .collect::<Option<_>>()
                .ok_or(INVALID);
        }
        let known = self.checkpoint.batch(index).digests.clone();
        if known.len() == sources.len() {
            return Ok(known);
        }
        let stale = self.checkpoint.summaries[index].stale;
        let mut hashes = Vec::with_capacity(sources.len());
        for source in sources {
            let digest = self
                .hash_range(&source.file, 0..source.size, Sha256::new(), stale)
                .await?;
            unchanged(&source.file, source.expected)?;
            hashes.push(hex::encode(digest.finalize()));
        }
        Ok(hashes)
    }

    /// Reads and sends one chunk. The bytes are read only once a connection
    /// and their share of the payload memory are held.
    async fn put(
        &self,
        stale: bool,
        ticket: Ticket,
        _seat: Seat<'_>,
        source: &Source,
        session: Session,
    ) -> Result<Put> {
        let length = ticket.length();
        if ticket.span.1 > source.size || length == 0 || length > CHUNK_LIMIT {
            return Err(INVALID);
        }
        let (offset, expected) = (ticket.span.0, source.expected);
        let read = self.read(&source.file, expected, offset, length as usize);
        let payload = match ticket.busy_until {
            // Waiting for memory takes from the same time.
            Some(until) => tokio::time::timeout_at(until.into(), read)
                .await
                .map_err(|_| Failure::BUSY.fault)??,
            None => read.await?,
        };
        self.check_io(stale)?;
        let start = Instant::now();
        let mut deadline = self.arbiter.deadline(length);
        if let Some(until) = ticket.busy_until {
            deadline = deadline.min(until.saturating_duration_since(start));
        }
        if deadline.is_zero() {
            return Err(Failure::BUSY.fault);
        }
        let sent = session
            .put(
                &self.http,
                &self.credentials.url,
                ticket.file,
                ticket.span.0,
                payload.into(),
                deadline,
            )
            .await;
        Ok(Put {
            ticket,
            elapsed: start.elapsed(),
            sent,
        })
    }

    /// Books the outcome of one PUT. Returns why sending has to halt.
    fn settle(
        &self,
        index: usize,
        lane: &Entry<'_>,
        sources: &[Source],
        put: Put,
    ) -> Result<Option<(Halt, Fault)>> {
        let Put {
            ticket,
            elapsed,
            sent,
        } = put;
        let source = &sources[ticket.file];
        let report = |kind, status, backoff| Report {
            kind,
            status,
            file: diagnostics::file_label(&source.name),
            chunk: ticket.length() as usize,
            offset: ticket.span.0,
            elapsed,
            backoff,
            recovery: None,
        };
        let failure = match sent {
            Ok(reply) if reply["received"].as_u64() == Some(ticket.span.1) => {
                self.arbiter.sent(ticket.length(), elapsed);
                lane.with(|lane| lane.stored(&ticket));
                self.note_stored(index, lane);
                let segment = &self.checkpoint.summaries[index].segment;
                self.progress("uploading", &format!("{segment} / {}", source.name));
                return Ok(None);
            }
            Ok(_) => {
                self.diagnose(&report("offset_mismatch", None, None));
                return Err(INVALID);
            }
            Err(failure) => failure,
        };
        let kind = diagnostics::kind(failure);
        let status = match failure.cause {
            Cause::Http(status) => Some(status),
            _ => None,
        };
        match verdict(failure) {
            Verdict::Again(trouble) => {
                if trouble == Trouble::TimedOut {
                    self.arbiter.timed_out(ticket.length(), elapsed);
                } else if failure.connection() {
                    self.arbiter.connection_failed();
                }
                let now = Instant::now();
                let delay = lane.with(|lane| lane.failed(&ticket, trouble, kind, now));
                self.diagnose(&report(kind, status, delay.ok()));
                match delay {
                    Ok(_) => Ok(None),
                    Err(Exhausted::Attempts) => Err(failure.fault),
                    Err(Exhausted::BusyTime) => Err(Failure::BUSY.fault),
                }
            }
            Verdict::Halt(halt) => {
                lane.with(|lane| lane.release(&ticket));
                self.diagnose(&report(kind, status, None));
                let fault = match halt {
                    Halt::Full if !failure.fault.tight() => Fault("insufficient_disk_space"),
                    _ => failure.fault,
                };
                Ok(Some((halt, fault)))
            }
            Verdict::Stop(fault) => {
                self.diagnose(&report(kind, status, None));
                Err(fault)
            }
        }
    }

    fn recovering<'a>(&'a self, lane: &Entry<'_>, guard: &mut Option<RecoveryGuard<'a>>) {
        match lane.read(Lane::worst) {
            Some((attempts, kind, delay)) => guard
                .get_or_insert_with(|| RecoveryGuard::enter(&self.diagnostics))
                .update(attempts, kind, delay),
            None => *guard = None,
        }
    }

    /// Publishes the stored bytes. More than ever before counts as progress
    /// and renews the batch's resyncs.
    fn note_stored(&self, index: usize, lane: &Entry<'_>) {
        let received = lane.read(Lane::received);
        let total = received.iter().sum();
        self.checkpoint.batch(index).received = received;
        let mut recovery = self.recovery(index);
        if total > recovery.stored {
            recovery.stored = total;
            recovery.resyncs = 0;
        }
    }

    async fn resync(&self, index: usize, fault: Fault) -> Result<()> {
        let done = {
            let mut recovery = self.recovery(index);
            if recovery.resyncs >= RESYNCS {
                return Err(fault);
            }
            recovery.resyncs += 1;
            recovery.resyncs - 1
        };
        if done > 0 {
            self.pause(super::lanes::jitter(super::backoff_delay(done - 1)), true)
                .await?;
        }
        Ok(())
    }

    /// Gives up the session and lets the batch begin again under a new ID.
    fn restart(&self, index: usize, fault: Fault) -> Result<()> {
        let mut recovery = self.recovery(index);
        if std::mem::replace(&mut recovery.restarted, true) {
            return Err(fault);
        }
        recovery.resyncs = 0;
        recovery.stored = 0;
        let mut batch = self.checkpoint.batch(index);
        batch.session = None;
        batch.received.clear();
        batch.digests.clear();
        batch.renew = true;
        Ok(())
    }

    /// Finds out where the batch stands once all of its PUTs are back.
    async fn recover(
        &self,
        index: usize,
        plan: &Plan,
        session: &mut Session,
        (mut halt, mut fault): (Halt, Fault),
    ) -> Result<Next> {
        if matches!(halt, Halt::Resync | Halt::Reopen) {
            self.resync(index, fault).await?;
        }
        loop {
            let reply = match halt {
                Halt::Full => {
                    if let Ok(Some(receipt)) = self.discard(session, true).await {
                        return Ok(Next::Sent(Sent::Receipt(receipt)));
                    }
                    let mut batch = self.checkpoint.batch(index);
                    batch.session = None;
                    batch.received.clear();
                    return Err(fault);
                }
                Halt::Restart => {
                    self.restart(index, fault)?;
                    return Ok(Next::Sent(Sent::Again));
                }
                Halt::Resync => self.status(session).await,
                Halt::Reopen => self.admit(index, plan, false).await,
            };
            let reply = match (halt, reply) {
                (_, Ok(reply)) => reply,
                (Halt::Resync, Err(error)) => {
                    halt = match error.0 {
                        "invalid_upload_token" | "session_not_found" => Halt::Reopen,
                        "session_expired" => Halt::Restart,
                        _ => return Err(error),
                    };
                    fault = error;
                    continue;
                }
                (_, Err(error)) => return Err(error),
            };
            if reply["state"] == "completed" {
                validate_result(&reply["result"])?;
                return Ok(Next::Sent(Sent::Receipt(reply["result"].clone())));
            }
            if halt == Halt::Resync {
                return Ok(Next::Resume(None, ranges(&reply, &plan.payload)?));
            }
            *session = Session::parse(reply.clone())?;
            self.checkpoint.batch(index).session = Some(session.clone());
            return Ok(match terms(&reply)? {
                Some(terms) if !plan.streaming || reply["checksum_mode"] == STREAM => {
                    Next::Resume(Some(terms), ranges(&reply, &plan.payload)?)
                }
                // Another server version answers: negotiate from the start.
                _ => Next::Sent(Sent::Again),
            });
        }
    }

    /// Registers a parallel session. Returns the result, or `None` to begin
    /// the batch again and send what is missing.
    pub(super) async fn register_parallel(
        &self,
        index: usize,
        session: &Session,
        body: &Option<Vec<u8>>,
    ) -> Result<Option<Value>> {
        let stale = self.checkpoint.summaries[index].stale;
        let mut retry = Retry::default();
        loop {
            self.wait_turn(&retry, true).await?;
            self.check_io(stale)?;
            let Some(deadline) = retry.deadline(FINISH_DEADLINE, self.busy_limit) else {
                return self
                    .probe(session)
                    .await
                    .map(Some)
                    .ok_or(Failure::BUSY.fault);
            };
            let failure = match self.finish(session, body, deadline).await {
                Ok(result) => {
                    validate_result(&result)?;
                    return Ok(Some(result));
                }
                Err(failure) => failure,
            };
            let failure = if failure.unanswered() {
                // The session may be registered by now.
                let Some(deadline) = retry.deadline(CONTROL_DEADLINE, self.busy_limit) else {
                    continue;
                };
                let asked = session
                    .request_traced(
                        &self.http,
                        &self.credentials.url,
                        Method::GET,
                        "",
                        None,
                        deadline,
                    )
                    .await;
                match asked {
                    Ok(reply) if reply["state"] == "completed" => {
                        validate_result(&reply["result"])?;
                        return Ok(Some(reply["result"].clone()));
                    }
                    Err(asked) if asked.busy() || !asked.retriable() => asked,
                    _ => failure,
                }
            } else {
                failure
            };
            match (failure.fault.0, failure.cause) {
                ("invalid_upload_token" | "incomplete_upload" | "session_not_found", _) => {
                    self.resync(index, failure.fault).await?;
                    return Ok(None);
                }
                ("checksum_mismatch", Cause::Http(422)) => {
                    return self.mismatched(index, session, failure.fault).await;
                }
                ("session_expired", _) => {
                    self.restart(index, failure.fault)?;
                    return Ok(None);
                }
                _ => {}
            }
            if let Err(failure) = retry.failed(failure, Instant::now(), self.busy_limit) {
                if failure.busy() {
                    return self.probe(session).await.map(Some).ok_or(failure.fault);
                }
                return Err(failure.fault);
            }
        }
    }

    /// After a 422. The refused session is gone, unless the hashes
    /// contradicted the manifest: then it is still there and has to go.
    async fn mismatched(
        &self,
        index: usize,
        session: &Session,
        fault: Fault,
    ) -> Result<Option<Value>> {
        let mut session = session.clone();
        loop {
            let asked = match self.status(&session).await {
                Ok(reply) if reply["state"] == "completed" => {
                    validate_result(&reply["result"])?;
                    return Ok(Some(reply["result"].clone()));
                }
                Ok(_) => self.discard(&session, true).await,
                Err(error) => Err(error),
            };
            match asked {
                Ok(Some(receipt)) => return Ok(Some(receipt)),
                Ok(None) | Err(Fault("session_not_found" | "session_expired")) => break,
                Err(error @ Fault("invalid_upload_token")) => {
                    // Only a new token can tell what became of the session.
                    self.resync(index, error).await?;
                    let plan = self.checkpoint.batch(index).plan.clone().ok_or(INVALID)?;
                    let reply = self.admit(index, &plan, false).await?;
                    if reply["state"] == "completed" {
                        validate_result(&reply["result"])?;
                        return Ok(Some(reply["result"].clone()));
                    }
                    session = Session::parse(reply)?;
                    self.checkpoint.batch(index).session = Some(session.clone());
                }
                Err(error) => return Err(error),
            }
        }
        self.restart(index, fault)?;
        Ok(None)
    }

    pub(super) async fn status(&self, session: &Session) -> Result<Value> {
        let ask = |deadline| {
            let url = &self.credentials.url;
            session.request_traced(&self.http, url, Method::GET, "", None, deadline)
        };
        Ok(self
            .control(true, CONTROL_DEADLINE, Retry::default(), ask)
            .await?)
    }

    /// The result of a session that is registered already, asked once.
    pub(super) async fn probe(&self, session: &Session) -> Option<Value> {
        let reply = session
            .request(&self.http, &self.credentials.url, Method::GET, "", None)
            .await
            .ok()?;
        validate_result(&reply["result"]).ok()?;
        (reply["state"] == "completed").then(|| reply["result"].clone())
    }

    /// Deletes a session whose PUTs have all ended. Returns the result when
    /// the server has registered it in the meantime.
    pub(super) async fn discard(
        &self,
        session: &Session,
        cancelable: bool,
    ) -> Result<Option<Value>> {
        let delete = |deadline| {
            let url = &self.credentials.url;
            session.request_traced(&self.http, url, Method::DELETE, "", None, deadline)
        };
        let reply = self
            .control(cancelable, CONTROL_DEADLINE, Retry::default(), delete)
            .await;
        match reply.map_err(Fault::from) {
            Ok(reply) if reply["state"] == "completed" => {
                validate_result(&reply["result"])?;
                Ok(Some(reply["result"].clone()))
            }
            Ok(_) | Err(Fault("session_not_found" | "session_expired")) => Ok(None),
            Err(error @ Fault("upload_busy")) => self.probe(session).await.map(Some).ok_or(error),
            Err(error) => Err(error),
        }
    }

    pub(super) async fn pause(&self, delay: Duration, cancelable: bool) -> Result<()> {
        let end = Instant::now() + delay;
        loop {
            if cancelable && self.job.canceled() {
                return Err(CANCELED);
            }
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(());
            }
            tokio::time::sleep(left.min(Duration::from_millis(250))).await;
        }
    }
}

pub(super) fn unchanged(file: &File, expected: Option<Fingerprint>) -> Result<()> {
    match expected {
        Some(expected) if super::source::fingerprint(file)? != expected => Err(CHANGED),
        _ => Ok(()),
    }
}
