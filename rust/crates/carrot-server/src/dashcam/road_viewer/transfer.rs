use super::{
    client::{
        self, Cause, Credentials, Failure, Fault, Result, Session, CANCELED, CONTROL_DEADLINE,
        INVALID, LOCAL_FILE, MAX_CHUNK, STREAM,
    },
    diagnostics::{self, Diagnostics, Outcome, RecoveryGuard, Report},
    ledger::Store,
    salvage::{Staged, Staging},
    source::{self, Fingerprint, Options, Summary, CHANGED, INCOMPLETE},
    ReadState,
};
use futures_util::{stream, StreamExt, TryStreamExt};
use openpilot_dashcam_upload::{manager::LocalJob, state::Progress, worker::clock};
use reqwest::{Client, Method};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    collections::VecDeque,
    fs::File,
    future::Future,
    ops::Range,
    os::unix::fs::FileExt,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};
use tokio::{
    sync::{oneshot, watch, OwnedSemaphorePermit, Semaphore},
    task::JoinHandle,
};

mod lanes;
mod parallel;

// Batches prepared at a time, and files sent at a time in sequential sessions.
pub(super) const PARALLEL: usize = 3;
/// All payloads in flight, in sequential and parallel sessions together.
const PAYLOAD_MEMORY: usize = 24 * 1024 * 1024;
/// Request deadline of a PUT in a sequential session.
const PUT_DEADLINE: Duration = Duration::from_secs(120);
const FINISH_DEADLINE: Duration = Duration::from_secs(180);
/// While driving, all batches together hash one block in this time.
const DRIVING_BLOCK_TIME: Duration = Duration::from_millis(250);
const INITIAL_CHUNK: usize = 1024 * 1024;
const CHUNK_TARGET: Duration = Duration::from_secs(4);
const FIRST_SAMPLE_WAIT: Duration = Duration::from_millis(
    CHUNK_TARGET.as_millis() as u64 * INITIAL_CHUNK as u64 / MAX_CHUNK as u64,
);
const RETRIES: usize = 7;
// PUT deadline (120 s) halved: a new file's first chunk should finish in
// this time at the last full-chunk rate even if the link slows further.
const TIMEOUT_SAFE: Duration = Duration::from_secs(60);
// Refresh speed and retry state while PUTs are in flight, so a stalled link
// shows a falling window speed instead of the last completed chunk's.
const PROGRESS_TICK: Duration = Duration::from_secs(1);

#[derive(Clone)]
struct Plan {
    batch_id: String,
    sources: Vec<Fingerprint>,
    payload: Summary,
    hashes: Vec<Option<String>>,
    streaming: bool,
}

impl Plan {
    fn manifest(&self) -> Value {
        let summary = &self.payload;
        let files: Vec<_> = summary
            .files
            .iter()
            .zip(&self.hashes)
            .map(|(file, hash)| json!({"kind":file.name,"size":file.size,"sha256":hash}))
            .collect();
        json!({"batch_id":self.batch_id,"segments":[{"route":summary.route,"segment":summary.segment_index,"files":files}]})
    }
}

#[derive(Clone, Default)]
struct Batch {
    plan: Option<Plan>,
    session: Option<Session>,
    received: Vec<u64>,
    complete: bool,
    skipped: Option<Fault>,
    digests: Vec<String>,
    unconfirmed_files: usize,
    /// The next begin needs a new batch ID.
    renew: bool,
}

pub struct Checkpoint {
    pub device_id: String,
    pub url: String,
    pub options: Options,
    pub only_unuploaded: bool,
    pub summaries: Vec<Summary>,
    batches: Vec<Mutex<Batch>>,
    legacy_checksum: AtomicBool,
}

impl Checkpoint {
    pub fn new(
        credentials: &Credentials,
        options: Options,
        summaries: Vec<Summary>,
        only_unuploaded: bool,
    ) -> Self {
        let batches = (0..summaries.len())
            .map(|_| Mutex::new(Batch::default()))
            .collect();
        Self {
            device_id: credentials.device_id.clone(),
            url: credentials.url.clone(),
            options,
            only_unuploaded,
            summaries,
            batches,
            legacy_checksum: AtomicBool::new(false),
        }
    }

    fn batch(&self, index: usize) -> std::sync::MutexGuard<'_, Batch> {
        self.batches[index]
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub fn complete(&self, index: usize) -> bool {
        let batch = self.batch(index);
        batch.complete || batch.skipped.is_some()
    }

    pub fn resume(&self, refreshed: Vec<Summary>) -> Self {
        let mut summaries = Vec::with_capacity(refreshed.len());
        let mut batches = Vec::with_capacity(refreshed.len());
        for (index, summary) in refreshed.into_iter().enumerate() {
            let batch = self.batch(index).clone();
            summaries.push(
                if batch.complete || batch.skipped.is_some() || batch.plan.is_some() {
                    self.summaries[index].clone()
                } else {
                    summary
                },
            );
            batches.push(Mutex::new(batch));
        }
        Self {
            device_id: self.device_id.clone(),
            url: self.url.clone(),
            options: self.options,
            only_unuploaded: self.only_unuploaded,
            summaries,
            batches,
            legacy_checksum: AtomicBool::new(self.legacy_checksum.load(Ordering::Relaxed)),
        }
    }

    pub fn reset_expired(&self) {
        for index in 0..self.summaries.len() {
            let mut batch = self.batch(index);
            if !batch.complete {
                if let Some(plan) = batch.plan.as_mut() {
                    plan.batch_id = client::nonce();
                }
                batch.received.clear();
                batch.session = None;
            }
        }
    }

    pub fn unconfirmed_files(&self) -> usize {
        (0..self.summaries.len())
            .map(|index| self.batch(index).unconfirmed_files)
            .sum()
    }

    pub fn results(&self) -> (Vec<Value>, usize, u64) {
        let mut uploaded = 0;
        let mut bytes = 0;
        let results = self.summaries.iter().enumerate().map(|(index, summary)| {
            let batch = self.batch(index);
            let summary = batch.plan.as_ref().map_or(summary, |plan| &plan.payload);
            let received = if batch.complete { summary.total_size } else { batch.received.iter().sum() };
            bytes += received;
            uploaded += usize::from(batch.complete);
            json!({
                "segment":summary.segment,"route":summary.route,"segmentIndex":summary.segment_index,
                "files":summary.files,"totalSize":summary.total_size,"totalSizeLabel":summary.total_size_label,
                "ok":batch.complete,"transferred":received == summary.total_size,
                "error":batch.skipped.map(|fault| fault.0),
            })
        }).collect();
        (results, uploaded, bytes)
    }
}

#[derive(Default)]
struct Meter {
    samples: VecDeque<(Instant, u64)>,
    origin: Option<(Instant, u64)>,
}

impl Meter {
    fn observe(&mut self, now: Instant, bytes: u64) -> (Option<u64>, Option<u64>) {
        if self.samples.back().is_none_or(|(_, value)| bytes < *value) {
            self.samples.clear();
            self.origin = Some((now, bytes));
        }
        if self.samples.back().is_none_or(|(time, previous)| {
            *previous != bytes || now.duration_since(*time).as_secs() >= 1
        }) {
            self.samples.push_back((now, bytes));
        }
        while self.samples.len() > 2 && now.duration_since(self.samples[1].0).as_secs() >= 30 {
            self.samples.pop_front();
        }
        let rate = |(time, start), threshold| {
            let elapsed = now.duration_since(time).as_secs_f64();
            (elapsed >= threshold).then(|| ((bytes - start) as f64 / elapsed).round() as u64)
        };
        (
            self.samples.front().and_then(|&sample| rate(sample, 3.0)),
            self.origin.and_then(|sample| rate(sample, 10.0)),
        )
    }
}

pub struct Run {
    pub checkpoint: Arc<Checkpoint>,
    pub job: Arc<LocalJob>,
    root: PathBuf,
    http: Client,
    credentials: Credentials,
    ledger: Arc<Store>,
    staging: Arc<Staging>,
    read_state: ReadState,
    slots: Semaphore,
    memory: Arc<Semaphore>,
    /// Held for each block that is hashed while driving.
    driving_hash: Semaphore,
    pub(super) busy_limit: Duration,
    #[cfg(test)]
    pub(super) gauges: Arc<Gauges>,
    arbiter: lanes::Arbiter,
    recoveries: Vec<Mutex<parallel::Recovery>>,
    chunk_sizing: Mutex<ChunkSizing>,
    first_sample: watch::Sender<bool>,
    meter: Mutex<Meter>,
    diagnostics: Mutex<Diagnostics>,
    host: String,
}

impl Run {
    pub fn new(
        checkpoint: Arc<Checkpoint>,
        job: LocalJob,
        root: PathBuf,
        http: Client,
        credentials: Credentials,
        ledger: Arc<Store>,
        staging: Arc<Staging>,
        read_state: ReadState,
    ) -> Self {
        Self {
            recoveries: checkpoint
                .summaries
                .iter()
                .map(|_| Mutex::default())
                .collect(),
            checkpoint,
            job: Arc::new(job),
            root,
            http,
            host: diagnostics::host_label(&credentials.url),
            credentials,
            ledger,
            staging,
            read_state,
            slots: Semaphore::new(PARALLEL),
            memory: Arc::new(Semaphore::new(PAYLOAD_MEMORY)),
            driving_hash: Semaphore::new(1),
            busy_limit: lanes::BUSY_LIMIT,
            #[cfg(test)]
            gauges: Arc::default(),
            arbiter: lanes::Arbiter::default(),
            chunk_sizing: Mutex::default(),
            first_sample: watch::channel(false).0,
            meter: Mutex::default(),
            diagnostics: Mutex::default(),
        }
    }

    fn ensure_active(&self) -> Result<()> {
        if self.job.canceled() {
            Err(CANCELED)
        } else {
            Ok(())
        }
    }

    fn can_salvage(&self) -> bool {
        super::offroad(&(self.read_state)())
    }

    fn check_io(&self, stale: bool) -> Result<()> {
        self.ensure_active()?;
        if !stale || self.can_salvage() {
            Ok(())
        } else {
            Err(INCOMPLETE)
        }
    }

    async fn while_offroad<T>(
        &self,
        index: usize,
        work: impl Future<Output = Result<T>>,
    ) -> Result<T> {
        if !self.checkpoint.summaries[index].stale {
            return work.await;
        }
        tokio::pin!(work);
        loop {
            self.check_io(true)?;
            tokio::select! {
                result = &mut work => {
                    self.check_io(true)?;
                    return result;
                }
                () = tokio::time::sleep(Duration::from_millis(100)) => {}
            }
        }
    }

    fn open_original(
        &self,
        summary: &Summary,
        file: &openpilot_dashcam_upload::catalog::SourceFile,
        expected: Option<Fingerprint>,
    ) -> Result<(std::fs::File, Fingerprint)> {
        source::open(&self.root, summary, file, expected, || self.can_salvage())
    }

    async fn prepare_stale(&self, index: usize, previous: Option<&Plan>) -> Result<Option<Staged>> {
        let summary = &self.checkpoint.summaries[index];
        if !summary.stale {
            return Ok(None);
        }
        let item = summary
            .files
            .iter()
            .position(|item| item.name == "rlog.zst")
            .ok_or(INVALID)?;
        let permit = self.staging.reserve().await?;
        self.check_io(true)?;
        let (source, original) = self.open_original(
            summary,
            &summary.files[item],
            previous.map(|plan| plan.sources[item]),
        )?;
        let staging = Arc::clone(&self.staging);
        let read_state = Arc::clone(&self.read_state);
        let job = self.job.clone();
        // A dropped async transfer signals its blocking decoder to stop.
        let (stopped, live) = oneshot::channel::<()>();
        let result = tokio::task::spawn_blocking(move || {
            staging.recover(source, original, permit, || {
                if stopped.is_closed() || job.canceled() {
                    Err(CANCELED)
                } else if !super::offroad(&read_state()) {
                    Err(INCOMPLETE)
                } else {
                    Ok(())
                }
            })
        })
        .await
        .map_err(|_| LOCAL_FILE)??;
        drop(live);
        self.open_original(summary, &summary.files[item], Some(original))?;
        if let Some(plan) = previous {
            if plan.payload.files[item].size != result.size {
                return Err(CHANGED);
            }
        }
        Ok(Some(result))
    }

    fn progress(&self, phase: &str, message: &str) {
        self.report(Some(phase), Some(message));
    }

    /// Refreshes speed, ETA inputs and retry state without changing the
    /// phase or message.
    fn tick(&self) {
        self.report(None, None);
    }

    fn report(&self, phase: Option<&str>, message: Option<&str>) {
        let upload_retry = self.diagnostics().upload_retry();
        let mut meter = self
            .meter
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut done = 0;
        let mut bytes = 0;
        let mut total = 0;
        for (index, summary) in self.checkpoint.summaries.iter().enumerate() {
            let batch = self.checkpoint.batch(index);
            if batch.skipped.is_some() {
                done += 1;
                continue;
            }
            let summary = batch.plan.as_ref().map_or(summary, |plan| &plan.payload);
            bytes += if batch.complete {
                summary.total_size
            } else {
                batch.received.iter().sum()
            };
            done += i64::from(batch.complete);
            total += summary.total_size;
        }
        let now = Instant::now();
        let (window, average) = meter.observe(now, bytes);
        let burst = meter.origin.map_or(0, |(since, start)| {
            ((bytes - start) as f64 / now.duration_since(since).as_secs_f64().max(0.01)) as u64
        });
        self.job.update(|job| {
            if job.cancel_requested {
                return;
            }
            let burst = if phase.unwrap_or(&job.phase) == "uploading" {
                burst
            } else {
                0
            };
            if job.window_bytes_per_second != window
                || job.average_bytes_per_second != average
                || job.upload_retry != upload_retry
            {
                job.revision += 1;
            }
            job.window_bytes_per_second = window;
            job.average_bytes_per_second = average;
            job.upload_retry = upload_retry;
            let limit = self.checkpoint.summaries.len();
            let _ = job.update(
                Progress {
                    message: message.map(Into::into),
                    phase: phase.map(Into::into),
                    current: Some(done),
                    bytes_current: Some(bytes as i64),
                    bytes_total: Some(total as i64),
                    bytes_per_second: Some(window.unwrap_or(burst) as i64),
                    percent: Some(
                        97.0 * bytes as f64 / total.max(1) as f64
                            + 2.0 * done as f64 / limit as f64,
                    ),
                    ..Progress::default()
                },
                clock(),
            );
        });
    }

    fn recovery(&self, index: usize) -> std::sync::MutexGuard<'_, parallel::Recovery> {
        self.recoveries[index]
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Reads one payload into the buffer it is sent from. Its share of the
    /// memory is given back when the last user of the bytes is done.
    async fn read(
        &self,
        file: &Arc<File>,
        expected: Option<Fingerprint>,
        offset: u64,
        length: usize,
    ) -> Result<Payload> {
        let permits = u32::try_from(length).map_err(|_| INVALID)?;
        let permit = Arc::clone(&self.memory)
            .acquire_many_owned(permits)
            .await
            .map_err(|_| CANCELED)?;
        let mut payload = Payload {
            bytes: vec![0; length],
            #[cfg(test)]
            _held: Gauges::hold(&self.gauges, |gauges| &gauges.payload, length),
            _permit: permit,
        };
        let file = Arc::clone(file);
        tokio::task::spawn_blocking(move || {
            file.read_exact_at(&mut payload.bytes, offset)
                .map_err(|_| CHANGED)?;
            parallel::unchanged(&file, expected)?;
            Ok(payload)
        })
        .await
        .map_err(|_| LOCAL_FILE)?
    }

    /// Whether the car may be driving, for this run's limits too.
    fn driving(&self) -> bool {
        let driving = !self.can_salvage();
        self.arbiter.set_onroad(driving);
        driving
    }

    async fn wait_turn(&self, retry: &Retry, cancelable: bool) -> Result<()> {
        let due = retry.due.unwrap_or_else(Instant::now);
        self.pause(due.saturating_duration_since(Instant::now()), cancelable)
            .await
    }

    /// Repeats a request other than a PUT. The request gets its deadline, cut
    /// to what is left of the time for `upload_busy`.
    async fn control<F: Future<Output = std::result::Result<Value, Failure>>>(
        &self,
        cancelable: bool,
        deadline: Duration,
        mut retry: Retry,
        operation: impl Fn(Duration) -> F,
    ) -> std::result::Result<Value, Failure> {
        loop {
            self.wait_turn(&retry, cancelable).await?;
            let Some(deadline) = retry.deadline(deadline, self.busy_limit) else {
                return Err(Failure::BUSY);
            };
            match operation(deadline).await {
                Ok(reply) => return Ok(reply),
                Err(failure) => retry.failed(failure, Instant::now(), self.busy_limit)?,
            }
        }
    }

    async fn finish(
        &self,
        session: &Session,
        body: &Option<Vec<u8>>,
        deadline: Duration,
    ) -> std::result::Result<Value, Failure> {
        let url = &self.credentials.url;
        let body = body.clone();
        session
            .request_traced(&self.http, url, Method::POST, "/finish", body, deadline)
            .await
    }

    async fn prepare(
        &self,
        index: usize,
        streaming: bool,
        previous: Option<&Plan>,
        staged: Option<&Staged>,
    ) -> Result<Plan> {
        let summary = &self.checkpoint.summaries[index];
        let mut payload = summary.clone();
        let mut sources = Vec::with_capacity(summary.files.len());
        let mut hashes = Vec::with_capacity(summary.files.len());
        for (file_index, item) in summary.files.iter().enumerate() {
            self.ensure_active()?;
            let expected = previous.map(|plan| plan.sources[file_index]);
            let (mut source, original) = self.open_original(summary, item, expected)?;
            if let Some(staged) = staged.filter(|_| item.name == "rlog.zst") {
                if staged.original != original {
                    return Err(CHANGED);
                }
                source = staged.reopen()?;
                payload.files[file_index].size = staged.size;
                payload.files[file_index].size_label =
                    openpilot_dashcam_upload::catalog::size_label(staged.size);
            }
            sources.push(original);
            let hash = if streaming {
                None
            } else {
                let size = payload.files[file_index].size;
                let digest = self
                    .hash_range(&Arc::new(source), 0..size, Sha256::new(), summary.stale)
                    .await?;
                self.open_original(summary, item, Some(original))?;
                Some(hex::encode(digest.finalize()))
            };
            hashes.push(hash);
        }
        payload.refresh_size();
        Ok(Plan {
            payload,
            batch_id: client::nonce(),
            sources,
            hashes,
            streaming,
        })
    }

    /// Adds a part of a file to `digest`. While driving, the batches take
    /// turns and rest after each block, also for bytes sent long ago.
    async fn hash_range(
        &self,
        file: &Arc<File>,
        range: Range<u64>,
        mut digest: Sha256,
        stale: bool,
    ) -> Result<Sha256> {
        let mut offset = range.start;
        while offset < range.end {
            self.check_io(stale)?;
            let turn = if self.driving() {
                Some(self.driving_hash.acquire().await.map_err(|_| CANCELED)?)
            } else {
                None
            };
            let length = (range.end - offset).min(source::BLOCK as u64) as usize;
            #[cfg(test)]
            let _held = Gauges::hold(&self.gauges, |gauges| &gauges.hashing, length);
            let file = Arc::clone(file);
            digest = tokio::task::spawn_blocking(move || {
                let mut block = vec![0; length];
                file.read_exact_at(&mut block, offset)
                    .map_err(|_| CHANGED)?;
                digest.update(&block);
                Ok::<_, Fault>(digest)
            })
            .await
            .map_err(|_| LOCAL_FILE)??;
            offset += length as u64;
            self.job.update(|job| job.touch(clock()));
            if turn.is_some() {
                tokio::time::sleep(DRIVING_BLOCK_TIME).await;
            }
        }
        Ok(digest)
    }

    async fn admit(&self, index: usize, plan: &Plan, ahead: bool) -> Result<Value> {
        self.ensure_active()?;
        let summary = &self.checkpoint.summaries[index];
        for (item, identity) in summary.files.iter().zip(&plan.sources) {
            self.open_original(summary, item, Some(*identity))?;
        }
        let manifest = plan.manifest();
        let manifest = &manifest;
        let begin = |deadline| async move {
            self.check_io(summary.stale)?;
            let (http, credentials) = (&self.http, &self.credentials);
            client::begin(http, credentials, manifest, plan.streaming, deadline).await
        };
        if ahead {
            // Anything that may pass is left to the attempts at its turn, and
            // this one counts as the first of them.
            begin(CONTROL_DEADLINE).await.map_err(|failure| {
                let retry = &mut self.recovery(index).begin;
                match retry.failed(failure, Instant::now(), self.busy_limit) {
                    Ok(()) => Fault("unreachable"),
                    Err(failure) => failure.fault,
                }
            })
        } else {
            let retry = std::mem::take(&mut self.recovery(index).begin);
            if retry.deadline(CONTROL_DEADLINE, self.busy_limit).is_none() {
                // The time ran out while other batches had their turn. Like
                // the GET after a `finish`, one request asks how it ended.
                return Ok(begin(CONTROL_DEADLINE).await?);
            }
            Ok(self.control(true, CONTROL_DEADLINE, retry, begin).await?)
        }
    }

    async fn send_batch(
        &self,
        index: usize,
        ahead: bool,
        after: Option<watch::Receiver<bool>>,
        admitted: watch::Sender<bool>,
    ) -> Result<Sent> {
        let mut after = after;
        loop {
            let work = self.send_batch_inner(index, ahead, after.take(), &admitted);
            match self.while_offroad(index, work).await? {
                Sent::Again => {}
                sent => return Ok(sent),
            }
        }
    }

    async fn send_batch_inner(
        &self,
        index: usize,
        ahead: bool,
        after: Option<watch::Receiver<bool>>,
        admitted: &watch::Sender<bool>,
    ) -> Result<Sent> {
        let summary = &self.checkpoint.summaries[index];
        // Admission is ordered, so queued segments observe the preceding
        // negotiation before choosing whether to read the files for SHA-256.
        if let Some(mut after) = after {
            after.wait_for(|ready| *ready).await.map_err(|_| CANCELED)?;
        }
        self.ensure_active()?;
        let (previous, renew) = {
            let batch = self.checkpoint.batch(index);
            (batch.plan.clone(), batch.renew)
        };
        let streaming = !self.checkpoint.legacy_checksum.load(Ordering::Relaxed);
        let staged = match self.prepare_stale(index, previous.as_ref()).await {
            Err(Fault("unreadable_log")) => {
                admitted.send_replace(true);
                return Ok(Sent::Skipped(Fault("unreadable_log")));
            }
            other => other?,
        };
        let mut plan = match previous {
            Some(plan) if renew => {
                let plan = self
                    .prepare(index, plan.streaming, Some(&plan), staged.as_ref())
                    .await?;
                let mut batch = self.checkpoint.batch(index);
                batch.plan = Some(plan.clone());
                batch.renew = false;
                plan
            }
            Some(plan) => plan,
            None => {
                if !ahead {
                    self.progress("preparing", &summary.segment);
                }
                let plan = self
                    .prepare(index, streaming, None, staged.as_ref())
                    .await?;
                self.checkpoint.batch(index).plan = Some(plan.clone());
                plan
            }
        };
        let mut reply =
            if plan.streaming && !streaming && self.checkpoint.batch(index).session.is_none() {
                // A queued streaming plan can survive an interrupted fallback.
                self.fallback(index, &mut plan, None, ahead, staged.as_ref())
                    .await
            } else {
                self.admit(index, &plan, ahead).await
            };
        if plan.streaming {
            let legacy = match &reply {
                Err(Fault(
                    "invalid_file"
                    | "invalid_batch"
                    | "invalid_checksum_mode"
                    | "unsupported_checksum_mode",
                )) => Some(self.checkpoint.batch(index).session.clone()),
                Ok(reply) if reply["state"] != "completed" && reply["checksum_mode"] != STREAM => {
                    Some(Some(Session::parse(reply.clone())?))
                }
                _ => None,
            };
            if let Some(session) = legacy {
                reply = self
                    .fallback(index, &mut plan, session, ahead, staged.as_ref())
                    .await;
            }
        }
        let reply = match reply {
            Err(error) if ahead && error.tight() => {
                admitted.send_replace(true);
                return Ok(Sent::Deferred);
            }
            other => other?,
        };
        if reply["state"] == "completed" {
            validate_result(&reply["result"])?;
            admitted.send_replace(true);
            return Ok(Sent::Receipt(reply["result"].clone()));
        }
        let session = Session::parse(reply.clone())?;
        self.checkpoint.batch(index).session = Some(session.clone());
        if let Some(terms) = parallel::terms(&reply)? {
            let stored = parallel::ranges(&reply, &plan.payload)?;
            admitted.send_replace(true);
            return self
                .send_parallel(index, &plan, session, terms, stored, staged.as_ref())
                .await;
        }
        let cap = reply["chunk_size"]
            .as_u64()
            .filter(|cap| (1..=MAX_CHUNK as u64).contains(cap))
            .ok_or(INVALID)? as usize;
        self.checkpoint.batch(index).received = offsets(&reply, &plan.payload)?;
        admitted.send_replace(true);
        self.progress("uploading", &summary.segment);
        let files = stream::iter(0..summary.files.len())
            .map(|file| self.send_file(index, file, &plan, &session, cap, staged.as_ref()))
            .buffered(PARALLEL)
            .try_collect::<Vec<_>>();
        let hashes = self.ticking(files).await?;
        self.finish_with(index, &plan, session, hashes, false)
    }

    fn finish_with(
        &self,
        index: usize,
        plan: &Plan,
        session: Session,
        hashes: Vec<String>,
        parallel: bool,
    ) -> Result<Sent> {
        let body = if plan.streaming {
            Some(serde_json::to_vec(&json!({"sha256":hashes})).map_err(|_| INVALID)?)
        } else {
            None
        };
        self.checkpoint.batch(index).digests = hashes;
        Ok(Sent::Finish(session, body, parallel))
    }

    async fn fallback(
        &self,
        index: usize,
        plan: &mut Plan,
        session: Option<Session>,
        ahead: bool,
        staged: Option<&Staged>,
    ) -> Result<Value> {
        self.checkpoint
            .legacy_checksum
            .store(true, Ordering::Relaxed);
        if let Some(session) = session {
            // Don't keep an incompatible session or reuse its offsets with a
            // different manifest. Keep its latest token for cancellation.
            self.checkpoint.batch(index).session = Some(session.clone());
            if let Some(receipt) = self.discard(&session, true).await? {
                return Ok(json!({"state":"completed","result":receipt}));
            }
        }
        {
            let mut batch = self.checkpoint.batch(index);
            batch.session = None;
            batch.received.clear();
            batch.digests.clear();
        }
        *plan = self.prepare(index, false, Some(plan), staged).await?;
        self.checkpoint.batch(index).plan = Some(plan.clone());
        self.admit(index, plan, ahead).await
    }

    async fn ticking<T>(&self, work: impl Future<Output = T>) -> T {
        tokio::pin!(work);
        let mut tick =
            tokio::time::interval_at(tokio::time::Instant::now() + PROGRESS_TICK, PROGRESS_TICK);
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        loop {
            tokio::select! {
                result = &mut work => return result,
                _ = tick.tick() => self.tick(),
            }
        }
    }

    fn diagnostics(&self) -> std::sync::MutexGuard<'_, Diagnostics> {
        self.diagnostics
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    fn diagnose(&self, report: &Report) {
        let line = self.diagnostics().record(report, &self.host);
        if let Some(line) = line {
            self.emit(&line);
        }
    }

    fn emit(&self, line: &str) {
        eprintln!("{line}");
        self.job.update(|job| job.append(Some(line), clock()));
    }

    /// Fixed-key failure totals for the job result.
    pub fn diagnostics_totals(&self) -> Value {
        self.diagnostics().totals()
    }

    fn chunk_sizing(&self) -> std::sync::MutexGuard<'_, ChunkSizing> {
        self.chunk_sizing
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    async fn initial_chunk_size(&self, cap: usize) -> usize {
        let waiting = std::mem::replace(&mut self.chunk_sizing().started, true);
        if waiting {
            // Let the first PUT guide concurrent files. After this deadline
            // a 1 MiB sample would no longer justify starting at 8 MiB.
            let mut sample = self.first_sample.subscribe();
            let _ = tokio::time::timeout(FIRST_SAMPLE_WAIT, sample.wait_for(|ready| *ready)).await;
        }
        self.chunk_sizing().start(cap)
    }

    async fn send_file(
        &self,
        index: usize,
        file_index: usize,
        plan: &Plan,
        session: &Session,
        cap: usize,
        staged: Option<&Staged>,
    ) -> Result<String> {
        let _slot = self.slots.acquire().await.map_err(|_| CANCELED)?;
        self.ensure_active()?;
        let summary = &self.checkpoint.summaries[index];
        let original = &summary.files[file_index];
        let item = &plan.payload.files[file_index];
        let expected = plan.sources[file_index];
        let (mut source, _) = self.open_original(summary, original, Some(expected))?;
        let staged = staged.filter(|_| item.name == "rlog.zst");
        if let Some(staged) = staged {
            source = staged.reopen()?;
        }
        let source = Arc::new(source);
        let mut digest = Sha256::new();
        let mut hashed = 0;
        let offset = self.checkpoint.batch(index).received[file_index];
        let mut send_size = if offset < item.size {
            self.initial_chunk_size(cap).await
        } else {
            cap.min(INITIAL_CHUNK)
        };
        let mut failures = 0;
        let mut recovery: Option<RecoveryGuard<'_>> = None;
        let file_label = diagnostics::file_label(&item.name);
        loop {
            self.check_io(summary.stale)?;
            let offset = self.checkpoint.batch(index).received[file_index];
            if plan.streaming && hashed != offset {
                digest = self
                    .hash_range(&source, 0..offset, Sha256::new(), summary.stale)
                    .await?;
                hashed = offset;
            }
            if offset == item.size {
                break;
            }
            let seat = self.arbiter.sequential(index).await;
            let length = (item.size - offset).min(send_size as u64) as usize;
            // Detects in-place mutation before the chunk is sent. The path is
            // checked again before registration to detect replacement.
            let expected = staged.is_none().then_some(expected);
            let payload = self.read(&source, expected, offset, length).await?;
            let previous_digest = digest.clone();
            if plan.streaming {
                digest.update(&payload.bytes);
                hashed += length as u64;
            }
            let end = offset + length as u64;
            let start = Instant::now();
            self.check_io(summary.stale)?;
            let sent = session
                .put(
                    &self.http,
                    &self.credentials.url,
                    file_index,
                    offset,
                    payload.into(),
                    PUT_DEADLINE,
                )
                .await;
            let elapsed = start.elapsed();
            drop(seat);
            let report = |kind, status, backoff, recovery| Report {
                kind,
                status,
                file: file_label,
                chunk: (end - offset) as usize,
                offset,
                elapsed,
                backoff,
                recovery,
            };
            let received = match sent {
                Ok(reply) if reply["received"].as_u64() == Some(end) => {
                    failures = 0;
                    recovery = None;
                    send_size =
                        self.chunk_sizing()
                            .sent(cap, send_size, (end - offset) as usize, elapsed);
                    self.first_sample
                        .send_if_modified(|ready| !std::mem::replace(ready, true));
                    end
                }
                Ok(_) => {
                    self.diagnose(&report("offset_mismatch", None, None, None));
                    return Err(INVALID);
                }
                // A non-JSON gateway page keeps its `invalid_response` code
                // but is retried here like a transient error, PUT only.
                Err(failure)
                    if (failure.fault.transient() || failure.gateway())
                        && failures + 1 < RETRIES =>
                {
                    let kind = diagnostics::kind(failure);
                    let status = match failure.cause {
                        Cause::Http(status) => Some(status),
                        _ => None,
                    };
                    send_size =
                        self.chunk_sizing()
                            .failed(cap, send_size, failure.cause == Cause::Timeout);
                    self.first_sample
                        .send_if_modified(|ready| !std::mem::replace(ready, true));
                    let delay = backoff_delay(failures);
                    failures += 1;
                    recovery
                        .get_or_insert_with(|| RecoveryGuard::enter(&self.diagnostics))
                        .update(failures, kind, delay);
                    self.tick();
                    tokio::time::sleep(delay).await;
                    let probe = Instant::now();
                    let status_reply = self.status(session).await;
                    let received =
                        match status_reply.and_then(|reply| offsets(&reply, &plan.payload)) {
                            Ok(offsets) => offsets[file_index],
                            Err(error) => {
                                if error != CANCELED {
                                    self.diagnose(&report(
                                        kind,
                                        status,
                                        Some(delay),
                                        Some((Outcome::Unknown, probe.elapsed())),
                                    ));
                                }
                                return Err(error);
                            }
                        };
                    self.diagnose(&report(
                        kind,
                        status,
                        Some(delay),
                        Some((Outcome::classify(received, offset, end), probe.elapsed())),
                    ));
                    if plan.streaming && received == offset {
                        digest = previous_digest;
                        hashed = offset;
                    }
                    received
                }
                Err(failure) => {
                    let status = match failure.cause {
                        Cause::Http(status) => Some(status),
                        _ => None,
                    };
                    self.diagnose(&report(diagnostics::kind(failure), status, None, None));
                    return Err(failure.fault);
                }
            };
            self.checkpoint.batch(index).received[file_index] = received;
            self.progress("uploading", &format!("{} / {}", summary.segment, item.name));
        }
        self.open_original(summary, original, Some(expected))?;
        Ok(plan.hashes[file_index]
            .clone()
            .unwrap_or_else(|| hex::encode(digest.finalize())))
    }

    async fn register(
        &self,
        index: usize,
        session: &Session,
        body: &Option<Vec<u8>>,
        parallel: bool,
    ) -> Result<Option<Value>> {
        let summary = &self.checkpoint.summaries[index];
        let plan = self.checkpoint.batch(index).plan.clone().ok_or(INVALID)?;
        for (item, identity) in summary.files.iter().zip(&plan.sources) {
            self.open_original(summary, item, Some(*identity))?;
        }
        self.progress(
            "notifying",
            &format!("Road Viewer: registering {}", summary.segment),
        );
        if parallel {
            return self.register_parallel(index, session, body).await;
        }
        let finish = |deadline| async move {
            self.check_io(summary.stale)?;
            self.finish(session, body, deadline).await
        };
        let result = match self
            .control(true, FINISH_DEADLINE, Retry::default(), finish)
            .await
        {
            Err(failure) if failure.busy() => self.probe(session).await.ok_or(failure)?,
            result => result?,
        };
        validate_result(&result)?;
        Ok(Some(result))
    }

    async fn completed(&self, index: usize, receipt: Value) {
        let summary = &self.checkpoint.summaries[index];
        let confirmed = {
            let mut batch = self.checkpoint.batch(index);
            let mut confirmed = Vec::new();
            if let Some(plan) = &batch.plan {
                for (file_index, (file, fingerprint)) in
                    summary.files.iter().zip(&plan.sources).enumerate()
                {
                    let digest = batch
                        .digests
                        .get(file_index)
                        .map(String::as_str)
                        .or(plan.hashes[file_index].as_deref());
                    if confirms(&receipt, &file.name, digest) {
                        confirmed.push((file.name.clone(), *fingerprint));
                    }
                }
            }
            batch.unconfirmed_files = summary.files.len() - confirmed.len();
            batch.complete = true;
            batch.session = None;
            confirmed
        };
        let ledger = Arc::clone(&self.ledger);
        let credentials = self.credentials.clone();
        let segment = summary.segment.clone();
        // Persist each confirmed segment before a later batch or cancellation can end the job.
        match tokio::task::spawn_blocking(move || {
            ledger.record(&credentials, &segment, confirmed.into_iter())
        })
        .await
        {
            Ok(Ok(())) => {}
            Ok(Err(error)) => eprintln!("Road Viewer upload ledger write: {}", error.kind()),
            Err(_) => eprintln!("Road Viewer upload ledger task failed"),
        }
        self.job.update(|job| {
            job.append(
                Some(&format!(
                    "Road Viewer: completed {}",
                    self.checkpoint.summaries[index].segment
                )),
                clock(),
            )
        });
        self.progress("notifying", "Road Viewer: segment complete");
    }

    fn start_transfer(
        self: &Arc<Self>,
        index: usize,
        after: Option<watch::Receiver<bool>>,
        ahead: bool,
    ) -> Pending {
        let (admitted, ready) = watch::channel(false);
        let run = Arc::clone(self);
        let task = tokio::spawn(async move { run.send_batch(index, ahead, after, admitted).await });
        Pending { index, ready, task }
    }

    pub async fn transfer(self: &Arc<Self>) -> Result<()> {
        let mut indices =
            (0..self.checkpoint.summaries.len()).filter(|&index| !self.checkpoint.complete(index));
        let mut queue: VecDeque<Pending> = VecDeque::new();
        let mut active = None;
        let outcome = async {
            while !queue.is_empty() || active.is_none() {
                while queue.len() < PARALLEL {
                    let Some(index) = indices.next() else { break };
                    let after = queue.back().map(|job| job.ready.clone());
                    let ahead = after.is_some();
                    queue.push_back(self.start_transfer(index, after, ahead));
                }
                let Some(mut pending) = queue.pop_front() else {
                    break;
                };
                let index = pending.index;
                active = Some(index);
                let mut sent = (&mut pending.task)
                    .await
                    .map_err(|_| Fault("upload_failed"))??;
                if matches!(sent, Sent::Deferred) {
                    let (admitted, _) = watch::channel(false);
                    sent = self.send_batch(index, false, None, admitted).await?;
                }
                loop {
                    self.ensure_active()?;
                    match sent {
                        Sent::Skipped(fault) => self.checkpoint.batch(index).skipped = Some(fault),
                        Sent::Receipt(receipt) => self.completed(index, receipt).await,
                        Sent::Finish(session, body, parallel) => {
                            if let Some(next) = queue.front_mut() {
                                // Like the reference, admit the next session before
                                // registration takes the receiver's storage lock.
                                let _ = next.ready.wait_for(|ready| *ready).await;
                            }
                            let work = self.register(index, &session, &body, parallel);
                            match self.while_offroad(index, work).await? {
                                Some(receipt) => self.completed(index, receipt).await,
                                None => {
                                    let (admitted, _) = watch::channel(false);
                                    sent = self.send_batch(index, false, None, admitted).await?;
                                    continue;
                                }
                            }
                        }
                        Sent::Deferred | Sent::Again => return Err(INVALID),
                    }
                    break;
                }
                self.ensure_active()?;
            }
            Ok(())
        }
        .await;

        for pending in &queue {
            pending.task.abort();
        }
        for mut pending in queue {
            let _ = (&mut pending.task).await;
        }
        // A blocking decoder may be finishing its current read after task abort.
        // Wait for its temporary file to drop before publishing job completion.
        if self
            .checkpoint
            .summaries
            .iter()
            .any(|summary| summary.stale)
        {
            drop(self.staging.reserve().await);
        }
        let summary = self.diagnostics().summary(&self.host);
        if let Some(line) = summary {
            self.emit(&line);
        }
        let canceled = self.job.canceled() || outcome == Err(CANCELED);
        let bad_source = matches!(
            outcome,
            Err(Fault(
                "file_changed" | "segment_incomplete" | "local_file_error"
            ))
        );
        if canceled || bad_source {
            let release = (0..self.checkpoint.summaries.len()).filter_map(|index| {
                if canceled
                    || active == Some(index)
                    || (bad_source && self.checkpoint.summaries[index].stale)
                {
                    let mut batch = self.checkpoint.batch(index);
                    let session = batch.session.take()?;
                    if bad_source {
                        *batch = Batch::default();
                    }
                    return Some((index, session));
                }
                None
            });
            stream::iter(release)
                .for_each_concurrent(PARALLEL, |(index, session)| async move {
                    if let (Ok(Some(receipt)), true) =
                        (self.discard(&session, false).await, canceled)
                    {
                        self.completed(index, receipt).await;
                    }
                })
                .await;
            if bad_source {
                if let Some(index) = active {
                    *self.checkpoint.batch(index) = Batch::default();
                }
            }
        }
        if canceled {
            Err(CANCELED)
        } else {
            outcome
        }
    }
}

struct Pending {
    index: usize,
    ready: watch::Receiver<bool>,
    task: JoinHandle<Result<Sent>>,
}

impl Drop for Pending {
    fn drop(&mut self) {
        if !self.task.is_finished() {
            self.task.abort();
        }
    }
}

enum Sent {
    Deferred,
    Skipped(Fault),
    Receipt(Value),
    /// The body of `finish`, and whether the session is a parallel one.
    Finish(Session, Option<Vec<u8>>, bool),
    /// The batch has to be begun again.
    Again,
}

/// Failed attempts of one request, and since when it met `upload_busy`.
#[derive(Clone, Copy, Default)]
struct Retry {
    failures: usize,
    busy: usize,
    busy_since: Option<Instant>,
    due: Option<Instant>,
}

impl Retry {
    /// The time a request that starts now may take, or `None` when the time
    /// for `upload_busy` is up.
    fn deadline(&self, most: Duration, busy_limit: Duration) -> Option<Duration> {
        let left = self
            .busy_since
            .map_or(most, |since| busy_limit.saturating_sub(since.elapsed()));
        (!left.is_zero()).then(|| most.min(left))
    }

    /// Sets when to try again, or returns the failure that ends it.
    fn failed(
        &mut self,
        failure: Failure,
        now: Instant,
        busy_limit: Duration,
    ) -> std::result::Result<(), Failure> {
        if failure.busy() {
            self.busy_since.get_or_insert(now);
        } else if !failure.retriable() {
            return Err(failure);
        }
        let since = self.busy_since;
        if since.is_some_and(|since| now.duration_since(since) >= busy_limit) {
            return Err(Failure::BUSY);
        }
        let delay = if failure.busy() {
            self.busy += 1;
            lanes::busy_delay(self.busy - 1)
        } else {
            self.failures += 1;
            if self.failures >= RETRIES {
                return Err(failure);
            }
            lanes::jitter(backoff_delay(self.failures - 1))
        };
        let end = since.map(|since| since + busy_limit);
        self.due = Some(end.map_or(now + delay, |end| end.min(now + delay)));
        Ok(())
    }
}

/// What the client holds right now, and its peak and sum.
#[cfg(test)]
#[derive(Default)]
pub(super) struct Gauge {
    pub now: (usize, usize),
    pub peak: (usize, usize),
    pub total: usize,
}

#[cfg(test)]
#[derive(Default)]
pub(super) struct Gauges {
    pub payload: Mutex<Gauge>,
    pub hashing: Mutex<Gauge>,
}

#[cfg(test)]
struct Held(Arc<Gauges>, fn(&Gauges) -> &Mutex<Gauge>, usize);

#[cfg(test)]
impl Gauges {
    fn hold(gauges: &Arc<Self>, which: fn(&Self) -> &Mutex<Gauge>, bytes: usize) -> Held {
        let mut gauge = which(gauges).lock().unwrap();
        gauge.now = (gauge.now.0 + 1, gauge.now.1 + bytes);
        gauge.peak = (gauge.peak.0.max(gauge.now.0), gauge.peak.1.max(gauge.now.1));
        gauge.total += bytes;
        drop(gauge);
        Held(Arc::clone(gauges), which, bytes)
    }
}

#[cfg(test)]
impl Drop for Held {
    fn drop(&mut self) {
        let mut gauge = (self.1)(&self.0).lock().unwrap();
        gauge.now = (gauge.now.0 - 1, gauge.now.1 - self.2);
    }
}

struct Payload {
    // The bytes go before their gauge and permit.
    bytes: Vec<u8>,
    #[cfg(test)]
    _held: Held,
    _permit: OwnedSemaphorePermit,
}

impl AsRef<[u8]> for Payload {
    fn as_ref(&self) -> &[u8] {
        &self.bytes
    }
}

impl From<Payload> for bytes::Bytes {
    fn from(payload: Payload) -> Self {
        Self::from_owner(payload)
    }
}

// Each batch contains one segment. A duplicate matches the rlog hash, but
// 2.4.2 can decline to replace an existing video with a different version.
fn confirms(receipt: &Value, name: &str, digest: Option<&str>) -> bool {
    let rows = |field| receipt[field].as_array().into_iter().flatten();
    rows("logs")
        .chain(rows("updated"))
        .any(|record| digest.is_some_and(|sha| record["content_hashes"][name]["sha256"] == sha))
        || rows("duplicates").any(|record| {
            record["id"].as_str().is_some_and(|id| !id.is_empty())
                && (name == "rlog.zst" || record["video_differs"] == false)
        })
}

fn validate_result(response: &Value) -> Result<()> {
    if ["logs", "updated", "duplicates"]
        .iter()
        .all(|field| response[*field].is_array())
    {
        Ok(())
    } else {
        Err(INVALID)
    }
}

fn offsets(response: &Value, summary: &Summary) -> Result<Vec<u64>> {
    let remote = response["files"]
        .as_array()
        .filter(|files| files.len() == summary.files.len())
        .ok_or(INVALID)?;
    remote
        .iter()
        .zip(&summary.files)
        .enumerate()
        .map(|(index, (actual, local))| {
            let name = format!(
                "{}--{}--{}",
                summary.route, summary.segment_index, local.name
            );
            if actual["name"] != name
                || actual["index"].as_u64() != Some(index as u64)
                || actual["size"].as_u64() != Some(local.size)
            {
                return Err(INVALID);
            }
            actual["received"]
                .as_u64()
                .filter(|received| *received <= local.size)
                .ok_or(INVALID)
        })
        .collect()
}

fn next_chunk_size(cap: usize, length: usize, elapsed: Duration) -> usize {
    let target =
        (length as f64 * CHUNK_TARGET.as_secs_f64() / elapsed.as_secs_f64().max(0.01)) as usize;
    cap.min(source::BLOCK.max(target / 65536 * 65536))
}

struct ChunkSizing {
    started: bool,
    // Fast-link hint for the next file's first chunk. A new file never
    // starts below INITIAL_CHUNK because of it.
    learned: usize,
    // Set only when the link is too slow to send INITIAL_CHUNK within
    // TIMEOUT_SAFE (after a request timeout or a slow full-size chunk).
    timeout_cap: Option<usize>,
}

impl Default for ChunkSizing {
    fn default() -> Self {
        Self {
            started: false,
            learned: INITIAL_CHUNK,
            timeout_cap: None,
        }
    }
}

impl ChunkSizing {
    fn start(&mut self, cap: usize) -> usize {
        cap.min(self.learned.max(INITIAL_CHUNK))
            .min(self.timeout_cap.unwrap_or(usize::MAX))
    }

    fn sent(&mut self, cap: usize, requested: usize, length: usize, elapsed: Duration) -> usize {
        let next = next_chunk_size(cap, length, elapsed);
        // A short tail mostly measures request overhead. Lower the hint for
        // a full chunk or a tail that itself took longer than the 4 s target.
        let full = length == requested || elapsed >= CHUNK_TARGET;
        if full || next > self.learned {
            self.learned = next;
        }
        if full {
            let safe = (length as f64 * TIMEOUT_SAFE.as_secs_f64()
                / elapsed.as_secs_f64().max(0.01)) as usize
                / 65536
                * 65536;
            self.timeout_cap = (safe < INITIAL_CHUNK).then(|| cap.min(source::BLOCK.max(safe)));
        }
        next
    }

    fn failed(&mut self, cap: usize, requested: usize, timed_out: bool) -> usize {
        let next = (requested / 2).max(cap.min(source::BLOCK));
        self.learned = self.learned.min(next);
        // Only a request that outlived its deadline says the chunk was too
        // large for the link; connect, DNS and server errors do not.
        if timed_out {
            self.timeout_cap = Some(self.timeout_cap.map_or(next, |limit| limit.min(next)));
        }
        next
    }
}

fn backoff_delay(attempt: usize) -> Duration {
    Duration::from_millis((500 << attempt).min(30_000))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn closed_admission_channel_cancels_before_preparing_segment() {
        let temp = tempfile::tempdir().unwrap();
        let route = "2026-12-01--10-00-00";
        let segment = format!("{route}--1");
        let credentials: Credentials = serde_json::from_value(json!({
            "url": "https://localhost", "device_id": "1".repeat(32),
            "device_secret": "2".repeat(64)
        }))
        .unwrap();
        let checkpoint = Arc::new(Checkpoint::new(
            &credentials,
            Options::default(),
            vec![Summary {
                segment: segment.clone(),
                route: route.into(),
                segment_index: 1,
                files: Vec::new(),
                total_size: 0,
                total_size_label: String::new(),
                stale: false,
                checked_media: Vec::new(),
            }],
            false,
        ));
        let (_, job) = openpilot_dashcam_upload::manager::Manager::new(PathBuf::new())
            .start_local(&[segment])
            .unwrap();
        let run = Run::new(
            checkpoint,
            job.unwrap(),
            temp.path().to_owned(),
            Client::new(),
            credentials,
            Arc::new(Store::new(temp.path().join("ledger.json"))),
            Arc::new(Staging::new(temp.path().join("staging"))),
            Arc::new(super::super::RuntimeState::default),
        );
        let (predecessor, after) = watch::channel(false);
        let (admitted, ready) = watch::channel(false);
        drop(predecessor);

        assert!(!run.job.canceled());
        assert!(matches!(
            run.send_batch(0, true, Some(after), admitted).await,
            Err(CANCELED)
        ));
        assert!(!*ready.borrow());
        assert!(run.checkpoint.batch(0).plan.is_none());
    }

    #[test]
    fn a_request_gets_no_more_than_the_time_left_for_busy_answers() {
        let limit = lanes::BUSY_LIMIT;
        let ago = |seconds| Instant::now().checked_sub(Duration::from_secs(seconds));
        let mut retry = Retry::default();
        assert_eq!(
            retry.deadline(FINISH_DEADLINE, limit),
            Some(FINISH_DEADLINE)
        );
        retry
            .failed(Failure::BUSY, ago(179).unwrap(), limit)
            .unwrap();
        let left = retry.deadline(FINISH_DEADLINE, limit).unwrap();
        assert!(left <= Duration::from_secs(1), "{left:?}");
        // Another error does not reset the clock, and past its end none counts.
        let lost = Failure::from(Fault("unreachable"));
        retry.failed(lost, ago(1).unwrap(), limit).unwrap();
        let since = retry.busy_since.unwrap();
        assert_eq!(retry.failed(lost, since + limit, limit), Err(Failure::BUSY));
        retry.busy_since = ago(180);
        assert_eq!(retry.deadline(FINISH_DEADLINE, limit), None);
    }

    #[test]
    fn new_file_restarts_at_initial_after_slow_put_or_error() {
        let mut sizing = ChunkSizing::default();
        let retry = sizing.failed(MAX_CHUNK, MAX_CHUNK, false);
        let slow = sizing.sent(MAX_CHUNK, retry, retry, Duration::from_secs(60));

        assert_eq!(slow, source::BLOCK);
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK);
    }

    #[test]
    fn timeout_caps_new_files_until_link_recovers() {
        let mut sizing = ChunkSizing::default();
        assert_eq!(
            sizing.failed(MAX_CHUNK, INITIAL_CHUNK, true),
            INITIAL_CHUNK / 2
        );
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK / 2);
        // 512 KiB in 100 ms is far above the 60 s safety margin.
        sizing.sent(
            MAX_CHUNK,
            INITIAL_CHUNK / 2,
            INITIAL_CHUNK / 2,
            Duration::from_millis(100),
        );
        assert!(sizing.start(MAX_CHUNK) >= INITIAL_CHUNK);
    }

    #[test]
    fn timeout_cap_clears_at_slow_but_safe_slot_rates() {
        let mut sizing = ChunkSizing::default();
        sizing.failed(MAX_CHUNK, INITIAL_CHUNK, true);
        // 20 KiB/s per slot (about 60 KiB/s for three slots): a full 256 KiB
        // chunk takes 12.8 s and 1 MiB fits in about 51 s < 60 s.
        sizing.sent(
            MAX_CHUNK,
            source::BLOCK,
            source::BLOCK,
            Duration::from_millis(12_800),
        );
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK);
        // 8 KiB/s: 1 MiB would need 128 s, so the cap comes back at 448 KiB.
        sizing.sent(
            MAX_CHUNK,
            source::BLOCK,
            source::BLOCK,
            Duration::from_secs(32),
        );
        assert_eq!(sizing.start(MAX_CHUNK), 448 * 1024);
        // A slightly faster full sample raises the cap again.
        sizing.sent(
            MAX_CHUNK,
            source::BLOCK,
            source::BLOCK,
            Duration::from_secs(20),
        );
        assert_eq!(sizing.start(MAX_CHUNK), 768 * 1024);
    }

    #[test]
    fn short_tail_does_not_clear_timeout_cap() {
        let mut sizing = ChunkSizing::default();
        sizing.failed(MAX_CHUNK, INITIAL_CHUNK, true);
        sizing.sent(
            MAX_CHUNK,
            INITIAL_CHUNK / 2,
            64 * 1024,
            Duration::from_millis(100),
        );
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK / 2);
    }

    #[test]
    fn non_timeout_error_does_not_shrink_next_file() {
        let mut sizing = ChunkSizing::default();
        sizing.failed(MAX_CHUNK, MAX_CHUNK, false);
        assert!(sizing.start(MAX_CHUNK) >= INITIAL_CHUNK);
        sizing.failed(MAX_CHUNK, source::BLOCK, false);
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK);
    }

    #[test]
    fn small_server_cap_still_wins() {
        let mut sizing = ChunkSizing::default();
        assert_eq!(sizing.start(INITIAL_CHUNK / 2), INITIAL_CHUNK / 2);
        assert_eq!(sizing.start(1024), 1024);
        sizing.failed(MAX_CHUNK, MAX_CHUNK, true);
        assert_eq!(sizing.start(1024), 1024);
    }

    #[test]
    fn stalled_ticks_drain_the_window_speed() {
        let now = Instant::now();
        let mut meter = Meter::default();
        meter.observe(now, 0);
        meter.observe(now + Duration::from_secs(5), 5_000_000);
        // No PUT completes from here on; only the 1 s progress tick samples.
        let mut window = None;
        for second in 6..=36 {
            window = meter
                .observe(now + Duration::from_secs(second), 5_000_000)
                .0;
        }
        assert_eq!(window, Some(0));
    }

    #[test]
    fn wall_clock_progress_includes_registration_pauses() {
        let now = Instant::now();
        let mut meter = Meter::default();
        assert_eq!(meter.observe(now, 0), (None, None));
        assert_eq!(
            meter.observe(now + Duration::from_secs(2), 800),
            (None, None)
        );
        assert_eq!(
            meter.observe(now + Duration::from_secs(4), 800),
            (Some(200), None)
        );
        assert_eq!(
            meter.observe(now + Duration::from_secs(10), 1000),
            (Some(100), Some(100))
        );
        assert_eq!(
            meter.observe(now + Duration::from_secs(11), 200),
            (None, None)
        );
    }

    #[test]
    fn negotiated_chunk_limit_applies_at_every_rate() {
        assert_eq!(PARALLEL * MAX_CHUNK, PAYLOAD_MEMORY);
        assert_eq!(next_chunk_size(1024, 1024, Duration::ZERO), 1024);
        assert_eq!(
            next_chunk_size(MAX_CHUNK, 1024 * 1024, Duration::from_secs(40)),
            source::BLOCK
        );
        assert_eq!(
            next_chunk_size(MAX_CHUNK, 1024 * 1024, Duration::from_millis(5)),
            MAX_CHUNK
        );
    }

    #[test]
    fn chunk_hint_preserves_fast_samples_and_backs_off_between_files() {
        let mut sizing = ChunkSizing::default();
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK);
        assert_eq!(
            sizing.sent(
                MAX_CHUNK,
                INITIAL_CHUNK,
                INITIAL_CHUNK,
                Duration::from_millis(200)
            ),
            MAX_CHUNK
        );
        sizing.sent(MAX_CHUNK, MAX_CHUNK, 1024, Duration::from_millis(200));
        assert_eq!(sizing.start(MAX_CHUNK), MAX_CHUNK);
        assert_eq!(sizing.start(INITIAL_CHUNK / 2), INITIAL_CHUNK / 2);

        assert_eq!(sizing.failed(MAX_CHUNK, MAX_CHUNK, false), MAX_CHUNK / 2);
        sizing.sent(
            MAX_CHUNK,
            MAX_CHUNK / 2,
            MAX_CHUNK / 2,
            Duration::from_millis(200),
        );
        // A fast sample after a non-timeout error is trusted again.
        assert_eq!(sizing.start(MAX_CHUNK), MAX_CHUNK);
        assert_eq!(
            sizing.sent(MAX_CHUNK, MAX_CHUNK, MAX_CHUNK, Duration::from_secs(60)),
            MAX_CHUNK / 16
        );
        assert_eq!(sizing.start(MAX_CHUNK), INITIAL_CHUNK);
        assert_eq!(sizing.failed(1024, 1024, false), 1024);
        assert_eq!(sizing.start(1024), 1024);
    }
}
