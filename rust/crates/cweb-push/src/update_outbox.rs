//! Durable queue owned by the update sender's exclusive lock.
use openpilot_update_notify::{
    is_attempt, is_nonce, is_sha, Component, Identity, Kind, Observation, Trigger,
};
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    os::unix::fs::{DirBuilderExt, OpenOptionsExt, PermissionsExt},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

pub const MAX_BODY: usize = 2048;
const MAX_EVENTS: usize = 128;
const MAX_BYTES: usize = 256 * 1024;
const LONG_TTL: u64 = 7 * 24 * 3600;
const SAMPLE_TTL: u64 = 30 * 60;

#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Binding {
    pub origin: String,
    pub device: String,
}

#[derive(Clone, Serialize, Deserialize)]
struct Attempt {
    id: uuid::Uuid,
    generation: u64,
    seq: u64,
    trigger: Trigger,
    attempt: Option<String>,
    from: Option<String>,
    to: Option<String>,
    nonce: Option<String>,
    transition: Option<(Kind, Option<Component>)>,
    seen: Vec<Kind>,
}

#[derive(Clone, Serialize, Deserialize)]
struct Entry {
    generation: u64,
    seq: u64,
    size: usize,
    sample: bool,
    component: Option<Component>,
    created: Option<u64>,
}

impl Entry {
    fn file(&self) -> String {
        format!("event-{}-{}.json", self.generation, self.seq)
    }
}

const STATE_SCHEMA: u8 = 1;

fn state_schema() -> u8 {
    STATE_SCHEMA
}

#[derive(Clone, Serialize, Deserialize)]
struct State {
    #[serde(default = "state_schema")]
    schema_version: u8,
    binding: Option<Binding>,
    generation: u64,
    attempts: Vec<Attempt>,
    entries: Vec<Entry>,
    #[serde(default)]
    ignored: Vec<Identity>,
    #[serde(default)]
    binding_floor: u64,
}

impl Default for State {
    fn default() -> Self {
        Self {
            schema_version: STATE_SCHEMA,
            binding: None,
            generation: 0,
            attempts: Vec::new(),
            entries: Vec::new(),
            ignored: Vec::new(),
            binding_floor: 0,
        }
    }
}

#[derive(Serialize, Deserialize)]
struct Event {
    schema_version: u8,
    update_id: uuid::Uuid,
    update_generation: u64,
    seq: u64,
    event_id: String,
    phase: String,
    status: String,
    component: Option<Component>,
    progress_pct: Option<u8>,
    downloaded_bytes: Option<u64>,
    total_bytes: Option<u64>,
    from_sha: Option<String>,
    to_sha: Option<String>,
    running_sha: Option<String>,
    source: String,
    trigger: String,
    message: String,
    error: Option<EventError>,
    timestamp: Option<String>,
    pending_after: u32,
}

#[derive(Serialize, Deserialize)]
struct EventError {
    code: String,
    message: String,
}

impl Event {
    fn build(attempt: &Attempt, signal: Observation) -> Self {
        let (phase, status, message, code) = match signal.kind {
            Kind::Prepare => ("prepare", "running", "업데이트 준비 중", None),
            Kind::WaitingNetwork => (
                "waiting_network",
                "running",
                "네트워크 연결을 기다리는 중",
                None,
            ),
            Kind::Download => (
                "download",
                "running",
                match signal.component {
                    Some(Component::Git) => "Git 변경 사항을 받는 중",
                    Some(Component::BootstrapSpinner) => "시작 화면을 받는 중",
                    Some(Component::Installer) => "설치기를 받는 중",
                    Some(Component::Delta) => "변경 파일을 받는 중",
                    Some(Component::FullArchive) => "전체 패키지를 받는 중",
                    None => "업데이트를 받는 중",
                },
                None,
            ),
            Kind::Verify => ("verify", "running", "받은 파일을 확인하는 중", None),
            Kind::Prepared => (
                "prepared",
                "succeeded",
                "준비 완료 · 다음 안전한 재부팅 때 적용",
                None,
            ),
            Kind::Reboot => (
                "reboot",
                "requested",
                "업데이트 적용을 위해 재부팅 요청",
                None,
            ),
            Kind::Exchange => ("exchange", "running", "새 버전으로 바꾸는 중", None),
            Kind::Exchanged => ("exchange", "succeeded", "새 버전으로 교환 완료", None),
            Kind::Deferred => ("exchange", "deferred", "현재 버전이 바뀌어 적용 연기", None),
            Kind::Rejected => (
                "exchange",
                "rejected",
                "업데이트를 격리했습니다",
                Some("exchange_rejected"),
            ),
            Kind::ExchangeFailed => (
                "exchange",
                "failed",
                "업데이트 교환 실패",
                Some("exchange_failed"),
            ),
            Kind::Stabilize => ("stabilize", "running", "안정화 확인 중", None),
            Kind::Stable => ("stabilize", "succeeded", "업데이트 완료", None),
            Kind::Failed => (
                "prepare",
                "failed",
                "업데이트 준비 실패",
                Some("prepare_failed"),
            ),
            Kind::DiskSpace => (
                "prepare",
                "failed",
                "업데이트를 위한 저장 공간이 부족합니다",
                Some("disk_space"),
            ),
            Kind::ChecksumMismatch => (
                "prepare",
                "failed",
                "업데이트 파일 검증 실패",
                Some("checksum_mismatch"),
            ),
            Kind::Rollback => ("rollback", "running", "이전 버전으로 되돌리는 중", None),
            Kind::RolledBack => ("rollback", "succeeded", "이전 버전으로 복귀했습니다", None),
            Kind::RollbackFailed => (
                "rollback",
                "failed",
                "이전 버전으로 복귀하지 못했습니다",
                Some("rollback_failed"),
            ),
            Kind::Takeover | Kind::Rescan => unreachable!("process control is not an event"),
        };
        let trigger = match signal.trigger {
            value @ (Trigger::AutomaticRollback | Trigger::ManualRollback) => value,
            _ => attempt.trigger,
        };
        let progress_pct = signal.done.zip(signal.total).and_then(|(done, total)| {
            (total > 0).then(|| (u128::from(done.min(total)) * 100 / u128::from(total)) as u8)
        });
        Self {
            schema_version: 1,
            update_id: attempt.id,
            update_generation: attempt.generation,
            seq: attempt.seq,
            event_id: format!("{}:{}", attempt.id, attempt.seq),
            phase: phase.into(),
            status: status.into(),
            component: signal.component,
            progress_pct,
            downloaded_bytes: signal.done,
            total_bytes: signal.total,
            from_sha: attempt.from.clone(),
            to_sha: attempt.to.clone(),
            running_sha: signal.running,
            source: attempt.trigger.source().into(),
            trigger: trigger.name().into(),
            message: message.into(),
            error: code.map(|code| EventError {
                code: code.into(),
                message: message.into(),
            }),
            timestamp: signal
                .timestamp
                .and_then(|seconds| {
                    chrono::DateTime::from_timestamp(i64::try_from(seconds).ok()?, 0)
                })
                .map(|date| date.to_rfc3339_opts(chrono::SecondsFormat::Secs, true)),
            pending_after: 0,
        }
    }
}

pub fn private_directory(path: &Path) -> io::Result<()> {
    match fs::DirBuilder::new().mode(0o700).create(path) {
        Ok(()) => File::open(path.parent().ok_or(io::ErrorKind::InvalidInput)?)?.sync_all(),
        Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {
            if !fs::symlink_metadata(path)?.is_dir() {
                return Err(io::ErrorKind::InvalidData.into());
            }
            fs::set_permissions(path, fs::Permissions::from_mode(0o700))
        }
        Err(error) => Err(error),
    }
}

fn read<T: serde::de::DeserializeOwned>(file: &Path, limit: u64) -> io::Result<T> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(file)?;
    if !file.metadata()?.is_file() || file.metadata()?.len() > limit {
        return Err(io::ErrorKind::InvalidData.into());
    }
    serde_json::from_reader(file.take(limit + 1)).map_err(io::Error::other)
}

fn replace(directory: &Path, name: &str, bytes: &[u8]) -> io::Result<()> {
    let temp = directory.join(".writing");
    match fs::remove_file(&temp) {
        Ok(()) => (),
        Err(error) if error.kind() == io::ErrorKind::NotFound => (),
        Err(error) => return Err(error),
    }
    let mut file = OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .open(&temp)?;
    file.write_all(bytes)?;
    file.sync_all()?;
    fs::rename(temp, directory.join(name))
}

struct Sample {
    generation: u64,
    component: Option<Component>,
    when: Instant,
    done: u64,
    pct: Option<u8>,
}

pub struct Outbox {
    directory: PathBuf,
    state: State,
    durable: bool,
    samples: Vec<Sample>,
}

impl Outbox {
    pub fn open(directory: PathBuf) -> io::Result<Self> {
        let state: State = match read(&directory.join("state.json"), 512 * 1024) {
            Ok(state) => state,
            Err(error) if error.kind() == io::ErrorKind::NotFound => State::default(),
            Err(error) => return Err(error),
        };
        if state.schema_version != STATE_SCHEMA {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let queue = Self {
            directory,
            state,
            durable: true,
            samples: Vec::new(),
        };
        queue.remove_orphans();
        Ok(queue)
    }

    fn remove_orphans(&self) {
        if let Ok(files) = fs::read_dir(&self.directory) {
            for file in files.flatten() {
                let name = file.file_name();
                if name == ".writing"
                    || (name.to_str().is_some_and(|name| name.starts_with("event-"))
                        && !self
                            .state
                            .entries
                            .iter()
                            .any(|entry| name == entry.file().as_str()))
                {
                    let _ = fs::remove_file(file.path());
                }
            }
        }
    }

    fn commit(&mut self, state: State) -> io::Result<()> {
        let bytes = serde_json::to_vec(&state).map_err(io::Error::other)?;
        // The index commits the event and its allocated sequence together.
        // A crash before this rename leaves only an unreferenced event file.
        replace(&self.directory, "state.json", &bytes)?;
        let previous = std::mem::replace(&mut self.state, state);
        self.durable = false;
        File::open(&self.directory)?.sync_all()?;
        self.durable = true;
        for entry in previous.entries {
            if !self
                .state
                .entries
                .iter()
                .any(|current| current.generation == entry.generation && current.seq == entry.seq)
            {
                let _ = fs::remove_file(self.directory.join(entry.file()));
            }
        }
        Ok(())
    }

    pub fn sync(&mut self) -> io::Result<()> {
        if !self.durable {
            File::open(&self.directory)?.sync_all()?;
            self.durable = true;
            self.remove_orphans();
        }
        Ok(())
    }

    pub fn bind(&mut self, binding: &Binding, visible: &[Identity]) -> io::Result<()> {
        if self.state.binding.as_ref() != Some(binding) {
            // Keep the allocator monotonic even if a device pairs back to its
            // former origin. The old queue and marker mappings have no owner now.
            let state = State {
                binding: Some(binding.clone()),
                generation: self.state.generation,
                binding_floor: self.state.generation,
                attempts: self.state.attempts.clone(),
                ignored: if self.state.binding.is_some() {
                    visible.to_vec()
                } else {
                    Vec::new()
                },
                ..State::default()
            };
            self.commit(state)?;
            self.samples.clear();
        }
        Ok(())
    }

    pub fn bound_to(&self, binding: &Binding) -> bool {
        self.state.binding.as_ref() == Some(binding)
    }

    pub fn is_empty(&self) -> bool {
        self.state.entries.is_empty()
    }

    pub fn expire(&mut self, now: Option<u64>) -> io::Result<()> {
        let Some(now) = now else {
            return Ok(());
        };
        if self.is_empty() && self.state.attempts.len() <= MAX_EVENTS {
            return Ok(());
        }
        let mut state = self.state.clone();
        state.entries.retain_mut(|entry| {
            let created = *entry.created.get_or_insert(now);
            now.saturating_sub(created) < if entry.sample { SAMPLE_TTL } else { LONG_TTL }
        });
        // Keep recent mappings for manual rollback, plus all queued attempts.
        // The current trial can legitimately be rolled back after weeks.
        let generation = state.generation;
        state.attempts.retain(|attempt| {
            generation.saturating_sub(attempt.generation) < 128
                || state
                    .entries
                    .iter()
                    .any(|entry| entry.generation == attempt.generation)
        });
        if state.entries.len() != self.state.entries.len()
            || state.attempts.len() != self.state.attempts.len()
            || self
                .state
                .entries
                .iter()
                .any(|entry| entry.created.is_none())
        {
            self.commit(state)?;
        }
        Ok(())
    }

    pub fn add(
        &mut self,
        mut signal: Observation,
        offline: bool,
        now: Option<u64>,
    ) -> io::Result<()> {
        signal.attempt = signal.attempt.filter(|value| is_attempt(value));
        signal.from = signal
            .from
            .filter(|value| is_sha(value))
            .map(|s| s.to_ascii_lowercase());
        signal.to = signal
            .to
            .filter(|value| is_sha(value))
            .map(|s| s.to_ascii_lowercase());
        signal.running = signal
            .running
            .filter(|value| is_sha(value))
            .map(|s| s.to_ascii_lowercase());
        signal.nonce = signal.nonce.filter(|value| is_nonce(value));
        if self.state.binding.is_none() || matches!(signal.kind, Kind::Takeover | Kind::Rescan) {
            return Ok(());
        }
        let mut state = self.state.clone();
        if state.ignored.iter().any(|id| {
            signal.nonce.as_ref() == Some(&id.nonce)
                && signal.from.as_ref() == Some(&id.previous)
                && signal.to.as_ref() == Some(&id.target)
        }) {
            return Ok(());
        }
        let index = if let Some(index) = find_attempt(&state.attempts, &signal) {
            if state.attempts[index].generation <= state.binding_floor {
                return Ok(());
            }
            index
        } else {
            if signal.kind == Kind::Reboot && signal.nonce.is_none() {
                return Ok(());
            }
            state.generation = state
                .generation
                .checked_add(1)
                .ok_or(io::ErrorKind::InvalidData)?;
            state.attempts.push(Attempt {
                id: uuid::Uuid::new_v4(),
                generation: state.generation,
                seq: 0,
                trigger: signal.trigger,
                attempt: signal.attempt.clone(),
                from: None,
                to: None,
                nonce: None,
                transition: None,
                seen: Vec::new(),
            });
            state.attempts.len() - 1
        };
        let attempt = &mut state.attempts[index];
        let kind = signal.kind;
        let component = signal.component;
        let transition = (kind, component);
        let new_transition = attempt.transition != Some(transition);
        let sample = kind == Kind::Download && signal.done.is_some() && !new_transition;
        let identities_changed = merge(&mut attempt.from, &signal.from)
            | merge(&mut attempt.to, &signal.to)
            | merge(&mut attempt.nonce, &signal.nonce);
        if once(kind) && attempt.seen.contains(&kind)
            || !sample && !new_transition
            || superseded(attempt, kind)
        {
            return if identities_changed {
                self.commit(state)
            } else {
                Ok(())
            };
        }
        attempt.seq = attempt
            .seq
            .checked_add(1)
            .ok_or(io::ErrorKind::InvalidData)?;
        attempt.transition = Some(transition);
        if once(kind) {
            attempt.seen.push(kind);
        }
        let done = signal.done;
        let event = Event::build(attempt, signal);
        let when = Instant::now();
        let pct = event.progress_pct;
        let last = self
            .samples
            .iter()
            .find(|last| last.generation == attempt.generation && last.component == component);
        if let (true, Some(last), Some(done)) = (sample, last, done) {
            let elapsed = when.duration_since(last.when);
            let significant = last.pct.zip(pct).is_some_and(|(a, b)| a.abs_diff(b) >= 5);
            if !(elapsed >= Duration::from_secs(2) && significant
                || elapsed >= Duration::from_secs(3) && done > last.done)
            {
                return Ok(());
            }
        }
        let bytes = serde_json::to_vec(&event).map_err(io::Error::other)?;
        // Leave space for the dynamic pending_after value at transmission.
        if bytes.len() + 3 > MAX_BODY {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let entry = Entry {
            generation: attempt.generation,
            seq: attempt.seq,
            size: bytes.len(),
            sample,
            component,
            created: now,
        };
        if offline && sample {
            state.entries.retain(|old| {
                !(old.sample && old.generation == entry.generation && old.component == component)
            });
        }
        replace(&self.directory, &entry.file(), &bytes)?;
        File::open(&self.directory)?.sync_all()?;
        state.entries.push(entry);
        prune(&mut state.entries);
        self.commit(state)?;
        if let Some(done) = done {
            self.samples.retain(|last| {
                last.generation.saturating_add(128) > event.update_generation
                    && (last.generation != event.update_generation || last.component != component)
            });
            self.samples.push(Sample {
                generation: event.update_generation,
                component,
                when,
                done,
                pct,
            });
        }
        Ok(())
    }

    pub fn next_body(&self) -> io::Result<Option<Vec<u8>>> {
        let Some(first) = self.state.entries.first().filter(|_| self.durable) else {
            return Ok(None);
        };
        let mut event: Event = read(&self.directory.join(first.file()), MAX_BODY as u64)?;
        event.pending_after = (self.state.entries.len() - 1) as u32;
        Ok(Some(serde_json::to_vec(&event).map_err(io::Error::other)?))
    }

    pub fn acknowledge(&mut self) -> io::Result<()> {
        let mut state = self.state.clone();
        state.entries.remove(0);
        self.commit(state)
    }

    pub fn tracked(&self) -> impl Iterator<Item = (Identity, bool)> + '_ {
        self.state
            .attempts
            .iter()
            .filter(|attempt| {
                attempt.generation > self.state.binding_floor
                    && !attempt.seen.contains(&Kind::Rejected)
                    && !attempt.seen.contains(&Kind::RolledBack)
            })
            .filter_map(|attempt| {
                let id = Identity {
                    previous: attempt.from.clone()?,
                    target: attempt.to.clone()?,
                    nonce: attempt.nonce.clone()?,
                };
                Some((id, attempt.seen.contains(&Kind::Exchanged)))
            })
    }
}

fn merge(slot: &mut Option<String>, value: &Option<String>) -> bool {
    if value.is_none() || slot == value {
        return false;
    }
    slot.clone_from(value);
    true
}

fn prune(entries: &mut Vec<Entry>) {
    while entries.len() > MAX_EVENTS
        || entries.iter().map(|entry| entry.size).sum::<usize>() > MAX_BYTES
    {
        let index = entries.iter().position(|entry| entry.sample).unwrap_or(0);
        entries.remove(index);
    }
}

fn once(kind: Kind) -> bool {
    !matches!(
        kind,
        Kind::Download | Kind::Verify | Kind::WaitingNetwork | Kind::Exchange | Kind::Deferred
    )
}

fn superseded(attempt: &Attempt, kind: Kind) -> bool {
    if matches!(
        kind,
        Kind::Rollback | Kind::RolledBack | Kind::RollbackFailed
    ) {
        return false;
    }
    if attempt.seen.iter().any(|kind| {
        matches!(
            kind,
            Kind::Stable
                | Kind::Rejected
                | Kind::ExchangeFailed
                | Kind::Failed
                | Kind::DiskSpace
                | Kind::ChecksumMismatch
                | Kind::RolledBack
        )
    }) {
        return true;
    }
    attempt.seen.contains(&Kind::Exchanged)
        && !matches!(kind, Kind::Stabilize | Kind::Stable | Kind::Reboot)
        || attempt.seen.contains(&Kind::Prepared)
            && matches!(
                kind,
                Kind::Prepare
                    | Kind::Download
                    | Kind::WaitingNetwork
                    | Kind::Failed
                    | Kind::DiskSpace
                    | Kind::ChecksumMismatch
            )
}

fn find_attempt(attempts: &[Attempt], signal: &Observation) -> Option<usize> {
    if let Some(nonce) = &signal.nonce {
        if let Some(index) = attempts.iter().rposition(|attempt| {
            attempt.nonce.as_ref() == Some(nonce)
                && attempt.from == signal.from
                && attempt.to == signal.to
        }) {
            return Some(index);
        }
    }
    if let Some(token) = &signal.attempt {
        return attempts
            .iter()
            .rposition(|attempt| attempt.attempt.as_ref() == Some(token));
    }
    // Marker reconciliation can fill in the transaction nonce after a lost
    // prepared signal. Only an unfinished exact SHA pair may be bound.
    attempts.iter().rposition(|attempt| {
        attempt.nonce.is_none()
            && signal.nonce.is_some()
            && attempt.from == signal.from
            && attempt.to == signal.to
            && !attempt.seen.iter().any(|kind| {
                matches!(
                    kind,
                    Kind::Failed | Kind::ChecksumMismatch | Kind::DiskSpace
                )
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn queue() -> (tempfile::TempDir, Outbox, Binding) {
        let dir = tempfile::tempdir().unwrap();
        let mut queue = Outbox::open(dir.path().into()).unwrap();
        let binding = Binding {
            origin: "https://first.invalid".into(),
            device: "fixture".into(),
        };
        queue.bind(&binding, &[]).unwrap();
        (dir, queue, binding)
    }

    fn signal(kind: Kind, id: usize) -> Observation {
        let mut event = Observation::new(kind, Trigger::CarrotWeb);
        event.attempt = Some(format!("attempt-{id}"));
        event
    }

    #[test]
    fn outbox_budget_removes_progress_first_and_keeps_the_stage_transition() {
        let (_dir, mut queue, _) = queue();
        let mut event = signal(Kind::Download, 0);
        event.component = Some(Component::Delta);
        event.done = Some(10);
        event.total = Some(100);
        queue.add(event.clone(), true, Some(1)).unwrap();
        queue.samples[0].when -= Duration::from_secs(3);
        event.done = Some(20);
        queue.add(event.clone(), true, Some(2)).unwrap();
        queue.samples[0].when -= Duration::from_secs(3);
        event.done = Some(30);
        queue.add(event, true, Some(3)).unwrap();
        assert_eq!(
            queue
                .state
                .entries
                .iter()
                .filter(|entry| entry.sample)
                .count(),
            1
        );
        assert_eq!(queue.state.entries.last().unwrap().seq, 3);

        for id in 1..128 {
            queue.add(signal(Kind::Prepare, id), true, Some(4)).unwrap();
        }
        assert_eq!(queue.state.entries.len(), 128);
        assert!(queue.state.entries.iter().all(|entry| !entry.sample));
        assert_eq!(queue.state.entries[0].generation, 1);
        assert_eq!(queue.state.entries[0].seq, 1);
        assert!(
            queue
                .state
                .entries
                .iter()
                .map(|entry| entry.size)
                .sum::<usize>()
                <= MAX_BYTES
        );
    }

    #[test]
    fn throttle_ttl_and_pairing_generations_survive_restart() {
        let (dir, mut queue, binding) = queue();
        let id = Identity {
            previous: "1".repeat(40),
            target: "2".repeat(40),
            nonce: "abc123".into(),
        };
        let mut event = signal(Kind::Download, 0);
        event.component = Some(Component::Delta);
        event.done = Some(10);
        event.total = Some(100);
        queue.add(event.clone(), true, None).unwrap();
        event.done = Some(15);
        queue.add(event.clone(), true, None).unwrap();
        assert_eq!(queue.state.entries.len(), 1);
        queue.samples[0].when -= Duration::from_secs(2);
        queue.add(event.clone(), true, None).unwrap();
        assert_eq!(queue.state.entries.len(), 2);
        queue.expire(Some(100_000)).unwrap(); // start TTL once wall time is valid
        queue.expire(Some(100_000 + SAMPLE_TTL)).unwrap();
        assert_eq!(queue.state.entries.len(), 1);
        queue
            .add(signal(Kind::Prepared, 0).identity(&id), true, Some(110_000))
            .unwrap();
        drop(queue);

        let mut queue = Outbox::open(dir.path().into()).unwrap();
        assert!(queue.bound_to(&binding));
        let prepared = Observation::new(Kind::Prepared, Trigger::Boot).identity(&id);
        queue.add(prepared.clone(), true, Some(110_001)).unwrap(); // observed at boot
        assert_eq!(queue.state.entries.len(), 2);
        let new_device = Binding {
            device: "new-fixture".into(),
            ..binding
        };
        queue.bind(&new_device, std::slice::from_ref(&id)).unwrap();
        queue.add(prepared, true, Some(110_001)).unwrap();
        assert!(queue.next_body().unwrap().is_none());
        queue
            .add(signal(Kind::Prepare, 1), true, Some(110_001))
            .unwrap();
        assert_eq!(queue.state.entries[0].generation, 2);
        queue.expire(Some(110_001 + LONG_TTL)).unwrap();
        assert!(queue.next_body().unwrap().is_none());
    }

    #[test]
    fn state_schema_defaults_for_legacy_files_and_is_written_on_commit() {
        let (dir, queue, _) = queue();
        drop(queue);
        let path = dir.path().join("state.json");
        let mut state: serde_json::Value = read(&path, 512 * 1024).unwrap();
        assert_eq!(state["schema_version"], 1);
        state.as_object_mut().unwrap().remove("schema_version");
        fs::write(&path, serde_json::to_vec(&state).unwrap()).unwrap();

        let mut queue = Outbox::open(dir.path().into()).unwrap();
        queue.add(signal(Kind::Prepare, 0), true, Some(1)).unwrap();
        let mut state: serde_json::Value = read(&path, 512 * 1024).unwrap();
        assert_eq!(state["schema_version"], 1);
        state["schema_version"] = 2.into();
        fs::write(&path, serde_json::to_vec(&state).unwrap()).unwrap();
        assert!(matches!(
            Outbox::open(dir.path().into()),
            Err(error) if error.kind() == io::ErrorKind::InvalidData
        ));
        assert!(dir.path().join("event-1-1.json").is_file());
    }

    #[test]
    fn orphan_files_cannot_reuse_a_published_event_id() {
        let (dir, mut queue, _) = queue();
        queue.add(signal(Kind::Prepare, 0), true, Some(1)).unwrap();
        let payload = queue.next_body().unwrap().unwrap();
        fs::write(dir.path().join("event-2-1.json"), b"incomplete commit").unwrap();
        drop(queue);
        let mut queue = Outbox::open(dir.path().into()).unwrap();
        assert_eq!(queue.next_body().unwrap().unwrap(), payload);
        assert!(!dir.path().join("event-2-1.json").exists());
        queue.acknowledge().unwrap();
        assert!(queue.next_body().unwrap().is_none());
    }

    #[test]
    fn stabilize_event_uses_duration_agnostic_message() {
        let (_dir, mut queue, _) = queue();
        let id = openpilot_update_notify::Identity {
            previous: "1".repeat(40),
            target: "2".repeat(40),
            nonce: "abcdef01".into(),
        };
        queue
            .add(
                Observation::new(Kind::Stabilize, Trigger::Boot).identity(&id),
                true,
                Some(10),
            )
            .unwrap();
        let body = queue.next_body().unwrap().unwrap();
        let event: serde_json::Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(event["phase"], "stabilize");
        assert_eq!(event["status"], "running");
        assert_eq!(event["message"], "안정화 확인 중");
    }
}
