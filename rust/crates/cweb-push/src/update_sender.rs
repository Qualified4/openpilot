use crate::{
    netlink::Monitor,
    update_markers::{FileStamp, Markers},
    update_outbox::{private_directory, Binding, Outbox, MAX_BODY},
};
use openpilot_road_viewer_diag::{
    post_signed_json, Credentials, DiagResult, Transport, DEFAULT_CREDENTIALS,
};
use openpilot_update_notify::{self as notify, Kind, Observation, Trigger};
use reqwest::{header::RETRY_AFTER, Client};
use std::{
    fs::{self, OpenOptions},
    io,
    os::unix::{
        fs::{OpenOptionsExt, PermissionsExt},
        net::UnixDatagram,
    },
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant, SystemTime},
};

const PATH: &str = "/api/device/update-events";
const MIN_SEND_INTERVAL: Duration = Duration::from_millis(250);
const TIMEOUT: Duration = Duration::from_secs(2);
const POLL: Duration = Duration::from_millis(250);
const IDLE_POLL: Duration = Duration::from_secs(2);

#[derive(Clone, Copy, PartialEq)]
enum Hold {
    None,
    Network,
    Clock,
    Pairing,
    Endpoint,
    RateLimit,
}

struct Retry {
    last_send: Instant,
    until: Instant,
    hold: Hold,
    failures: usize,
}

impl Retry {
    fn new(now: Instant) -> Self {
        Self {
            last_send: now,
            until: now,
            hold: Hold::None,
            failures: 0,
        }
    }

    fn ready(&self, now: Instant) -> bool {
        now >= self.until && now.duration_since(self.last_send) >= MIN_SEND_INTERVAL
    }

    fn record(&mut self, now: Instant, result: &DiagResult, retry_after: Option<Duration>) {
        let hold = match result.status {
            401 if result.error == "stale_timestamp" => Hold::Clock,
            401 | 403 => Hold::Pairing,
            404 => Hold::Endpoint,
            429 => Hold::RateLimit,
            _ if result.ok => Hold::None,
            _ => Hold::Network,
        };
        if hold != self.hold {
            self.failures = 0;
        }
        let delay = match hold {
            Hold::None => Duration::ZERO,
            Hold::Clock => Duration::from_secs([5, 10, 20, 60][self.failures.min(3)]),
            Hold::Pairing | Hold::Endpoint => Duration::from_secs(600),
            Hold::Network | Hold::RateLimit => {
                let base = (1_u64 << self.failures.min(6)).min(60);
                retry_after.unwrap_or_else(|| {
                    // A fresh signed nonce is used by the client on every try.
                    // Derive a small jitter from the monotonic attempt time.
                    let jitter = now.duration_since(self.last_send).subsec_nanos() % 250;
                    (Duration::from_secs(base) + Duration::from_millis(jitter.into()))
                        .min(Duration::from_secs(60))
                })
            }
        };
        self.hold = hold;
        self.until = now + delay;
        self.failures = self.failures.saturating_add(1);
    }

    fn wake(&mut self, hold: Hold, now: Instant) {
        if self.hold == hold {
            self.until = now;
        }
    }
}

/// Guards against a pairing change between loading the binding and the
/// existing RV1 client's own credential read. No request is built unless the
/// exact origin and device match the owner of the queued event.
struct UpdateHttp<'a> {
    binding: &'a Binding,
    client: &'a Client,
    runtime: &'a tokio::runtime::Runtime,
    now: u64,
    retry_after: Option<Duration>,
}

impl Transport for UpdateHttp<'_> {
    fn now(&self) -> u64 {
        self.now
    }

    fn post(
        &mut self,
        url: &str,
        headers: &[(&'static str, String)],
        body: &[u8],
        _: f64,
    ) -> Result<(u16, Vec<u8>), String> {
        if url != format!("{}{PATH}", self.binding.origin)
            || !headers
                .iter()
                .any(|(name, value)| *name == "X-RV-Device" && *value == self.binding.device)
        {
            return Err("pairing_changed".into());
        }
        let mut request = self.client.post(url);
        for (name, value) in headers {
            request = request.header(*name, value);
        }
        let result = self.runtime.block_on(async {
            tokio::time::timeout(TIMEOUT, async {
                let mut response = request
                    .body(body.to_vec())
                    .send()
                    .await
                    .map_err(|_| "request_failed")?;
                let status = response.status().as_u16();
                let delay = (status == 429)
                    .then(|| {
                        let header = response.headers().get(RETRY_AFTER)?.to_str().ok()?;
                        let seconds = header.parse::<u64>().ok().or_else(|| {
                            let date = httpdate::parse_http_date(header).ok()?;
                            Some(
                                date.duration_since(SystemTime::now())
                                    .unwrap_or_default()
                                    .as_secs(),
                            )
                        })?;
                        Some(Duration::from_secs(seconds.clamp(1, 600)))
                    })
                    .flatten();
                let mut bytes = Vec::new();
                // A 2xx header is sufficient even when the server has no body.
                // Only the 401 error code requires decoding server JSON.
                if status == 401 {
                    while let Some(chunk) = response.chunk().await.map_err(|_| "response_failed")? {
                        if chunk.len() > 4096 - bytes.len() {
                            break;
                        }
                        bytes.extend_from_slice(&chunk);
                    }
                }
                Ok::<_, &str>((status, bytes, delay))
            })
            .await
            .map_err(|_| "request_timeout")?
        })?;
        self.retry_after = result.2;
        Ok((result.0, result.1))
    }
}

fn client() -> Result<Client, reqwest::Error> {
    client_builder().build()
}

fn client_builder() -> reqwest::ClientBuilder {
    Client::builder()
        .no_proxy()
        .https_only(true)
        .http1_only()
        .redirect(reqwest::redirect::Policy::none())
        .retry(reqwest::retry::never())
        .timeout(TIMEOUT)
}

struct Owner {
    socket: UnixDatagram,
    _lock: std::fs::File,
}

impl Owner {
    fn acquire(directory: &Path) -> io::Result<Self> {
        private_directory(directory)?;
        let lock = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
            .open(directory.join("sender.lock"))?;
        if !lock.metadata()?.is_file() {
            return Err(io::ErrorKind::InvalidData.into());
        }
        rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive)
            .map_err(io::Error::from)?;
        let path = directory.join(notify::SOCKET);
        match fs::remove_file(&path) {
            Ok(()) => (),
            Err(error) if error.kind() == io::ErrorKind::NotFound => (),
            Err(error) => return Err(error),
        }
        let socket = UnixDatagram::bind(path)?;
        socket.set_nonblocking(true)?;
        fs::set_permissions(
            directory.join(notify::SOCKET),
            fs::Permissions::from_mode(0o600),
        )?;
        Ok(Self {
            socket,
            _lock: lock,
        })
    }
}

pub fn managed(root: PathBuf, stop: Arc<AtomicBool>) {
    let _ = std::thread::Builder::new()
        .name("update-notify".into())
        .spawn(move || run(root, false, &stop));
}

pub fn run(root: PathBuf, dedicated: bool, stop: &AtomicBool) {
    let Ok(client) = client() else {
        return;
    };
    run_with(
        root,
        dedicated,
        stop,
        Path::new(DEFAULT_CREDENTIALS),
        client,
        || (notify::unix_seconds(), notify::trusted_seconds()),
    );
}

fn run_with(
    root: PathBuf,
    dedicated: bool,
    stop: &AtomicBool,
    credentials: &Path,
    client: Client,
    clock: impl Fn() -> (u64, Option<u64>),
) {
    let default_staging = notify::staging(&root);
    let directory = default_staging.join(notify::DIRECTORY);
    let owner = loop {
        if stop.load(Ordering::Relaxed) {
            return;
        }
        match Owner::acquire(&directory) {
            Ok(owner) => break owner,
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                if dedicated {
                    return;
                }
                Observation::new(Kind::Takeover, Trigger::Boot).send(&default_staging);
                std::thread::sleep(POLL);
            }
            Err(_) => std::thread::sleep(Duration::from_secs(1)),
        }
    };
    let mut markers = Markers::new(root, default_staging);
    let Ok(runtime) = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    else {
        return;
    };
    let monitor = Monitor::open();
    let mut signals = [0; notify::MAX_SIGNAL_BYTES + 1];
    let mut notices = Vec::new();
    let mut partials: Vec<Observation> = Vec::new();
    let mut last_observation: Option<(u64, Instant, bool)> = None;
    let mut pairing_stamp = None;
    let mut pairing = None;
    let mut retry = Retry::new(Instant::now());
    let mut changed = false;
    let mut queue = None;
    let mut partials_at = Instant::now();
    let mut marker_retry_at = partials_at;
    let mut clock_needs_confirmation = false;

    while !stop.load(Ordering::Relaxed) {
        let mut stop_after_flush = false;
        let mut stable_at = None;
        let mut rescan = false;
        let tick = Instant::now();
        if changed {
            retry.wake(Hold::Network, tick);
        }
        let (wall, synchronized) = clock();
        if let Some((previous, then, valid)) = last_observation {
            let expected = previous + tick.duration_since(then).as_secs();
            if synchronized.is_some() && (!valid || wall.abs_diff(expected) > 2) {
                retry.wake(Hold::Clock, tick);
                // A large correction must not expire queued events before we
                // learn whether the server accepts the new signing clock.
                clock_needs_confirmation |= wall.abs_diff(expected) > 120;
            }
        }
        last_observation = Some((wall, tick, synchronized.is_some()));

        notices.clear();
        for _ in 0..64 {
            let Ok(received) = owner.socket.recv(&mut signals) else {
                break;
            };
            if received > notify::MAX_SIGNAL_BYTES {
                continue;
            }
            let Ok(signal) = serde_json::from_slice::<Observation>(&signals[..received]) else {
                continue;
            };
            if signal.kind == Kind::Takeover {
                if dedicated {
                    stop_after_flush = true;
                }
                continue;
            }
            if signal.kind == Kind::Rescan {
                stable_at = signal.timestamp;
                rescan = true;
                continue;
            }
            notices.push(signal);
        }

        if queue.is_none() {
            queue = Outbox::open(directory.clone()).ok();
        }
        let stamp = FileStamp::read(credentials);
        if pairing_stamp != stamp {
            pairing_stamp = stamp;
            pairing = Credentials::load(credentials)
                .ok()
                .flatten()
                .map(|credentials| Binding {
                    origin: credentials.url,
                    device: credentials.device_id,
                });
            if pairing.is_some() {
                retry.wake(Hold::Pairing, tick);
            }
        }
        if let (Some(queue), Some(binding)) = (&mut queue, &pairing) {
            if !queue.bound_to(binding) {
                partials.clear();
                if queue.bind(binding, &markers.identities()).is_ok() {
                    retry.hold = Hold::None;
                    retry.until = tick;
                    retry.failures = 0;
                    rescan = true;
                }
                // These packets arrived before the new binding was established.
                notices.clear();
            }
            if queue.bound_to(binding) {
                if retry.hold != Hold::Clock && !clock_needs_confirmation {
                    let _ = queue.expire(synchronized);
                }
                let offline = synchronized.is_none() || retry.hold != Hold::None;
                for mut notice in notices.drain(..) {
                    // Stop sampling an earlier component or finished stage.
                    partials.retain(|previous| previous.attempt != notice.attempt);
                    if notice.partial.is_some() && notice.kind == Kind::Download {
                        partials.push(notice.clone());
                        if partials.len() > 8 {
                            partials.remove(0);
                        }
                        fill_partial(&mut notice);
                    }
                    if matches!(notice.kind, Kind::Rollback | Kind::RollbackFailed)
                        && notice.nonce.is_none()
                    {
                        let Some(id) = markers.active_trial() else {
                            continue;
                        };
                        notice = notice.identity(&id);
                    }
                    if notice.kind == Kind::Reboot
                        && notice.nonce.is_none()
                        && notice.attempt.is_none()
                    {
                        let Some(id) = markers.prepared() else {
                            continue;
                        };
                        notice = notice.identity(&id);
                        // A reboot request dropped by the producer may be
                        // reconciled only if its committed ready marker exists.
                        for found in markers
                            .recover(queue.tracked())
                            .unwrap_or_default()
                            .into_iter()
                            .filter(|found| found.kind == Kind::Prepared)
                        {
                            let _ = queue.add(found, offline, synchronized);
                        }
                    }
                    let _ = queue.add(notice, offline, synchronized);
                }
                if tick >= partials_at {
                    for partial in &partials {
                        if let Some(mut sample) = observed_sample(partial) {
                            sample.timestamp = synchronized;
                            let _ = queue.add(sample, offline, synchronized);
                        }
                    }
                    partials_at = tick + Duration::from_secs(1);
                }
                let tracked: Vec<_> = queue.tracked().collect();
                let markers_changed = markers.changed(&tracked);
                if rescan || (markers_changed && tick >= marker_retry_at) {
                    let recovered = markers.recover(tracked.into_iter());
                    let mut retry_scan = recovered.is_none();
                    for mut found in recovered.into_iter().flatten() {
                        if found.kind == Kind::Stable {
                            found.timestamp = stable_at;
                        }
                        retry_scan |= queue.add(found, offline, synchronized).is_err();
                    }
                    if retry_scan {
                        markers.retry_scan();
                        marker_retry_at = tick + IDLE_POLL;
                    }
                } else if markers_changed {
                    // Preserve a change observed during an I/O retry delay.
                    markers.retry_scan();
                }
                if let Some(now) = synchronized.filter(|_| !stop_after_flush && retry.ready(tick)) {
                    if queue.sync().is_ok() {
                        if let Ok(Some(body)) = queue.next_body() {
                            let mut http = UpdateHttp {
                                binding,
                                client: &client,
                                runtime: &runtime,
                                now,
                                retry_after: None,
                            };
                            retry.last_send = Instant::now();
                            let result = post_signed_json(
                                &mut http,
                                credentials,
                                PATH,
                                &body,
                                MAX_BODY,
                                TIMEOUT.as_secs_f64(),
                                &[],
                            );
                            if result.ok {
                                clock_needs_confirmation = false;
                                let _ = queue.acknowledge();
                            }
                            retry.record(Instant::now(), &result, http.retry_after);
                        }
                    }
                }
            }
        } else {
            partials.clear();
        }
        if stop_after_flush {
            break;
        }
        let active = !partials.is_empty() || queue.as_ref().is_some_and(|queue| !queue.is_empty());
        let interval = if active { POLL } else { IDLE_POLL };
        changed = monitor.wait_for_update(&owner.socket, interval.saturating_sub(tick.elapsed()));
    }
    drop(owner);
    runtime.shutdown_background();
}

fn observed_sample(signal: &Observation) -> Option<Observation> {
    let metadata = fs::metadata(signal.partial.as_ref()?).ok()?;
    if !metadata.is_file() {
        return None;
    }
    let mut sample = signal.clone();
    let done = sample
        .done
        .unwrap_or_default()
        .saturating_add(metadata.len());
    sample.done = Some(sample.total.map_or(done, |total| done.min(total)));
    Some(sample)
}

fn fill_partial(signal: &mut Observation) {
    if let Some(sample) = observed_sample(signal) {
        signal.done = sample.done;
    }
}

pub fn shell_signal(mut args: impl Iterator<Item = std::ffi::OsString>) {
    use notify::{Component, Producer};

    let Some(root) = args.next().map(PathBuf::from) else {
        return;
    };
    let Some(context) = args.next().and_then(|arg| arg.into_string().ok()) else {
        return;
    };
    let Some((trigger, attempt)) = context.split_once(':') else {
        return;
    };
    let Some(trigger) = Trigger::parse(trigger) else {
        return;
    };
    let kind = match args.next().as_deref().and_then(std::ffi::OsStr::to_str) {
        Some("prepare") => Kind::Prepare,
        Some("waiting_network") => Kind::WaitingNetwork,
        Some("download") => Kind::Download,
        Some("verify") => Kind::Verify,
        Some("failed") => Kind::Failed,
        Some("checksum_mismatch") => Kind::ChecksumMismatch,
        Some("exchange_failed") => Kind::ExchangeFailed,
        Some("reboot") => Kind::Reboot,
        Some("rollback") => Kind::Rollback,
        Some("rollback_failed") => Kind::RollbackFailed,
        _ => return,
    };
    let producer = Producer::with_context(
        notify::staging(&root),
        trigger,
        notify::is_attempt(attempt).then(|| attempt.to_owned()),
    );
    let mut event = producer.event(kind);
    event.from = args
        .next()
        .and_then(|arg| arg.into_string().ok())
        .filter(|sha| notify::is_sha(sha));
    event.to = args
        .next()
        .and_then(|arg| arg.into_string().ok())
        .filter(|sha| notify::is_sha(sha));
    event.component = args
        .next()
        .as_deref()
        .and_then(std::ffi::OsStr::to_str)
        .and_then(Component::parse);
    event.partial = args
        .next()
        .filter(|path| !path.is_empty())
        .map(PathBuf::from);
    producer.send(event);
}

#[cfg(test)]
mod tests;
