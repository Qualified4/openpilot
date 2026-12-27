//! Parallel uploads against a model of the server's contract, over real TCP
//! connections with TLS.

use super::transfer::Gauges;
use super::*;
use http_body_util::{BodyExt, Full};
use hyper::body::{Bytes, Incoming};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, HashMap},
    result::Result,
};
use tokio::{net::TcpListener, sync::Semaphore};

const MIB: u64 = 1024 * 1024;
const MIN: u64 = 64 * 1024;
const WINDOW: u64 = 64 * MIB;
const ROUTE: &str = "2026-12-01--10-00-00";
const UPLOADS: &str = "/api/device/uploads";
const PAGE: &str = "<html>proxy</html>";

type Span = (u64, u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Begin,
    Put,
    Status,
    Finish,
    Delete,
}

#[derive(Clone, Debug)]
struct Call {
    kind: Kind,
    segment: u64,
    file: usize,
    span: Span,
    connection: usize,
    batch: String,
    status: u16,
}

/// What a rule makes of a request.
enum Step {
    Go,
    Reply(u16, Json),
    /// Handles the request, then answers something else.
    GoThen(u16, Json),
    /// Breaks the connection after so many body bytes.
    Cut(u64),
    /// Handles the request and breaks the connection without an answer.
    Mute,
    /// Handles the request once the gate opens.
    Hold(Arc<Semaphore>),
}

type Act = Box<dyn FnMut(&mut State, &Call) -> Option<Step> + Send>;

#[derive(Clone)]
struct Remote {
    batch: String,
    segment: u64,
    token: String,
    parallel: bool,
    streaming: bool,
    stored: Vec<Vec<Span>>,
    writing: Vec<Vec<Span>>,
    /// PUTs being handled.
    open: usize,
}

#[derive(Default)]
struct State {
    issued: usize,
    sessions: BTreeMap<String, Remote>,
    receipts: HashMap<String, Json>,
    /// Tokens and batches of registered sessions, by their ID.
    done: HashMap<String, Remote>,
    calls: Vec<Call>,
    /// PUTs being handled and their declared bytes, with the peaks.
    active: (usize, u64),
    peak: (usize, u64),
    /// Segments of the PUTs being handled, and the most at a time.
    segments: Vec<u64>,
    together: usize,
}

impl State {
    fn count(&self, kind: Kind) -> usize {
        self.calls.iter().filter(|call| call.kind == kind).count()
    }

    /// Sessions deleted. While PUTs are still ending, DELETE is answered with
    /// `upload_busy` and repeated.
    fn deleted(&self) -> usize {
        let calls = self.calls.iter();
        calls
            .filter(|call| call.kind == Kind::Delete && call.status == 200)
            .count()
    }

    /// The requests in order, PUTs left out.
    fn order(&self) -> Vec<Kind> {
        let calls = self.calls.iter().map(|call| call.kind);
        calls.filter(|kind| *kind != Kind::Put).collect()
    }

    fn puts(&self) -> Vec<Call> {
        let puts = self.calls.iter().filter(|call| call.kind == Kind::Put);
        puts.cloned().collect()
    }

    fn sent(&self, span: Span) -> usize {
        self.puts().iter().filter(|call| call.span == span).count()
    }

    fn only(&mut self) -> &mut Remote {
        self.sessions.values_mut().next().unwrap()
    }
}

struct Peer {
    files: Vec<(&'static str, Vec<u8>)>,
    hashes: Vec<String>,
    window: u64,
    /// Segments whose sessions stay sequential.
    sequential: Vec<u64>,
    rules: Mutex<Vec<Act>>,
    state: Mutex<State>,
}

/// A PUT the server is working on. Its bytes are free again when it ends,
/// also when the client hangs up.
struct Open<'a> {
    peer: &'a Peer,
    id: String,
    file: usize,
    segment: u64,
    length: u64,
    claim: Mutex<Vec<Span>>,
}

impl Drop for Open<'_> {
    fn drop(&mut self) {
        let mut state = self.peer.state.lock().unwrap();
        state.active.0 -= 1;
        state.active.1 -= self.length;
        let gone = state.segments.iter().position(|at| *at == self.segment);
        state.segments.swap_remove(gone.unwrap());
        if let Some(remote) = state.sessions.get_mut(&self.id) {
            remote.open -= 1;
            let claim = self.claim.lock().unwrap();
            remote.writing[self.file].retain(|span| !claim.contains(span));
        }
    }
}

fn add(rows: &mut Vec<Span>, span: Span) {
    rows.push(span);
    rows.sort_unstable();
    let mut merged: Vec<Span> = Vec::new();
    for &(start, end) in rows.iter() {
        match merged.last_mut() {
            Some(last) if start <= last.1 => last.1 = last.1.max(end),
            _ => merged.push((start, end)),
        }
    }
    *rows = merged;
}

fn missing(rows: &[Span], (start, end): Span) -> Vec<Span> {
    let mut gaps = Vec::new();
    let mut at = start;
    for &(from, to) in rows.iter().filter(|row| row.1 > start && row.0 < end) {
        if at < from {
            gaps.push((at, from));
        }
        at = at.max(to);
    }
    if at < end {
        gaps.push((at, end));
    }
    gaps
}

fn prefix(rows: &[Span]) -> u64 {
    rows.first().filter(|row| row.0 == 0).map_or(0, |row| row.1)
}

fn error(status: u16, code: &str) -> (u16, Json) {
    (status, json!({ "error": code }))
}

fn refuse(status: u16, code: &str) -> Step {
    Step::Reply(status, json!({ "error": code }))
}

impl Peer {
    fn listing(&self, remote: &Remote) -> Json {
        let files = self.files.iter().enumerate();
        files
            .map(|(index, (name, content))| {
                let rows = &remote.stored[index];
                let mut file = json!({
                    "index":index, "name":format!("{ROUTE}--{}--{name}", remote.segment),
                    "size":content.len(), "received":prefix(rows),
                });
                if remote.parallel {
                    file["ranges"] = json!(rows);
                }
                file
            })
            .collect()
    }

    fn receipt(&self) -> Json {
        let hashes = self.files.iter().zip(&self.hashes);
        let hashes = hashes.map(|((name, _), sha)| ((*name).to_owned(), json!({ "sha256": sha })));
        let hashes: serde_json::Map<_, _> = hashes.collect();
        json!({"logs":[{"content_hashes":hashes}],"updated":[],"duplicates":[]})
    }

    fn begin(&self, state: &mut State, manifest: &Json, headers: &hyper::HeaderMap) -> (u16, Json) {
        for (name, value) in [("X-RV-Parallel", "1"), ("X-RV-Max-Chunk", "8388608")] {
            assert_eq!(headers[name], value);
        }
        let batch = manifest["batch_id"].as_str().unwrap().to_owned();
        if let Some(result) = state.receipts.get(&batch) {
            return (200, json!({"state":"completed","result":result}));
        }
        let segment = manifest["segments"][0]["segment"].as_u64().unwrap();
        state.issued += 1;
        let token = format!("token-{}", state.issued);
        let known = state.sessions.iter_mut().find(|(_, s)| s.batch == batch);
        let status = if known.is_some() { 200 } else { 201 };
        let id = match known {
            Some((id, remote)) => {
                remote.token = token.clone();
                id.clone()
            }
            None => {
                let id = format!("{:032x}", state.issued);
                let remote = Remote {
                    batch,
                    segment,
                    token: token.clone(),
                    parallel: !self.sequential.contains(&segment),
                    streaming: headers.contains_key("X-RV-Checksum"),
                    stored: vec![Vec::new(); self.files.len()],
                    writing: vec![Vec::new(); self.files.len()],
                    open: 0,
                };
                state.sessions.insert(id.clone(), remote);
                id
            }
        };
        let remote = &state.sessions[&id];
        // Like the server, a resumed session answers without a `state`.
        let mut reply = json!({"id":id,"token":token,"chunk_size":8 * MIB,"files":self.listing(remote),
            "checksum_mode":if remote.streaming { "sha256-stream" } else { "sha256-manifest" }});
        if remote.parallel {
            reply["parallel_chunks"] = json!(true);
            reply["max_parallel_chunks"] = json!(5);
            reply["chunk_window"] = json!(self.window);
            reply["min_chunk_size"] = json!(MIN);
        }
        (status, reply)
    }

    fn claim(
        &self,
        remote: &mut Remote,
        file: usize,
        span: Span,
    ) -> Result<Vec<Span>, (u16, Json)> {
        let size = self.files[file].1.len() as u64;
        let length = span.1 - span.0;
        if length == 0 || length > 8 * MIB || span.1 > size {
            return Err(error(400, "invalid_chunk"));
        }
        let rows = &remote.stored[file];
        if !remote.parallel {
            return if span.0 == prefix(rows) {
                Ok(vec![span])
            } else {
                Err(error(409, "offset_conflict"))
            };
        }
        assert!(length <= 4 * MIB, "chunk of {length} bytes");
        if length < MIN && span.1 != size {
            return Err(error(400, "invalid_chunk"));
        }
        let claim = missing(rows, span);
        if !claim.is_empty() && span.1 > prefix(rows) + self.window {
            return Err(error(409, "chunk_window_exceeded"));
        }
        let writing = &remote.writing[file];
        if claim
            .iter()
            .any(|a| writing.iter().any(|b| a.0 < b.1 && b.0 < a.1))
        {
            return Err(error(409, "upload_busy"));
        }
        remote.writing[file].extend(&claim);
        Ok(claim)
    }

    fn finish(&self, state: &mut State, id: &str, body: &[u8]) -> (u16, Json) {
        let remote = &state.sessions[id];
        let sizes = self.files.iter().map(|(_, content)| content.len() as u64);
        if remote
            .stored
            .iter()
            .zip(sizes)
            .any(|(rows, size)| rows[..] != [(0, size)])
        {
            return error(409, "incomplete_upload");
        }
        if remote.open > 0 {
            return error(409, "upload_busy");
        }
        if remote.streaming {
            let body: Json = serde_json::from_slice(body).unwrap();
            assert_eq!(body, json!({ "sha256": self.hashes }));
        } else {
            assert!(body.is_empty());
        }
        let remote = state.sessions.remove(id).unwrap();
        state.receipts.insert(remote.batch.clone(), self.receipt());
        state.done.insert(id.into(), remote);
        (201, self.receipt())
    }

    async fn serve(
        &self,
        request: Request<Incoming>,
        connection: usize,
    ) -> Result<(u16, Json), ()> {
        let (parts, body) = request.into_parts();
        let mut body = Some(body);
        let path = parts.uri.path().strip_prefix(UPLOADS).unwrap().to_owned();
        let mut segments = path.split('/').skip(1);
        let id = segments.next().unwrap_or_default().to_owned();
        let kind = match (parts.method.as_str(), segments.next()) {
            ("POST", None) => Kind::Begin,
            ("PUT", Some("files")) => Kind::Put,
            ("GET", None) => Kind::Status,
            ("POST", Some("finish")) => Kind::Finish,
            ("DELETE", None) => Kind::Delete,
            other => panic!("unexpected request {other:?}"),
        };
        let mut bytes = Vec::new();
        let mut open = None;
        let mut call = Call {
            kind,
            segment: 0,
            file: 0,
            span: (0, 0),
            connection,
            batch: String::new(),
            status: 0,
        };
        if kind == Kind::Put {
            let length: u64 = parts.headers["Content-Length"]
                .to_str()
                .unwrap()
                .parse()
                .unwrap();
            let offset = parts.uri.query().unwrap().strip_prefix("offset=").unwrap();
            let offset: u64 = offset.parse().unwrap();
            assert_eq!(parts.headers["Content-Type"], "application/octet-stream");
            call.file = segments.next().unwrap().parse().unwrap();
            call.span = (offset, offset + length);
            let mut state = self.state.lock().unwrap();
            state.active.0 += 1;
            state.active.1 += length;
            state.peak = (
                state.peak.0.max(state.active.0),
                state.peak.1.max(state.active.1),
            );
            let segment = state.sessions.get_mut(&id).map_or(u64::MAX, |remote| {
                remote.open += 1;
                remote.segment
            });
            state.segments.push(segment);
            let distinct: HashSet<_> = state.segments.iter().collect();
            state.together = state.together.max(distinct.len());
            open = Some(Open {
                peer: self,
                id: id.clone(),
                file: call.file,
                segment,
                length,
                claim: Mutex::default(),
            });
        } else {
            let body = body.take().unwrap().collect().await.map_err(|_| ())?;
            bytes = body.to_bytes().to_vec();
        }
        let manifest: Json = if kind == Kind::Begin {
            serde_json::from_slice(&bytes).unwrap()
        } else {
            Json::Null
        };
        let step = {
            let mut state = self.state.lock().unwrap();
            if let Some(remote) = state.sessions.get(&id) {
                (call.segment, call.batch) = (remote.segment, remote.batch.clone());
            } else if kind == Kind::Begin {
                call.segment = manifest["segments"][0]["segment"].as_u64().unwrap();
                call.batch = manifest["batch_id"].as_str().unwrap().into();
            }
            let mut rules = self.rules.lock().unwrap();
            rules
                .iter_mut()
                .find_map(|rule| rule(&mut state, &call))
                .unwrap_or(Step::Go)
        };
        let outcome = self
            .handle(
                &parts.headers,
                &call,
                &id,
                &manifest,
                &mut bytes,
                body,
                step,
                open.as_ref(),
            )
            .await;
        drop(open);
        let mut state = self.state.lock().unwrap();
        call.status = outcome.as_ref().map_or(0, |reply| reply.0);
        state.calls.push(call);
        outcome
    }

    #[allow(clippy::too_many_arguments)]
    async fn handle(
        &self,
        headers: &hyper::HeaderMap,
        call: &Call,
        id: &str,
        manifest: &Json,
        bytes: &mut Vec<u8>,
        mut body: Option<Incoming>,
        step: Step,
        open: Option<&Open<'_>>,
    ) -> Result<(u16, Json), ()> {
        let limit = match &step {
            Step::Cut(limit) => *limit,
            _ => u64::MAX,
        };
        while let Some(body) = body.as_mut() {
            let Some(frame) = body.frame().await else {
                break;
            };
            bytes.extend_from_slice(&frame.map_err(|_| ())?.into_data().unwrap());
            if bytes.len() as u64 >= limit {
                return Err(());
            }
        }
        let override_reply = match step {
            Step::Reply(status, reply) => return Ok((status, reply)),
            Step::GoThen(status, reply) => Some(Ok((status, reply))),
            Step::Cut(_) => return Err(()),
            Step::Mute => Some(Err(())),
            Step::Hold(gate) => {
                gate.acquire().await.unwrap().forget();
                None
            }
            Step::Go => None,
        };
        let reply = self.apply(headers, call, id, manifest, bytes);
        // Other PUTs run between the claim and the commit of this one.
        let reply = match reply {
            Ok(claim) => {
                *open.unwrap().claim.lock().unwrap() = claim;
                tokio::time::sleep(Duration::from_millis(5)).await;
                let mut state = self.state.lock().unwrap();
                match state.sessions.get_mut(id) {
                    Some(remote) => {
                        add(&mut remote.stored[call.file], call.span);
                        (200, json!({"received":call.span.1}))
                    }
                    None => error(404, "session_not_found"),
                }
            }
            Err(reply) => reply,
        };
        override_reply.unwrap_or(Ok(reply))
    }

    /// The reply, or the claimed bytes of a PUT that may go on.
    fn apply(
        &self,
        headers: &hyper::HeaderMap,
        call: &Call,
        id: &str,
        manifest: &Json,
        bytes: &[u8],
    ) -> Result<Vec<Span>, (u16, Json)> {
        let mut state = self.state.lock().unwrap();
        if call.kind == Kind::Begin {
            return Err(self.begin(&mut state, manifest, headers));
        }
        if let Some(remote) = state.done.get(id) {
            assert_eq!(headers["Authorization"], format!("Bearer {}", remote.token));
            return Err(match call.kind {
                Kind::Put => error(409, "session_completed"),
                Kind::Finish => (200, self.receipt()),
                _ => (200, json!({"state":"completed","result":self.receipt()})),
            });
        }
        let Some(remote) = state.sessions.get_mut(id) else {
            return Err(error(404, "session_not_found"));
        };
        if headers["Authorization"] != format!("Bearer {}", remote.token) {
            return Err(error(401, "invalid_upload_token"));
        }
        match call.kind {
            Kind::Put => {
                let (start, end) = call.span;
                assert_eq!(bytes.len() as u64, end - start);
                assert!(*bytes == self.files[call.file].1[start as usize..end as usize]);
                self.claim(remote, call.file, call.span)
            }
            Kind::Status => Err((
                200,
                json!({"id":id,"state":"uploading","files":self.listing(remote)}),
            )),
            Kind::Finish => Err(self.finish(&mut state, id, bytes)),
            Kind::Delete => {
                if remote.open > 0 {
                    return Err(error(409, "upload_busy"));
                }
                state.sessions.remove(id);
                Err((200, json!({ "deleted": id })))
            }
            Kind::Begin => unreachable!(),
        }
    }
}

struct Fixture {
    temp: tempfile::TempDir,
    peer: Arc<Peer>,
    service: Arc<Service>,
    uploads: Arc<Uploads>,
    server: JoinHandle<()>,
    selection: Json,
    onroad: Arc<std::sync::atomic::AtomicBool>,
    gauges: Arc<Mutex<Arc<Gauges>>>,
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.server.abort();
    }
}

fn content(size: u64, seed: u64) -> Vec<u8> {
    (0..size).map(|i| ((i + seed) % 251) as u8).collect()
}

struct Setup {
    count: u64,
    rlog: u64,
    qcamera: u64,
    window: u64,
    sequential: Vec<u64>,
    onroad: bool,
    busy_limit: Duration,
}

fn setup(rlog: u64) -> Setup {
    Setup {
        count: 1,
        rlog,
        qcamera: 0,
        window: WINDOW,
        sequential: Vec::new(),
        onroad: false,
        busy_limit: Duration::from_secs(180),
    }
}

impl Setup {
    async fn start(self, rules: Vec<Act>) -> Fixture {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("segments");
        let mut files = Vec::new();
        if self.qcamera > 0 {
            files.push(("qcamera.ts", content(self.qcamera, 7)));
        }
        files.push(("rlog.zst", content(self.rlog, 0)));
        let segments: Vec<_> = (0..self.count).map(|i| format!("{ROUTE}--{i}")).collect();
        for segment in &segments {
            std::fs::create_dir_all(root.join(segment)).unwrap();
            for (name, content) in &files {
                std::fs::write(root.join(segment).join(name), content).unwrap();
            }
        }
        let digest = |content: &Vec<u8>| hex::encode(Sha256::digest(content));
        let peer = Arc::new(Peer {
            hashes: files.iter().map(|(_, content)| digest(content)).collect(),
            files,
            window: self.window,
            sequential: self.sequential,
            rules: Mutex::new(rules),
            state: Mutex::default(),
        });
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(accept(listener, Arc::clone(&peer)));
        let (mut service, uploads) = paired(&temp, root, port);
        let gauges = Arc::new(Mutex::new(Arc::<Gauges>::default()));
        let shown = Arc::clone(&gauges);
        Arc::get_mut(&mut service).unwrap().test_run = Some(Box::new(move |run| {
            run.busy_limit = self.busy_limit;
            *shown.lock().unwrap() = Arc::clone(&run.gauges);
        }));
        let fixture = Fixture {
            temp,
            peer,
            service,
            uploads,
            server,
            selection: json!({ "segments": segments }),
            onroad: Arc::new(self.onroad.into()),
            gauges,
        };
        fixture.start(None).await;
        fixture
    }

    async fn run(self, rules: Vec<Act>) -> (Fixture, Json) {
        let fixture = self.start(rules).await;
        let result = fixture.result().await;
        (fixture, result)
    }
}

async fn accept(listener: TcpListener, peer: Arc<Peer>) {
    let acceptor = test_acceptor();
    let mut connections = JoinSet::new();
    for connection in 0.. {
        let (stream, _) = listener.accept().await.unwrap();
        let (acceptor, peer) = (acceptor.clone(), Arc::clone(&peer));
        connections.spawn(async move {
            let Ok(stream) = acceptor.accept(stream).await else {
                return;
            };
            let handler = service_fn(move |request| {
                let peer = Arc::clone(&peer);
                async move {
                    let (status, body) = peer
                        .serve(request, connection)
                        .await
                        .map_err(|()| std::io::Error::other("cut"))?;
                    let body = match body {
                        Json::String(page) => page,
                        body => body.to_string(),
                    };
                    let mut response = Response::new(Full::new(Bytes::from(body)));
                    *response.status_mut() = StatusCode::from_u16(status).unwrap();
                    Ok::<_, std::io::Error>(response)
                }
            });
            let _ = hyper::server::conn::http1::Builder::new()
                .serve_connection(TokioIo::new(stream), handler)
                .await;
        });
        while let Some(done) = connections.try_join_next() {
            done.unwrap();
        }
    }
}

/// A paired service whose client trusts the test certificate of `localhost`.
fn paired(temp: &tempfile::TempDir, root: PathBuf, port: u16) -> (Arc<Service>, Arc<Uploads>) {
    let state = temp.path().join("state");
    let credentials: Credentials = serde_json::from_value(json!({
        "url":format!("https://localhost:{port}"),
        "device_id":"1".repeat(32), "device_secret":"2".repeat(64)
    }))
    .unwrap();
    credentials
        .save(&state.join("road_viewer_secret.json"))
        .unwrap();
    let uploads = Uploads::for_test(root.clone(), root.join("unused-worker"), None);
    let mut service = Service::new(root, state, Arc::clone(&uploads));
    let ca = reqwest::Certificate::from_pem(include_bytes!("test_tls/ca.pem")).unwrap();
    let http = client::builder()
        .unwrap()
        .tls_certs_only([ca])
        .resolve("localhost", ([127, 0, 0, 1], port).into())
        .build()
        .unwrap();
    Arc::get_mut(&mut service).unwrap().test_client = Some(http);
    (service, uploads)
}

impl Fixture {
    async fn start(&self, retry_id: Option<&str>) -> String {
        let mut selection = self.selection.clone();
        if let Some(id) = retry_id {
            selection["retry_job_id"] = json!(id);
        }
        let onroad = Arc::clone(&self.onroad);
        let read = Arc::new(move || RuntimeState {
            is_onroad: onroad.load(std::sync::atomic::Ordering::Relaxed),
            ..RuntimeState::default()
        });
        let (status, started) = self
            .service
            .operate_with_state("start", &selection, read)
            .await
            .unwrap();
        assert_eq!(status, StatusCode::OK);
        started["job_id"].as_str().unwrap().to_owned()
    }

    async fn job(&self) -> String {
        self.service
            .control
            .lock()
            .await
            .active
            .as_ref()
            .unwrap()
            .0
            .clone()
    }

    async fn snapshot(&self, id: &str) -> Json {
        let snapshot = self.uploads.snapshot(id.to_owned()).await.unwrap();
        serde_json::from_str(&snapshot.encode().unwrap()).unwrap()
    }

    async fn result(&self) -> Json {
        let (id, task) = self.service.control.lock().await.active.take().unwrap();
        tokio::time::timeout(Duration::from_secs(60), task)
            .await
            .unwrap()
            .unwrap();
        self.snapshot(&id).await["result"].clone()
    }

    fn gauges(&self) -> Arc<Gauges> {
        Arc::clone(&self.gauges.lock().unwrap())
    }

    fn state(&self) -> std::sync::MutexGuard<'_, State> {
        self.peer.state.lock().unwrap()
    }

    /// Everything arrived, was confirmed by its hash and left no session.
    fn assert_uploaded(&self, result: &Json) {
        let count = self.selection["segments"].as_array().unwrap().len();
        assert_eq!(result["uploaded"], count, "{result}");
        assert_eq!(result["unconfirmed_files"], 0, "{result}");
        assert!(self.state().sessions.is_empty());
    }
}

/// Applies `step` to the first `times` requests that match.
fn rule(
    mut times: usize,
    matches: impl Fn(&Call) -> bool + Send + 'static,
    mut step: impl FnMut(&mut State) -> Step + Send + 'static,
) -> Act {
    Box::new(move |state, call| {
        (times > 0 && matches(call)).then(|| {
            times -= 1;
            step(state)
        })
    })
}

fn at(offset: u64) -> impl Fn(&Call) -> bool + Send + 'static {
    move |call| call.kind == Kind::Put && call.span.0 == offset
}

fn is(kind: Kind) -> impl Fn(&Call) -> bool + Send + 'static {
    move |call| call.kind == kind
}

/// The first begin finds these bytes of the last file stored already.
fn holding(peer_files: usize, rows: &'static [Span]) -> Act {
    let mut done = false;
    Box::new(move |state, call| {
        if done || call.kind != Kind::Begin {
            return None;
        }
        done = true;
        state.sessions.insert(
            "f".repeat(32),
            Remote {
                batch: call.batch.clone(),
                segment: call.segment,
                token: String::new(),
                parallel: true,
                streaming: true,
                stored: [vec![Vec::new(); peer_files - 1], vec![rows.to_vec()]].concat(),
                writing: vec![Vec::new(); peer_files],
                open: 0,
            },
        );
        None
    })
}

fn page(status: u16) -> Step {
    Step::Reply(status, Json::String(PAGE.into()))
}

fn sent_bytes(puts: &[Call]) -> u64 {
    puts.iter().map(|call| call.span.1 - call.span.0).sum()
}

#[tokio::test]
async fn one_large_file_uses_four_connections_at_once() {
    let (fixture, result) = setup(24 * MIB + 5).run(Vec::new()).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    let puts = state.puts();
    let connections: HashSet<_> = puts.iter().map(|call| call.connection).collect();
    assert_eq!(state.peak.0, 4);
    assert!(connections.len() >= 4, "{connections:?}");
    // Every byte went out once, in the server's window and size limits.
    assert_eq!(sent_bytes(&puts), 24 * MIB + 5);
    assert_eq!(
        (state.count(Kind::Begin), state.count(Kind::Status)),
        (1, 0)
    );
}

#[tokio::test]
async fn a_broken_connection_costs_only_its_own_chunk() {
    let cut = rule(1, at(MIB), |_| Step::Cut(100_000));
    let (fixture, result) = setup(12 * MIB).run(vec![cut]).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    let puts = state.puts();
    assert_eq!(state.sent((MIB, 2 * MIB)), 2);
    assert_eq!(sent_bytes(&puts), 13 * MIB);
    assert_eq!(puts.iter().filter(|call| call.status != 200).count(), 1);
    assert_eq!(
        (state.count(Kind::Begin), state.count(Kind::Status)),
        (1, 0)
    );
    // The others went on while the broken chunk waited for its retry.
    let broken = puts.iter().position(|call| call.status == 0).unwrap();
    let again = puts.iter().rposition(|call| call.span.0 == MIB).unwrap();
    assert!(again > broken + 3, "{puts:?}");
}

#[tokio::test]
async fn answers_out_of_order_keep_the_digest_and_the_progress_right() {
    let gate = Arc::new(Semaphore::new(0));
    let held = Arc::clone(&gate);
    let hold = rule(1, at(0), move |_| Step::Hold(Arc::clone(&held)));
    let fixture = setup(9 * MIB + 3).start(vec![hold]).await;
    let id = fixture.job().await;
    let mut seen = Vec::new();
    loop {
        let snapshot = fixture.snapshot(&id).await;
        seen.push(snapshot["bytes_current"].as_u64().unwrap_or(0));
        if *seen.last().unwrap() == 8 * MIB + 3 {
            // Everything but the first chunk is stored.
            gate.add_permits(1);
        }
        if snapshot["done"] == true {
            break;
        }
        assert!(seen.len() < 4000, "{seen:?}");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let result = fixture.result().await;
    fixture.assert_uploaded(&result);
    assert!(seen.is_sorted(), "{seen:?}");
    assert!(seen.contains(&(8 * MIB + 3)), "{seen:?}");
    let puts = fixture.state().puts();
    assert_eq!(puts.last().unwrap().span.0, 0);
    assert_eq!(sent_bytes(&puts), 9 * MIB + 3);
}

#[tokio::test]
async fn reconnecting_sends_only_what_the_server_misses() {
    // Only the end is stored.
    let rules = vec![holding(1, &[(4 * MIB, 6 * MIB)])];
    let (fixture, result) = setup(6 * MIB).run(rules).await;
    fixture.assert_uploaded(&result);
    let puts = fixture.state().puts();
    assert_eq!(sent_bytes(&puts), 4 * MIB);
    assert!(puts.iter().all(|call| call.span.1 <= 4 * MIB));

    // All is stored: nothing to send, but the digest is still computed.
    let rules = vec![holding(1, &[(0, 6 * MIB)])];
    let (fixture, result) = setup(6 * MIB).run(rules).await;
    fixture.assert_uploaded(&result);
    assert_eq!(fixture.state().count(Kind::Put), 0);
}

#[tokio::test]
async fn ranges_the_server_lost_are_sent_again_after_reconnecting() {
    let last = |call: &Call| call.kind == Kind::Put && call.span.1 == 6 * MIB;
    let lose = rule(1, last, |state| {
        let remote = state.only();
        remote.stored[0] = vec![(0, MIB)];
        remote.token = "rotated".into();
        Step::Go
    });
    let (fixture, result) = setup(6 * MIB).run(vec![lose]).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    assert_eq!(state.count(Kind::Begin), 2);
    assert_eq!(state.sent((0, MIB)), 1);
    assert!(sent_bytes(&state.puts()) > 6 * MIB);
}

#[tokio::test]
async fn a_late_answer_of_the_lost_session_does_not_count() {
    let gate = Arc::new(Semaphore::new(0));
    let (held, open) = (Arc::clone(&gate), Arc::clone(&gate));
    // The second chunk is answered with 200 only after the first one has
    // learned that the session is gone.
    let hold = rule(1, at(MIB), move |_| Step::Hold(Arc::clone(&held)));
    let drop_session = rule(1, at(0), move |state| {
        let old = state.only().clone();
        state.sessions.clear();
        // The PUTs in flight still find their session under the old ID.
        state.sessions.insert(
            format!("{:032x}", 1),
            Remote {
                batch: "gone".into(),
                ..old
            },
        );
        open.add_permits(1);
        refuse(404, "session_not_found")
    });
    let fixture = setup(4 * MIB).start(vec![hold, drop_session]).await;
    let result = fixture.result().await;
    assert_eq!(result["uploaded"], 1, "{result}");
    assert_eq!(result["unconfirmed_files"], 0, "{result}");
    let state = fixture.state();
    let again = state
        .calls
        .iter()
        .rposition(|call| call.kind == Kind::Begin);
    let (before, after) = state.calls.split_at(again.unwrap());
    let late = before.iter().find(|call| call.span.0 == MIB).unwrap();
    assert_eq!(late.status, 200);
    // The new session has nothing, so all of it goes out again.
    let after: Vec<_> = after
        .iter()
        .filter(|call| call.kind == Kind::Put)
        .cloned()
        .collect();
    assert_eq!(sent_bytes(&after), 4 * MIB);
    assert_eq!(state.count(Kind::Begin), 2);
}

#[tokio::test]
async fn a_one_byte_gap_is_sent_with_the_stored_bytes_behind_it() {
    let rules = vec![holding(1, &[(0, 3 * MIB), (3 * MIB + 1, 8 * MIB)])];
    let (fixture, result) = setup(8 * MIB).run(rules).await;
    fixture.assert_uploaded(&result);
    let spans: Vec<_> = fixture
        .state()
        .puts()
        .iter()
        .map(|call| call.span)
        .collect();
    assert_eq!(spans, [(3 * MIB, 3 * MIB + MIN)]);
}

#[tokio::test]
async fn malformed_sessions_are_refused_on_begin_and_on_status() {
    type Damage = fn(&mut Json);
    let cases: [Damage; 4] = [
        |reply| drop(reply["files"][0].as_object_mut().unwrap().remove("ranges")),
        |reply| reply["files"][0]["ranges"] = json!([[0, 65536.0]]),
        |reply| {
            reply["files"][0]["ranges"] = json!([[0, 65536], [65536, 131072]]);
            reply["files"][0]["received"] = json!(65536);
        },
        |reply| reply["files"][0]["received"] = json!(17),
    ];
    let runs = cases.into_iter().flat_map(|damage| {
        [Kind::Begin, Kind::Status].map(|kind| async move {
            let name = format!("{ROUTE}--0--rlog.zst");
            let mut reply = json!({"id":"a".repeat(32),"token":"fixture","state":"uploading",
                "chunk_size":8 * MIB,"checksum_mode":"sha256-stream","parallel_chunks":true,
                "max_parallel_chunks":5,"chunk_window":WINDOW,"min_chunk_size":MIN,
                "files":[{"index":0,"name":name,"size":2 * MIB,"received":65536,"ranges":[[0, 65536]]}]});
            damage(&mut reply);
            let mut rules = vec![rule(1, is(kind), move |_| Step::Reply(200, reply.clone()))];
            if kind == Kind::Status {
                rules.push(rule(1, at(0), |_| refuse(409, "chunk_window_exceeded")));
            }
            let (fixture, result) = setup(2 * MIB).run(rules).await;
            assert_eq!(result["error"], "invalid_response", "{kind:?} {result}");
            let state = fixture.state();
            assert_eq!(state.count(Kind::Finish), 0);
            assert_eq!(state.count(Kind::Put) > 0, kind == Kind::Status);
        })
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn a_waiting_chunk_the_server_has_is_not_sent_again() {
    // The answer to the first chunk is lost, and before its retry another
    // chunk makes the client ask for the ranges.
    let lost = rule(1, at(0), |_| Step::GoThen(502, Json::String(PAGE.into())));
    let mut answered = false;
    let window = Box::new(move |state: &mut State, call: &Call| {
        let lost = state.calls.iter().any(|call| call.status == 502);
        if answered || !lost || call.kind != Kind::Put || call.span.0 == 0 {
            return None;
        }
        answered = true;
        Some(refuse(409, "chunk_window_exceeded"))
    });
    let (fixture, result) = setup(24 * MIB).run(vec![lost, window]).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    assert_eq!(
        state.puts().iter().filter(|call| call.span.0 == 0).count(),
        1
    );
    assert_eq!(
        (state.count(Kind::Begin), state.count(Kind::Status)),
        (1, 1)
    );
}

/// Statuses the PUT retries by itself, next to the ones that look alike but
/// concern the session.
#[tokio::test]
async fn put_answers_are_told_apart_by_code_before_status() {
    let runs = [
        (refuse(503, "upload_busy"), "upload_busy", 1),
        (refuse(409, "upload_busy"), "upload_busy", 1),
        (page(503), "http", 1),
        (page(404), "http", 1),
        (page(429), "http", 1),
        (page(524), "http", 1),
        (refuse(400, "invalid_chunk"), "http", 1),
        (Step::Mute, "other", 1),
        (page(200), "invalid_response", 1),
        // These two begin the batch again under the same ID.
        (refuse(404, "session_not_found"), "http", 2),
        (refuse(401, "invalid_upload_token"), "http", 2),
    ]
    .map(|(step, kind, begins)| async move {
        let mut step = Some(step);
        let rules = vec![rule(1, at(0), move |_| step.take().unwrap())];
        let (fixture, result) = setup(3 * MIB).run(rules).await;
        fixture.assert_uploaded(&result);
        let counts = &result["diagnostics"]["counts"];
        let total: u64 = counts
            .as_object()
            .unwrap()
            .values()
            .map(|n| n.as_u64().unwrap())
            .sum();
        assert_eq!(total, 1, "{kind} {counts}");
        // A connection closed without an answer may be read either way.
        if kind != "other" {
            assert_eq!(counts[kind], 1, "{counts}");
        }
        let state = fixture.state();
        assert_eq!(state.count(Kind::Begin), begins, "{kind}");
        let batches: HashSet<_> = state.calls.iter().map(|call| &call.batch).collect();
        assert_eq!(batches.len(), 1);
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn put_answers_that_end_the_upload() {
    let runs = [
        // error, code shown, PUTs of the chunk, DELETEs
        (refuse(400, "invalid_chunk"), 9, "invalid_chunk", 2, 0),
        (refuse(400, "invalid_offset"), 9, "invalid_offset", 1, 0),
        (
            refuse(413, "request_too_large"),
            9,
            "request_too_large",
            1,
            0,
        ),
        (refuse(409, "offset_conflict"), 9, "file_changed", 1, 1),
        (
            refuse(507, "insufficient_disk_space"),
            9,
            "insufficient_disk_space",
            1,
            1,
        ),
        (
            refuse(500, "storage_error"),
            9,
            "insufficient_disk_space",
            1,
            1,
        ),
    ]
    .map(|(step, times, code, puts, deletes)| async move {
        let Step::Reply(status, body) = step else {
            unreachable!()
        };
        let reply = move |_: &mut State| Step::Reply(status, body.clone());
        let (fixture, result) = setup(8 * MIB).run(vec![rule(times, at(0), reply)]).await;
        assert_eq!(result["error"], code, "{result}");
        let state = fixture.state();
        let tries = state.puts().iter().filter(|call| call.span.0 == 0).count();
        assert_eq!(tries, puts, "{code}");
        assert_eq!(state.deleted(), deletes, "{code}");
        assert_eq!(state.count(Kind::Finish), 0);
        // What the server has is kept for a later retry, or gone for good.
        assert_eq!(state.sessions.len(), 1 - deletes);
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn an_expired_session_restarts_once_as_a_new_batch() {
    let expire = |times| {
        rule(times, at(0), |state| {
            state.sessions.clear();
            refuse(410, "session_expired")
        })
    };
    let (fixture, result) = setup(3 * MIB).run(vec![expire(1)]).await;
    fixture.assert_uploaded(&result);
    let begins = |fixture: &Fixture| {
        let state = fixture.state();
        let begins = state.calls.iter().filter(|call| call.kind == Kind::Begin);
        begins.map(|call| call.batch.clone()).collect::<Vec<_>>()
    };
    let batches = begins(&fixture);
    assert_eq!(batches.len(), 2);
    assert_ne!(batches[0], batches[1]);

    let (fixture, result) = setup(3 * MIB).run(vec![expire(9)]).await;
    assert_eq!(result["error"], "session_expired", "{result}");
    assert_eq!(begins(&fixture).len(), 2);
}

#[tokio::test]
async fn refused_registrations_follow_the_state_of_the_session() {
    let mismatch = || refuse(422, "checksum_mismatch");
    let runs: [(&str, Act, [usize; 5]); 7] = [
        // begins, batches, finishes, status requests, DELETEs
        (
            "busy",
            rule(2, is(Kind::Finish), |_| refuse(409, "upload_busy")),
            [1, 1, 3, 0, 0],
        ),
        (
            "500",
            rule(1, is(Kind::Finish), |_| refuse(500, "storage_error")),
            [1, 1, 2, 0, 0],
        ),
        (
            "html 404",
            rule(1, is(Kind::Finish), |_| page(404)),
            [1, 1, 2, 0, 0],
        ),
        (
            "401",
            rule(1, is(Kind::Finish), |_| refuse(401, "invalid_upload_token")),
            [2, 1, 2, 0, 0],
        ),
        (
            "422 and the session is gone",
            rule(1, is(Kind::Finish), move |state| {
                state.sessions.clear();
                mismatch()
            }),
            [2, 2, 2, 1, 0],
        ),
        (
            "422 and the session stays",
            rule(1, is(Kind::Finish), move |_| mismatch()),
            [2, 2, 2, 1, 1],
        ),
        (
            "incomplete",
            rule(1, is(Kind::Finish), |state| {
                state.only().stored[0] = vec![(0, MIB), (2 * MIB, 3 * MIB)];
                Step::Go
            }),
            [2, 1, 2, 0, 0],
        ),
    ];
    let runs = runs.map(|(name, act, expected)| async move {
        let (fixture, result) = setup(3 * MIB).run(vec![act]).await;
        fixture.assert_uploaded(&result);
        let state = fixture.state();
        let batches: HashSet<_> = state.calls.iter().map(|call| call.batch.as_str()).collect();
        let batches = batches.iter().filter(|batch| !batch.is_empty()).count();
        let counts = [Kind::Finish, Kind::Status, Kind::Delete].map(|kind| state.count(kind));
        let begins = state.count(Kind::Begin);
        assert_eq!(
            [begins, batches, counts[0], counts[1], counts[2]],
            expected,
            "{name}"
        );
        let again = if name == "incomplete" { MIB } else { 0 };
        let rounds = if expected[1] == 2 { 2 } else { 1 };
        assert_eq!(
            sent_bytes(&state.puts()),
            rounds * 3 * MIB + again,
            "{name}"
        );
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn a_lost_registration_answer_is_looked_up_before_finishing_again() {
    use Kind::{Begin, Finish, Status};
    let lost = || rule(1, is(Finish), |_| Step::Mute);
    let gone = || rule(1, is(Status), |_| refuse(404, "session_not_found"));
    let cut = || rule(1, is(Finish), |_| Step::Cut(0));
    let away = || rule(1, is(Status), |_| page(502));
    let runs: [(Vec<Act>, &[Kind]); 4] = [
        // Registered: the session still tells, or only its batch does.
        (vec![lost()], &[Begin, Finish, Status]),
        (vec![lost(), gone()], &[Begin, Finish, Status, Begin]),
        // Not registered, or not known: finish again.
        (vec![cut()], &[Begin, Finish, Status, Finish]),
        (vec![lost(), away()], &[Begin, Finish, Status, Finish]),
    ];
    let runs = runs.map(|(rules, order)| async move {
        let (fixture, result) = setup(3 * MIB).run(rules).await;
        fixture.assert_uploaded(&result);
        let state = fixture.state();
        assert_eq!(state.order(), order);
        assert_eq!(sent_bytes(&state.puts()), 3 * MIB);
        let batches: HashSet<_> = state.calls.iter().map(|call| &call.batch).collect();
        assert_eq!(batches.iter().filter(|batch| !batch.is_empty()).count(), 1);
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn only_a_422_is_taken_for_a_refused_checksum() {
    use Kind::{Begin, Delete, Finish, Status};
    // 409 comes while the server is registering. The session stays as it is.
    let act = rule(9, is(Finish), |_| refuse(409, "checksum_mismatch"));
    let (fixture, result) = setup(MIB).run(vec![act]).await;
    assert_eq!(result["error"], "checksum_mismatch", "{result}");
    assert_eq!(fixture.state().order(), [Begin, Finish]);

    // The token is refused after a 422: a new one, then the same question.
    let rules = vec![
        rule(1, is(Finish), |_| refuse(422, "checksum_mismatch")),
        rule(1, is(Status), |_| refuse(401, "invalid_upload_token")),
    ];
    let (fixture, result) = setup(MIB).run(rules).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    let order = [Begin, Finish, Status, Begin, Status, Delete, Begin, Finish];
    assert_eq!(state.order(), order);
    let begins: Vec<_> = state
        .calls
        .iter()
        .filter(|call| call.kind == Begin)
        .collect();
    assert_eq!(begins[0].batch, begins[1].batch);
    assert_ne!(begins[1].batch, begins[2].batch);
}

#[tokio::test]
async fn no_request_outlasts_the_time_for_busy_answers() {
    use Kind::{Delete, Finish, Put, Status};
    // Busy first, then no answer at all: the request must be given up in time.
    let stuck = |kind: Kind| -> Act {
        let mut met = false;
        Box::new(move |_, call| {
            (call.kind == kind && call.span.0 == 0).then(|| {
                if std::mem::replace(&mut met, true) {
                    Step::Hold(Arc::new(Semaphore::new(0)))
                } else {
                    refuse(409, "upload_busy")
                }
            })
        })
    };
    let busy = |kind| rule(99, is(kind), |_| refuse(409, "upload_busy"));
    let refused = || rule(1, is(Finish), |_| refuse(422, "checksum_mismatch"));
    let receipt = json!({"state":"completed","result":{"logs":[],"updated":[],"duplicates":[]}});
    let known = rule(1, is(Status), move |_| Step::Reply(200, receipt.clone()));
    let runs: [(&str, Vec<Act>, usize, bool); 7] = [
        // name, rules, status requests, uploaded
        ("busy finish", vec![busy(Finish)], 1, false),
        ("stuck finish", vec![stuck(Finish)], 1, false),
        ("finish that ended", vec![busy(Finish), known], 1, true),
        ("busy DELETE", vec![refused(), busy(Delete)], 2, false),
        ("stuck DELETE", vec![refused(), stuck(Delete)], 2, false),
        ("busy PUT", vec![busy(Put)], 0, false),
        ("stuck PUT", vec![stuck(Put)], 0, false),
    ];
    let runs = runs.map(|(name, rules, asked, uploaded)| async move {
        let limit = Duration::from_millis(1500);
        let start = std::time::Instant::now();
        let setup = Setup {
            busy_limit: limit,
            ..setup(MIB)
        };
        let (fixture, result) = setup.run(rules).await;
        let elapsed = start.elapsed();
        // Uncut, the stuck requests would take 45 to 180 seconds.
        let most = Duration::from_secs(15);
        assert!(elapsed >= limit && elapsed < most, "{name} {elapsed:?}");
        assert_eq!(result["uploaded"], usize::from(uploaded), "{name} {result}");
        if !uploaded {
            assert_eq!(result["error"], "upload_busy", "{name}");
        }
        let state = fixture.state();
        assert_eq!(state.count(Status), asked, "{name}");
        // What arrived stays for a later retry.
        assert_eq!(state.sessions.len(), 1, "{name}");
        if asked > 0 {
            assert_eq!(state.calls.last().unwrap().kind, Status, "{name}");
        }
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn a_sequential_finish_is_looked_up_too_when_its_time_is_up() {
    let receipt = json!({"state":"completed","result":{"logs":[],"updated":[],"duplicates":[]}});
    let setup = Setup {
        sequential: vec![0],
        busy_limit: Duration::from_millis(300),
        ..setup(MIB)
    };
    let rules = vec![
        rule(99, is(Kind::Finish), |_| refuse(409, "upload_busy")),
        rule(1, is(Kind::Status), move |_| {
            Step::Reply(200, receipt.clone())
        }),
    ];
    let (fixture, result) = setup.run(rules).await;
    assert_eq!(result["uploaded"], 1, "{result}");
    assert_eq!(fixture.state().order().last(), Some(&Kind::Status));
}

#[tokio::test]
async fn only_200_counts_as_stored() {
    for status in [201, 202] {
        let mut done = false;
        let act: Act = Box::new(move |_, call| {
            let first =
                call.kind == Kind::Put && !std::mem::replace(&mut done, call.kind == Kind::Put);
            first.then(|| Step::Reply(status, json!({"received":call.span.1})))
        });
        let (fixture, result) = setup(MIB).run(vec![act]).await;
        fixture.assert_uploaded(&result);
        let state = fixture.state();
        assert_eq!(state.sent((0, MIB)), 2);
        // Nothing was booked for it, so the server never had to correct us.
        assert_eq!(state.order(), [Kind::Begin, Kind::Finish]);
        drop(state);

        let act: Act = Box::new(move |_, call| {
            let reply = json!({"received":call.span.1});
            (call.kind == Kind::Put).then_some(Step::Reply(status, reply))
        });
        let setup = Setup {
            sequential: vec![0],
            ..setup(MIB)
        };
        let (_fixture, result) = setup.run(vec![act]).await;
        assert_eq!(result["error"], "invalid_response", "{result}");
        assert_eq!(result["bytes_received"], 0, "{result}");
    }
}

#[tokio::test]
async fn a_begin_ahead_of_its_turn_counts_as_an_attempt() {
    let second = |call: &Call| call.kind == Kind::Begin && call.segment == 1;
    let act = rule(99, second, |_| page(502));
    let two = Setup {
        count: 2,
        ..setup(MIB)
    };
    let (fixture, result) = two.run(vec![act]).await;
    assert_eq!(result["error"], "invalid_response", "{result}");
    let state = fixture.state();
    let begins = state.calls.iter().filter(|call| second(call)).count();
    assert_eq!(begins, 7);
}

#[tokio::test]
async fn a_begin_whose_busy_time_passed_in_the_queue_is_not_sent_again() {
    let second = |call: &Call| call.kind == Kind::Begin && call.segment == 1;
    let gate = Arc::new(Semaphore::new(0));
    let (held, open) = (Arc::clone(&gate), gate);
    let rules = vec![
        rule(1, second, |_| refuse(409, "upload_busy")),
        rule(1, at(0), move |_| Step::Hold(Arc::clone(&held))),
    ];
    let two = Setup {
        count: 2,
        busy_limit: Duration::from_millis(300),
        ..setup(MIB)
    };
    let fixture = two.start(rules).await;
    while !fixture.state().calls.iter().any(second) {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    tokio::time::sleep(Duration::from_millis(400)).await;
    open.add_permits(1);
    let result = fixture.result().await;
    // The batch before it is registered all the same.
    assert_eq!(result["uploaded"], 1, "{result}");
    assert_eq!(result["error"], "upload_busy", "{result}");
    let state = fixture.state();
    assert_eq!(state.calls.iter().filter(|call| second(call)).count(), 1);
}

#[tokio::test]
async fn a_busy_chunk_gives_up_in_time_without_a_free_connection() {
    // The retry of the first chunk finds all four connections stuck.
    let stuck = Arc::new(Semaphore::new(0));
    let rules = vec![
        rule(1, at(0), |_| refuse(409, "upload_busy")),
        rule(99, is(Kind::Put), move |_| Step::Hold(Arc::clone(&stuck))),
    ];
    let limit = Duration::from_millis(1500);
    let setup = Setup {
        busy_limit: limit,
        ..setup(9 * MIB)
    };
    let start = std::time::Instant::now();
    let (fixture, result) = setup.run(rules).await;
    // The stuck PUTs themselves would go on for 120 seconds.
    assert!(start.elapsed() >= limit && start.elapsed() < limit * 10);
    assert_eq!(result["error"], "upload_busy", "{result}");
    let state = fixture.state();
    assert_eq!(state.peak.0, 4);
    assert_eq!(
        state.puts().iter().filter(|call| call.span.0 == 0).count(),
        1
    );
}

/// The owner wants uploads as fast while driving as when parked.
#[tokio::test]
async fn driving_does_not_hold_back_the_hashing_of_stored_files() {
    let whole = |state: &mut State, call: &Call| {
        if call.kind == Kind::Begin {
            let id = format!("{:032x}", 1000 + call.segment);
            let stored = Remote {
                batch: call.batch.clone(),
                segment: call.segment,
                token: String::new(),
                parallel: true,
                streaming: true,
                stored: vec![vec![(0, 8 * MIB)]],
                writing: vec![Vec::new()],
                open: 0,
            };
            state.sessions.entry(id).or_insert(stored);
        }
        None
    };
    let setup = Setup {
        count: 3,
        onroad: true,
        ..setup(8 * MIB)
    };
    let (fixture, result) = setup.run(vec![Box::new(whole)]).await;
    fixture.assert_uploaded(&result);
    assert_eq!(fixture.state().count(Kind::Put), 0);
    let gauges = fixture.gauges();
    let hashing = gauges.hashing.lock().unwrap();
    // The three batches read at the same time, and every file once.
    assert_eq!(hashing.peak.0, 3);
    assert_eq!(hashing.total as u64, 24 * MIB);
}

#[tokio::test]
async fn a_completed_session_met_by_a_put_ends_with_its_result() {
    let act = rule(1, at(0), |_| refuse(409, "session_completed"));
    let done = json!({"state":"completed","result":{"logs":[],"updated":[],"duplicates":[]}});
    let status = rule(1, is(Kind::Status), move |_| Step::Reply(200, done.clone()));
    let (_fixture, result) = setup(MIB).run(vec![act, status]).await;
    assert_eq!(result["uploaded"], 1, "{result}");
}

#[tokio::test]
async fn five_resyncs_without_progress_end_the_upload() {
    let runs = [
        (Kind::Put, 401, "invalid_upload_token", [6, 0]),
        (Kind::Put, 409, "chunk_window_exceeded", [1, 5]),
        (Kind::Finish, 409, "incomplete_upload", [6, 0]),
    ]
    .map(|(kind, status, code, [begins, asked])| async move {
        let act = rule(usize::MAX, is(kind), move |_| refuse(status, code));
        let (fixture, result) = setup(MIB).run(vec![act]).await;
        assert_eq!(result["error"], code, "{result}");
        let state = fixture.state();
        assert_eq!(state.count(kind), 6, "{code}");
        assert_eq!(
            [state.count(Kind::Begin), state.count(Kind::Status)],
            [begins, asked]
        );
    });
    futures_util::future::join_all(runs).await;
}

#[tokio::test]
async fn mixed_sessions_share_the_payload_memory() {
    let setup = Setup {
        count: 3,
        rlog: 17 * MIB,
        qcamera: 17 * MIB,
        sequential: vec![0, 1],
        ..setup(0)
    };
    // Slow answers keep the PUTs in flight together.
    let slow: Act = Box::new(|_, call| {
        let gate = Arc::new(Semaphore::new(0));
        let open = Arc::clone(&gate);
        (call.kind == Kind::Put).then(|| {
            tokio::spawn(async move {
                tokio::time::sleep(Duration::from_millis(60)).await;
                open.add_permits(1);
            });
            Step::Hold(gate)
        })
    });
    let (fixture, result) = setup.run(vec![slow]).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    assert!(state.peak.0 <= 4, "{:?}", state.peak);
    // Three sequential chunks of 8 MiB fill the memory, so a fourth PUT waits.
    assert!(
        (20 * MIB..=24 * MIB).contains(&state.peak.1),
        "{:?}",
        state.peak
    );
    // Two sequential batches and the parallel one were sending together.
    assert_eq!(state.together, 3);
    // The same on the client, from each buffer's allocation to its release.
    let gauges = fixture.gauges();
    let payload = gauges.payload.lock().unwrap();
    assert!(payload.peak.1 as u64 <= 24 * MIB, "{:?}", payload.peak);
    assert!(payload.peak.1 as u64 >= 20 * MIB, "{:?}", payload.peak);
    assert_eq!(payload.now, (0, 0));
    assert_eq!(payload.total as u64, 6 * 17 * MIB);
}

#[tokio::test]
async fn canceling_ends_the_puts_before_the_session() {
    let held = Arc::new(Semaphore::new(0));
    let hold = rule(9, is(Kind::Put), move |_| Step::Hold(Arc::clone(&held)));
    let fixture = setup(8 * MIB).start(vec![hold]).await;
    while fixture.state().active.0 < 4 {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let id = fixture.job().await;
    fixture.uploads.cancel(id).await.unwrap();
    let result = fixture.result().await;
    assert_eq!(result["canceled"], true, "{result}");
    let state = fixture.state();
    // The server may still be busy with the PUTs when the first DELETE arrives.
    let last = state.calls.last().unwrap();
    assert_eq!((last.kind, last.status), (Kind::Delete, 200));
    assert_eq!(state.count(Kind::Finish), 0);
    assert!(state.sessions.is_empty());
}

#[tokio::test]
async fn driving_uses_all_connections_and_large_chunks() {
    let setup = Setup {
        onroad: true,
        ..setup(24 * MIB)
    };
    let (fixture, result) = setup.run(Vec::new()).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    assert_eq!(state.peak.0, 4);
    let puts = state.puts();
    assert_eq!(sent_bytes(&puts), 24 * MIB);
    let largest = puts.iter().map(|call| call.span.1 - call.span.0).max();
    assert_eq!(largest, Some(4 * MIB));
    let gauges = fixture.gauges();
    assert!(gauges.payload.lock().unwrap().peak.1 as u64 <= 24 * MIB);
}

#[tokio::test]
async fn a_source_that_changes_ends_the_upload_and_the_session() {
    let held = Arc::new(Semaphore::new(0));
    let open = Arc::clone(&held);
    let hold = rule(1, at(0), move |_| Step::Hold(Arc::clone(&held)));
    let fixture = setup(40 * MIB).start(vec![hold]).await;
    while fixture.state().active.0 < 1 {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    let path = fixture
        .temp
        .path()
        .join(format!("segments/{ROUTE}--0/rlog.zst"));
    let file = std::fs::OpenOptions::new().append(true).open(path).unwrap();
    std::io::Write::write_all(&mut &file, b"more").unwrap();
    open.add_permits(1);
    let result = fixture.result().await;
    assert_eq!(result["error"], "file_changed", "{result}");
    let state = fixture.state();
    assert_eq!((state.deleted(), state.count(Kind::Finish)), (1, 0));
}

#[tokio::test]
async fn a_small_window_is_filled_from_the_front() {
    let setup = Setup {
        window: 2 * MIB,
        ..setup(12 * MIB)
    };
    let (fixture, result) = setup.run(Vec::new()).await;
    fixture.assert_uploaded(&result);
    let state = fixture.state();
    assert_eq!(sent_bytes(&state.puts()), 12 * MIB);
    assert!(state.puts().iter().all(|call| call.status == 200));
}

/// Relays TLS connections to the plain port of the real server. The second
/// and the fourth connection break while a chunk is on its way.
async fn relay(listener: TcpListener, port: u16) {
    let acceptor = test_acceptor();
    let mut connections = JoinSet::new();
    for number in 1.. {
        let (stream, _) = listener.accept().await.unwrap();
        let acceptor = acceptor.clone();
        connections.spawn(async move {
            use tokio::io::{copy, split, AsyncReadExt};
            let Ok(stream) = acceptor.accept(stream).await else {
                return;
            };
            let server = tokio::net::TcpStream::connect(("127.0.0.1", port))
                .await
                .unwrap();
            let (from_client, mut to_client) = split(stream);
            let (mut from_server, mut to_server) = split(server);
            let limit = if [2, 4].contains(&number) {
                1_300_000
            } else {
                u64::MAX
            };
            let mut from_client = from_client.take(limit);
            tokio::select! {
                _ = copy(&mut from_client, &mut to_server) => {}
                _ = copy(&mut from_server, &mut to_client) => {}
            }
        });
    }
}

#[tokio::test]
#[ignore = "requires ROAD_VIEWER_SERVER, the roadviewer-hars binary of a source tree"]
async fn uploads_to_the_real_server() {
    let binary = PathBuf::from(std::env::var_os("ROAD_VIEWER_SERVER").expect("server binary"));
    let web = binary.ancestors().nth(3).unwrap().join("web");
    let temp = tempfile::tempdir().unwrap();
    let mut ports = [0; 2];
    for port in &mut ports {
        let free = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        *port = free.local_addr().unwrap().port();
    }
    let [ui, device] = ports;
    let _server = tokio::process::Command::new(&binary)
        .env("HARS_DATA", temp.path().join("server"))
        .env("HARS_WEB", web)
        .env("HARS_INGRESS_ONLY", "0")
        .env("HARS_BIND", format!("127.0.0.1:{ui}"))
        .env("HARS_DEVICE_BIND", format!("127.0.0.1:{device}"))
        .stdout(std::process::Stdio::null())
        .kill_on_drop(true)
        .spawn()
        .unwrap();
    let plain = reqwest::Client::new();
    let mut tries = 0;
    let pairing = loop {
        let request = plain
            .post(format!(
                "http://127.0.0.1:{ui}/api/settings/devices/pairing"
            ))
            .header("X-RoadViewer-Request", "1");
        match request.send().await {
            Ok(reply) => break reply.text().await.unwrap(),
            Err(_) if tries < 100 => tokio::time::sleep(Duration::from_millis(100)).await,
            Err(error) => panic!("{error}"),
        }
        tries += 1;
    };
    let pairing: Json = serde_json::from_str(&pairing).unwrap();

    let root = temp.path().join("segments");
    let segments: Vec<_> = (0..3).map(|i| format!("{ROUTE}--{i}")).collect();
    for (seed, segment) in segments.iter().enumerate() {
        std::fs::create_dir_all(root.join(segment)).unwrap();
        for (name, size) in [("rlog.zst", 11 * MIB + 17), ("qcamera.ts", 3 * MIB)] {
            let content = content(size, seed as u64 * 13 + size);
            std::fs::write(root.join(segment).join(name), content).unwrap();
        }
    }
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let front = listener.local_addr().unwrap().port();
    let relay = tokio::spawn(relay(listener, device));
    let (service, uploads) = paired(&temp, root, front);
    let pair = json!({"url":format!("https://localhost:{front}"),"code":pairing["code"]});
    service.operate("pair", &pair).await.unwrap();
    let selection = json!({ "segments": segments });
    let (_, started) = service.operate("start", &selection).await.unwrap();
    let (id, task) = service.control.lock().await.active.take().unwrap();
    assert_eq!(started["job_id"], id);
    tokio::time::timeout(Duration::from_secs(50), task)
        .await
        .unwrap()
        .unwrap();
    let snapshot = uploads.snapshot(id).await.unwrap().encode().unwrap();
    let result = serde_json::from_str::<Json>(&snapshot).unwrap()["result"].clone();
    println!("{result}");
    assert_eq!(result["uploaded"], 3, "{result}");
    // The server's own digests match the ones computed here.
    assert_eq!(result["unconfirmed_files"], 0, "{result}");
    relay.abort();
}
