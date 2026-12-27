mod client;
mod diagnostics;
mod ledger;
pub(super) use ledger::SegmentSnapshot;
mod salvage;
mod source;
mod transfer;

use self::{
    client::{Credentials, Fault, Result, CANCELED, LOCAL_FILE},
    source::{Options, Summary},
    transfer::{Checkpoint, Run},
};
use super::{delete::RuntimeState, Uploads};
use crate::{
    http::{Body, RequestBody},
    http_response::{json_response, text},
    Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use openpilot_dashcam_upload::{catalog, state::Finish, worker::clock};
use serde_json::{json, Value as Json};
use std::{
    collections::{HashSet, VecDeque},
    path::PathBuf,
    sync::{Arc, Mutex},
};
use tokio::{sync::Mutex as AsyncMutex, task::JoinHandle};

pub(crate) type ReadState = Arc<dyn Fn() -> RuntimeState + Send + Sync>;

fn offroad(runtime: &RuntimeState) -> bool {
    !runtime.state_unavailable && !runtime.is_onroad
}

/// Lets a test change a run's limits and keep its gauges.
#[cfg(test)]
type AdjustRun = Box<dyn Fn(&mut Run) + Send + Sync>;

const RETRY_UNAVAILABLE: Fault = Fault("retry_unavailable");
const SETTINGS: Fault = Fault("local_settings_error");
const DISCONNECTED: Fault = Fault("disconnected");

struct Retry {
    id: String,
    checkpoint: Arc<Checkpoint>,
    expired: bool,
}

#[derive(Default)]
struct Control {
    active: Option<(String, JoinHandle<()>)>,
    closed: bool,
}

pub struct Service {
    root: PathBuf,
    path: PathBuf,
    ledger: Arc<ledger::Store>,
    staging: Arc<salvage::Staging>,
    uploads: Arc<Uploads>,
    control: AsyncMutex<Control>,
    retries: Mutex<VecDeque<Retry>>,
    error: Mutex<Option<Fault>>,
    #[cfg(test)]
    test_client: Option<reqwest::Client>,
    #[cfg(test)]
    test_run: Option<AdjustRun>,
}

impl Service {
    pub fn new(root: PathBuf, state: PathBuf, uploads: Arc<Uploads>) -> Arc<Self> {
        Arc::new(Self {
            root,
            path: state.join("road_viewer_secret.json"),
            staging: Arc::new(salvage::Staging::new(state.join("rv-salvage-tmp"))),
            ledger: Arc::new(ledger::Store::new(state.join("road_viewer_uploaded.json"))),
            uploads,
            control: AsyncMutex::default(),
            retries: Mutex::default(),
            error: Mutex::default(),
            #[cfg(test)]
            test_client: None,
            #[cfg(test)]
            test_run: None,
        })
    }

    fn http(&self) -> Result<reqwest::Client> {
        #[cfg(test)]
        if let Some(http) = &self.test_client {
            return Ok(http.clone());
        }
        client::builder()?.build().map_err(|_| Fault("tls_error"))
    }

    fn set_error(&self, error: Option<Fault>) {
        *self
            .error
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) =
            error.filter(|fault| *fault != client::STALE_TIMESTAMP);
    }

    fn retries(&self) -> std::sync::MutexGuard<'_, VecDeque<Retry>> {
        self.retries
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    async fn stop(&self, control: &mut Control) {
        if let Some((id, task)) = control.active.as_mut() {
            let _ = self.uploads.cancel(id.clone()).await;
            let _ = task.await;
        }
        control.active = None;
    }

    pub async fn shutdown(&self) {
        let mut control = self.control.lock().await;
        control.closed = true;
        if tokio::time::timeout(std::time::Duration::from_secs(45), self.stop(&mut control))
            .await
            .is_err()
        {
            if let Some((_, task)) = control.active.take() {
                task.abort();
                let _ = task.await;
            }
        }
    }

    fn status(&self) -> Json {
        self.status_at(std::time::SystemTime::now())
    }

    fn status_at(&self, now: std::time::SystemTime) -> Json {
        let credentials = match Credentials::load(&self.path) {
            Ok(value) => value,
            Err(error) => return json!({"state":"re_pair_required","error":error.0,"url":""}),
        };
        let error = self
            .error
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            // Keep remote clock failures on the job only. Recheck local time
            // on every status read without changing the pairing state.
            .or_else(|| {
                credentials
                    .as_ref()
                    .and_then(|_| client::timestamp(now).err())
            })
            .map_or("", |error| error.0);
        let state = match (&credentials, error) {
            (None, _) => "disconnected",
            (_, "invalid_device") => "revoked_or_unknown",
            (_, "invalid_authentication" | "invalid_signature") => "authentication_failed",
            (_, "unreachable" | "dns_error" | "tls_error") => "unreachable",
            _ => "connected",
        };
        json!({"state":state,"url":credentials.map_or_else(String::new, |value| value.url),"error":error})
    }

    #[cfg(test)]
    async fn operate(self: &Arc<Self>, action: &str, body: &Json) -> Result<(StatusCode, Json)> {
        self.operate_with_state(action, body, Arc::new(RuntimeState::default))
            .await
    }

    async fn operate_with_state(
        self: &Arc<Self>,
        action: &str,
        body: &Json,
        read_state: ReadState,
    ) -> Result<(StatusCode, Json)> {
        let mut control = self.control.try_lock().map_err(|_| Fault("pairing_busy"))?;
        if control.closed {
            return Err(Fault("upload_failed"));
        }
        if control
            .active
            .as_ref()
            .is_some_and(|(_, task)| task.is_finished())
        {
            control.active = None;
        }
        match action {
            "disconnect" => {
                client::clear(&self.path)?;
                self.stop(&mut control).await;
                self.retries().clear();
                self.uploads
                    .clear_road_viewer_retries()
                    .await
                    .map_err(|_| SETTINGS)?;
                self.set_error(None);
            }
            "pair" => {
                if control.active.is_some() {
                    return Err(Fault("upload_running"));
                }
                let url = client::normalize_url(body["url"].as_str().ok_or(Fault("invalid_url"))?)?;
                let code = body["code"]
                    .as_str()
                    .filter(|code| code.chars().count() <= 128)
                    .ok_or(Fault("invalid_pairing_request"))?;
                let credentials = client::pair(&self.http()?, url, code).await?;
                credentials.save(&self.path)?;
                self.retries().clear();
                self.uploads
                    .clear_road_viewer_retries()
                    .await
                    .map_err(|_| SETTINGS)?;
                self.set_error(None);
            }
            "summary" | "start" => {
                return self.select(action, body, &mut control, read_state).await
            }
            _ => return Err(Fault("invalid_pairing_request")),
        }
        let mut status = self.status();
        status["ok"] = json!(true);
        Ok((StatusCode::OK, status))
    }

    pub(super) fn upload_status_snapshot<'a>(
        &self,
        segments: impl IntoIterator<Item = &'a str>,
    ) -> (bool, Option<ledger::SegmentSnapshot>) {
        let credentials = Credentials::load(&self.path).ok().flatten();
        let paired = credentials.is_some();
        let snapshot = {
            let ledger = self.ledger.read();
            credentials
                .as_ref()
                .filter(|credentials| ledger.matches(credentials))
                .map(|_| ledger.snapshot_segments(segments))
        };
        (paired, snapshot)
    }

    async fn select(
        self: &Arc<Self>,
        action: &str,
        body: &Json,
        control: &mut Control,
        read_state: ReadState,
    ) -> Result<(StatusCode, Json)> {
        let single = vec![body["segment"].clone()];
        let selected = if let Some(segments) = body.get("segments") {
            segments.as_array().ok_or(Fault("invalid_segments"))?
        } else {
            &single
        };
        let retry_id = body["retry_job_id"].as_str().filter(|id| !id.is_empty());
        let mut segments = Vec::new();
        let mut seen = HashSet::new();
        for segment in selected {
            let Some(segment) = segment.as_str().filter(|s| !s.is_empty()) else {
                if segment.is_null() || segment == "" || segment == false || segment == 0 {
                    continue;
                }
                return Err(Fault("invalid_segment"));
            };
            let segment = catalog::safe_segment(segment).map_err(|_| Fault("invalid_segment"))?;
            if seen.insert(segment) {
                segments.push(segment.to_owned());
            }
        }
        if segments.is_empty() {
            return Err(Fault("invalid_segments"));
        }
        let credentials = Credentials::load(&self.path)?.ok_or(DISCONNECTED)?;
        if let ("start", Some((id, _))) = (action, &control.active) {
            return Ok((
                StatusCode::CONFLICT,
                json!({"ok":false,"error":"upload_running","job_id":id}),
            ));
        }
        let option = |name| match body.get(name) {
            Some(value) => value.as_bool().ok_or(Fault("invalid_file")),
            None => Ok(false),
        };
        let options = Options {
            front: option("include_front")?,
            wide: option("include_wide")?,
        };
        let only_unuploaded = option("only_unuploaded")?;
        let mut summaries = Vec::new();
        let mut skipped = Vec::new();
        let mut counts = SelectionCounts::default();
        let checkpoint = if let Some(id) = retry_id {
            let (previous, expired) = self
                .retries()
                .iter()
                .find(|entry| entry.id == id)
                .map(|entry| (Arc::clone(&entry.checkpoint), entry.expired))
                .ok_or(RETRY_UNAVAILABLE)?;
            let snapshot = self
                .uploads
                .snapshot(id.to_owned())
                .await
                .map_err(|_| SETTINGS)?;
            if snapshot
                .get("result")
                .get("retry_job_id")
                .string()
                .ok()
                .as_deref()
                != Some(id)
            {
                return Err(RETRY_UNAVAILABLE);
            }
            if previous.device_id != credentials.device_id
                || previous.url != credentials.url
                || !previous
                    .summaries
                    .iter()
                    .map(|summary| json!(summary.segment))
                    .eq(selected.iter().cloned())
            {
                return Err(RETRY_UNAVAILABLE);
            }
            let mut refreshed = Vec::new();
            for (index, summary) in previous.summaries.iter().enumerate() {
                if previous.complete(index) {
                    refreshed.push(summary.clone());
                } else {
                    let mut current =
                        source::discover(&self.root, &summary.segment, previous.options, || {
                            offroad(&read_state())
                        })?;
                    if previous.only_unuploaded {
                        current
                            .files
                            .retain(|file| summary.files.iter().any(|old| old.name == file.name));
                        current.refresh_size();
                    }
                    summaries.push(current.clone());
                    refreshed.push(current);
                }
            }
            let copy = Arc::new(previous.resume(refreshed));
            if expired {
                copy.reset_expired();
            }
            copy
        } else {
            let root = self.root.clone();
            let ledger = Arc::clone(&self.ledger);
            let target = credentials.clone();
            let state = Arc::clone(&read_state);
            (summaries, skipped, counts) = tokio::task::spawn_blocking(move || {
                let snapshot = {
                    let ledger = ledger.read();
                    (only_unuploaded && ledger.matches(&target))
                        .then(|| ledger.snapshot_segments(segments.iter().map(String::as_str)))
                };
                partition(&root, &segments, options, snapshot.as_ref(), &state)
            })
            .await
            .map_err(|_| LOCAL_FILE)??;
            Arc::new(Checkpoint::new(
                &credentials,
                options,
                summaries.clone(),
                only_unuploaded,
            ))
        };
        let mut payload = json!({
            "ok":true, "skipped":skipped,
            "queued_segments":summaries.len(),
            "queued_files":summaries.iter().map(|summary| summary.files.len()).sum::<usize>(),
            "skipped_segments":counts.segments,
            "skipped_files":counts.files,
            "already_all_uploaded":summaries.is_empty() && skipped.is_empty() && counts.segments > 0,
        });
        if action == "summary" {
            payload["summaries"] = json!(summaries);
            return Ok((StatusCode::OK, payload));
        }
        if checkpoint.summaries.is_empty() {
            payload["segments"] = json!([]);
            return Ok((StatusCode::OK, payload));
        }
        let segments: Vec<_> = checkpoint
            .summaries
            .iter()
            .map(|summary| summary.segment.clone())
            .collect();
        let http = self.http()?;
        let (reserved, job) = self
            .uploads
            .reserve_local(segments.clone())
            .await
            .map_err(|_| SETTINGS)?;
        let Some(job) = job else {
            return Ok((
                StatusCode::CONFLICT,
                json!({"ok":false,"error":"upload_running","job_id":reserved.get("job_id").string().unwrap_or_default()}),
            ));
        };
        let id = job.id.clone();
        let run = Run::new(
            checkpoint,
            job,
            self.root.clone(),
            http,
            credentials,
            Arc::clone(&self.ledger),
            Arc::clone(&self.staging),
            read_state,
        );
        #[cfg(test)]
        let run = {
            let mut run = run;
            if let Some(adjust) = &self.test_run {
                adjust(&mut run);
            }
            run
        };
        let run = Arc::new(run);
        let service = Arc::clone(self);
        let task = tokio::spawn(async move { service.run(run).await });
        control.active = Some((id.clone(), task));
        payload["job_id"] = json!(id);
        payload["status"] = json!("running");
        payload["segments"] = json!(segments);
        Ok((StatusCode::OK, payload))
    }

    async fn run(&self, run: Arc<Run>) {
        self.set_error(None);
        let outcome = run.transfer().await;
        let (results, uploaded, received) = run.checkpoint.results();
        let canceled = outcome == Err(CANCELED);
        let error = outcome.err().filter(|_| !canceled);
        let mut result = json!({
            "ok":outcome.is_ok(),"target":"road_viewer","uploaded":uploaded,
            "total":run.checkpoint.summaries.len(),"results":results,"bytes_received":received,
            "unconfirmed_files":run.checkpoint.unconfirmed_files(),
            "error":error.map(|e|e.0),"canceled":canceled,
            "message":error.map_or(if canceled { "Upload canceled" } else { "Upload complete" }, |e|e.0),
            "diagnostics":run.diagnostics_totals(),
        });
        self.set_error(error);
        if let Some(error) = error {
            let mut retries = self.retries();
            if retries.len() >= 12 {
                retries.pop_front();
            }
            retries.push_back(Retry {
                id: run.job.id.clone(),
                checkpoint: Arc::clone(&run.checkpoint),
                expired: matches!(error.0, "session_expired" | "session_not_found"),
            });
            result["retry_job_id"] = json!(run.job.id);
        }
        run.job.update(|job| {
            job.finish(
                Finish {
                    ok: outcome.is_ok(),
                    result: Some(result),
                    error: error.map(|error| error.0.into()),
                    status: canceled.then(|| "canceled".into()),
                },
                clock(),
            )
        });
    }
}

#[derive(Default)]
struct SelectionCounts {
    segments: usize,
    files: usize,
}

fn partition(
    root: &std::path::Path,
    segments: &[String],
    options: Options,
    ledger: Option<&ledger::SegmentSnapshot>,
    read_state: &ReadState,
) -> Result<(Vec<Summary>, Vec<Json>, SelectionCounts)> {
    let mut summaries = Vec::new();
    let mut skipped = Vec::new();
    let mut first_error = LOCAL_FILE;
    let mut counts = SelectionCounts::default();
    for segment in segments {
        match source::discover(root, segment, options, || offroad(&read_state())) {
            Ok(mut summary) => {
                counts.files += ledger.map_or(0, |ledger| ledger.filter(root, &mut summary));
                if summary.files.is_empty() {
                    counts.segments += 1;
                } else {
                    summaries.push(summary);
                }
            }
            Err(error) => {
                if skipped.is_empty() {
                    first_error = error;
                }
                skipped.push(json!({"segment":segment,"error":error.0}));
            }
        }
    }
    if summaries.is_empty() && counts.segments == 0 {
        Err(first_error)
    } else {
        Ok((summaries, skipped, counts))
    }
}

fn same_origin(request: &Request<RequestBody>) -> bool {
    let headers = request.headers();
    let json = headers
        .get(header::CONTENT_TYPE)
        .and_then(|kind| kind.to_str().ok())
        .and_then(|kind| kind.split(';').next())
        .is_some_and(|kind| kind.trim().eq_ignore_ascii_case("application/json"));
    json && openpilot_http_access::origin_is_host(headers) != Some(false)
}

fn response(status: StatusCode, value: Json, head: bool) -> Response<Body> {
    let parsed = Value::parse(&value.to_string()).expect("serializable Road Viewer response");
    let mut response = json_response(status, parsed, head, "").unwrap_or_else(|_| {
        text(
            StatusCode::INTERNAL_SERVER_ERROR,
            "500: Internal Server Error",
            head,
        )
    });
    response.headers_mut().insert(
        header::CACHE_CONTROL,
        header::HeaderValue::from_static("no-store"),
    );
    response
}

pub(crate) async fn handle(
    request: Request<RequestBody>,
    service: &Arc<Service>,
    action: &str,
    read_state: ReadState,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    match (request.method(), action) {
        (&Method::GET | &Method::HEAD, "status") => {
            return response(StatusCode::OK, service.status(), head);
        }
        (&Method::POST, "pair" | "disconnect" | "summary" | "start") => {}
        _ => return text(StatusCode::NOT_FOUND, "404: Not Found", head),
    }
    if !same_origin(&request) {
        return text(StatusCode::FORBIDDEN, "403: Forbidden", head);
    }
    let body = match crate::http_request::read_json_detailed(request).await {
        Ok(body) => body,
        Err(error) => {
            if let Some(response) = crate::http_response::parser_response(&error, head) {
                return response;
            }
            return response(
                StatusCode::BAD_REQUEST,
                json!({"ok":false,"error":"invalid_pairing_request"}),
                head,
            );
        }
    };
    let result = body
        .encode()
        .ok()
        .and_then(|body| serde_json::from_str::<Json>(&body).ok())
        .filter(Json::is_object)
        .ok_or(Fault("invalid_pairing_request"));
    let result = match result {
        Ok(body) => service.operate_with_state(action, &body, read_state).await,
        Err(error) => Err(error),
    };
    match result {
        Ok((status, payload)) => response(status, payload, head),
        Err(error) => {
            let status = match error.0 {
                "pairing_busy" => StatusCode::CONFLICT,
                "local_settings_error" => StatusCode::INTERNAL_SERVER_ERROR,
                _ => StatusCode::BAD_REQUEST,
            };
            if error.0 != "pairing_busy" {
                service.set_error(Some(error));
            }
            response(status, json!({"ok":false,"error":error.0}), head)
        }
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod ledger_tests;
