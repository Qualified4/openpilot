//! Original modeld phase definitions, fed only by the Rust loop's actual clocks and results.
use openpilot_logging::{
    diagnostics::Diagnostics, log_site, producer::Factory, record::Record, Fields, Number, Value,
};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::mpsc::{self, SyncSender},
    thread::{self, JoinHandle},
};

const INTERVAL: f64 = 1.0;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Backend {
    Internal,
    UsbGpu,
    Jetlink,
}

impl Backend {
    fn name(self) -> &'static str {
        match self {
            Self::Internal => "internal",
            Self::UsbGpu => "usbgpu",
            Self::Jetlink => "jetlink",
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum ModelIdentity<'a> {
    Id(&'a str),
    Sha256(&'a str),
}

impl<'a> ModelIdentity<'a> {
    fn field(self) -> (&'static str, &'a str) {
        match self {
            Self::Id(id) => ("model_id", id),
            Self::Sha256(hash) => ("model_sha256", hash),
        }
    }
}

pub fn thread_cpu() -> f64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::ThreadCPUTime);
    now.tv_sec as f64 + now.tv_nsec as f64 * 1e-9
}

pub struct FrameTiming {
    pub frame_id: u32,
    pub loop_start: f64,
    pub cpu_start: f64,
    pub camera_ready: f64,
    pub camera_age_at_run_ms: f64,
    pub inference_seconds: f64,
    pub inference_cpu_ms: f64,
    pub inference_finished: f64,
    pub postprocess_end: f64,
    pub loop_end: f64,
    pub cpu_end: f64,
    pub dropped: u32,
    pub published: bool,
    /// Warp, hand-off, round trip and parse of the phone model's frame in ms.
    pub jetlink: Option<[f64; 4]>,
}
impl FrameTiming {
    fn metrics(&self) -> impl Iterator<Item = (String, Number)> {
        [
            (
                "camera_wait_ms",
                Number::Float((self.camera_ready - self.loop_start) * 1000.0),
            ),
            (
                "camera_age_at_run_ms",
                Number::Float(self.camera_age_at_run_ms),
            ),
            (
                "inference_ms",
                Number::Float(self.inference_seconds * 1000.0),
            ),
            (
                "inference_thread_cpu_ms",
                Number::Float(self.inference_cpu_ms),
            ),
            (
                "postprocess_ms",
                Number::Float((self.postprocess_end - self.inference_finished) * 1000.0),
            ),
            (
                "loop_ms",
                Number::Float((self.loop_end - self.loop_start) * 1000.0),
            ),
            (
                "thread_cpu_ms",
                Number::Float((self.cpu_end - self.cpu_start) * 1000.0),
            ),
            ("dropped_frames", Number::Integer(i64::from(self.dropped))),
            ("published", Number::Integer(i64::from(self.published))),
        ]
        .into_iter()
        // Include peer timings when a Jetlink result, including a shadow
        // probe, was collected in this iteration.
        .chain(self.jetlink.into_iter().flat_map(|stages| {
            [
                "jetlink_warp_ms",
                "jetlink_handoff_ms",
                "jetlink_roundtrip_ms",
                "jetlink_parse_ms",
            ]
            .into_iter()
            .zip(stages.map(Number::Float))
        }))
        .map(|(name, value)| (name.to_owned(), value))
    }
}

enum Event {
    Timing(&'static str, Fields),
    UsbFailure(PathBuf, openpilot_usbgpu::Error),
}

pub(crate) fn record_usb_failure(path: &Path, error: &openpilot_usbgpu::Error) {
    use openpilot_usbgpu::model_delivery::{failure, smoke};
    if matches!(error, openpilot_usbgpu::Error::Cancelled) {
        return;
    }
    if let Err(err) =
        smoke::wall_time().and_then(|time| failure::record_error(path, error, "inference", time))
    {
        eprintln!("could not persist eGPU failure: {err}");
    }
}

/// Console output and log transport setup belong off the realtime thread.
pub struct TimingLog {
    events: SyncSender<Event>,
    thread: Option<JoinHandle<()>>,
}

impl TimingLog {
    pub fn new(factory: Factory) -> Self {
        let (events, receiver) = mpsc::sync_channel::<Event>(8);
        let thread = thread::Builder::new()
            .name("modeld-timing".into())
            .spawn(move || {
                let mut logger = factory.logger();
                while let Ok(event) = receiver.recv() {
                    match event {
                        Event::Timing(event, fields) => {
                            if let Ok(record) = Record::event(event, Vec::new(), fields) {
                                let _ = logger.emit(log_site!(), record);
                            }
                        }
                        Event::UsbFailure(path, error) => record_usb_failure(&path, &error),
                    }
                }
            })
            .ok();
        Self { events, thread }
    }

    pub fn finish(self) {
        drop(self.events);
        if let Some(thread) = self.thread {
            let _ = thread.join();
        }
    }

    /// A receipt lock or fsync must never hold up internal inference.
    pub fn usb_failure(&self, path: PathBuf, error: openpilot_usbgpu::Error) {
        if self
            .events
            .try_send(Event::UsbFailure(path, error))
            .is_err()
        {
            eprintln!("eGPU failure logged but diagnostics queue unavailable");
        }
    }

    fn emit(&self, event: &'static str, fields: Fields) {
        let _ = self.events.try_send(Event::Timing(event, fields));
    }
}

pub struct FrameDiagnostics {
    aggregate: Diagnostics,
    scheduler_path: PathBuf,
    started: f64,
    active: (Backend, &'static str, Box<str>),
    // Hold the latest sample so a transition can flush the old window
    // through Diagnostics::record_with without counting an extra frame.
    pending: Option<FrameTiming>,
}

impl FrameDiagnostics {
    pub fn new(now: f64, internal_model_id: &str) -> Self {
        let tid = rustix::thread::gettid().as_raw_nonzero();
        let scheduler_path = PathBuf::from(format!("/proc/self/task/{tid}/schedstat"));
        let scheduler = schedstat(&scheduler_path);
        let enabled = fs::read_to_string("/proc/sys/kernel/sched_schedstats")
            .ok()
            .map(|text| text.trim() == "1");
        Self {
            // The caller selects when a window ends, including short windows
            // at backend changes. Preserve the common runtimeTiming format.
            aggregate: Diagnostics::new("modeld", 0.0, now, scheduler, enabled, std::process::id()),
            scheduler_path,
            started: now,
            active: (Backend::Internal, "model_id", internal_model_id.into()),
            pending: None,
        }
    }

    pub fn published(
        &mut self,
        frame_id: u32,
        backend: Backend,
        model: ModelIdentity<'_>,
        clock: impl FnOnce() -> f64,
        log: &TimingLog,
    ) {
        self.published_with(frame_id, backend, model, clock, &mut |event, fields| {
            log.emit(event, fields)
        });
    }

    fn published_with(
        &mut self,
        frame_id: u32,
        backend: Backend,
        model: ModelIdentity<'_>,
        clock: impl FnOnce() -> f64,
        emit: &mut impl FnMut(&'static str, Fields),
    ) {
        let (model_field, model) = model.field();
        let (active_backend, active_field, active_model) = &self.active;
        if (*active_backend, *active_field, active_model.as_ref()) == (backend, model_field, model)
        {
            return;
        }
        let now = clock();
        self.sample(Some(now), false, emit);
        let (previous, previous_field, previous_model) = &self.active;
        let mut fields = context(frame_id, backend, model_field, model);
        fields.insert("mono_time".into(), Value::Float(now));
        fields.insert(
            "previous_output_backend".into(),
            Value::Text(previous.name().into()),
        );
        fields.insert(
            format!("previous_{previous_field}"),
            Value::Text(previous_model.to_string()),
        );
        emit("modelBackendTransition", fields);
        self.active = (backend, model_field, model.into());
        self.started = now;
    }

    pub fn record(&mut self, frame: FrameTiming, backend: Backend, log: &TimingLog) {
        self.record_with(frame, backend, &mut |event, fields| log.emit(event, fields));
    }

    fn record_with(
        &mut self,
        frame: FrameTiming,
        backend: Backend,
        emit: &mut impl FnMut(&'static str, Fields),
    ) {
        // A warm-up attempt before the first publication of a new backend
        // must not contribute timing to the previously published source.
        if backend != self.active.0 {
            return;
        }
        let now = frame.loop_end;
        self.sample(None, false, emit);
        self.pending = Some(frame);
        if now - self.started >= INTERVAL {
            self.sample(Some(now), true, emit);
        }
    }

    pub fn flush(&mut self, now: f64, log: &TimingLog) {
        self.sample(Some(now), false, &mut |event, fields| {
            log.emit(event, fields)
        });
    }

    fn sample(
        &mut self,
        end: Option<f64>,
        read_scheduler: bool,
        emit: &mut impl FnMut(&'static str, Fields),
    ) {
        let Some(frame) = self.pending.take() else {
            return;
        };
        let (backend, model_field, model) = &self.active;
        let fields = end.map_or_else(Fields::new, |_| {
            context(frame.frame_id, *backend, model_field, model)
        });
        // A non-emitting sample stays below the shared aggregator's time gate.
        let result = self.aggregate.record_with(
            frame.metrics(),
            fields,
            || end.unwrap_or(f64::NEG_INFINITY),
            // Scheduler counters are sampled only for the normal cadence;
            // transition flushes add no procfs reads on the camera thread.
            || {
                if read_scheduler {
                    schedstat(&self.scheduler_path)
                } else {
                    None
                }
            },
        );
        if let Some(now) = end {
            let seconds = ((now - self.started) * 1000.0).round() / 1000.0;
            self.started = now;
            if let Ok(Some(mut fields)) = result {
                fields.insert("seconds".into(), Value::Float(seconds));
                emit("runtimeTiming", fields);
            }
        }
    }
}

fn context(frame_id: u32, backend: Backend, model_field: &str, model: &str) -> Fields {
    [
        (
            "backend".into(),
            Value::Text(std::any::type_name::<crate::runtime::DrivingRuntime<'_>>().into()),
        ),
        ("output_backend".into(), Value::Text(backend.name().into())),
        (model_field.into(), Value::Text(model.into())),
        ("usbgpu".into(), Value::Bool(backend == Backend::UsbGpu)),
        ("frame_id".into(), Value::Integer(i128::from(frame_id))),
    ]
    .into_iter()
    .collect()
}

fn schedstat(path: &Path) -> Option<[u64; 3]> {
    let text = fs::read_to_string(path).ok()?;
    let mut values = text.split_whitespace().map(str::parse);
    Some([
        values.next()?.ok()?,
        values.next()?.ok()?,
        values.next()?.ok()?,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    const HASH: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    const INTERNAL: ModelIdentity<'static> = ModelIdentity::Id("cd210");
    const USB: ModelIdentity<'static> = ModelIdentity::Sha256(HASH);

    #[test]
    fn usb_failure_never_waits_for_the_diagnostic_writer() {
        let (events, receiver) = mpsc::sync_channel(1);
        let log = TimingLog {
            events,
            thread: None,
        };
        for _ in 0..2 {
            log.usb_failure(
                "model.pkl".into(),
                openpilot_usbgpu::Error::Contract("precompiled eGPU worker timed out"),
            );
        }
        assert!(matches!(receiver.try_recv(), Ok(Event::UsbFailure(..))));
        assert!(receiver.try_recv().is_err());
    }

    fn frame(id: u32, now: f64, inference_ms: f64, published: bool) -> FrameTiming {
        FrameTiming {
            frame_id: id,
            loop_start: now - 0.040,
            cpu_start: 0.0,
            camera_ready: now - 0.035,
            camera_age_at_run_ms: 6.0,
            inference_seconds: inference_ms * 0.001,
            inference_cpu_ms: 1.0,
            inference_finished: now - 0.003,
            postprocess_end: now,
            loop_end: now,
            cpu_end: 0.001,
            dropped: 0,
            published,
            jetlink: None,
        }
    }

    fn record(
        diagnostics: &mut FrameDiagnostics,
        frame: FrameTiming,
        backend: Backend,
        model: ModelIdentity<'_>,
        emit: &mut impl FnMut(&'static str, Fields),
    ) {
        if frame.published {
            diagnostics.published_with(frame.frame_id, backend, model, || frame.loop_end, emit);
        }
        diagnostics.record_with(frame, backend, emit);
    }

    fn inference(fields: &Fields) -> &Fields {
        let Value::Object(metrics) = &fields["metrics"] else {
            panic!("missing metrics");
        };
        let Value::Object(inference) = &metrics["inference_ms"] else {
            panic!("missing inference_ms");
        };
        inference
    }

    #[test]
    fn runtime_timing_reports_the_output_model_and_usb_flag() {
        let mut diagnostics = FrameDiagnostics::new(0.0, "cd210");
        let mut events = Vec::new();
        let mut emit = |event, fields| events.push((event, fields));
        record(
            &mut diagnostics,
            frame(1, 1.0, 5.0, true),
            Backend::Internal,
            INTERNAL,
            &mut emit,
        );
        record(
            &mut diagnostics,
            frame(2, 1.1, 30.0, true),
            Backend::UsbGpu,
            USB,
            &mut emit,
        );
        record(
            &mut diagnostics,
            frame(3, 2.2, 32.0, true),
            Backend::UsbGpu,
            USB,
            &mut emit,
        );
        let summaries: Vec<_> = events
            .iter()
            .filter(|(event, _)| *event == "runtimeTiming")
            .collect();
        assert_eq!(summaries.len(), 2);
        let (_, internal) = &summaries[0];
        assert_eq!(internal["output_backend"], Value::Text("internal".into()));
        assert_eq!(internal["usbgpu"], Value::Bool(false));
        assert_eq!(internal["model_id"], Value::Text("cd210".into()));
        let (_, usb) = &summaries[1];
        assert_eq!(usb["output_backend"], Value::Text("usbgpu".into()));
        assert_eq!(usb["usbgpu"], Value::Bool(true));
        assert_eq!(usb["model_sha256"], Value::Text(HASH.into()));
    }

    #[test]
    fn handover_and_error_flush_each_backend_without_mixing_samples() {
        let mut diagnostics = FrameDiagnostics::new(0.0, "cd210");
        let mut events = Vec::new();
        let mut emit = |event, fields| events.push((event, fields));
        for (id, now, ms, backend, model, published) in [
            (1, 0.10, 4.0, Backend::Internal, INTERNAL, true),
            (2, 0.15, 6.0, Backend::Internal, INTERNAL, true),
            (3, 0.20, 99.0, Backend::UsbGpu, USB, false),
            (4, 0.25, 30.0, Backend::UsbGpu, USB, true),
            (5, 0.30, 34.0, Backend::UsbGpu, USB, true),
        ] {
            record(
                &mut diagnostics,
                frame(id, now, ms, published),
                backend,
                model,
                &mut emit,
            );
        }
        diagnostics.sample(Some(0.35), false, &mut emit);
        record(
            &mut diagnostics,
            frame(6, 0.40, 99.0, false),
            Backend::Internal,
            INTERNAL,
            &mut emit,
        );
        record(
            &mut diagnostics,
            frame(7, 0.45, 8.0, true),
            Backend::Internal,
            INTERNAL,
            &mut emit,
        );
        diagnostics.sample(Some(0.50), false, &mut emit);

        let summaries: Vec<_> = events
            .iter()
            .filter(|(event, _)| *event == "runtimeTiming")
            .collect();
        assert_eq!(summaries.len(), 3);
        for ((_, fields), (last_id, frames, mean, max)) in
            summaries
                .into_iter()
                .zip([(2, 2, 5.0, 6.0), (5, 2, 32.0, 34.0), (7, 1, 8.0, 8.0)])
        {
            assert_eq!(fields["frame_id"], Value::Integer(last_id));
            assert_eq!(fields["frames"], Value::Integer(frames));
            let inference = inference(fields);
            assert_eq!(inference["count"], Value::Integer(frames));
            assert_eq!(inference["mean"], Value::Float(mean));
            assert_eq!(inference["max"], Value::Float(max));
        }
    }

    #[test]
    fn transition_events_only_describe_successful_new_outputs() {
        let mut diagnostics = FrameDiagnostics::new(0.0, "cd210");
        let mut events = Vec::new();
        let mut emit = |event, fields| events.push((event, fields));
        let jetlink = ModelIdentity::Sha256("jetlink-model-hash");
        for (id, backend, model, published) in [
            (1, Backend::Internal, INTERNAL, true),
            (2, Backend::UsbGpu, USB, false),
            (3, Backend::UsbGpu, USB, true),
            (4, Backend::UsbGpu, USB, true),
            (5, Backend::Internal, INTERNAL, false),
            (6, Backend::Internal, INTERNAL, true),
            (7, Backend::Internal, INTERNAL, true),
            (8, Backend::Jetlink, jetlink, true),
            (9, Backend::Jetlink, jetlink, true),
        ] {
            record(
                &mut diagnostics,
                frame(id, f64::from(id) * 0.05, 5.0, published),
                backend,
                model,
                &mut emit,
            );
        }

        let transitions: Vec<_> = events
            .iter()
            .filter(|(event, _)| *event == "modelBackendTransition")
            .collect();
        assert_eq!(transitions.len(), 3);
        for ((_, fields), (id, old, new, model)) in transitions.into_iter().zip([
            (3, "internal", "usbgpu", USB),
            (6, "usbgpu", "internal", INTERNAL),
            (8, "internal", "jetlink", jetlink),
        ]) {
            assert_eq!(fields["frame_id"], Value::Integer(id));
            assert_eq!(fields["previous_output_backend"], Value::Text(old.into()));
            assert_eq!(fields["output_backend"], Value::Text(new.into()));
            assert_eq!(fields[model.field().0], Value::Text(model.field().1.into()));
            assert_eq!(fields["usbgpu"], Value::Bool(new == "usbgpu"));
        }
    }
}
