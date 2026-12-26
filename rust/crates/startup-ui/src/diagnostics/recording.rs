use super::raw_video;
use crate::Error;
use num_traits::ToPrimitive;
use std::{
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, SyncSender, TrySendError},
        Arc,
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};
/// How long each picture stays on screen when the file is played.
#[derive(Clone, Copy, Debug)]
pub enum Timing {
    /// Every picture lasts equally long, whenever it was drawn.
    Fixed { capture_every: u64, speed: u32 },
    /// Every picture is shown at the time it was drawn, so skipped or late
    /// pictures leave a pause instead of making the rest play too fast.
    Drawn,
}
#[derive(Clone, Debug)]
pub struct Encoding {
    pub width: i32,
    pub height: i32,
    pub fps: i32,
    pub timing: Timing,
    pub quality: u8,
    pub bitrate: String,
    pub preset: &'static str,
    pub capacity: usize,
}
impl Encoding {
    pub fn arguments(&self, output: &Path) -> Result<Vec<String>, Error> {
        if self.width <= 0 || self.height <= 0 || self.fps <= 0 {
            return Err(Error::Contract(
                "recording dimensions and fps must be positive",
            ));
        }
        let fps = u32::try_from(self.fps).map_err(|_| Error::Contract("invalid fps"))?;
        let mut args: Vec<String> = ["-v", "warning", "-nostats"].map(Into::into).into();
        match self.timing {
            Timing::Fixed { capture_every, .. } => args.extend([
                "-f".into(),
                "rawvideo".into(),
                "-pix_fmt".into(),
                "rgba".into(),
                "-s".into(),
                format!("{}x{}", self.width, self.height),
                "-r".into(),
                capture_rate(f64::from(self.fps) / capture_every.max(1) as f64),
            ]),
            Timing::Drawn => args.extend(["-f", "matroska"].map(Into::into)),
        }
        args.extend(["-i", "pipe:0", "-vf", "vflip,format=yuv420p"].map(Into::into));
        match self.timing {
            Timing::Fixed { speed, .. } => args.extend([
                "-r".into(),
                fps.checked_mul(speed)
                    .ok_or(Error::Contract("recording fps overflow"))?
                    .to_string(),
            ]),
            // Never encode a picture again to fill a pause. Pictures are then
            // sparse, so ask for key pictures often enough to seek.
            Timing::Drawn => args.extend(["-fps_mode", "vfr", "-g", "50"].map(Into::into)),
        }
        args.extend([
            "-c:v".into(),
            "libx264".into(),
            "-preset".into(),
            self.preset.into(),
            "-crf".into(),
            self.quality.to_string(),
        ]);
        if !self.bitrate.is_empty() {
            for key in ["-b:v", "-maxrate", "-bufsize"] {
                args.push(key.into());
                args.push(self.bitrate.clone());
            }
        }
        args.extend([
            "-y".into(),
            "-f".into(),
            "mp4".into(),
            output
                .to_str()
                .ok_or(Error::Contract("recording path is not UTF-8"))?
                .into(),
        ]);
        Ok(args)
    }
    /// What the encoder reads before the first picture.
    fn stream_header(&self) -> Result<Vec<u8>, Error> {
        let positive = |value: i32| {
            u32::try_from(value).map_err(|_| Error::Contract("invalid recording dimensions"))
        };
        Ok(match self.timing {
            Timing::Fixed { .. } => Vec::new(),
            Timing::Drawn => raw_video::header(
                positive(self.width)?,
                positive(self.height)?,
                positive(self.fps)?,
            ),
        })
    }
}
// Python's default :g rate uses six significant digits and a locale-independent
// decimal point. Generate the rounded scientific digits once, then place the
// decimal according to the same general-format exponent rule.
fn capture_rate(value: f64) -> String {
    let scientific = format!("{value:.5e}");
    let (mantissa, exponent) = scientific.split_once('e').expect("finite positive rate");
    let exponent: i32 = exponent.parse().expect("scientific exponent");
    if !(-4..6).contains(&exponent) {
        return format!(
            "{}e{exponent:+03}",
            mantissa.trim_end_matches('0').trim_end_matches('.')
        );
    }
    let mut digits = mantissa.replace('.', "");
    let position = exponent + 1;
    if position <= 0 {
        digits = format!("0.{}{}", "0".repeat((-position) as usize), digits);
    } else if position < digits.len() as i32 {
        digits.insert(position as usize, '.');
    } else {
        digits.push_str(&"0".repeat(position as usize - digits.len()));
    }
    if digits.contains('.') {
        digits
            .trim_end_matches('0')
            .trim_end_matches('.')
            .to_owned()
    } else {
        digits
    }
}
struct Picture {
    prefix: Vec<u8>,
    pixels: Vec<u8>,
}
pub struct Recorder {
    child: Child,
    sender: Option<SyncSender<Picture>>,
    done: mpsc::Receiver<Result<(), std::io::Error>>,
    worker: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
    expected_bytes: usize,
    pending: Arc<AtomicUsize>,
    capacity: usize,
    timing: Timing,
    /// When the first picture of this file was drawn, in monotonic seconds.
    first_drawn: Option<f64>,
    pub output: PathBuf,
    pub accepted: u64,
    pub dropped: u64,
}
impl Recorder {
    pub fn child_pid(&self) -> u32 {
        self.child.id()
    }
    pub fn start(encoding: &Encoding, output: &Path) -> Result<Self, Error> {
        let args = encoding.arguments(output)?;
        let header = encoding.stream_header()?;
        let mut child = Command::new("ffmpeg")
            .args(args)
            .stdin(Stdio::piped())
            .spawn()?;
        let mut input = child
            .stdin
            .take()
            .ok_or(Error::Contract("ffmpeg stdin missing"))?;
        let (sender, receiver) = mpsc::sync_channel::<Picture>(encoding.capacity);
        let (done_sender, done) = mpsc::sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        let worker_stop = stop.clone();
        let pending = Arc::new(AtomicUsize::new(0));
        let worker_pending = pending.clone();
        let worker = std::thread::Builder::new()
            .name("ui-ffmpeg".into())
            .spawn(move || {
                let result = (|| {
                    input.write_all(&header)?;
                    loop {
                        match receiver.recv_timeout(Duration::from_secs(1)) {
                            Ok(picture) => {
                                worker_pending.fetch_sub(1, Ordering::Relaxed);
                                input.write_all(&picture.prefix)?;
                                input.write_all(&picture.pixels)?;
                            }
                            Err(mpsc::RecvTimeoutError::Disconnected) => break,
                            Err(mpsc::RecvTimeoutError::Timeout) => {
                                if worker_stop.load(Ordering::Relaxed) {
                                    break;
                                }
                            }
                        }
                    }
                    input.flush()
                })();
                drop(input);
                if done_sender.send(result).is_err() {
                    eprintln!("UI recording completion receiver closed");
                }
            });
        let worker = match worker {
            Ok(worker) => worker,
            Err(error) => {
                if let Err(kill) = child.kill() {
                    eprintln!("UI recording child cleanup: {kill}");
                }
                if let Err(wait) = child.wait() {
                    eprintln!("UI recording child wait: {wait}");
                }
                return Err(error.into());
            }
        };
        let expected_bytes = usize::try_from(encoding.width)
            .ok()
            .and_then(|width| {
                usize::try_from(encoding.height)
                    .ok()
                    .and_then(|height| width.checked_mul(height))
            })
            .and_then(|pixels| pixels.checked_mul(4))
            .ok_or(Error::Contract("recording image size overflow"))?;
        Ok(Self {
            child,
            sender: Some(sender),
            done,
            worker: Some(worker),
            stop,
            expected_bytes,
            pending,
            capacity: encoding.capacity,
            timing: encoding.timing,
            first_drawn: None,
            output: output.into(),
            accepted: 0,
            dropped: 0,
        })
    }
    pub fn can_accept(&self) -> bool {
        self.sender.is_some() && self.pending.load(Ordering::Relaxed) < self.capacity
    }
    /// Queues one picture that was drawn at `drawn`, in monotonic seconds.
    /// A full queue drops the picture; the next one keeps its own time.
    pub fn submit(&mut self, pixels: Vec<u8>, drawn: f64) -> Result<(), Error> {
        if pixels.len() != self.expected_bytes {
            return Err(Error::Contract("recording frame byte length mismatch"));
        }
        let first_drawn = self.first_drawn.unwrap_or(drawn);
        let prefix = match self.timing {
            Timing::Fixed { .. } => Vec::new(),
            Timing::Drawn => raw_video::picture(
                ((drawn - first_drawn).max(0.0) * 1000.0)
                    .round()
                    .to_u64()
                    .ok_or(Error::Contract("invalid recording picture time"))?,
                pixels.len(),
            ),
        };
        let sender = self
            .sender
            .as_ref()
            .ok_or(Error::Contract("recording already closed"))?;
        self.pending.fetch_add(1, Ordering::Relaxed);
        match sender.try_send(Picture { prefix, pixels }) {
            Ok(()) => {
                self.first_drawn = Some(first_drawn);
                self.accepted = self.accepted.saturating_add(1);
            }
            Err(TrySendError::Full(_)) => {
                self.pending.fetch_sub(1, Ordering::Relaxed);
                self.dropped = self.dropped.saturating_add(1);
            }
            Err(TrySendError::Disconnected(_)) => {
                self.pending.fetch_sub(1, Ordering::Relaxed);
                return Err(Error::Contract("ffmpeg writer disconnected"));
            }
        }
        Ok(())
    }
    pub fn close(&mut self) -> Result<(), Error> {
        if self.worker.is_none() {
            return Ok(());
        }
        self.stop.store(true, Ordering::Relaxed);
        self.sender.take();
        let writer = self.done.recv_timeout(Duration::from_secs(30));
        if matches!(writer, Err(mpsc::RecvTimeoutError::Timeout)) {
            self.child.kill()?;
        }
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| Error::Contract("recording writer panicked"))?;
        }
        let deadline = Instant::now() + Duration::from_secs(10);
        let status = loop {
            if let Some(status) = self.child.try_wait()? {
                break status;
            }
            if Instant::now() >= deadline {
                self.child.kill()?;
                break self.child.wait()?;
            }
            std::thread::sleep(Duration::from_millis(10));
        };
        match writer {
            Ok(result) => result?,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                return Err(Error::Contract("ffmpeg writer timed out"));
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                return Err(Error::Contract("ffmpeg completion lost"));
            }
        }
        if !status.success() {
            return Err(Error::Contract("ffmpeg encoding failed"));
        }
        Ok(())
    }
}
impl Drop for Recorder {
    fn drop(&mut self) {
        if let Err(error) = self.close() {
            eprintln!("UI recording close: {error}");
        }
    }
}
#[cfg(test)]
#[path = "recording_tests.rs"]
mod tests;
