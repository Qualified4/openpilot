use crate::{
    geometry::{MouseEvent, Point},
    Error,
};
#[derive(Default)]
pub struct Mouse {
    previous: [Option<MouseEvent>; 2],
}
impl Mouse {
    pub fn sample(
        &mut self,
        slot: u8,
        position: Point,
        down: bool,
        time: f64,
    ) -> Option<MouseEvent> {
        let index = usize::from(slot);
        let previous = self.previous.get(index).copied().flatten();
        let prior_down = previous.is_some_and(|event| event.down);
        let position = if down {
            position
        } else {
            previous.map_or(Point::default(), |event| event.pos)
        };
        let event = MouseEvent {
            pos: position,
            slot,
            pressed: down && !prior_down,
            released: prior_down && !down,
            down,
            time,
        };
        let changed = previous.is_none_or(|prior| {
            prior.pos.x != event.pos.x
                || prior.pos.y != event.pos.y
                || prior.pressed != event.pressed
                || prior.released != event.released
                || prior.down != event.down
        });
        if changed {
            if let Some(target) = self.previous.get_mut(index) {
                *target = Some(event);
            }
            Some(event)
        } else {
            None
        }
    }
}
/// Non-blocking line reader over a file descriptor.
/// Drains any complete lines already buffered in userspace before polling the kernel,
/// so multi-line reads from a pipe never strand trailing lines when the pipe stays open.
#[derive(Default)]
pub struct StdinReader {
    pending: Vec<u8>,
}

impl StdinReader {
    fn take_complete_lines(&mut self, lines: &mut Vec<String>) -> bool {
        while let Some(nl) = self.pending.iter().position(|&b| b == b'\n') {
            let raw: Vec<u8> = self.pending.drain(..=nl).collect();
            let text = String::from_utf8_lossy(&raw);
            let line = crate::text::trim(&text);
            if line.is_empty() {
                return true;
            }
            lines.push(line.into());
        }
        false
    }

    pub fn read_from_fd(&mut self, descriptor: rustix::fd::BorrowedFd<'_>) -> Result<Vec<String>, Error> {
        let mut lines = Vec::new();
        if self.take_complete_lines(&mut lines) {
            return Ok(lines);
        }
        let mut chunk = [0u8; 4096];
        loop {
            let mut poll = [rustix::event::PollFd::new(
                &descriptor,
                rustix::event::PollFlags::IN,
            )];
            let ready = rustix::event::poll(
                &mut poll,
                Some(&rustix::event::Timespec {
                    tv_sec: 0,
                    tv_nsec: 0,
                }),
            )
            .map_err(std::io::Error::from)?;
            if ready == 0 {
                break;
            }
            match rustix::io::read(descriptor, &mut chunk) {
                Ok(0) => {
                    if !self.pending.is_empty() {
                        let raw = std::mem::take(&mut self.pending);
                        let text = String::from_utf8_lossy(&raw);
                        let line = crate::text::trim(&text);
                        if !line.is_empty() {
                            lines.push(line.into());
                        }
                    }
                    break;
                }
                Ok(n) => {
                    self.pending.extend_from_slice(&chunk[..n]);
                    if self.take_complete_lines(&mut lines) {
                        break;
                    }
                }
                Err(rustix::io::Errno::INTR) => continue,
                Err(rustix::io::Errno::AGAIN) => break,
                Err(err) => return Err(std::io::Error::from(err).into()),
            }
        }
        Ok(lines)
    }
}

pub fn read_stdin(reader: &mut StdinReader) -> Result<Vec<String>, Error> {
    reader.read_from_fd(rustix::stdio::stdin())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::os::fd::AsFd;

    #[test]
    fn two_lines_in_one_write_with_open_pipe_are_both_returned() {
        let (r_fd, w_fd) = rustix::pipe::pipe().unwrap();
        let mut writer = std::fs::File::from(w_fd);
        let read_file = std::fs::File::from(r_fd);
        writer
            .write_all(
                b"USB eGPU model: checking the eGPU for this boot\nStarting openpilot: ready\n",
            )
            .unwrap();
        let mut reader = StdinReader::default();
        let got = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(
            got,
            vec![
                "USB eGPU model: checking the eGPU for this boot",
                "Starting openpilot: ready",
            ]
        );
        // Pipe still open with no more data: must return empty without blocking.
        assert!(reader.read_from_fd(read_file.as_fd()).unwrap().is_empty());
        drop(writer);
    }

    #[test]
    fn three_lines_in_one_write_with_open_pipe_are_all_returned() {
        let (r_fd, w_fd) = rustix::pipe::pipe().unwrap();
        let mut writer = std::fs::File::from(w_fd);
        let read_file = std::fs::File::from(r_fd);
        writer
            .write_all(b"Starting openpilot\nUSB eGPU model: checking\nStarting openpilot: ready\n")
            .unwrap();
        let mut reader = StdinReader::default();
        let got = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(
            got,
            vec![
                "Starting openpilot",
                "USB eGPU model: checking",
                "Starting openpilot: ready",
            ]
        );
        drop(writer);
    }

    #[test]
    fn partial_line_is_buffered_without_blocking_until_newline_arrives() {
        let (r_fd, w_fd) = rustix::pipe::pipe().unwrap();
        let mut writer = std::fs::File::from(w_fd);
        let read_file = std::fs::File::from(r_fd);
        let mut reader = StdinReader::default();

        writer
            .write_all(b"USB eGPU model: checking\nStarting open")
            .unwrap();
        let first = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(first, vec!["USB eGPU model: checking"]);

        // Still no newline: must not block and must not emit incomplete fragment.
        assert!(reader.read_from_fd(read_file.as_fd()).unwrap().is_empty());

        writer.write_all(b"pilot: ready\n").unwrap();
        let second = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(second, vec!["Starting openpilot: ready"]);
        drop(writer);
    }

    #[test]
    fn eof_flushes_trailing_partial_line_and_subsequent_reads_stay_nonblocking() {
        let (r_fd, w_fd) = rustix::pipe::pipe().unwrap();
        let mut writer = std::fs::File::from(w_fd);
        let read_file = std::fs::File::from(r_fd);
        writer
            .write_all(b"USB eGPU model: checking\nStarting openpilot: ready")
            .unwrap();
        drop(writer);

        let mut reader = StdinReader::default();
        let got = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(
            got,
            vec!["USB eGPU model: checking", "Starting openpilot: ready"]
        );
        assert!(reader.read_from_fd(read_file.as_fd()).unwrap().is_empty());
    }

    #[test]
    fn buffered_line_after_blank_line_is_drained_before_polling() {
        let (r_fd, w_fd) = rustix::pipe::pipe().unwrap();
        let mut writer = std::fs::File::from(w_fd);
        let read_file = std::fs::File::from(r_fd);
        writer
            .write_all(b"USB eGPU model: checking\n\nStarting openpilot: ready\n")
            .unwrap();
        let mut reader = StdinReader::default();
        let batch1 = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(batch1, vec!["USB eGPU model: checking"]);
        // No new kernel write; poll would report 0, yet buffered complete line must be returned.
        let batch2 = reader.read_from_fd(read_file.as_fd()).unwrap();
        assert_eq!(batch2, vec!["Starting openpilot: ready"]);
        drop(writer);
    }
}

#[derive(Default)]
pub struct TouchSlots {
    active: [bool; 2],
    current: i32,
    saw_mt: bool,
}
impl TouchSlots {
    pub fn event(&mut self, kind: u16, code: u16, value: i32) -> Option<[bool; 2]> {
        match (kind, code) {
            (3, 0x2f) => self.current = value,
            (3, 0x39) => {
                self.saw_mt = true;
                if let Ok(slot) = usize::try_from(self.current) {
                    if let Some(active) = self.active.get_mut(slot) {
                        *active = value != -1;
                    }
                }
            }
            (1, 0x14a) if !self.saw_mt => self.active[0] = value != 0,
            (0, 0) => return Some(self.active),
            _ => {}
        }
        None
    }
}
#[cfg(feature = "native")]
pub struct BoardInput {
    stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
    events: std::sync::Arc<std::sync::Mutex<std::collections::VecDeque<MouseEvent>>>,
    worker: Option<std::thread::JoinHandle<()>>,
}
#[cfg(feature = "native")]
impl BoardInput {
    pub fn start(scale: f32) -> Result<Self, Error> {
        use std::{
            collections::VecDeque,
            sync::{
                atomic::{AtomicBool, Ordering},
                Arc, Mutex,
            },
            time::{Duration, Instant},
        };
        let stop = Arc::new(AtomicBool::new(false));
        let events = Arc::new(Mutex::new(VecDeque::new()));
        let worker_stop = stop.clone();
        let worker_events = events.clone();
        let worker = std::thread::Builder::new()
            .name("startup-touch".into())
            .spawn(move || {
                let fd = match rustix::fs::open(
                    "/dev/input/by-path/platform-894000.i2c-event",
                    rustix::fs::OFlags::RDONLY | rustix::fs::OFlags::NONBLOCK,
                    rustix::fs::Mode::empty(),
                ) {
                    Ok(fd) => Some(fd),
                    Err(error) => {
                        eprintln!("mouse: using raylib touch, can't open touch device: {error}");
                        None
                    }
                };
                let mut slots = TouchSlots::default();
                let mut mouse = Mouse::default();
                let start = Instant::now();
                let period = Duration::from_secs_f64(1.0 / 140.0);
                let mut next = start;
                while !worker_stop.load(Ordering::Relaxed) {
                    crate::bridge::ffi::poll_input();
                    let mut append = |active: Option<[bool; 2]>| {
                        for slot in 0..2u8 {
                            let sample = crate::bridge::ffi::sample_input(i32::from(slot));
                            let down = active.map_or(sample.down, |state| state[usize::from(slot)]);
                            if let Some(event) = mouse.sample(
                                slot,
                                Point {
                                    x: sample.x / scale,
                                    y: sample.y / scale,
                                },
                                down,
                                start.elapsed().as_secs_f64(),
                            ) {
                                let Ok(mut queue) = worker_events.lock() else {
                                    return;
                                };
                                if queue.len() == 140 {
                                    queue.pop_front();
                                }
                                queue.push_back(event);
                            }
                        }
                    };
                    if let Some(fd) = &fd {
                        let mut bytes = [0u8; 24 * 64];
                        if let Ok(count) = rustix::io::read(fd, &mut bytes) {
                            for event in bytes[..count].chunks_exact(24) {
                                let kind = u16::from_ne_bytes([event[16], event[17]]);
                                let code = u16::from_ne_bytes([event[18], event[19]]);
                                let value = i32::from_ne_bytes([
                                    event[20], event[21], event[22], event[23],
                                ]);
                                if let Some(active) = slots.event(kind, code, value) {
                                    append(Some(active));
                                }
                            }
                        }
                    } else {
                        append(None);
                    }
                    next += period;
                    let now = Instant::now();
                    if next > now {
                        std::thread::sleep(next - now);
                    } else {
                        next = now;
                    }
                }
            })?;
        Ok(Self {
            stop,
            events,
            worker: Some(worker),
        })
    }
    pub fn drain(&self) -> Result<Vec<MouseEvent>, Error> {
        Ok(self
            .events
            .lock()
            .map_err(|_| Error::Contract("touch queue poisoned"))?
            .drain(..)
            .collect())
    }
}
#[cfg(feature = "native")]
impl Drop for BoardInput {
    fn drop(&mut self) {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            if worker.join().is_err() {
                eprintln!("startup touch worker panicked");
            }
        }
    }
}
