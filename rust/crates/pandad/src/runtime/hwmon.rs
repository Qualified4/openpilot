use super::{Error, Shared};
use openpilot_logging::record::Level;
use std::{
    sync::atomic::{AtomicBool, AtomicU64, Ordering},
    time::{Duration, Instant},
};

#[derive(Default)]
pub(super) struct Hwmon {
    // Publish a coherent pair without taking a lock in the 100 Hz loop.
    pair: AtomicU64,
    initialized: AtomicBool,
}

impl Hwmon {
    fn publish(&self, voltage: u32, current: u32) {
        self.pair.store(
            (u64::from(voltage) << 32) | u64::from(current),
            Ordering::Relaxed,
        );
        self.initialized.store(true, Ordering::Release);
    }

    pub(super) fn sample(&self) -> Option<(u32, u32)> {
        self.initialized.load(Ordering::Acquire).then(|| {
            let pair = self.pair.load(Ordering::Relaxed);
            ((pair >> 32) as u32, pair as u32)
        })
    }

    pub(super) fn run(&self, shared: &Shared) -> Result<(), Error> {
        // New threads inherit the main loop's FIFO policy on the device.
        if shared.hardware.board {
            if let Err(error) = openpilot_panda_spi_linux::set_scheduler(libc::SCHED_OTHER, 0) {
                shared.logs.write(
                    Level::Warning,
                    format!("failed to lower hwmon priority: {error}"),
                );
            }
        }
        self.sample_until_stopped(&shared.stop, || {
            let start = Instant::now();
            let (voltage, current) = shared.hardware.power();
            let elapsed = start.elapsed().as_secs_f64() * 1000.;
            if elapsed > 50. {
                shared
                    .logs
                    .write(Level::Warning, format!("reading hwmon took {elapsed:.6}ms"));
            }
            (voltage, current)
        });
        Ok(())
    }

    fn sample_until_stopped(&self, stop: &AtomicBool, mut read: impl FnMut() -> (u32, u32)) {
        while !stop.load(Ordering::Relaxed) {
            let (voltage, current) = read();
            self.publish(voltage, current);
            if !stop.load(Ordering::Relaxed) {
                std::thread::park_timeout(Duration::from_millis(500));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pending_read_does_not_block_sample_or_restart_after_stop() {
        let power = Hwmon::default();
        let stop = AtomicBool::new(false);
        let (entered, ready) = std::sync::mpsc::channel();
        let (resume, blocked) = std::sync::mpsc::channel();
        std::thread::scope(|scope| {
            let (power, stop) = (&power, &stop);
            let thread = scope.spawn(move || {
                power.sample_until_stopped(stop, || {
                    entered.send(()).unwrap();
                    blocked.recv_timeout(Duration::from_secs(2)).unwrap();
                    (12000, 700)
                });
            });
            ready.recv_timeout(Duration::from_secs(2)).unwrap();
            assert_eq!(power.sample(), None);
            stop.store(true, Ordering::Relaxed);
            resume.send(()).unwrap();
            thread.join().unwrap();
            assert_eq!(power.sample(), Some((12000, 700)));
        });
    }

    #[test]
    fn waits_for_first_sample_and_preserves_zero_and_signed_bits() {
        let power = Hwmon::default();
        assert_eq!(power.sample(), None);
        for (voltage, current) in [(0, 0), (12345, u32::MAX), (u32::MAX, 1)] {
            power.publish(voltage, current);
            assert_eq!(power.sample(), Some((voltage, current)));
        }
    }
}
