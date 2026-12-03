use super::*;
use std::sync::{atomic::AtomicU64, Weak};
use std::time::{Duration, Instant};

#[derive(Clone, Default)]
struct VirtualClock(Arc<AtomicU64>);
impl Clock for VirtualClock {
    fn now_ns(&self) -> u64 {
        self.0.load(Ordering::SeqCst)
    }
}
impl VirtualClock {
    fn advance_us(&self, us: u64) {
        self.0.fetch_add(us * 1000, Ordering::SeqCst);
    }
}

#[derive(Default)]
struct Hooks {
    clock: VirtualClock,
    device: OnceLock<Weak<Device<Bus>>>,
    logs: Mutex<Vec<(u8, String)>>,
    yields: AtomicU64,
    sleeps: Mutex<Vec<u32>>,
    contend: AtomicBool,
}
impl Hooks {
    fn check_unlocked(&self) -> Arc<Device<Bus>> {
        let dev = self.device.get().unwrap().upgrade().unwrap();
        assert!(
            !dev.state
                .try_lock()
                .expect("state held in retry hook")
                .io
                .locked
        );
        assert!(dev.shared.bus.try_lock().is_ok());
        dev
    }
}
impl RetryHooks for Arc<Hooks> {
    fn yield_now(&self) {
        self.check_unlocked();
        self.yields.fetch_add(1, Ordering::SeqCst);
    }
    fn sleep_us(&self, us: u32) {
        let dev = self.check_unlocked();
        self.sleeps.lock().unwrap().push(us);
        self.clock.advance_us(us.into());
        if self.contend.swap(false, Ordering::SeqCst) {
            // Hold admission until all three contenders have registered on this handle.
            let gate = dev.shared.priority.acquire(0);
            std::thread::scope(|scope| {
                let tx = scope.spawn(|| dev.bulk_write(3, &[0x42], 100).unwrap());
                let rx = scope.spawn(|| dev.bulk_read(0x81, &mut [0; 1], 100).unwrap());
                let control = scope.spawn(|| dev.control_write(0xa1, 0, 0, 100).unwrap());
                let deadline = Instant::now() + Duration::from_secs(5);
                while dev.shared.priority.waiters() != [1, 1, 1] && Instant::now() < deadline {
                    std::thread::yield_now();
                }
                let queued = dev.shared.priority.waiters();
                drop(gate);
                assert_eq!(queued, [1, 1, 1]);
                assert_eq!(
                    (
                        tx.join().unwrap(),
                        rx.join().unwrap(),
                        control.join().unwrap()
                    ),
                    (0, 1, 0)
                );
            });
        }
    }
    fn log(&self, level: u8, message: String) {
        self.check_unlocked();
        self.logs.lock().unwrap().push((level, message));
    }
}

#[derive(Default)]
struct Bus {
    hooks: Arc<Hooks>,
    nacks: usize,
    silent_recovery: usize,
    recovery_delay_us: u64,
    lock_us: u64,
    late_wake_us: u64,
    phase: u8,
    endpoint: u8,
    locked: bool,
    wire: Vec<(u64, Vec<u8>)>,
}
impl Io for Bus {
    fn now_ns(&mut self) -> u64 {
        self.hooks.clock.now_ns()
    }
    fn wait_until(&mut self, start: u64, duration: u64) {
        let now = self.now_ns();
        if start + duration > now {
            self.hooks.clock.0.store(
                start + duration + self.late_wake_us * 1000,
                Ordering::SeqCst,
            );
        }
    }
    fn transfer(&mut self, tx: &mut [u8], rx: &mut [u8], len: usize) -> i32 {
        assert!(self.locked);
        let now = self.now_ns();
        self.wire.push((now, tx[..len].to_vec()));
        self.hooks.clock.advance_us(10);
        rx[..len].fill(0);
        if len == 1024 {
            self.hooks.clock.advance_us(self.recovery_delay_us);
            assert!(tx[..len].iter().all(|&b| b == 0x14));
            if self.silent_recovery > 0 {
                self.silent_recovery -= 1;
            } else {
                rx[0] = 0x1f;
            }
            return len as i32;
        }
        match self.phase {
            0 => {
                assert_eq!(tx[0], 0x5a);
                self.endpoint = tx[1];
            }
            1 if self.nacks > 0 => {
                self.nacks -= 1;
                rx[0] = 0x1f;
                self.phase = 0;
                return len as i32;
            }
            1 => rx[0] = 0x79,
            2 => {}
            3 => rx[..3].copy_from_slice(&[0x85, u8::from(self.endpoint == 0x81), 0]),
            4 if self.endpoint == 0x81 => rx[..2].copy_from_slice(&[0x31, 0x1e]),
            4 => rx[0] = 0x2e,
            _ => unreachable!(),
        }
        self.phase = (self.phase + 1) % 5;
        len as i32
    }
    fn log(&mut self, _: u8, _: String) {}
}
impl Transport for Bus {
    type Clock = VirtualClock;
    fn clock(&self) -> VirtualClock {
        self.hooks.clock.clone()
    }
    type Hooks = Arc<Hooks>;
    fn retry_hooks(&self) -> Arc<Hooks> {
        self.hooks.clone()
    }
    fn file_lock(&mut self) {
        assert!(!self.locked);
        self.locked = true;
        self.hooks.clock.advance_us(self.lock_us);
    }
    fn file_unlock(&mut self) {
        assert!(self.locked);
        self.locked = false;
    }
    fn close(&mut self) {}
}
fn fixture(io: Bus) -> Arc<Device<Bus>> {
    let dev = Arc::new(Device {
        shared: Arc::default(),
        clock: io.clock(),
        hooks: io.retry_hooks(),
        state: Mutex::new(State {
            protocol: Protocol::default(),
            io,
        }),
        serial: "fixture".into(),
        connected: true.into(),
        healthy: true.into(),
    });
    dev.hooks.device.set(Arc::downgrade(&dev)).unwrap();
    dev
}
fn diag(dev: &Device<Bus>, prefix: &str) -> String {
    dev.hooks
        .logs
        .lock()
        .unwrap()
        .iter()
        .find(|(level, text)| *level == 30 && text.starts_with(prefix))
        .unwrap()
        .1
        .clone()
}
fn field(log: &str, key: &str) -> u64 {
    log.split_once(&format!("{key}="))
        .unwrap()
        .1
        .split(',')
        .next()
        .unwrap()
        .parse()
        .unwrap()
}
#[test]
fn can_tx_rx_wire_and_quiet_intervals() {
    let dev = fixture(Bus::default());
    assert_eq!(dev.bulk_write(3, &[0x42], 100).unwrap(), 0);
    let mut rx = [0];
    assert_eq!(dev.bulk_read(0x81, &mut rx, 100).unwrap(), 1);
    assert_eq!(rx, [0x31]);
    let state = dev.state.lock().unwrap();
    let wire = &state.io.wire;
    let expected: &[&[u8]] = &[
        &[0x5a, 3, 1, 0, 0, 0, 0xf3],
        &[0x11],
        &[0x42, 0xe9],
        &[0x13; 3],
        &[0x13],
        &[0x5a, 0x81, 0, 0, 1, 0, 0x71],
        &[0x11],
        &[0xab],
        &[0x13; 3],
        &[0x13; 2],
    ];
    assert_eq!(
        wire.iter().map(|(_, b)| b.as_slice()).collect::<Vec<_>>(),
        expected
    );
    for (previous, next) in [(1, 2), (4, 5), (6, 7)] {
        assert!(wire[next].0 - (wire[previous].0 + 10_000) >= 400_000);
    }
}
#[test]
fn two_nacks_attribute_first_failure_and_complete_request() {
    let dev = fixture(Bus {
        nacks: 2,
        ..Bus::default()
    });
    assert_eq!(dev.bulk_write(3, &[0x42], 100).unwrap(), 0);
    let event = dev.shared.error_event();
    assert_eq!(
        (
            event.attempts,
            event.recoveries,
            event.result,
            event.final_result
        ),
        (3, 2, -2, 0)
    );
    assert_eq!(dev.hooks.yields.load(Ordering::SeqCst), 2);
    assert!(dev.hooks.sleeps.lock().unwrap().is_empty());
    let log = diag(&dev, "spi_failure_diag");
    assert_eq!((event.total_us, field(&log, "first_total_us")), (450, 450));
    assert_eq!(field(&log, "request_total_us"), 1750);
    assert_eq!(field(&log, "request_sequence"), 1);
    assert_eq!(field(&log, "request_hack_polls"), 3);
    assert_eq!(field(&log, "request_recovery_xfers"), 6);
    assert_eq!(field(&log, "request_recovery_xfer_us"), 60);
    assert!(log.contains("request_endpoint=0x3,"));
}
#[test]
fn late_wake_lock_and_late_recovery_response_are_separate() {
    let dev = fixture(Bus {
        nacks: 1,
        silent_recovery: 2,
        lock_us: 75,
        late_wake_us: 125,
        ..Bus::default()
    });
    assert_eq!(dev.bulk_read(0x81, &mut [0; 1], 100).unwrap(), 1);
    let log = diag(&dev, "spi_failure_diag");
    assert_eq!(field(&log, "request_lock_us"), 150);
    assert_eq!(field(&log, "request_turnaround_us"), 1425);
    assert_eq!(field(&log, "request_recovery_xfers"), 5);
    assert_eq!(field(&log, "request_recovery_xfer_us"), 50);
    assert_eq!(field(&log, "request_recovery_us"), 50);
    assert_eq!(field(&log, "request_total_us"), 1695);
}
#[test]
fn can_and_control_run_in_priority_order_during_backoff() {
    let dev = fixture(Bus {
        nacks: 4,
        ..Bus::default()
    });
    dev.hooks.contend.store(true, Ordering::SeqCst);
    assert_eq!(dev.control_write(0xa1, 0, 0, 100).unwrap(), 0);
    let state = dev.state.lock().unwrap();
    let endpoints = state
        .io
        .wire
        .iter()
        .filter(|(_, b)| b.len() == 7 && b[0] == 0x5a)
        .map(|(_, b)| b[1])
        .collect::<Vec<_>>();
    assert_eq!(endpoints, [0, 0, 0, 0, 3, 0x81, 0, 0]);
    assert_eq!(*dev.hooks.sleeps.lock().unwrap(), [200]);
    assert!(dev
        .hooks
        .logs
        .lock()
        .unwrap()
        .contains(&(10, "NACK sleep 4".into())));
}
#[test]
fn phase_window_keeps_the_longest_requests_own_counters() {
    let dev = fixture(Bus {
        nacks: 2,
        ..Bus::default()
    });
    for i in 0..100 {
        dev.state.lock().unwrap().io.lock_us = if i == 13 { 5000 } else { 0 };
        dev.bulk_write(3, &[0x42], 100).unwrap();
    }
    let log = diag(&dev, "spi_phase_diag");
    assert_eq!(field(&log, "request_sequence"), 14);
    assert_eq!(field(&log, "total_max_us"), field(&log, "request_total_us"));
    assert_eq!(field(&log, "request_lock_us"), 5000);
    assert_eq!(field(&log, "request_turnaround_us"), 400);
    assert_eq!(field(&log, "request_hack_polls"), 1);
    assert_eq!(field(&log, "request_recovery_xfers"), 0);
    assert_eq!(field(&log, "recoveries"), 2);
}

#[test]
fn recovery_deadline_reports_request_without_changing_alert_sequence() {
    let dev = fixture(Bus {
        nacks: 1,
        silent_recovery: 100,
        recovery_delay_us: 25_000,
        ..Bus::default()
    });
    assert!(matches!(
        dev.bulk_read(0x81, &mut [0; 1], 100),
        Err(Error::Request(RequestError::RecoveryTimeout))
    ));
    assert!(!dev.connected());
    assert_eq!(dev.shared.error_sequence(), 0);
    let log = diag(&dev, "spi_failure_diag");
    assert!(log.contains("final_error=SPI recovery exceeded its 500 ms budget"));
    assert_eq!(field(&log, "request_recovery_xfers"), 20);
    assert_eq!(field(&log, "request_recovery_xfer_us"), 500_200);
    assert_eq!(
        field(&log, "first_total_us"),
        field(&log, "request_total_us")
    );
}
