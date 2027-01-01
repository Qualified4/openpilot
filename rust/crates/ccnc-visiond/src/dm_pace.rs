//! Start the detector just after driver inference releases the shared GPU.
use crate::{capacity, clock_ns, Sub};
use std::time::Duration;

const SERVICE: &str = "driverStateV2";
const LIMIT_NS: u64 = 60_000_000;
// Do not mistake delayed delivery for the beginning of a GPU idle interval.
const MAX_AGE_NS: u64 = 5_000_000;

pub fn subscribe() -> Option<Sub> {
    // Keep only the newest completion. A missing timing hint must not disable detection.
    Sub::for_runtime(SERVICE, true, capacity(SERVICE))
        .map_err(|err| eprintln!("ccnc_visiond: driver timing unavailable: {err}"))
        .ok()
}

pub fn wait(driver: &mut Sub) {
    wait_for_completion(
        || clock_ns(libc::CLOCK_MONOTONIC),
        |timeout| driver.receive(timeout).ok().flatten(),
    );
}

fn completion(bytes: &[u8]) -> Option<u64> {
    let message = ccnc_vision_msg::Message::new(bytes)?;
    let event = message.root()?;
    // cereal/log.capnp: driverStateV2 @92 is union member 90, valid defaults to true.
    (event.u16_at(8) == 90 && !event.bit(80)).then(|| event.u64_at(0))
}

fn wait_for_completion(
    mut now: impl FnMut() -> u64,
    mut receive: impl FnMut(Duration) -> Option<Vec<u8>>,
) {
    let start = now();
    let deadline = start.saturating_add(LIMIT_NS);
    // At 20 Hz at most one queued value and two new frames fit. Bound work even
    // for a corrupt publisher, and never restart the timeout after a stale frame.
    for _ in 0..3 {
        let remaining = deadline.saturating_sub(now());
        if remaining < 1_000_000 {
            return; // msgq truncates timeouts to whole milliseconds
        }
        let Some(bytes) = receive(Duration::from_nanos(remaining)) else {
            return;
        };
        let received = now();
        if received >= deadline
            || completion(&bytes)
                .is_some_and(|t| t > start && t <= received && received - t <= MAX_AGE_NS)
        {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    fn event(time: u64) -> Vec<u8> {
        // Single segment, root struct with two data words and one pointer.
        [4u64 << 32, (2u64 << 32) | (1u64 << 48), time, 90, 0]
            .into_iter()
            .flat_map(u64::to_le_bytes)
            .collect()
    }

    #[test]
    fn twenty_hz_waits_for_next_completion_after_preprocessing() {
        for phase in [0, 1, 25, 49] {
            let clock = Cell::new(50 + phase);
            let mut frames = [50u64, 100].into_iter();
            wait_for_completion(
                || clock.get() * 1_000_000,
                |timeout| {
                    let t = frames
                        .next()
                        .expect("must submit immediately after the next completion");
                    assert!(timeout.as_millis() >= (t.saturating_sub(clock.get())) as u128);
                    clock.set(clock.get().max(t));
                    Some(event(t * 1_000_000))
                },
            );
            assert_eq!(clock.get(), 100);
        }
    }

    #[test]
    fn startup_and_signal_loss_use_one_deadline_per_inference() {
        let clock = Cell::new(0);
        for expected in [60, 120, 180] {
            let mut queued = expected != 60;
            wait_for_completion(
                || clock.get() * 1_000_000,
                |timeout| {
                    if std::mem::take(&mut queued) {
                        clock.set(clock.get() + 12);
                        return Some(event(1));
                    }
                    clock.set(clock.get() + timeout.as_millis() as u64);
                    None
                },
            );
            assert_eq!(clock.get(), expected);
        }
    }

    #[test]
    fn reversed_future_and_invalid_messages_do_not_release_early() {
        let mut invalid = event(101);
        invalid[26] = 1;
        let mut other = event(101);
        other[24] = 21;
        for bad in [
            event(99),
            event(100),
            event(u64::MAX),
            invalid,
            other,
            vec![],
        ] {
            let clock = Cell::new(100);
            let mut frames = [bad, event(102)].into_iter();
            wait_for_completion(
                || clock.get(),
                |_| {
                    clock.set(clock.get() + 1);
                    Some(frames.next().unwrap())
                },
            );
            assert_eq!(clock.get(), 102);
        }
    }

    #[test]
    fn delayed_delivery_must_still_be_near_completion() {
        for age in [MAX_AGE_NS, MAX_AGE_NS + 1] {
            let clock = Cell::new(0);
            let mut reads = 0;
            wait_for_completion(
                || clock.get(),
                |_| {
                    reads += 1;
                    clock.set(clock.get() + age + 1);
                    Some(event(if reads == 1 { 1 } else { clock.get() }))
                },
            );
            assert_eq!(reads, if age == MAX_AGE_NS { 1 } else { 2 });
        }
    }

    #[test]
    fn malformed_flood_is_bounded_even_on_a_stalled_clock() {
        let mut reads = 0;
        wait_for_completion(
            || 0,
            |_| {
                reads += 1;
                Some(event(0))
            },
        );
        assert_eq!(reads, 3);
    }
}
