use super::{
    protocol::{receive_bounded, TIMED_OUT},
    Client, Frame,
};
use crate::Error;
use std::{
    io::Write,
    sync::atomic::Ordering,
    time::{Duration, Instant},
};

const INFERENCE_TIMEOUT: Duration = Duration::from_millis(150);
const LATE_RESPONSE_LIMIT: Duration = Duration::from_millis(450);
const LATE_WINDOW: Duration = Duration::from_secs(10);
const LATE_COUNT: usize = 3;

impl Client {
    fn frame_response(&mut self, timeout: Duration) -> Result<Vec<u8>, Error> {
        let stdout = self
            .child
            .as_mut()
            .and_then(|child| child.stdout.as_mut())
            .ok_or(Error::Contract("missing worker output"))?;
        let mut scratch = Vec::new();
        let partial = self
            .live
            .as_mut()
            .map_or(&mut scratch, |live| &mut live.response);
        receive_bounded(stdout, timeout, timeout, &self.cancelled, partial, || None)
    }

    fn map(&self) -> Result<&super::SharedMap, Error> {
        self.map
            .as_ref()
            .ok_or(Error::Contract("worker shared map missing"))
    }

    pub(super) fn drain_pending(&mut self) -> Result<bool, Error> {
        let Some((sent, prepare_only)) = self.live.as_ref().and_then(|live| live.pending) else {
            return Ok(true);
        };
        let remaining = LATE_RESPONSE_LIMIT.saturating_sub(sent.elapsed());
        let response = match self.frame_response(remaining.min(INFERENCE_TIMEOUT)) {
            Ok(response) if sent.elapsed() < LATE_RESPONSE_LIMIT => response,
            Ok(_) => return Err(Error::Contract(TIMED_OUT)),
            Err(Error::Contract(TIMED_OUT)) if sent.elapsed() < LATE_RESPONSE_LIMIT => {
                return Ok(false);
            }
            Err(error) => return Err(error),
        };
        match response.as_slice() {
            b"1\n" => {
                let mut discarded = vec![0; self.output.len()];
                self.map()?.read(self.info.input_bytes, &mut discarded)?;
                if discarded
                    .chunks_exact(4)
                    .any(|bytes| !f32::from_le_bytes(bytes.try_into().unwrap()).is_finite())
                {
                    return Err(Error::Contract("non-finite model output"));
                }
            }
            // carrot's worker answers '0' when it restored history and holds output.
            b"0\n" if prepare_only || self.python => {}
            _ => return Err(Error::Contract("invalid model worker response")),
        }
        // The recurrent graph consumed the request, but this output belongs to
        // an older frame. It must never reach either values or raw_output().
        self.live.as_mut().expect("pending live request").pending = None;
        Ok(true)
    }

    /// Update the N16 inputs before submitting the camera frame. An unchanged
    /// map stays in the shared input buffer until mapsd replaces or clears it.
    pub fn set_navigation(
        &mut self,
        navigation: &[f32; 47],
        map: Option<&[u8]>,
    ) -> Result<(), Error> {
        let address = |name| {
            self.info
                .layout
                .get(name)
                .map(|v| v.offset)
                .ok_or(Error::Contract("worker navigation input missing"))
        };
        let start = address("navigation")?;
        for (dst, value) in self.packed[start..start + 47 * 4]
            .chunks_exact_mut(4)
            .zip(navigation)
        {
            dst.copy_from_slice(&value.to_le_bytes());
        }
        if let Some(map) = map {
            if map.len() != 256 * 256 {
                return Err(Error::Contract("worker navigation map size"));
            }
            let start = address("nav_map")?;
            for (dst, pixel) in self.packed[start..start + map.len() * 4]
                .chunks_exact_mut(4)
                .zip(map)
            {
                dst.copy_from_slice(&f32::from(*pixel).to_le_bytes());
            }
        }
        Ok(())
    }

    pub(super) fn run_inner(
        &mut self,
        frame: Frame<'_>,
        prepare_only: bool,
    ) -> Result<bool, Error> {
        if self.cancelled.load(Ordering::Acquire) {
            return Err(Error::Cancelled);
        }
        if frame.inputs.len() < 12
            || frame.main.len() != self.info.frame_size
            || frame.extra.len() != self.info.frame_size
        {
            return Err(Error::Contract("model worker input layout mismatch"));
        }
        for (target, value) in self.packed[..72]
            .chunks_exact_mut(4)
            .zip(frame.transforms.into_iter().flatten())
        {
            target.copy_from_slice(&value.to_le_bytes());
        }
        for (name, values) in [
            ("desire", &frame.inputs[..8]),
            ("traffic_convention", &frame.inputs[8..10]),
            ("action_t", &frame.inputs[10..12]),
        ] {
            let view = &self.info.layout[name];
            for (target, value) in self.packed[view.offset..view.offset + values.len() * 4]
                .chunks_exact_mut(4)
                .zip(values)
            {
                target.copy_from_slice(&value.to_le_bytes());
            }
        }
        let head = self.packed.len();
        let map = self
            .map
            .as_mut()
            .ok_or(Error::Contract("worker shared map missing"))?;
        map.write(0, &self.packed)?;
        map.write(head, frame.main)?;
        map.write(head + frame.main.len(), frame.extra)?;
        self.child
            .as_mut()
            .and_then(|child| child.stdin.as_mut())
            .ok_or(Error::Contract("missing worker input"))?
            // carrot's worker knows only 'r': its fused graph advances history
            // and returns a full policy on catch-up frames too.
            .write_all(if prepare_only && !self.python {
                b"p"
            } else {
                b"r"
            })?;
        let sent = Instant::now();
        let absorbable = !self.first && self.live.is_some();
        let timeout = if absorbable {
            INFERENCE_TIMEOUT
        } else {
            Duration::from_secs(if self.first { 30 } else { 5 })
        };
        let response = match self.frame_response(timeout) {
            Err(Error::Contract(TIMED_OUT)) if absorbable => {
                let live = self.live.as_mut().expect("live worker");
                let now = Instant::now();
                while live
                    .late
                    .front()
                    .is_some_and(|time| now.duration_since(*time) > LATE_WINDOW)
                {
                    live.late.pop_front();
                }
                live.late.push_back(now);
                if live.late.len() >= LATE_COUNT {
                    return Err(Error::Contract(TIMED_OUT));
                }
                live.pending = Some((sent, prepare_only));
                return Ok(false);
            }
            reply => reply?,
        };
        // '0': no new output this cycle (Rust worker: prepare only; carrot's
        // worker: it restored recurrent history and holds the last output).
        if response == b"0\n" && (prepare_only || (self.python && !self.first)) {
            return Ok(false);
        }
        if response != b"1\n" {
            return Err(Error::Contract("invalid model worker response"));
        }
        self.first = false;
        self.map
            .as_ref()
            .ok_or(Error::Contract("worker shared map missing"))?
            .read(self.info.input_bytes, &mut self.output)?;
        for (value, bytes) in self.values.iter_mut().zip(self.output.chunks_exact(4)) {
            *value = f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        }
        if !self.values.iter().all(|value| value.is_finite()) {
            return Err(Error::Contract("non-finite model output"));
        }
        Ok(true)
    }
}
