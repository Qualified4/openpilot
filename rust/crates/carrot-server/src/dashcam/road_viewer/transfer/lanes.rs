//! Which bytes of the parallel uploads are stored, in flight or waiting for a
//! retry, and which chunk goes out next. Pure state: no I/O and no clock reads
//! except where a permit is handed out.

use super::{backoff_delay, source, CHUNK_TARGET, INITIAL_CHUNK, RETRIES};
use std::{
    collections::BTreeMap,
    sync::Mutex,
    time::{Duration, Instant},
};
use tokio::sync::watch;

/// PUTs in flight over all files and batches of a run.
pub(super) const CONNECTIONS: usize = 4;
pub(super) const CHUNK_LIMIT: u64 = 4 * 1024 * 1024;
/// How long `upload_busy` answers are waited out, from the first one.
pub(super) const BUSY_LIMIT: Duration = Duration::from_secs(180);
const BUSY_BACKOFF: Duration = Duration::from_secs(5);
/// Two failed connections within this time cost one connection, and the same
/// time without a failure gives one back.
const CALM: Duration = Duration::from_secs(60);

/// `[start, end)`
pub(super) type Span = (u64, u64);

/// Sorted rows that neither overlap nor touch.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(super) struct Ranges(Vec<Span>);

impl Ranges {
    /// Rows as the server must report them for a file of `size` bytes.
    pub fn parse(rows: Vec<Span>, size: u64) -> Option<Self> {
        (rows.iter().all(|(start, end)| start < end && *end <= size)
            && rows.windows(2).all(|pair| pair[0].1 < pair[1].0))
        .then_some(Self(rows))
    }

    pub fn insert(&mut self, (mut start, mut end): Span) {
        let first = self.0.partition_point(|row| row.1 < start);
        let last = self.0.partition_point(|row| row.0 <= end);
        if first < last {
            start = start.min(self.0[first].0);
            end = end.max(self.0[last - 1].1);
        }
        self.0.splice(first..last, [(start, end)]);
    }

    /// The end of the stored bytes that start at 0.
    pub fn prefix(&self) -> u64 {
        self.0
            .first()
            .filter(|row| row.0 == 0)
            .map_or(0, |row| row.1)
    }

    pub fn total(&self) -> u64 {
        self.0.iter().map(|row| row.1 - row.0).sum()
    }

    fn overlaps(&self, (start, end): Span) -> bool {
        self.0.iter().any(|row| row.0 < end && start < row.1)
    }

    fn gaps(&self, size: u64) -> Vec<Span> {
        let mut gaps = Vec::new();
        let mut at = 0;
        for &(start, end) in &self.0 {
            if at < start {
                gaps.push((at, start));
            }
            at = end;
        }
        if at < size {
            gaps.push((at, size));
        }
        gaps
    }
}

/// The limits a server sets for a parallel session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Terms {
    /// Largest chunk to send: the server's limit, its window and `CHUNK_LIMIT`.
    pub chunk: u64,
    pub connections: usize,
    pub window: u64,
    pub min_chunk: u64,
}

/// What failed attempts have used up for some bytes. It outlives the chunk:
/// halves of a split chunk and chunks planned anew after a resync inherit it.
#[derive(Clone, Copy, Debug)]
struct Spent {
    span: Span,
    failures: usize,
    busy: usize,
    busy_since: Option<Instant>,
    rejected: bool,
    kind: &'static str,
    delay: Duration,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Trouble {
    /// No answer, or one that does not say whether the bytes were stored.
    Lost,
    /// Like `Lost`, after the request outlived its deadline.
    TimedOut,
    Busy,
    /// `invalid_chunk`, for example a body cut short on the way.
    Rejected,
}

#[derive(Debug, Default)]
struct File {
    size: u64,
    stored: Ranges,
    sending: Vec<Span>,
    waiting: Vec<(Span, Instant)>,
    spent: Vec<Spent>,
}

impl File {
    /// The lowest bytes nobody has or is handling, as a chunk the server will
    /// accept now.
    fn fresh(&self, terms: &Terms, wanted: u64) -> Option<Span> {
        let mut held = Ranges::default();
        let mut taken = self.stored.clone();
        for &span in self.sending.iter().chain(self.waiting.iter().map(|w| &w.0)) {
            held.insert(span);
            taken.insert(span);
        }
        let limit = self.stored.prefix().saturating_add(terms.window);
        for (start, gap_end) in taken.gaps(self.size) {
            if start >= limit {
                break;
            }
            let mut end = gap_end.min(start + wanted);
            let left = gap_end - end;
            if gap_end < self.size && left > 0 && left < terms.min_chunk {
                // The rest would be too short for a chunk of its own.
                let shorter = gap_end - terms.min_chunk;
                if gap_end - start <= terms.chunk {
                    end = gap_end;
                } else if shorter >= start + terms.min_chunk {
                    end = shorter;
                }
            }
            end = end.min(limit);
            if end - start < terms.min_chunk && end < self.size {
                // A gap this short goes out with the stored bytes behind it.
                end = self.size.min(start + terms.min_chunk);
                if end > limit || held.overlaps((start, end)) {
                    continue;
                }
            }
            return Some((start, end));
        }
        None
    }

    fn spent_on(&self, span: Span) -> Spent {
        let none = Spent {
            span,
            failures: 0,
            busy: 0,
            busy_since: None,
            rejected: false,
            kind: "other",
            delay: Duration::ZERO,
        };
        self.spent
            .iter()
            .filter(|old| old.span.0 < span.1 && span.0 < old.span.1)
            .fold(none, |all, old| Spent {
                span,
                failures: all.failures.max(old.failures),
                busy: all.busy.max(old.busy),
                busy_since: match (all.busy_since, old.busy_since) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                },
                rejected: all.rejected || old.rejected,
                ..all
            })
    }

    fn forget(&mut self, (start, end): Span) {
        self.spent = self
            .spent
            .iter()
            .flat_map(|old| {
                let (from, to) = old.span;
                [(from, to.min(start)), (from.max(end), to)]
                    .into_iter()
                    .filter(|part| part.0 < part.1)
                    .map(|span| Spent { span, ..*old })
            })
            .collect();
    }
}

/// One chunk handed out for sending.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Ticket {
    generation: u64,
    pub file: usize,
    pub span: Span,
    /// The end of the time for `upload_busy`, once these bytes have met it.
    pub busy_until: Option<Instant>,
}

/// What a chunk has run out of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Exhausted {
    Attempts,
    BusyTime,
}

impl Ticket {
    pub fn length(&self) -> u64 {
        self.span.1 - self.span.0
    }
}

/// The parallel session of one batch.
#[derive(Debug)]
pub(super) struct Lane {
    terms: Terms,
    files: Vec<File>,
    /// Raised whenever the server's ranges replace ours, so that a late answer
    /// to an older chunk no longer counts.
    generation: u64,
    paused: bool,
    busy_limit: Duration,
}

impl Lane {
    pub fn new(
        terms: Terms,
        busy_limit: Duration,
        files: impl IntoIterator<Item = (u64, Ranges)>,
    ) -> Self {
        Self {
            terms,
            busy_limit,
            files: files
                .into_iter()
                .map(|(size, stored)| File {
                    size,
                    stored,
                    ..File::default()
                })
                .collect(),
            generation: 0,
            paused: false,
        }
    }

    pub fn pause(&mut self) {
        self.paused = true;
    }

    /// Takes over what the server says it has. Bytes of earlier 200 answers
    /// are not kept, waiting chunks are planned anew, and what failed attempts
    /// used up still counts for the bytes that are missing.
    pub fn reconcile(&mut self, terms: Option<Terms>, stored: Vec<Ranges>) {
        self.terms = terms.unwrap_or(self.terms);
        self.generation += 1;
        self.paused = false;
        for (file, stored) in self.files.iter_mut().zip(stored) {
            file.sending.clear();
            file.waiting.clear();
            for &row in &stored.0 {
                file.forget(row);
            }
            file.stored = stored;
        }
    }

    pub fn complete(&self) -> bool {
        self.files
            .iter()
            .all(|file| file.stored.total() == file.size)
    }

    pub fn received(&self) -> Vec<u64> {
        self.files.iter().map(|file| file.stored.total()).collect()
    }

    pub fn next_due(&self) -> Option<Instant> {
        let waiting = self.files.iter().flat_map(|file| &file.waiting);
        waiting.map(|(_, due)| *due).min()
    }

    /// When the time for `upload_busy` ends for bytes that are not in flight.
    /// A PUT in flight has it as its own deadline.
    pub fn busy_until(&self) -> Option<Instant> {
        let idle = self.files.iter().flat_map(|file| {
            let sending = |span: Span| file.sending.iter().any(|s| s.0 < span.1 && span.0 < s.1);
            file.spent.iter().filter(move |spent| !sending(spent.span))
        });
        let since = idle.filter_map(|spent| spent.busy_since).min();
        since.map(|since| since + self.busy_limit)
    }

    /// Attempts, reason and delay of the chunk that has failed most often.
    pub fn worst(&self) -> Option<(usize, &'static str, Duration)> {
        let spent = self.files.iter().flat_map(|file| &file.spent);
        spent
            .map(|spent| (spent.failures + spent.busy, spent.kind, spent.delay))
            .max_by_key(|(attempts, ..)| *attempts)
    }

    fn sending(&self) -> usize {
        self.files.iter().map(|file| file.sending.len()).sum()
    }

    fn open(&self) -> bool {
        !self.paused && self.sending() < self.terms.connections
    }

    fn retry(&self, now: Instant) -> Option<(Instant, usize, Span)> {
        let files = self.files.iter().enumerate();
        files
            .flat_map(|(index, file)| file.waiting.iter().map(move |w| (w.1, index, w.0)))
            .filter(|(due, ..)| *due <= now)
            .min()
    }

    fn fresh(&self, wanted: u64) -> Option<(usize, Span)> {
        let wanted = wanted.max(self.terms.min_chunk).min(self.terms.chunk);
        let files = self.files.iter().enumerate();
        files
            .filter_map(|(index, file)| Some((index, file, file.fresh(&self.terms, wanted)?)))
            .min_by_key(|(_, file, _)| {
                let left = file.size - file.stored.total();
                (file.sending.len(), std::cmp::Reverse(left))
            })
            .map(|(index, _, span)| (index, span))
    }

    fn take(&mut self, file: usize, span: Span) -> Ticket {
        let state = &mut self.files[file];
        state.waiting.retain(|waiting| waiting.0 != span);
        state.sending.push(span);
        let since = state.spent_on(span).busy_since;
        Ticket {
            busy_until: since.map(|at| at + self.busy_limit),
            generation: self.generation,
            file,
            span,
        }
    }

    /// The file of a chunk that is no longer in flight, or `None` when the
    /// server's ranges have replaced it since.
    fn settle(&mut self, ticket: &Ticket) -> Option<&mut File> {
        if ticket.generation != self.generation {
            return None;
        }
        let file = &mut self.files[ticket.file];
        file.sending.retain(|span| *span != ticket.span);
        Some(file)
    }

    pub fn stored(&mut self, ticket: &Ticket) {
        if let Some(file) = self.settle(ticket) {
            file.stored.insert(ticket.span);
            file.forget(ticket.span);
        }
    }

    /// Gives the bytes back without charging the chunk for it.
    pub fn release(&mut self, ticket: &Ticket) {
        self.settle(ticket);
    }

    /// Queues the chunk again and returns the delay. The time for
    /// `upload_busy` goes on through other errors.
    pub fn failed(
        &mut self,
        ticket: &Ticket,
        trouble: Trouble,
        kind: &'static str,
        now: Instant,
    ) -> Result<Duration, Exhausted> {
        let (min_chunk, limit) = (self.terms.min_chunk, self.busy_limit);
        let Some(file) = self.settle(ticket) else {
            return Ok(Duration::ZERO);
        };
        let mut spent = file.spent_on(ticket.span);
        if trouble == Trouble::Busy {
            spent.busy_since.get_or_insert(now);
        }
        if spent
            .busy_since
            .is_some_and(|at| now.duration_since(at) >= limit)
        {
            return Err(Exhausted::BusyTime);
        }
        let delay = if trouble == Trouble::Busy {
            spent.busy += 1;
            busy_delay(spent.busy - 1)
        } else {
            let again = spent.rejected && trouble == Trouble::Rejected;
            spent.rejected |= trouble == Trouble::Rejected;
            spent.failures += 1;
            if again || spent.failures >= RETRIES {
                return Err(Exhausted::Attempts);
            }
            jitter(backoff_delay(spent.failures - 1))
        };
        // Nothing waits past the end of the time for `upload_busy`.
        let left = spent
            .busy_since
            .map(|since| (since + limit).saturating_duration_since(now));
        let delay = left.map_or(delay, |left| delay.min(left));
        spent.kind = kind;
        spent.delay = delay;
        file.forget(ticket.span);
        file.spent.push(spent);
        let (start, end) = ticket.span;
        let middle = start + (end - start) / 2;
        if trouble == Trouble::TimedOut && middle - start >= min_chunk {
            file.waiting.push(((start, middle), now + delay));
            file.waiting.push(((middle, end), now + delay));
        } else {
            file.waiting.push((ticket.span, now + delay));
        }
        Ok(delay)
    }
}

/// Up to a quarter more, so that chunks that failed together spread out.
pub(super) fn jitter(delay: Duration) -> Duration {
    let random = uuid::Uuid::new_v4().as_bytes()[0];
    delay + delay.mul_f64(f64::from(random) / 1024.0)
}

pub(super) fn busy_delay(attempt: usize) -> Duration {
    jitter(backoff_delay(attempt.min(8)).min(BUSY_BACKOFF))
}

/// Chunk size and request deadline from the last PUTs of this run.
#[derive(Debug)]
struct Pace {
    chunk: u64,
    /// Bytes per second of one connection.
    rate: Option<f64>,
}

impl Pace {
    fn sent(&mut self, length: u64, elapsed: Duration) {
        // A short tail mostly measures the round trip.
        if length < source::BLOCK as u64 && elapsed < CHUNK_TARGET {
            return;
        }
        let rate = length as f64 / elapsed.as_secs_f64().max(0.01);
        let target = (rate * CHUNK_TARGET.as_secs_f64()) as u64 / 65536 * 65536;
        self.chunk = target.clamp(source::BLOCK as u64, CHUNK_LIMIT);
        self.rate = Some(rate);
    }

    fn timed_out(&mut self, length: u64, elapsed: Duration) {
        self.chunk = self.chunk.min(length / 2).max(source::BLOCK as u64);
        self.rate = Some(length as f64 / elapsed.as_secs_f64().max(0.01));
    }

    fn deadline(&self, length: u64) -> Duration {
        let seconds = self.rate.map_or(120.0, |rate| length as f64 / rate * 4.0);
        Duration::from_secs_f64(seconds.clamp(30.0, 120.0))
    }
}

#[derive(Debug, PartialEq, Eq)]
enum Pick {
    Chunk(usize, usize, Span),
    /// A waiting sequential PUT, by its number.
    Sequential(u64),
}

#[derive(Debug)]
struct Board {
    lanes: BTreeMap<usize, Lane>,
    /// Sequential PUTs waiting for a connection: batch and number.
    sequential: Vec<(usize, u64)>,
    issued: u64,
    active: usize,
    /// Connections given up after connection failures.
    cut: usize,
    failures: Vec<Instant>,
    calm_since: Option<Instant>,
    pace: Pace,
}

impl Board {
    /// The fewest and the most PUTs the open sessions allow at once.
    fn bounds(&self) -> (usize, usize) {
        let lanes = self.lanes.values().map(|lane| lane.terms.connections);
        let most = lanes.min().unwrap_or(CONNECTIONS).min(CONNECTIONS);
        (most.min(2), most)
    }

    fn limit(&self) -> usize {
        let (least, most) = self.bounds();
        most.saturating_sub(self.cut).max(least)
    }

    fn connection_failed(&mut self, now: Instant) {
        self.calm_since = Some(now);
        self.failures.retain(|at| now.duration_since(*at) < CALM);
        self.failures.push(now);
        if self.failures.len() >= 2 {
            self.failures.clear();
            if self.limit() > self.bounds().0 {
                self.cut += 1;
            }
        }
    }

    /// Retries that are due go first, then the earliest batch.
    fn pick(&mut self, now: Instant) -> Option<Pick> {
        if self.cut > 0
            && self
                .calm_since
                .is_none_or(|at| now.duration_since(at) >= CALM)
        {
            self.cut -= 1;
            self.calm_since = Some(now);
        }
        if self.active >= self.limit() {
            return None;
        }
        let open = || self.lanes.iter().filter(|(_, lane)| lane.open());
        let retry = open().find_map(|(&batch, lane)| {
            let (_, file, span) = lane.retry(now)?;
            Some(Pick::Chunk(batch, file, span))
        });
        if retry.is_some() {
            return retry;
        }
        let sequential = self.sequential.iter().min().copied();
        let fresh = open()
            .take_while(|(batch, _)| sequential.is_none_or(|(first, _)| **batch < first))
            .find_map(|(&batch, lane)| {
                let (file, span) = lane.fresh(self.pace.chunk)?;
                Some(Pick::Chunk(batch, file, span))
            });
        fresh.or(sequential.map(|(_, number)| Pick::Sequential(number)))
    }
}

/// Hands the run's connections to the batches that send at the same time.
pub(super) struct Arbiter {
    board: Mutex<Board>,
    changed: watch::Sender<()>,
}

impl Default for Arbiter {
    fn default() -> Self {
        Self {
            board: Mutex::new(Board {
                lanes: BTreeMap::new(),
                sequential: Vec::new(),
                issued: 0,
                active: 0,
                cut: 0,
                failures: Vec::new(),
                calm_since: None,
                pace: Pace {
                    chunk: INITIAL_CHUNK as u64,
                    rate: None,
                },
            }),
            changed: watch::channel(()).0,
        }
    }
}

impl Arbiter {
    fn board(&self) -> std::sync::MutexGuard<'_, Board> {
        self.board
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub fn subscribe(&self) -> watch::Receiver<()> {
        self.changed.subscribe()
    }

    pub fn enter(&self, batch: usize, lane: Lane) -> Entry<'_> {
        self.board().lanes.insert(batch, lane);
        self.changed.send_replace(());
        Entry {
            arbiter: self,
            batch,
        }
    }

    pub fn connection_failed(&self) {
        self.board().connection_failed(Instant::now());
    }

    pub fn sent(&self, length: u64, elapsed: Duration) {
        self.board().pace.sent(length, elapsed);
    }

    pub fn timed_out(&self, length: u64, elapsed: Duration) {
        self.board().pace.timed_out(length, elapsed);
    }

    pub fn deadline(&self, length: u64) -> Duration {
        self.board().pace.deadline(length)
    }

    fn seat(&self, mut board: std::sync::MutexGuard<'_, Board>) -> Seat<'_> {
        board.active += 1;
        drop(board);
        self.changed.send_replace(());
        Seat(self)
    }

    /// Waits for a connection for one PUT of a sequential session.
    pub async fn sequential(&self, batch: usize) -> Seat<'_> {
        let mut changed = self.subscribe();
        let number = {
            let mut board = self.board();
            board.issued += 1;
            let number = board.issued;
            board.sequential.push((batch, number));
            number
        };
        let _queued = Queued(self, number);
        loop {
            changed.borrow_and_update();
            {
                let mut board = self.board();
                if board.pick(Instant::now()) == Some(Pick::Sequential(number)) {
                    board.sequential.retain(|waiting| waiting.1 != number);
                    return self.seat(board);
                }
            }
            // A connection given back after a calm minute has no event.
            let _ = tokio::time::timeout(super::PROGRESS_TICK, changed.changed()).await;
        }
    }
}

struct Queued<'a>(&'a Arbiter, u64);

impl Drop for Queued<'_> {
    fn drop(&mut self) {
        let mut board = self.0.board();
        let before = board.sequential.len();
        board.sequential.retain(|waiting| waiting.1 != self.1);
        let left = board.sequential.len() < before;
        drop(board);
        if left {
            self.0.changed.send_replace(());
        }
    }
}

/// One of the run's connections, held while a PUT is read and sent.
pub(super) struct Seat<'a>(&'a Arbiter);

impl Drop for Seat<'_> {
    fn drop(&mut self) {
        self.0.board().active -= 1;
        self.0.changed.send_replace(());
    }
}

/// A batch's lane on the board. Dropping it takes the lane away.
pub(super) struct Entry<'a> {
    arbiter: &'a Arbiter,
    batch: usize,
}

impl<'a> Entry<'a> {
    pub fn with<T>(&self, work: impl FnOnce(&mut Lane) -> T) -> T {
        let mut board = self.arbiter.board();
        let result = work(board.lanes.get_mut(&self.batch).expect("entered lane"));
        drop(board);
        self.arbiter.changed.send_replace(());
        result
    }

    /// Reads the lane without waking the other batches.
    pub fn read<T>(&self, work: impl FnOnce(&Lane) -> T) -> T {
        work(&self.arbiter.board().lanes[&self.batch])
    }

    /// The next chunk, when it is this batch's turn.
    pub fn take(&self) -> Option<(Ticket, Seat<'a>)> {
        let mut board = self.arbiter.board();
        match board.pick(Instant::now()) {
            Some(Pick::Chunk(batch, file, span)) if batch == self.batch => {
                let lane = board.lanes.get_mut(&batch).expect("picked lane");
                let ticket = lane.take(file, span);
                Some((ticket, self.arbiter.seat(board)))
            }
            _ => None,
        }
    }
}

impl Drop for Entry<'_> {
    fn drop(&mut self) {
        self.arbiter.board().lanes.remove(&self.batch);
        self.arbiter.changed.send_replace(());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KIB: u64 = 1024;
    const MIB: u64 = 1024 * KIB;
    const MIN: u64 = 64 * KIB;

    fn terms() -> Terms {
        Terms {
            chunk: CHUNK_LIMIT,
            connections: 5,
            window: 64 * MIB,
            min_chunk: MIN,
        }
    }

    fn lane(size: u64, rows: &[Span]) -> Lane {
        let stored = Ranges::parse(rows.to_vec(), size).unwrap();
        Lane::new(terms(), BUSY_LIMIT, [(size, stored)])
    }

    fn next(lane: &mut Lane) -> Option<Ticket> {
        let (file, span) = lane.fresh(MIB)?;
        Some(lane.take(file, span))
    }

    #[test]
    fn a_short_gap_waits_for_the_bytes_in_flight_behind_it() {
        let mut lane = lane(4 * MIB, &[(0, MIB), (MIB + 1, MIB + 100)]);
        let behind = lane.take(0, (MIB + 100, 2 * MIB));
        // The extended chunk would overlap the PUT in flight, so later bytes go first.
        let later = next(&mut lane).unwrap();
        assert_eq!(later.span, (2 * MIB, 3 * MIB));
        // Waiting for a retry holds the bytes just the same.
        let now = Instant::now();
        lane.failed(&behind, Trouble::Lost, "http", now).unwrap();
        assert_eq!(next(&mut lane).unwrap().span, (3 * MIB, 4 * MIB));
        assert_eq!(next(&mut lane), None);
        let (_, file, span) = lane.retry(now + Duration::from_secs(1)).unwrap();
        assert_eq!(span, behind.span);
        let behind = lane.take(file, span);
        assert_eq!(next(&mut lane), None);
        lane.stored(&behind);
        assert_eq!(next(&mut lane).unwrap().span, (MIB, MIB + MIN));
    }

    #[test]
    fn no_remainder_is_left_shorter_than_a_chunk() {
        let mut lane = lane(9 * MIB, &[(0, MIB), (2 * MIB + 5, 9 * MIB - 5)]);
        assert_eq!(next(&mut lane).unwrap().span, (MIB, 2 * MIB + 5));
        // The end of the file may be short.
        assert_eq!(next(&mut lane).unwrap().span, (9 * MIB - 5, 9 * MIB));
    }

    #[test]
    fn the_window_ends_at_the_first_gap() {
        let mut lane = lane(200 * MIB, &[(MIB, 64 * MIB)]);
        assert_eq!(next(&mut lane).unwrap().span, (0, MIB));
        assert_eq!(next(&mut lane), None);
    }

    #[test]
    fn resyncing_keeps_what_was_spent_and_drops_what_is_stored() {
        let now = Instant::now();
        let mut lane = lane(4 * MIB, &[]);
        let first = next(&mut lane).unwrap();
        let second = next(&mut lane).unwrap();
        let late = next(&mut lane).unwrap();
        for ticket in [&first, &first, &first, &second] {
            lane.failed(ticket, Trouble::Lost, "http", now).unwrap();
        }
        lane.failed(&second, Trouble::Busy, "upload_busy", now)
            .unwrap();
        // The second chunk was stored after all, and part of the first.
        let stored = Ranges::parse(vec![(0, 512 * KIB), (MIB, 2 * MIB)], 4 * MIB).unwrap();
        lane.reconcile(None, vec![stored.clone()]);
        assert_eq!(lane.next_due(), None);
        assert_eq!(lane.worst().unwrap().0, 3);
        // An answer from before the resync changes nothing.
        lane.stored(&late);
        assert_eq!(lane.files[0].stored, stored);
        let rest = next(&mut lane).unwrap();
        assert_eq!(rest.span, (512 * KIB, MIB));
        // Three of seven attempts are gone.
        for _ in 0..3 {
            assert!(lane.failed(&rest, Trouble::Lost, "http", now).is_ok());
        }
        let end = lane.failed(&rest, Trouble::Lost, "http", now);
        assert_eq!(end, Err(Exhausted::Attempts));
    }

    #[test]
    fn a_timed_out_chunk_is_halved_and_both_halves_inherit_its_attempts() {
        let now = Instant::now();
        let mut lane = lane(MIB, &[]);
        let ticket = next(&mut lane).unwrap();
        lane.failed(&ticket, Trouble::TimedOut, "timeout", now)
            .unwrap();
        let halves: Vec<_> = lane.files[0].waiting.iter().map(|w| w.0).collect();
        assert_eq!(halves, [(0, 512 * KIB), (512 * KIB, MIB)]);
        let half = lane.take(0, halves[1]);
        for _ in 0..5 {
            assert!(lane.failed(&half, Trouble::Lost, "http", now).is_ok());
        }
        let end = lane.failed(&half, Trouble::Lost, "http", now);
        assert_eq!(end, Err(Exhausted::Attempts));
        // The smallest chunk stays whole.
        let short = lane.take(0, (0, MIN));
        lane.failed(&short, Trouble::TimedOut, "timeout", now)
            .unwrap();
        assert!(lane.files[0].waiting.iter().any(|w| w.0 == (0, MIN)));
    }

    #[test]
    fn busy_answers_run_by_the_clock_across_other_errors() {
        let start = Instant::now();
        let second = Duration::from_secs(1);
        let mut lane = lane(MIB, &[]);
        let ticket = next(&mut lane).unwrap();
        for at in 0..30 {
            let delay = lane.failed(&ticket, Trouble::Busy, "upload_busy", start + second * at);
            assert!(delay.unwrap() <= Duration::from_millis(6250));
        }
        lane.failed(&ticket, Trouble::Lost, "http", start + second * 100)
            .unwrap();
        // Its next PUT must end with the time that is left.
        let (_, file, span) = lane.retry(start + second * 110).unwrap();
        let ticket = lane.take(file, span);
        assert_eq!(ticket.busy_until, Some(start + BUSY_LIMIT));
        assert_eq!(lane.busy_until(), None);
        let near = lane.failed(&ticket, Trouble::Busy, "upload_busy", start + second * 179);
        assert_eq!(near, Ok(second));
        assert_eq!(lane.next_due(), Some(start + BUSY_LIMIT));
        assert_eq!(lane.busy_until(), Some(start + BUSY_LIMIT));
        // Other errors and the halves of a split chunk wait no longer either.
        for trouble in [Trouble::Lost, Trouble::TimedOut] {
            let (_, file, span) = lane.retry(start + BUSY_LIMIT).unwrap();
            let ticket = lane.take(file, span);
            let near = start + BUSY_LIMIT - second / 10;
            assert_eq!(lane.failed(&ticket, trouble, "http", near), Ok(second / 10));
        }
        let waiting = &lane.files[0].waiting;
        assert_eq!(waiting.len(), 2);
        assert!(waiting.iter().all(|w| w.1 == start + BUSY_LIMIT));
        // Whatever the last answer was, the time is up.
        let over = lane.failed(&ticket, Trouble::Lost, "http", start + second * 180);
        assert_eq!(over, Err(Exhausted::BusyTime));
    }

    fn board(lanes: Vec<Lane>) -> Board {
        let mut board = Arbiter::default().board.into_inner().unwrap();
        board.lanes = lanes.into_iter().enumerate().collect();
        board
    }

    #[test]
    fn two_broken_connections_in_a_minute_cost_one_until_it_is_calm() {
        let now = Instant::now();
        let at = |seconds| now + Duration::from_secs(seconds);
        let mut board = board(vec![lane(MIB, &[])]);
        assert_eq!(board.limit(), 4);
        board.connection_failed(at(0));
        board.connection_failed(at(61));
        assert_eq!(board.limit(), 4);
        board.connection_failed(at(62));
        assert_eq!(board.limit(), 3);
        for second in 63..80 {
            board.connection_failed(at(second));
        }
        assert_eq!(board.limit(), 2);
        board.pick(at(138));
        assert_eq!(board.limit(), 2);
        board.pick(at(139));
        assert_eq!(board.limit(), 3);
        board.pick(at(199));
        board.pick(at(300));
        assert_eq!(board.limit(), 4);
        board.lanes.get_mut(&0).unwrap().terms.connections = 1;
        assert_eq!(board.limit(), 1);
    }

    #[test]
    fn due_retries_go_first_then_the_front_batch_and_its_emptiest_file() {
        let now = Instant::now();
        let files = [(3 * MIB, Ranges::default()), (9 * MIB, Ranges::default())];
        let mut later = lane(4 * MIB, &[]);
        let failed = next(&mut later).unwrap();
        let delay = later.failed(&failed, Trouble::Lost, "http", now).unwrap();
        let mut board = board(vec![Lane::new(terms(), BUSY_LIMIT, files), later]);
        let mut take = |at| {
            let Some(Pick::Chunk(batch, file, span)) = board.pick(at) else {
                panic!("nothing picked");
            };
            board.lanes.get_mut(&batch).unwrap().take(file, span);
            (batch, file, span.0)
        };
        assert_eq!(take(now), (0, 1, 0));
        assert_eq!(take(now), (0, 0, 0));
        assert_eq!(take(now + delay), (1, 0, 0));
        assert_eq!(take(now + delay), (0, 1, MIB));
        board.lanes.get_mut(&0).unwrap().pause();
        let next = board.pick(now + delay);
        assert_eq!(next, Some(Pick::Chunk(1, 0, (MIB, 2 * MIB))));
        board.sequential.push((0, 7));
        assert_eq!(board.pick(now), Some(Pick::Sequential(7)));
        board.active = 4;
        assert_eq!(board.pick(now), None);
    }

    #[test]
    fn chunks_aim_at_four_seconds_and_deadlines_at_four_times_that() {
        let seconds = Duration::from_secs;
        let mut pace = board(Vec::new()).pace;
        assert_eq!(pace.chunk, MIB);
        assert_eq!(pace.deadline(MIB), seconds(120));
        pace.sent(MIB, seconds(2));
        assert_eq!(pace.chunk, 2 * MIB);
        assert_eq!(pace.deadline(2 * MIB), seconds(30));
        assert_eq!(pace.deadline(5 * MIB), seconds(40));
        pace.sent(1000, Duration::from_millis(500));
        assert_eq!(pace.chunk, 2 * MIB);
        pace.sent(2 * MIB, Duration::from_millis(100));
        assert_eq!(pace.chunk, CHUNK_LIMIT);
        pace.timed_out(4 * MIB, seconds(30));
        assert_eq!(pace.chunk, 2 * MIB);
        pace.sent(256 * KIB, seconds(60));
        assert_eq!(pace.chunk, 256 * KIB);
        assert_eq!(pace.deadline(MIB), seconds(120));
    }
}
