//! The arithmetic behind `examples/feetech-bench.rs`, which times the FeeTech bus.
//!
//! The question the bench answers is whether `rustypot`'s sync read holds 50 Hz on a real
//! 16-device bus, or whether the tick read has to be replaced by one that searches the reply
//! stream for each id. `rustypot`'s is all-or-nothing: one silent device or one stray byte fails
//! the whole read, and the bytes left behind make the next transaction drain the port and sleep
//! 5 ms first. So the numbers that decide it are the failure rate, what kind of failure, how
//! failures cluster, and what a failure costs the tick after it.
//!
//! The binary only talks to the port; everything that turns timings and outcomes into those
//! numbers is here, so it is tested without one.

use std::collections::BTreeMap;
use std::error::Error;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Duration;

use rustypot::CommunicationErrorKind;

use super::{FEEDBACK_LEN, Ft6Block, Ft6Fault, Ft6Tracker, POSITION_AT};
use super::{from_sign_magnitude, to_sign_magnitude};

/// How far a held servo may move from the position latched at the start before the bench stops
/// writing, in counts (~8.8° at 4096 per turn). A servo held at its own position moves by its
/// steady-state error and no more; one that moves further is being pushed, or is not holding.
pub const DEFAULT_MAX_DRIFT: u32 = 100;

/// Why one tick's read gave the loop nothing to use.
///
/// The first seven come from `rustypot`'s error, which is a `Box<dyn Error>`, by downcasting; the
/// last two are checks the loop makes on a read `rustypot` called good.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FailKind {
    /// `std::io::ErrorKind::TimedOut` out of `read_exact`: some device's reply did not arrive,
    /// or arrived short, within the port timeout. `rustypot` cannot say which of the two.
    Timeout,
    /// `CommunicationErrorKind::ParsingError`. On protocol 1 this is any of: a reply not starting
    /// with `FF FF` (one stray byte ahead of it is enough), a reply from a different id than the
    /// one expected next, or a length byte that disagrees with the packet.
    Garbled,
    /// `CommunicationErrorKind::ChecksumError`.
    Checksum,
    /// `CommunicationErrorKind::IncorrectId`: only protocol 2 raises it; listed so a change of
    /// that is not silently counted as something else.
    WrongId,
    /// `CommunicationErrorKind::TimeoutError`: not a reply timing out but the port still holding
    /// bytes after three drain-and-sleep rounds before sending, or the request failing to write.
    Drain,
    /// Any other I/O error, such as an end of file from an unplugged adapter.
    Io,
    /// A `serialport` error, from asking the port how many bytes it holds.
    Port,
    /// Anything else `rustypot` returned.
    Other,
    /// `rustypot` succeeded but a block was not [`FEEDBACK_LEN`] bytes, or there were not as many
    /// blocks as ids. The loop refuses such a read.
    BlockShape,
    /// The IMU block failed [`Ft6Block::parse`]. The loop refuses such a read.
    ImuCorrupt,
}

impl FailKind {
    pub const ALL: [FailKind; 10] = [
        FailKind::Timeout,
        FailKind::Garbled,
        FailKind::Checksum,
        FailKind::WrongId,
        FailKind::Drain,
        FailKind::Io,
        FailKind::Port,
        FailKind::Other,
        FailKind::BlockShape,
        FailKind::ImuCorrupt,
    ];

    pub fn label(self) -> &'static str {
        match self {
            FailKind::Timeout => "timeout",
            FailKind::Garbled => "garbled",
            FailKind::Checksum => "checksum",
            FailKind::WrongId => "wrong-id",
            FailKind::Drain => "drain",
            FailKind::Io => "io",
            FailKind::Port => "port",
            FailKind::Other => "other",
            FailKind::BlockShape => "block-shape",
            FailKind::ImuCorrupt => "imu-corrupt",
        }
    }

    fn meaning(self) -> &'static str {
        match self {
            FailKind::Timeout => "a reply missing or short within the port timeout",
            FailKind::Garbled => "bad header (stray byte), reply from the wrong id, or bad length",
            FailKind::Checksum => "a reply with a bad checksum",
            FailKind::WrongId => "protocol-2 wrong id (should never appear here)",
            FailKind::Drain => "port still held bytes after 3 drain+5 ms rounds, or write failed",
            FailKind::Io => "other I/O error",
            FailKind::Port => "serial port error",
            FailKind::Other => "unrecognised rustypot error",
            FailKind::BlockShape => "read succeeded but a block had the wrong length",
            FailKind::ImuCorrupt => "IMU block trailer/reserved bits wrong",
        }
    }
}

/// Sort a `rustypot` error into a [`FailKind`].
pub fn classify(e: &(dyn Error + 'static)) -> FailKind {
    if let Some(kind) = e.downcast_ref::<CommunicationErrorKind>() {
        return match kind {
            CommunicationErrorKind::ParsingError => FailKind::Garbled,
            CommunicationErrorKind::ChecksumError => FailKind::Checksum,
            CommunicationErrorKind::IncorrectId(..) => FailKind::WrongId,
            CommunicationErrorKind::TimeoutError => FailKind::Drain,
            CommunicationErrorKind::Unsupported => FailKind::Other,
        };
    }
    if let Some(io) = e.downcast_ref::<std::io::Error>() {
        return if io.kind() == std::io::ErrorKind::TimedOut {
            FailKind::Timeout
        } else {
            FailKind::Io
        };
    }
    if e.downcast_ref::<serialport::Error>().is_some() {
        return FailKind::Port;
    }
    FailKind::Other
}

/// A set of durations, kept whole so percentiles are exact.
#[derive(Debug, Default, Clone)]
pub struct Series {
    us: Vec<u64>,
}

/// A [`Series`] reduced, in milliseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Summary {
    pub n: usize,
    pub min: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    pub max: f64,
    pub mean: f64,
}

/// Nearest-rank percentile of an ascending slice: the smallest value with at least `p` of the
/// samples at or below it. Never interpolates, so every number printed is one that happened.
pub fn percentile(sorted: &[u64], p: f64) -> Option<u64> {
    if sorted.is_empty() {
        return None;
    }
    let rank = (p.clamp(0.0, 1.0) * sorted.len() as f64).ceil() as usize;
    Some(sorted[rank.clamp(1, sorted.len()) - 1])
}

impl Series {
    pub fn push(&mut self, d: Duration) {
        self.us
            .push(u64::try_from(d.as_micros()).unwrap_or(u64::MAX));
    }

    pub fn len(&self) -> usize {
        self.us.len()
    }

    pub fn is_empty(&self) -> bool {
        self.us.is_empty()
    }

    pub fn summary(&self) -> Option<Summary> {
        let mut s = self.us.clone();
        s.sort_unstable();
        let ms = |p: f64| percentile(&s, p).map_or(0.0, |us| us as f64 / 1000.0);
        let first = *s.first()?;
        Some(Summary {
            n: s.len(),
            min: first as f64 / 1000.0,
            p50: ms(0.50),
            p95: ms(0.95),
            p99: ms(0.99),
            max: ms(1.0),
            mean: s.iter().map(|&us| us as f64).sum::<f64>() / s.len() as f64 / 1000.0,
        })
    }

    fn line(&self) -> String {
        match self.summary() {
            None => "no samples".to_owned(),
            Some(s) => format!(
                "n {:>6}  min {:6.2}  p50 {:6.2}  p95 {:6.2}  p99 {:6.2}  max {:6.2}  mean {:6.2} ms",
                s.n, s.min, s.p50, s.p95, s.p99, s.max, s.mean
            ),
        }
    }
}

/// Runs of consecutive hits in a sequence of yes/no events.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Runs {
    pub current: u64,
    pub longest: u64,
    /// How many separate runs have started.
    pub count: u64,
}

impl Runs {
    pub fn push(&mut self, hit: bool) {
        if hit {
            if self.current == 0 {
                self.count += 1;
            }
            self.current += 1;
            self.longest = self.longest.max(self.current);
        } else {
            self.current = 0;
        }
    }
}

/// When slot `slot` of a fixed-rate schedule falls, counted from its start.
pub fn slot_time(period: Duration, slot: u64) -> Duration {
    let ns = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX);
    Duration::from_nanos(ns.saturating_mul(slot))
}

/// The slot to run next after slot `slot` finished `elapsed` into the schedule.
///
/// `robotd`'s loop is a tokio interval with `MissedTickBehavior::Skip`: a tick that overruns
/// drops the slots it ran into rather than replaying them, and the schedule never shifts. That
/// is the first slot not already past, and never the one just run.
pub fn next_slot(elapsed: Duration, period: Duration, slot: u64) -> u64 {
    let period = period.as_nanos().max(1);
    let first_not_past = elapsed.as_nanos().div_ceil(period);
    u64::try_from(first_not_past)
        .unwrap_or(u64::MAX)
        .max(slot + 1)
}

/// The servo ids in a read list: everything but the IMU node. These, and only these, are ever
/// written.
pub fn servo_ids(ids: &[u8], imu_id: Option<u8>) -> Vec<u8> {
    ids.iter()
        .copied()
        .filter(|&id| Some(id) != imu_id)
        .collect()
}

/// Goal bytes that hold each servo where it was latched: its own present position, re-encoded.
pub fn hold_goals(latched: &[i32]) -> Vec<Vec<u8>> {
    latched
        .iter()
        .map(|&counts| to_sign_magnitude(counts).to_le_bytes().to_vec())
        .collect()
}

/// The first servo whose present position is more than `limit` counts from where it was
/// latched, as an index into both slices.
pub fn drifted(latched: &[i32], present: &[i32], limit: u32) -> Option<usize> {
    latched
        .iter()
        .zip(present)
        .position(|(&l, &p)| l.abs_diff(p) > limit)
}

/// What the IMU node's blocks said over the run.
#[derive(Debug, Default)]
pub struct ImuStats {
    /// Blocks that parsed.
    pub blocks: u64,
    pub bad_length: u64,
    pub bad_trailer: u64,
    pub bad_reserved: u64,
    /// The board's own low status bits: not ready, too old, sensor error.
    pub unusable: u64,
    /// Bit 3: the board thinks the host reads too slowly.
    pub host_slow: u64,
    /// Blocks whose sequence number had not moved for the backend's stale threshold.
    pub seq_stuck: u64,
    /// Runs of blocks the backend counts as stale (unusable or stuck): its `ImuStale`.
    pub stale: Runs,
    tracker: Ft6Tracker,
}

impl ImuStats {
    fn refused(&mut self, fault: Ft6Fault) {
        match fault {
            Ft6Fault::Length(_) => self.bad_length += 1,
            Ft6Fault::Trailer(_) => self.bad_trailer += 1,
            Ft6Fault::Reserved(_) => self.bad_reserved += 1,
        }
    }

    /// Record a block that parsed — called only once the whole read has passed, as the backend
    /// does, so a refused read does not advance the sequence tracker.
    fn observe(&mut self, block: &Ft6Block) {
        self.blocks += 1;
        let usable = self.tracker.observe(block);
        let stuck = self.tracker.seq_stuck();
        self.unusable += u64::from(!usable);
        self.host_slow += u64::from(block.host_slow());
        self.seq_stuck += u64::from(stuck);
        self.stale.push(!usable || stuck);
    }
}

/// One tick, as the binary measured it.
#[derive(Debug, Clone, Copy)]
pub struct Tick {
    /// How late the tick started against its slot.
    pub lateness: Duration,
    /// Bytes already waiting in the port before the read went out, if the port could be asked.
    /// Non-zero means `rustypot` is about to drain and sleep before sending.
    pub residual_bytes: Option<u32>,
    pub read: Duration,
    pub outcome: Result<(), FailKind>,
    /// The goal write, in read+write mode.
    pub write: Option<(Duration, Result<(), FailKind>)>,
    /// Slots dropped after this tick because it overran.
    pub skipped_after: u64,
    /// The per-id diagnosis ran just before this tick, so its start and any drain belong to that.
    pub after_diagnosis: bool,
}

/// Everything the bench reports, accumulated tick by tick.
#[derive(Debug)]
pub struct Stats {
    period: Duration,
    pub ticks: u64,
    pub skipped: u64,
    lateness: Series,
    read_ok: Series,
    read_failed: Series,
    /// Reads on the tick right after a failed read: where the drain penalty shows.
    read_after_fail: Series,
    write: Series,
    write_after_fail: Series,
    /// Read plus write: the tick's time on the bus.
    busy: Series,
    pub failures: BTreeMap<FailKind, u64>,
    pub write_failures: BTreeMap<FailKind, u64>,
    pub fail_runs: Runs,
    prev_failed: bool,
    /// Ticks that began with bytes waiting, and how many of those followed a failed read.
    pub residual_ticks: u64,
    pub residual_after_fail: u64,
    probed: bool,
    pub imu: ImuStats,
    /// Per id: replies whose status-packet error byte was not zero, and the last such byte.
    pub status_nonzero: BTreeMap<u8, (u64, u8)>,
    /// Per id: blocks of the wrong length.
    pub bad_length: BTreeMap<u8, u64>,
    /// Per-id diagnosis after failed reads: who failed a single read, and how.
    pub diagnosis: BTreeMap<u8, BTreeMap<FailKind, u64>>,
    pub diagnosis_rounds: u64,
    /// Diagnosis rounds in which every id answered its single read: the failure did not repeat.
    pub diagnosis_all_answered: u64,
    diagnosis_time: Series,
}

impl Stats {
    pub fn new(period: Duration) -> Self {
        Self {
            period,
            ticks: 0,
            skipped: 0,
            lateness: Series::default(),
            read_ok: Series::default(),
            read_failed: Series::default(),
            read_after_fail: Series::default(),
            write: Series::default(),
            write_after_fail: Series::default(),
            busy: Series::default(),
            failures: BTreeMap::new(),
            write_failures: BTreeMap::new(),
            fail_runs: Runs::default(),
            prev_failed: false,
            residual_ticks: 0,
            residual_after_fail: 0,
            probed: false,
            imu: ImuStats::default(),
            status_nonzero: BTreeMap::new(),
            bad_length: BTreeMap::new(),
            diagnosis: BTreeMap::new(),
            diagnosis_rounds: 0,
            diagnosis_all_answered: 0,
            diagnosis_time: Series::default(),
        }
    }

    /// Check a read `rustypot` returned as the loop would, and record what the blocks say.
    ///
    /// `blocks` are `(bytes, status error byte)` in `ids` order. Every block is checked before
    /// the IMU tracker is told anything, like `FeetechIo::read`. Returns the present position, in
    /// counts, of each servo (each id but `imu_id`), in order.
    pub fn inspect(
        &mut self,
        ids: &[u8],
        imu_id: Option<u8>,
        blocks: &[(Vec<u8>, u8)],
    ) -> Result<Vec<i32>, FailKind> {
        for (&id, (_, err)) in ids.iter().zip(blocks) {
            if *err != 0 {
                let entry = self.status_nonzero.entry(id).or_default();
                entry.0 += 1;
                entry.1 = *err;
            }
        }
        if blocks.len() != ids.len() {
            return Err(FailKind::BlockShape);
        }
        let mut shape_ok = true;
        for (&id, (bytes, _)) in ids.iter().zip(blocks) {
            if bytes.len() != FEEDBACK_LEN as usize {
                *self.bad_length.entry(id).or_default() += 1;
                shape_ok = false;
            }
        }
        if !shape_ok {
            return Err(FailKind::BlockShape);
        }
        let mut imu = None;
        let mut positions = Vec::with_capacity(ids.len());
        for (&id, (bytes, _)) in ids.iter().zip(blocks) {
            if Some(id) == imu_id {
                match Ft6Block::parse(bytes) {
                    Ok(block) => imu = Some(block),
                    Err(fault) => {
                        self.imu.refused(fault);
                        return Err(FailKind::ImuCorrupt);
                    }
                }
            } else {
                let raw = u16::from_le_bytes([bytes[POSITION_AT], bytes[POSITION_AT + 1]]);
                positions.push(from_sign_magnitude(raw));
            }
        }
        if let Some(block) = imu {
            self.imu.observe(&block);
        }
        Ok(positions)
    }

    pub fn record(&mut self, t: &Tick) {
        self.ticks += 1;
        self.skipped += t.skipped_after;
        let failed = t.outcome.is_err();
        if !t.after_diagnosis {
            self.lateness.push(t.lateness);
        }
        if let Some(n) = t.residual_bytes {
            self.probed = true;
            if n > 0 {
                self.residual_ticks += 1;
                self.residual_after_fail += u64::from(self.prev_failed);
            }
        }
        if failed {
            self.read_failed.push(t.read);
        } else {
            self.read_ok.push(t.read);
        }
        if self.prev_failed && !t.after_diagnosis {
            self.read_after_fail.push(t.read);
        }
        if let Err(kind) = t.outcome {
            *self.failures.entry(kind).or_default() += 1;
        }
        self.fail_runs.push(failed);
        let mut busy = t.read;
        if let Some((d, outcome)) = t.write {
            busy += d;
            self.write.push(d);
            if failed {
                self.write_after_fail.push(d);
            }
            if let Err(kind) = outcome {
                *self.write_failures.entry(kind).or_default() += 1;
            }
        }
        self.busy.push(busy);
        self.prev_failed = failed;
    }

    /// One id's single read in the diagnosis after a failed sync read.
    pub fn record_diagnosis(&mut self, id: u8, outcome: Result<(), FailKind>) {
        if let Err(kind) = outcome {
            *self
                .diagnosis
                .entry(id)
                .or_default()
                .entry(kind)
                .or_default() += 1;
        }
    }

    /// One whole diagnosis round: how long it took and whether anyone failed.
    pub fn record_diagnosis_round(&mut self, took: Duration, all_answered: bool) {
        self.diagnosis_rounds += 1;
        self.diagnosis_all_answered += u64::from(all_answered);
        self.diagnosis_time.push(took);
    }

    pub fn failed(&self) -> u64 {
        self.failures.values().sum()
    }

    fn percent(&self, n: u64) -> f64 {
        if self.ticks == 0 {
            0.0
        } else {
            100.0 * n as f64 / self.ticks as f64
        }
    }

    fn rate(&self, elapsed: Duration) -> f64 {
        if elapsed.is_zero() {
            0.0
        } else {
            self.ticks as f64 / elapsed.as_secs_f64()
        }
    }

    /// The one line printed every few seconds.
    pub fn brief(&self, elapsed: Duration) -> String {
        let read = self.read_ok.summary();
        format!(
            "[{:6.1} s] {:>7} ticks {:6.2} Hz | read ok p50 {:.2} p99 {:.2} max {:.2} ms | failed {} ({:.2} %), longest run {} | skipped {}",
            elapsed.as_secs_f64(),
            self.ticks,
            self.rate(elapsed),
            read.map_or(0.0, |s| s.p50),
            read.map_or(0.0, |s| s.p99),
            read.map_or(0.0, |s| s.max),
            self.failed(),
            self.percent(self.failed()),
            self.fail_runs.longest,
            self.skipped,
        )
    }

    /// The full report.
    pub fn report(&self, elapsed: Duration) -> String {
        let mut o = String::new();
        let period_ms = self.period.as_secs_f64() * 1000.0;
        let target = 1.0 / self.period.as_secs_f64();
        let _ = writeln!(o, "==== feetech-bench report ====");
        let _ = writeln!(
            o,
            "ticks {}  in {:.1} s  achieved {:.2} Hz (target {:.2})  skipped slots {}",
            self.ticks,
            elapsed.as_secs_f64(),
            self.rate(elapsed),
            target,
            self.skipped
        );
        let _ = writeln!(o, "read, ok          {}", self.read_ok.line());
        let _ = writeln!(o, "read, failed      {}", self.read_failed.line());
        let _ = writeln!(o, "read, after fail  {}", self.read_after_fail.line());
        if !self.write.is_empty() {
            let _ = writeln!(o, "write             {}", self.write.line());
            let _ = writeln!(
                o,
                "write, same tick as failed read  {}",
                self.write_after_fail.line()
            );
        }
        let _ = writeln!(o, "tick start late   {}", self.lateness.line());
        if let Some(b) = self.busy.summary() {
            let _ = writeln!(
                o,
                "bus utilisation   mean {:.1} %  p99 {:.1} %  max {:.1} % of the {:.1} ms period",
                100.0 * b.mean / period_ms,
                100.0 * b.p99 / period_ms,
                100.0 * b.max / period_ms,
                period_ms
            );
        }
        let _ = writeln!(
            o,
            "failed reads      {} of {} ({:.3} %)  runs {}  longest run {} ticks",
            self.failed(),
            self.ticks,
            self.percent(self.failed()),
            self.fail_runs.count,
            self.fail_runs.longest
        );
        for kind in FailKind::ALL {
            if let Some(&n) = self.failures.get(&kind) {
                let _ = writeln!(
                    o,
                    "  {:<12} {:>7} ({:.3} %)  {}",
                    kind.label(),
                    n,
                    self.percent(n),
                    kind.meaning()
                );
            }
        }
        for (kind, n) in &self.write_failures {
            let _ = writeln!(
                o,
                "  write {:<6} {:>7}  {}",
                kind.label(),
                n,
                kind.meaning()
            );
        }
        if self.probed {
            let _ = writeln!(
                o,
                "ticks starting with bytes already waiting (rustypot drains + sleeps 5 ms): {} ({} right after a failed read)",
                self.residual_ticks, self.residual_after_fail
            );
        } else {
            let _ = writeln!(
                o,
                "bytes waiting before a tick: not measured (port could not be cloned)"
            );
        }
        for (id, n) in &self.bad_length {
            let _ = writeln!(o, "  id {id:>3}: {n} blocks of the wrong length");
        }
        for (id, (n, last)) in &self.status_nonzero {
            let _ = writeln!(
                o,
                "  id {id:>3}: {n} replies with a non-zero error byte (last {last:#04x})"
            );
        }
        let i = &self.imu;
        if i.blocks + i.bad_length + i.bad_trailer + i.bad_reserved > 0 {
            let _ = writeln!(
                o,
                "imu: {} blocks parsed; refused: {} length, {} trailer, {} reserved bits",
                i.blocks, i.bad_length, i.bad_trailer, i.bad_reserved
            );
            let _ = writeln!(
                o,
                "imu: unusable (status bits 0-2) {}  host-slow (bit 3) {}  sequence stuck {}  stale runs {} longest {}",
                i.unusable, i.host_slow, i.seq_stuck, i.stale.count, i.stale.longest
            );
        }
        if self.diagnosis_rounds > 0 {
            let _ = writeln!(
                o,
                "diagnosis: {} rounds, {} where every id then answered alone; round time {}",
                self.diagnosis_rounds,
                self.diagnosis_all_answered,
                self.diagnosis_time.line()
            );
            for (id, kinds) in &self.diagnosis {
                let detail: Vec<String> = kinds
                    .iter()
                    .map(|(k, n)| format!("{} {n}", k.label()))
                    .collect();
                let _ = writeln!(o, "  id {id:>3} failed alone: {}", detail.join(", "));
            }
        }
        o
    }
}

/// How long to run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Stop {
    Ticks(u64),
    Seconds(f64),
}

/// Which devices to read.
#[derive(Debug, Clone, PartialEq)]
pub enum Devices {
    /// As given, in that order.
    Ids(Vec<u8>),
    /// The IMU node, then the calibration's 15 servos in joint order — the loop's list.
    Calibration(PathBuf),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Options {
    pub port: String,
    pub devices: Devices,
    /// The id whose block is read as the ft6 IMU node, when it is in the list.
    pub imu_id: u8,
    /// With a calibration: leave the IMU node out of the list.
    pub no_imu: bool,
    pub hz: f64,
    pub stop: Stop,
    pub report_every: Duration,
    pub diagnose: bool,
    /// Read+write mode. Only ever true together with the confirmation flag.
    pub write: bool,
    pub max_drift: u32,
}

pub const USAGE: &str = "\
usage: feetech-bench --port PATH (--ids ID,ID,... | --calibration FILE) [options]

  --port PATH          serial port, e.g. /dev/cu.usbserial-XXXX (Mac) or /dev/ttyS3 (board)
  --ids LIST           devices to sync-read, in this order, e.g. 200,20,21,22 (any subset)
  --calibration FILE   read the IMU node then the 15 servos of this robotd calibration file
  --imu-id N           which id is the ft6 IMU node (default 200)
  --no-imu             with --calibration: leave the IMU node out
  --hz F               tick rate (default 50)
  --seconds F          run this long (default 60)
  --ticks N            run this many ticks instead
  --report-every F     seconds between progress lines (default 5)
  --diagnose           after a failed read, read each id alone to find who failed
                       (changes the timing of the following tick; off by default)
  --write              ALSO sync-write goal positions, as the loop does. Each servo is sent the
                       position it was at when the bench started, every tick, and nothing else.
                       Never touches torque. Requires --confirm-hold.
  --confirm-hold       confirm --write
  --max-drift N        with --write: stop writing if a servo moves more than N counts from where
                       it was latched (default 100)

Read-only by default: no write instruction of any kind is sent.";

/// Parse the command line (without the program name).
pub fn parse_args<I: IntoIterator<Item = String>>(args: I) -> Result<Options, String> {
    let mut port = None;
    let mut ids = None;
    let mut calibration = None;
    let mut imu_id = 200u8;
    let mut no_imu = false;
    let mut hz = 50.0;
    let mut seconds = None;
    let mut ticks = None;
    let mut report_every = 5.0;
    let mut diagnose = false;
    let mut write = false;
    let mut confirm = false;
    let mut max_drift = DEFAULT_MAX_DRIFT;

    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        let mut value = |name: &str| args.next().ok_or_else(|| format!("{name} needs a value"));
        match arg.as_str() {
            "--port" => port = Some(value("--port")?),
            "--ids" => ids = Some(parse_ids(&value("--ids")?)?),
            "--calibration" => calibration = Some(PathBuf::from(value("--calibration")?)),
            "--imu-id" => imu_id = parse_id(&value("--imu-id")?)?,
            "--no-imu" => no_imu = true,
            "--hz" => hz = parse_num(&value("--hz")?, "--hz")?,
            "--seconds" => seconds = Some(parse_num(&value("--seconds")?, "--seconds")?),
            "--ticks" => {
                let v = value("--ticks")?;
                ticks = Some(
                    v.parse::<u64>()
                        .map_err(|_| format!("--ticks {v}: not a count"))?,
                )
            }
            "--report-every" => {
                report_every = parse_num(&value("--report-every")?, "--report-every")?
            }
            "--diagnose" => diagnose = true,
            "--write" => write = true,
            "--confirm-hold" => confirm = true,
            "--max-drift" => {
                let v = value("--max-drift")?;
                max_drift = v
                    .parse()
                    .map_err(|_| format!("--max-drift {v}: not a count"))?
            }
            "-h" | "--help" => return Err(USAGE.to_owned()),
            other => return Err(format!("unknown argument {other:?}")),
        }
    }

    let port = port.ok_or("--port is required")?;
    let devices = match (ids, calibration) {
        (Some(ids), None) => Devices::Ids(ids),
        (None, Some(path)) => Devices::Calibration(path),
        (None, None) => return Err("one of --ids or --calibration is required".to_owned()),
        (Some(_), Some(_)) => return Err("--ids and --calibration are exclusive".to_owned()),
    };
    if no_imu && matches!(devices, Devices::Ids(_)) {
        return Err("--no-imu is for --calibration; with --ids, leave the IMU id out".to_owned());
    }
    if hz <= 0.0 || hz > 1000.0 {
        return Err(format!("--hz {hz}: must be in (0, 1000]"));
    }
    if report_every <= 0.0 {
        return Err("--report-every must be positive".to_owned());
    }
    let stop = match (ticks, seconds) {
        (Some(_), Some(_)) => return Err("--ticks and --seconds are exclusive".to_owned()),
        (Some(0), None) => return Err("--ticks must be at least 1".to_owned()),
        (Some(n), None) => Stop::Ticks(n),
        (None, Some(s)) if s > 0.0 => Stop::Seconds(s),
        (None, Some(s)) => return Err(format!("--seconds {s}: must be positive")),
        (None, None) => Stop::Seconds(60.0),
    };
    if confirm && !write {
        return Err("--confirm-hold confirms --write, which was not given".to_owned());
    }
    if write && !confirm {
        return Err(
            "--write sends goal positions to every servo in the list: each is told to \
                    hold the position it is at when the bench starts. If that is what you want, \
                    add --confirm-hold."
                .to_owned(),
        );
    }
    if write
        && let Devices::Ids(ids) = &devices
        && servo_ids(ids, Some(imu_id)).is_empty()
    {
        return Err("--write with no servo in --ids: nothing to write".to_owned());
    }

    Ok(Options {
        port,
        devices,
        imu_id,
        no_imu,
        hz,
        stop,
        report_every: Duration::from_secs_f64(report_every),
        diagnose,
        write,
        max_drift,
    })
}

fn parse_id(s: &str) -> Result<u8, String> {
    match s.trim().parse::<u8>() {
        // 254 is broadcast, 255 is not an id.
        Ok(id) if id < 254 => Ok(id),
        _ => Err(format!("{s:?} is not a device id (0-253)")),
    }
}

/// A comma-separated id list. Duplicates are refused: `rustypot` would expect two replies from
/// that id in a row, and the first failed read would be the bench's own doing.
pub fn parse_ids(s: &str) -> Result<Vec<u8>, String> {
    let mut ids = Vec::new();
    for part in s.split(',').filter(|p| !p.trim().is_empty()) {
        let id = parse_id(part)?;
        if ids.contains(&id) {
            return Err(format!("id {id} is listed twice"));
        }
        ids.push(id);
    }
    if ids.is_empty() {
        return Err("--ids is empty".to_owned());
    }
    Ok(ids)
}

fn parse_num(s: &str, name: &str) -> Result<f64, String> {
    s.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("{name} {s}: not a number"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(str::to_owned).collect()
    }

    fn boxed(e: impl Error + 'static) -> Box<dyn Error> {
        Box::new(e)
    }

    /// Each error `rustypot` can hand back lands in its own bucket. If they collapsed into one,
    /// the report could not tell a silent servo (timeout) from line noise (garbled, checksum) —
    /// and those call for different fixes.
    #[test]
    fn rustypot_errors_are_told_apart() {
        let cases: [(Box<dyn Error>, FailKind); 8] = [
            (
                boxed(std::io::Error::from(std::io::ErrorKind::TimedOut)),
                FailKind::Timeout,
            ),
            (
                boxed(std::io::Error::from(std::io::ErrorKind::UnexpectedEof)),
                FailKind::Io,
            ),
            (
                boxed(CommunicationErrorKind::ParsingError),
                FailKind::Garbled,
            ),
            (
                boxed(CommunicationErrorKind::ChecksumError),
                FailKind::Checksum,
            ),
            (
                boxed(CommunicationErrorKind::IncorrectId(1, 2)),
                FailKind::WrongId,
            ),
            // rustypot's own TimeoutError is the drain giving up, not a reply timing out.
            (boxed(CommunicationErrorKind::TimeoutError), FailKind::Drain),
            (
                boxed(serialport::Error::new(
                    serialport::ErrorKind::NoDevice,
                    "gone",
                )),
                FailKind::Port,
            ),
            (boxed(std::fmt::Error), FailKind::Other),
        ];
        for (e, want) in cases {
            assert_eq!(classify(&*e), want, "{e}");
        }
    }

    /// Nearest rank, never interpolated: p99 of 100 samples is the 99th, and every percentile is
    /// a value that was measured.
    #[test]
    fn percentiles_are_nearest_rank() {
        let s: Vec<u64> = (1..=100).collect();
        assert_eq!(percentile(&s, 0.5), Some(50));
        assert_eq!(percentile(&s, 0.95), Some(95));
        assert_eq!(percentile(&s, 0.99), Some(99));
        assert_eq!(percentile(&s, 1.0), Some(100));
        assert_eq!(percentile(&s, 0.0), Some(1));
        assert_eq!(percentile(&[7], 0.99), Some(7));
        assert_eq!(percentile(&[], 0.5), None);
        // A single slow read in 1000 must show at max but not drag p99.
        let mut t = vec![2u64; 999];
        t.push(30);
        assert_eq!(percentile(&t, 0.99), Some(2));
        assert_eq!(percentile(&t, 1.0), Some(30));
    }

    #[test]
    fn a_series_summarises_in_milliseconds() {
        let mut s = Series::default();
        assert!(
            s.summary().is_none(),
            "an empty series has no summary, not zeros"
        );
        for ms in [3, 1, 2] {
            s.push(Duration::from_millis(ms));
        }
        let sum = s.summary().unwrap();
        assert_eq!(
            (sum.n, sum.min, sum.p50, sum.max, sum.mean),
            (3, 1.0, 2.0, 3.0, 2.0)
        );
    }

    /// The longest run of consecutive failures is what decides whether the loop's coasting
    /// covers a bad patch; a counter that did not reset on success would report the total.
    #[test]
    fn runs_reset_on_a_miss() {
        let mut r = Runs::default();
        for hit in [true, true, false, true, true, true, false, false, true] {
            r.push(hit);
        }
        assert_eq!(
            r,
            Runs {
                current: 1,
                longest: 3,
                count: 3
            }
        );
    }

    /// The schedule matches `robotd`'s `Skip`: a tick within its period runs the next slot; an
    /// overrun drops the slots it ran into and keeps the original grid. Shifting the grid
    /// instead would hide overruns as a lower rate, which is the bug `Skip` was chosen to fix.
    #[test]
    fn the_schedule_skips_overrun_slots_and_keeps_the_grid() {
        let p = Duration::from_millis(20);
        assert_eq!(next_slot(Duration::from_millis(5), p, 0), 1);
        assert_eq!(
            next_slot(Duration::from_millis(20), p, 0),
            1,
            "exactly on the next slot"
        );
        assert_eq!(
            next_slot(Duration::from_millis(21), p, 0),
            2,
            "slot 1 is past: skipped"
        );
        assert_eq!(next_slot(Duration::from_millis(55), p, 0), 3);
        // Never the slot just run, even if it finished before it was due.
        assert_eq!(next_slot(Duration::from_millis(0), p, 4), 5);
        assert_eq!(slot_time(p, 3), Duration::from_millis(60));
    }

    /// The IMU node is never in the write list, whatever position it has in the read list.
    /// Its block is not a servo's, and a goal written to it would land in whatever register 42
    /// is on that board.
    #[test]
    fn the_imu_node_is_never_written() {
        assert_eq!(servo_ids(&[200, 20, 21], Some(200)), vec![20, 21]);
        assert_eq!(servo_ids(&[20, 200, 21], Some(200)), vec![20, 21]);
        assert_eq!(servo_ids(&[20, 21], Some(200)), vec![20, 21]);
        assert_eq!(servo_ids(&[20, 21], None), vec![20, 21]);
    }

    /// The hold goal is the latched present position byte for byte in the servo's own encoding,
    /// negative positions included: a goal re-encoded as two's complement would send a servo
    /// most of eight turns away.
    #[test]
    fn hold_goals_echo_the_latched_position() {
        assert_eq!(
            hold_goals(&[2048, -1, 0]),
            vec![vec![0x00, 0x08], vec![0x01, 0x80], vec![0x00, 0x00]]
        );
        for counts in [0, 1, 2047, 4095, -5] {
            let g = hold_goals(&[counts]);
            assert_eq!(
                from_sign_magnitude(u16::from_le_bytes([g[0][0], g[0][1]])),
                counts
            );
        }
    }

    /// The drift guard fires past the limit, not at it, and names the first servo that moved.
    #[test]
    fn drift_is_detected_per_servo() {
        assert_eq!(drifted(&[100, 200], &[150, 300], 100), None);
        assert_eq!(drifted(&[100, 200], &[150, 301], 100), Some(1));
        assert_eq!(drifted(&[100, 200], &[-1, 200], 100), Some(0));
    }

    fn block(position: u16) -> Vec<u8> {
        let mut b = vec![0u8; FEEDBACK_LEN as usize];
        b[..2].copy_from_slice(&position.to_le_bytes());
        b
    }

    fn ft6(seq: u8, status: u8) -> Vec<u8> {
        let mut b = vec![0u8; FEEDBACK_LEN as usize];
        b[12] = seq;
        b[13] = status;
        b
    }

    /// A read `rustypot` accepted is still refused for a short block or a corrupt IMU block —
    /// the loop refuses it, so the bench must count it as a failure too — and positions come
    /// back for the servos only, sign and magnitude decoded.
    #[test]
    fn inspect_applies_the_loops_checks() {
        let ids = [200, 20, 21];
        let mut s = Stats::new(Duration::from_millis(20));
        let ok = [(ft6(1, 0), 0), (block(2048), 0), (block(0x8005), 0x20)];
        assert_eq!(s.inspect(&ids, Some(200), &ok), Ok(vec![2048, -5]));
        assert_eq!(s.status_nonzero[&21], (1, 0x20));

        let short = [(ft6(2, 0), 0), (vec![0u8; 14], 0), (block(1), 0)];
        assert_eq!(
            s.inspect(&ids, Some(200), &short),
            Err(FailKind::BlockShape)
        );
        assert_eq!(s.bad_length[&20], 1);

        let mut corrupt = ft6(3, 0);
        corrupt[14] = 1;
        let bad = [(corrupt, 0), (block(1), 0), (block(1), 0)];
        assert_eq!(s.inspect(&ids, Some(200), &bad), Err(FailKind::ImuCorrupt));
        assert_eq!(s.imu.bad_trailer, 1);
        assert_eq!(
            s.imu.blocks, 1,
            "refused reads do not reach the IMU tracker"
        );

        assert_eq!(
            s.inspect(&ids, Some(200), &ok[..2]),
            Err(FailKind::BlockShape)
        );
    }

    /// The board's own "unusable" bits and a stuck sequence number are counted apart, but both
    /// extend the stale run the backend reports.
    #[test]
    fn imu_unusable_and_stuck_are_counted_apart() {
        let ids = [200];
        let mut s = Stats::new(Duration::from_millis(20));
        for (seq, status) in [(1, 0), (1, 0), (1, 0), (1, 0b1000), (2, 0b001), (3, 0)] {
            s.inspect(&ids, Some(200), &[(ft6(seq, status), 0)])
                .unwrap();
        }
        let i = &s.imu;
        assert_eq!(
            (i.blocks, i.unusable, i.host_slow, i.seq_stuck),
            (6, 1, 1, 2)
        );
        assert_eq!(
            i.stale,
            Runs {
                current: 0,
                longest: 3,
                count: 1
            }
        );
    }

    fn tick(read_ms: u64, outcome: Result<(), FailKind>, residual: u32) -> Tick {
        Tick {
            lateness: Duration::from_micros(100),
            residual_bytes: Some(residual),
            read: Duration::from_millis(read_ms),
            outcome,
            write: None,
            skipped_after: 0,
            after_diagnosis: false,
        }
    }

    /// The read after a failed one is reported on its own line, and a tick starting with bytes
    /// already waiting is attributed to the failure before it: that is the drain-and-sleep cost
    /// the report exists to expose. A diagnosis in between absorbs the drain, so that tick is
    /// left out rather than reported as cheap.
    #[test]
    fn the_tick_after_a_failure_is_measured_separately() {
        let mut s = Stats::new(Duration::from_millis(20));
        s.record(&tick(4, Ok(()), 0));
        s.record(&tick(31, Err(FailKind::Timeout), 0));
        s.record(&tick(9, Ok(()), 12));
        s.record(&tick(31, Err(FailKind::Timeout), 0));
        s.record(&Tick {
            after_diagnosis: true,
            ..tick(4, Ok(()), 0)
        });
        assert_eq!(s.read_after_fail.summary().unwrap().n, 1);
        assert_eq!(s.read_after_fail.summary().unwrap().max, 9.0);
        assert_eq!((s.residual_ticks, s.residual_after_fail), (1, 1));
        assert_eq!(s.failures[&FailKind::Timeout], 2);
        assert_eq!(
            s.fail_runs,
            Runs {
                current: 0,
                longest: 1,
                count: 2
            }
        );
        assert_eq!(
            s.lateness.len(),
            4,
            "the tick after a diagnosis has no fair start time"
        );
        // The report renders whatever was recorded, including the empty series.
        let r = s.report(Duration::from_millis(100));
        assert!(r.contains("timeout"), "{r}");
        assert!(
            Stats::new(Duration::from_millis(20))
                .report(Duration::ZERO)
                .contains("no samples")
        );
    }

    /// Read-only is the default, and read+write cannot be asked for by one flag alone.
    #[test]
    fn write_mode_needs_its_confirmation() {
        let o = parse_args(args("--port /dev/x --ids 200,20")).unwrap();
        assert!(!o.write);
        assert_eq!(o.stop, Stop::Seconds(60.0));
        assert_eq!(o.hz, 50.0);
        assert!(parse_args(args("--port /dev/x --ids 20 --write")).is_err());
        assert!(parse_args(args("--port /dev/x --ids 20 --confirm-hold")).is_err());
        let o = parse_args(args("--port /dev/x --ids 20 --write --confirm-hold")).unwrap();
        assert!(o.write);
        // Only the IMU in the list: nothing to hold, so nothing to confirm.
        assert!(parse_args(args("--port /dev/x --ids 200 --write --confirm-hold")).is_err());
    }

    #[test]
    fn arguments_are_validated() {
        let o = parse_args(args(
            "--port p --calibration c.toml --imu-id 199 --no-imu --hz 100 --ticks 500 --diagnose",
        ))
        .unwrap();
        assert_eq!(o.devices, Devices::Calibration("c.toml".into()));
        assert_eq!(
            (o.imu_id, o.no_imu, o.hz, o.stop),
            (199, true, 100.0, Stop::Ticks(500))
        );
        assert!(o.diagnose);
        for bad in [
            "--ids 20",
            "--port p",
            "--port p --ids 20 --calibration c",
            "--port p --ids 20,20",
            "--port p --ids 254",
            "--port p --ids 20 --hz 0",
            "--port p --ids 20 --ticks 5 --seconds 5",
            "--port p --ids 20 --no-imu",
            "--port p --ids 20 --bogus",
            "--port p --ids",
        ] {
            assert!(parse_args(args(bad)).is_err(), "{bad}");
        }
        assert_eq!(parse_ids("200, 20,21,").unwrap(), vec![200, 20, 21]);
    }
}
