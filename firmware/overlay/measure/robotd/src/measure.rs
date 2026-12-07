//! Per-tick recording for system identification: what the loop read, what the network saw and
//! said, what went out, and when each of those happened — one JSON object per control tick, in
//! a file on the robot.
//!
//! Why not `robot.state`: that stream is for viewers. It is published after the tick, only to
//! subscribers, and a slow subscriber is skipped rather than waited for — the right behaviour
//! for a dashboard and the wrong one for measuring the loop's own timing, where a missing tick
//! has to be a missed tick and not a dropped frame. It also has no place for the observation or
//! the raw action. This writes every tick or says how many it did not.
//!
//! **How a recording is started.** Not with an RPC: a file. While `<dir>/current` exists and
//! names a recording, ticks go to `<dir>/<name>.jsonl`; remove it and the recording ends.
//! `<dir>` is `/var/lib/robot/measure`, or `$ROBOTD_MEASURE_DIR`. No directory, no recording, and
//! then the loop pays one atomic load per tick. `duck-record.sh` in the package does the
//! writing and removing.
//!
//! The first line of every file is a header: the tuning the loop is actually running with, as
//! resolved from config — so a recording says what produced it, and a setting changed by hand
//! on the robot cannot hide.
//!
//! The loop never waits for the disk. A tick is formatted on the loop's thread (tens of
//! microseconds) and handed to a writer thread through a bounded queue; if the queue is full the
//! tick is counted in `dropped` and the next line that gets through carries the count.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use duck_control::NUM_JOINTS;
use duck_control::io::{Sensors, SlowSensors};
use duck_control::obs::{ACTION_LEN, OBS_LEN};

/// Where recordings go unless `$ROBOTD_MEASURE_DIR` says otherwise.
pub const DEFAULT_DIR: &str = "/var/lib/robot/measure";
/// The file whose presence starts a recording and whose first line names it.
const REQUEST: &str = "current";
/// Ticks the writer may fall behind by before ticks are dropped: over a minute at 50 Hz.
const QUEUE: usize = 4096;
/// How often the writer looks at the request file when nothing is arriving.
const POLL: Duration = Duration::from_millis(100);

/// What the network was fed and what it answered on one tick, kept by the controller.
#[derive(Debug, Clone, Copy)]
pub struct Inference {
    pub obs: [f32; OBS_LEN],
    /// The network's output as it came out: before the action scale, the low-pass and any clamp.
    pub action: [f32; ACTION_LEN],
    /// `CLOCK_MONOTONIC` ns when the forward pass returned.
    pub done_ns: u64,
}

/// One tick, as the loop saw it.
pub struct Tick<'a> {
    /// Seconds since the daemon started — `robot.state`'s `t`.
    pub t: f64,
    /// `CLOCK_MONOTONIC` ns: the tick began (just before the sync read was sent), the sync read
    /// returned, the goal positions had been handed to the serial port.
    pub tick_ns: u64,
    pub read_done_ns: u64,
    pub write_done_ns: u64,
    /// Whether this tick's read succeeded. When false `sensors` is the last good sample again.
    pub fresh: bool,
    pub sensors: Option<&'a Sensors>,
    pub slow: Option<SlowSensors>,
    /// Set when the network ran on this tick.
    pub inference: Option<&'a Inference>,
    /// What was handed to the safety layer, radians — after scale and low-pass, before the
    /// backend's per-joint limits.
    pub targets: &'a [f64; NUM_JOINTS],
    pub write_ok: bool,
    pub policy: &'a str,
    pub gain: Option<u16>,
    pub fallen: bool,
    pub twist_requested: [f64; 3],
    pub twist_applied: [f64; 3],
    pub hz: f64,
    pub missed: u64,
}

fn secs(ns: u64) -> f64 {
    // Microseconds: more than the clock is good for here, and it keeps the lines short.
    (ns / 1_000) as f64 / 1e6
}

pub struct Recorder {
    on: Arc<AtomicBool>,
    dropped: Arc<AtomicU64>,
    header: Arc<Mutex<String>>,
    tx: Option<SyncSender<String>>,
}

impl Recorder {
    /// A recorder for `$ROBOTD_MEASURE_DIR` or [`DEFAULT_DIR`]. The directory need not exist
    /// yet: the writer looks for it, so creating it later starts nothing but makes starting
    /// possible.
    pub fn from_env() -> Self {
        let dir = std::env::var_os("ROBOTD_MEASURE_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_DIR));
        Self::new(dir)
    }

    pub fn new(dir: PathBuf) -> Self {
        let on = Arc::new(AtomicBool::new(false));
        let dropped = Arc::new(AtomicU64::new(0));
        let header = Arc::new(Mutex::new(String::from("{}")));
        let (tx, rx) = sync_channel(QUEUE);
        let writer = Writer {
            dir,
            on: on.clone(),
            header: header.clone(),
            rx,
            open: None,
        };
        let spawned = std::thread::Builder::new()
            .name("measure".into())
            .spawn(move || writer.run());
        Self {
            on,
            dropped,
            header,
            tx: spawned.is_ok().then_some(tx),
        }
    }

    /// The settings a recording's first line reports. Called at startup and whenever the policy
    /// configuration is replaced, so the header is what was in force when the file was opened.
    pub fn set_header(&self, header: serde_json::Value) {
        if let Ok(mut held) = self.header.lock() {
            *held = header.to_string();
        }
    }

    /// Whether ticks are being written — so the loop can skip gathering what only this wants.
    pub fn recording(&self) -> bool {
        self.on.load(Ordering::Relaxed)
    }

    pub fn tick(&self, tick: &Tick<'_>) {
        let Some(tx) = self.tx.as_ref().filter(|_| self.recording()) else {
            return;
        };
        let line = serde_json::json!({
            "t": tick.t,
            "t_tick": secs(tick.tick_ns),
            "t_read_done": secs(tick.read_done_ns),
            "t_infer_done": tick.inference.map(|i| secs(i.done_ns)),
            "t_write_done": secs(tick.write_done_ns),
            "fresh": tick.fresh,
            "write_ok": tick.write_ok,
            "policy": tick.policy,
            "joints": tick.sensors.map(|s| s.positions),
            "velocities": tick.sensors.map(|s| s.velocities),
            "currents_ma": tick.sensors.map(|s| s.currents_ma),
            "targets": tick.targets,
            "obs": tick.inference.map(|i| i.obs.to_vec()),
            "action": tick.inference.map(|i| i.action),
            "voltage_v": tick.slow.as_ref().map(|s| s.volts),
            "temperature_c": tick.slow.as_ref().map(|s| s.temps_c),
            "imu_gyro": tick.sensors.map(|s| s.imu.gyro),
            "imu_gravity": tick.sensors.map(|s| s.imu.gravity),
            "safety": { "fallen": tick.fallen, "gain": tick.gain },
            "move": { "requested": tick.twist_requested, "applied": tick.twist_applied },
            "loop": { "hz": tick.hz, "missed": tick.missed },
            "dropped": self.dropped.swap(0, Ordering::Relaxed),
        })
        .to_string();
        match tx.try_send(line) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

struct Writer {
    dir: PathBuf,
    on: Arc<AtomicBool>,
    header: Arc<Mutex<String>>,
    rx: Receiver<String>,
    open: Option<(String, std::io::BufWriter<std::fs::File>)>,
}

/// The recording `request` names: its first line, if that is a plain file name.
fn requested(dir: &Path) -> Option<String> {
    let text = std::fs::read_to_string(dir.join(REQUEST)).ok()?;
    let name = text.lines().next()?.trim();
    let plain = !name.is_empty()
        && name.len() <= 100
        && !name.starts_with('.')
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'));
    plain.then(|| name.to_owned())
}

impl Writer {
    fn run(mut self) {
        loop {
            let line = match self.rx.recv_timeout(POLL) {
                Ok(line) => Some(line),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => break,
            };
            self.follow_request();
            if let (Some(line), Some((_, file))) = (line, self.open.as_mut()) {
                let _ = writeln!(file, "{line}");
            }
        }
        self.close();
    }

    /// Open, switch or close the file to match the request file. Checked on every line and
    /// every [`POLL`] without one: a stat, on a thread that has nothing else to do.
    fn follow_request(&mut self) {
        let want = requested(&self.dir);
        if want.as_deref() == self.open.as_ref().map(|(name, _)| name.as_str()) {
            return;
        }
        self.close();
        let Some(name) = want else { return };
        let path = self.dir.join(format!("{name}.jsonl"));
        match std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
        {
            Ok(file) => {
                let mut file = std::io::BufWriter::new(file);
                let header = self
                    .header
                    .lock()
                    .map(|h| h.clone())
                    .unwrap_or_else(|_| "{}".into());
                let _ = writeln!(file, "{{\"header\":{header}}}");
                tracing::warn!(path = %path.display(), "measure: recording every tick");
                self.open = Some((name, file));
                self.on.store(true, Ordering::Relaxed);
            }
            Err(e) => {
                // Said once per request, not per poll: the name is remembered with no file.
                tracing::error!(path = %path.display(), error = %e, "measure: cannot record");
            }
        }
    }

    fn close(&mut self) {
        self.on.store(false, Ordering::Relaxed);
        // Whatever the loop queued before it saw the flag still belongs to this file.
        while let Ok(line) = self.rx.try_recv() {
            if let Some((_, file)) = self.open.as_mut() {
                let _ = writeln!(file, "{line}");
            }
        }
        if let Some((name, mut file)) = self.open.take() {
            let _ = file.flush();
            tracing::warn!(name, "measure: recording closed");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait_for(what: impl Fn() -> bool) {
        for _ in 0..200 {
            if what() {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        panic!("timed out");
    }

    fn tick<'a>(
        n: u64,
        sensors: &'a Sensors,
        inference: Option<&'a Inference>,
        targets: &'a [f64; NUM_JOINTS],
    ) -> Tick<'a> {
        Tick {
            t: n as f64 * 0.02,
            tick_ns: n * 20_000_000,
            read_done_ns: n * 20_000_000 + 3_600_000,
            write_done_ns: n * 20_000_000 + 5_000_000,
            fresh: true,
            sensors: Some(sensors),
            slow: Some(SlowSensors {
                volts: 7.7,
                temps_c: [31.0; NUM_JOINTS],
            }),
            inference,
            targets,
            write_ok: true,
            policy: "walk",
            gain: Some(200),
            fallen: false,
            twist_requested: [0.3, 0.0, 0.0],
            twist_applied: [0.3, 0.0, 0.0],
            hz: 50.0,
            missed: 0,
        }
    }

    /// Nothing is written until the request file names a recording; then every tick is a line
    /// after one header line, with the fields the identification needs and the times in
    /// seconds; and removing the request ends the file. A recorder that wrote without being
    /// asked would fill a robot's disk, and one that lost ticks silently would be measuring
    /// its own gaps.
    #[test]
    fn a_recording_starts_and_stops_with_the_request_file_and_keeps_every_tick() {
        let dir = std::env::temp_dir().join(format!("measure-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let recorder = Recorder::new(dir.clone());
        recorder.set_header(serde_json::json!({"action_scale": 1.0}));

        let sensors = Sensors::default();
        let targets = [0.25; NUM_JOINTS];
        let inference = Inference {
            obs: [0.5; OBS_LEN],
            action: [-0.125; ACTION_LEN],
            done_ns: 4_200_000,
        };
        recorder.tick(&tick(0, &sensors, None, &targets));
        assert!(!recorder.recording());

        std::fs::write(dir.join(REQUEST), "1-stand-run1\n").unwrap();
        wait_for(|| recorder.recording());
        for n in 1..=100 {
            recorder.tick(&tick(
                n,
                &sensors,
                (n % 2 == 0).then_some(&inference),
                &targets,
            ));
        }
        std::fs::remove_file(dir.join(REQUEST)).unwrap();
        wait_for(|| !recorder.recording());
        // The flag drops before the writer has drained and flushed; the file is complete a
        // moment later.
        let lines_on_disk = || {
            std::fs::read_to_string(dir.join("1-stand-run1.jsonl"))
                .map(|t| t.lines().count())
                .unwrap_or(0)
        };
        wait_for(|| lines_on_disk() == 101);

        let text = std::fs::read_to_string(dir.join("1-stand-run1.jsonl")).unwrap();
        let lines: Vec<serde_json::Value> = text
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        assert_eq!(lines.len(), 101, "a header and one line per tick");
        assert_eq!(lines[0]["header"]["action_scale"], 1.0);
        let second = &lines[2];
        assert_eq!(second["t_tick"], 0.04);
        assert_eq!(second["t_read_done"], 0.0436);
        assert_eq!(second["t_infer_done"], 0.0042);
        assert_eq!(second["t_write_done"], 0.045);
        assert_eq!(second["obs"].as_array().unwrap().len(), OBS_LEN);
        assert_eq!(second["action"].as_array().unwrap().len(), ACTION_LEN);
        assert_eq!(second["action"][0], -0.125);
        assert_eq!(second["joints"].as_array().unwrap().len(), NUM_JOINTS);
        assert_eq!(
            second["temperature_c"].as_array().unwrap().len(),
            NUM_JOINTS
        );
        assert_eq!(second["voltage_v"], 7.7);
        assert_eq!(second["imu_gravity"].as_array().unwrap().len(), 3);
        // A tick the network did not run on says so rather than repeating the last one.
        assert!(lines[1]["obs"].is_null() && lines[1]["t_infer_done"].is_null());
        assert!(lines.iter().skip(1).all(|l| l["dropped"] == 0));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A request that is not a plain file name records nothing: the name becomes a path.
    #[test]
    fn a_request_that_is_not_a_plain_name_is_ignored() {
        let dir = std::env::temp_dir().join(format!("measure-name-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        for bad in ["../escape", "a/b", ".hidden", "", "has space"] {
            std::fs::write(dir.join(REQUEST), bad).unwrap();
            assert_eq!(requested(&dir), None, "{bad:?}");
        }
        std::fs::write(dir.join(REQUEST), "2a-head_pitch-run1\nnotes").unwrap();
        assert_eq!(requested(&dir).as_deref(), Some("2a-head_pitch-run1"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
