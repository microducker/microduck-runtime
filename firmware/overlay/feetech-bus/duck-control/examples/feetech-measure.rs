//! Moves one joint about the home pose on a timetable and records every tick, for identifying
//! how an HD-1910 follows a target. `robotd` must be stopped: this owns the bus.
//!
//!   feetech-measure --out FILE.jsonl hold 10 --limp          # torque off: sampling and drops
//!   feetech-measure --out FILE.jsonl step left_knee          # 3 runs of 0, ±10°, ±20°
//!   feetech-measure --out FILE.jsonl sine head_pitch         # 8° at 1, 2, 3, 4 Hz
//!   feetech-measure --out FILE.jsonl step left_knee --fast   # read that servo alone at 200 Hz
//!   feetech-measure --help
//!
//! It is the control loop's tick without a policy, through the backend the loop uses: every
//! 20 ms one sync read of the IMU node and all fifteen servos, then one sync write of all
//! fifteen goal positions — home for every joint but the one under test. Port, calibration,
//! gains, read order and speed unit come from the `robotd.toml` the daemon runs with, so the
//! servos are in the state they are in under a policy. Torque comes on the backend's way (gains
//! to SRAM, read back, then torque), the robot is ramped to home, the timetable runs, and torque
//! goes off — also on Ctrl-C, and on any error once torque is on.
//!
//! The file is one JSON object per tick after a header line, with `robotd`'s recording's field
//! names: `t_tick`, `t_read_done`, `t_write_done` (CLOCK_MONOTONIC seconds), `joints`,
//! `velocities`, `currents_ma`, `targets`, `voltage_v`, `temperature_c`, `imu_gyro`,
//! `imu_gravity`, plus `segment`.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use duck_control::feetech::measure::Schedule;
use duck_control::feetech::{Direction, FeetechConfig, FeetechIo, JointCalibration};
use duck_control::io::{JointTargets, RobotIo};
use duck_control::{DEFAULT_POSITION, JOINT_NAMES};
use duck_ipc_proto::clock::monotonic_ns;
use robotd_params::Params;
use robotd_params::feetech::Calibration;
use serde_json::json;

const USAGE: &str = "\
usage: feetech-measure --out FILE [options] hold SECONDS
       feetech-measure --out FILE [options] step JOINT
       feetech-measure --out FILE [options] sine JOINT

  hold SECONDS     every joint at home for this long
  step JOINT       home, +10, home, -10, home, +20, home, -20, home (degrees), 1.5 s each
  sine JOINT       8 degrees at 1, 2, 3 and 4 Hz, 5 s each, 1 s of home between

  --out FILE       where the recording goes (refuses to overwrite)
  --config FILE    the robotd.toml to take port, calibration, gains, read order and speed
                   unit from (default /etc/robot/robotd.toml, with its user layer)
  --runs N         step: how many times over (default 3)
  --limp           torque stays off and nothing is written to the servos: the read side of the
                   loop alone, to check the sampling rate and dropped reads before anything moves
  --fast           step only: read the joint under test alone at 200 Hz, writing every joint's
                   target at 50 Hz as before. No IMU and no other joint in the recording.
  --ramp SECONDS   time to travel to home after torque comes on (default 2)

robotd must be stopped (sudo systemctl stop robotd). Suspend the robot or fix its trunk with
the limbs free: the joint under test moves up to 20 degrees either way and nothing balances.";

static STOP: AtomicBool = AtomicBool::new(false);

unsafe extern "C" {
    fn signal(signum: i32, handler: extern "C" fn(i32)) -> usize;
}

extern "C" fn on_signal(_: i32) {
    STOP.store(true, Ordering::Relaxed);
}

struct Options {
    out: PathBuf,
    config: PathBuf,
    schedule: Schedule,
    /// Index into `JOINT_NAMES` of the joint under test, when there is one.
    joint: Option<usize>,
    limp: bool,
    fast: bool,
    ramp: f64,
}

fn parse(args: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut out = None;
    let mut config = PathBuf::from(robotd_params::DEFAULT_PATH);
    let (mut runs, mut limp, mut fast, mut ramp) = (3u32, false, false, 2.0f64);
    let mut words = Vec::new();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        let mut value = |name: &str| args.next().ok_or(format!("{name} needs a value"));
        match arg.as_str() {
            "-h" | "--help" => return Err(USAGE.to_owned()),
            "--out" => out = Some(PathBuf::from(value("--out")?)),
            "--config" => config = PathBuf::from(value("--config")?),
            "--runs" => {
                runs = value("--runs")?
                    .parse()
                    .ok()
                    .filter(|n| (1..=20).contains(n))
                    .ok_or("--runs must be 1 to 20")?
            }
            "--ramp" => {
                ramp = value("--ramp")?
                    .parse()
                    .ok()
                    .filter(|s: &f64| (0.5..=10.0).contains(s))
                    .ok_or("--ramp must be 0.5 to 10 seconds")?
            }
            "--limp" => limp = true,
            "--fast" => fast = true,
            other if other.starts_with('-') => return Err(format!("unknown option {other}")),
            _ => words.push(arg),
        }
    }
    let joint = |name: &str| {
        JOINT_NAMES.iter().position(|&n| n == name).ok_or(format!(
            "no joint is called {name:?}; the names are {JOINT_NAMES:?}"
        ))
    };
    let (schedule, joint) = match words.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["hold", seconds] => {
            let seconds: f64 = seconds
                .parse()
                .ok()
                .filter(|s: &f64| (1.0..=600.0).contains(s))
                .ok_or("hold takes 1 to 600 seconds")?;
            (Schedule::Hold(seconds), None)
        }
        ["step", name] => (Schedule::Step { runs }, Some(joint(name)?)),
        ["sine", name] => (Schedule::Sine, Some(joint(name)?)),
        _ => return Err(USAGE.to_owned()),
    };
    if fast && !matches!(schedule, Schedule::Step { .. }) {
        return Err("--fast is for step only".to_owned());
    }
    if fast && limp {
        return Err("--fast and --limp do not go together".to_owned());
    }
    Ok(Options {
        out: out.ok_or("--out FILE is required")?,
        config,
        schedule,
        joint,
        limp,
        fast,
        ramp,
    })
}

/// The backend configuration `robotd` builds from the same two files (`robotd/src/feetech_bus.rs`).
fn backend_config(params: &Params, calibration: &Calibration) -> FeetechConfig {
    let bus = &params.bus;
    FeetechConfig {
        joints: calibration.joints.map(|j| JointCalibration {
            id: j.id,
            zero: j.zero,
            direction: if j.reversed {
                Direction::Reversed
            } else {
                Direction::Same
            },
            min: j.min,
            max: j.max,
        }),
        imu_id: bus.feetech_imu_id,
        read_order: bus.feetech_read_order.clone(),
        speed_unit: bus.feetech_speed_unit,
        torque_limit: bus.feetech_torque_limit,
        goal_clears_torque_speed: bus.feetech_goal_clears_torque_speed,
        imu_mount: calibration.imu_mount,
        kp: bus.feetech_kp,
        kd: bus.feetech_kd,
        kp_limp: bus.feetech_kp_limp,
        limp_gain: params.safety.gain_limp,
    }
}

fn secs(ns: u64) -> f64 {
    (ns / 1_000) as f64 / 1e6
}

/// Sleep until `at_ns` on the monotonic clock; returns at once if that has passed.
fn sleep_until(at_ns: u64) {
    let now = monotonic_ns();
    if at_ns > now {
        std::thread::sleep(Duration::from_nanos(at_ns - now));
    }
}

struct Run<'a> {
    io: &'a mut FeetechIo,
    file: std::io::BufWriter<std::fs::File>,
    opts: &'a Options,
    /// Reads that failed, and slots skipped because the tick before overran.
    failed_reads: u64,
    skipped: u64,
    ticks: u64,
}

impl Run<'_> {
    /// One loop tick at 50 Hz: sync read, then every joint's target. `offset` is the joint under
    /// test's distance from home.
    fn tick(&mut self, t: f64, offset: f64, segment: &str) -> Result<(), String> {
        let tick_ns = monotonic_ns();
        let read = self.io.read();
        let read_done_ns = monotonic_ns();
        let mut targets = DEFAULT_POSITION;
        if let Some(joint) = self.opts.joint {
            targets[joint] += offset;
        }
        let write_ok = self.opts.limp || self.io.write(&JointTargets::new(targets)).is_ok();
        let write_done_ns = monotonic_ns();
        let slow = self.io.slow_sensors().ok();
        if read.is_err() {
            self.failed_reads += 1;
        }
        self.ticks += 1;
        let sensors = read.as_ref().ok();
        let line = json!({
            "t": t,
            "t_tick": secs(tick_ns),
            "t_read_done": secs(read_done_ns),
            "t_write_done": secs(write_done_ns),
            "fresh": sensors.is_some(),
            "read_error": read.as_ref().err().map(|e| e.to_string()),
            "write_ok": write_ok,
            "sent": !self.opts.limp,
            "segment": segment,
            "joints": sensors.map(|s| s.positions),
            "velocities": sensors.map(|s| s.velocities),
            "currents_ma": sensors.map(|s| s.currents_ma),
            "targets": targets,
            "voltage_v": slow.as_ref().map(|s| s.volts),
            "temperature_c": slow.as_ref().map(|s| s.temps_c),
            "imu_gyro": sensors.map(|s| s.imu.gyro),
            "imu_gravity": sensors.map(|s| s.imu.gravity),
        });
        writeln!(self.file, "{line}").map_err(|e| format!("writing the recording: {e}"))
    }

    /// The schedule on the loop's grid: a tick every 20 ms, and a slot the previous tick ran
    /// into is skipped, not run late — `robotd`'s interval does the same.
    fn run(&mut self, schedule: Schedule, prefix: &str) -> Result<(), String> {
        const PERIOD_NS: u64 = 20_000_000;
        let start = monotonic_ns();
        let mut slot = 0u64;
        while !STOP.load(Ordering::Relaxed) {
            let t = (slot * PERIOD_NS) as f64 / 1e9;
            if t >= schedule.duration() {
                break;
            }
            sleep_until(start + slot * PERIOD_NS);
            let point = schedule.at(t);
            self.tick(t, point.offset, &format!("{prefix}{}", point.segment))?;
            let next = (monotonic_ns() - start).div_ceil(PERIOD_NS).max(slot + 1);
            self.skipped += next - slot - 1;
            slot = next;
        }
        Ok(())
    }

    /// The step schedule with the joint under test read alone at 200 Hz. Every fourth sample
    /// is also a write of all fifteen targets, so the servos are driven exactly as in [`Run::run`].
    fn run_fast(&mut self, schedule: Schedule, joint: usize) -> Result<(), String> {
        const PERIOD_NS: u64 = 5_000_000;
        let start = monotonic_ns();
        let mut slot = 0u64;
        while !STOP.load(Ordering::Relaxed) {
            let t = (slot * PERIOD_NS) as f64 / 1e9;
            if t >= schedule.duration() {
                break;
            }
            sleep_until(start + slot * PERIOD_NS);
            let point = schedule.at(t);
            let tick_ns = monotonic_ns();
            let sample = self.io.read_joint(joint);
            let read_done_ns = monotonic_ns();
            let mut targets = DEFAULT_POSITION;
            targets[joint] += point.offset;
            let wrote = slot.is_multiple_of(4);
            let write_ok = !wrote || self.io.write(&JointTargets::new(targets)).is_ok();
            let write_done_ns = monotonic_ns();
            if sample.is_err() {
                self.failed_reads += 1;
            }
            self.ticks += 1;
            let s = sample.as_ref().ok();
            let line = json!({
                "t": t,
                "t_tick": secs(tick_ns),
                "t_read_done": secs(read_done_ns),
                "t_write_done": wrote.then(|| secs(write_done_ns)),
                "fresh": s.is_some(),
                "read_error": sample.as_ref().err().map(|e| e.to_string()),
                "wrote": wrote,
                "write_ok": write_ok,
                "segment": point.segment,
                "joint": JOINT_NAMES[joint],
                "position": s.map(|s| s.position),
                "velocity": s.map(|s| s.velocity),
                "current_ma": s.map(|s| s.current_ma),
                "target": targets[joint],
                "voltage_v": s.map(|s| s.volts),
                "temperature_c": s.map(|s| s.temp_c),
            });
            writeln!(self.file, "{line}").map_err(|e| format!("writing the recording: {e}"))?;
            let next = (monotonic_ns() - start).div_ceil(PERIOD_NS).max(slot + 1);
            self.skipped += next - slot - 1;
            slot = next;
        }
        Ok(())
    }
}

fn run(opts: &Options) -> Result<(), String> {
    let params = Params::load(&opts.config, true).map_err(|e| e.to_string())?;
    if params.bus.servo != robotd_params::feetech::Servo::Feetech {
        return Err(format!(
            "{} does not say bus.servo = \"feetech\"",
            opts.config.display()
        ));
    }
    let calibration = Calibration::load(
        Path::new(&params.bus.feetech_calibration),
        params.bus.feetech_imu_id,
    )
    .map_err(|e| e.to_string())?;
    let config = backend_config(&params, &calibration);
    duck_control::feetech::read_order(&config)
        .map_err(|e| format!("bus.feetech_read_order does not match the calibration: {e}"))?;

    // Checked before anything is opened: the joint's whole excursion must be inside its limits,
    // or the backend would hold the target at the limit and the recording would be of that.
    if let Some(joint) = opts.joint {
        let (home, cal) = (DEFAULT_POSITION[joint], &config.joints[joint]);
        let extent = opts.schedule.extent();
        if home - extent < cal.min || home + extent > cal.max {
            return Err(format!(
                "{}: home {:.1} deg ± {:.1} deg leaves its limits {:.1}..{:.1} deg",
                JOINT_NAMES[joint],
                home.to_degrees(),
                extent.to_degrees(),
                cal.min.to_degrees(),
                cal.max.to_degrees()
            ));
        }
    }

    let file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&opts.out)
        .map_err(|e| format!("{}: {e}", opts.out.display()))?;
    let mut file = std::io::BufWriter::new(file);
    let header = json!({ "header": {
        "tool": "feetech-measure",
        "version": env!("CARGO_PKG_VERSION"),
        "config": opts.config.display().to_string(),
        "schedule": format!("{:?}", opts.schedule),
        "joint": opts.joint.map(|j| JOINT_NAMES[j]),
        "limp": opts.limp,
        "fast": opts.fast,
        "tick_hz": if opts.fast { 200 } else { 50 },
        "joint_names": JOINT_NAMES,
        "home": DEFAULT_POSITION,
        "bus": {
            "port": params.bus.port,
            "feetech_kp": params.bus.feetech_kp,
            "feetech_kd": params.bus.feetech_kd,
            "feetech_speed_unit": params.bus.feetech_speed_unit,
            "feetech_read_order": params.bus.feetech_read_order,
        },
        "limits_rad": config.joints.map(|j| [j.min, j.max]),
    }});
    writeln!(file, "{header}").map_err(|e| e.to_string())?;

    let mut io = FeetechIo::open(&params.bus.port, config).map_err(|e| e.to_string())?;
    let silent = io.silent_joints().map_err(|e| e.to_string())?;
    if !silent.is_empty() {
        let names: Vec<&str> = silent.iter().map(|&j| JOINT_NAMES[j]).collect();
        return Err(format!("servos do not answer: {}", names.join(", ")));
    }
    io.check_registers().map_err(|e| e.to_string())?;

    let mut run = Run {
        io: &mut io,
        file,
        opts,
        failed_reads: 0,
        skipped: 0,
        ticks: 0,
    };
    let outcome = if opts.limp {
        eprintln!("torque stays off; reading only");
        run.run(opts.schedule, "")
    } else {
        // Torque off whatever happens next, once it has been asked for.
        let moved = (|| {
            run.io.set_torque(true).map_err(|e| e.to_string())?;
            eprintln!("torque on; {} s to the home pose", opts.ramp);
            run.io
                .interpolate_to(
                    &DEFAULT_POSITION,
                    Duration::from_secs_f64(opts.ramp),
                    Duration::from_millis(20),
                )
                .map_err(|e| e.to_string())?;
            run.run(Schedule::Hold(1.0), "settle-")?;
            match (opts.fast, opts.joint) {
                (true, Some(joint)) => run.run_fast(opts.schedule, joint),
                _ => run.run(opts.schedule, ""),
            }
        })();
        let released = run.io.set_torque(false).map_err(|e| e.to_string());
        if released.is_ok() {
            eprintln!("torque off, confirmed on every servo");
        }
        moved.and(released)
    };
    run.file.flush().map_err(|e| e.to_string())?;
    eprintln!(
        "{} ticks, {} failed reads, {} skipped slots -> {}{}",
        run.ticks,
        run.failed_reads,
        run.skipped,
        opts.out.display(),
        if STOP.load(Ordering::Relaxed) {
            "  (stopped early)"
        } else {
            ""
        }
    );
    outcome
}

fn main() -> ExitCode {
    let opts = match parse(std::env::args().skip(1)) {
        Ok(opts) => opts,
        Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
    };
    // SIGINT and SIGTERM end the schedule; `run` then cuts torque as it would at the end.
    unsafe {
        signal(2, on_signal);
        signal(15, on_signal);
    }
    match run(&opts) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("feetech-measure: {msg}");
            ExitCode::FAILURE
        }
    }
}
