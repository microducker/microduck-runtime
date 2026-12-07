//! Times the FeeTech bus the way `robotd`'s loop uses it, to decide whether `rustypot`'s sync
//! read is good enough at 50 Hz.
//!
//! cargo run --release -p duck-control --example feetech-bench -- --port PATH --ids 200,20,21
//! cargo run --release -p duck-control --example feetech-bench -- --help
//!
//! Each tick is the loop's transaction: one protocol-1 sync read of the 15 bytes at 56 over the
//! id list, on `robotd`'s schedule (fixed grid, overrun slots skipped). With `--write` it also
//! sends the loop's sync write of goal positions — each servo's own position latched at the
//! start, nothing computed. Statistics are in `duck_control::feetech::bench`.
//!
//! The read goes through `sync_read_raw_data_with_error` rather than the loop's
//! `sync_read_raw_data`: the same instruction, the same bytes on the wire and the same parsing in
//! `rustypot`, but it keeps each reply's error byte instead of dropping it.
//!
//! No signal handling: Ctrl-C ends the run without the final report. The progress lines carry
//! the headline numbers for that case; for the full report, bound the run with --seconds/--ticks.

use std::process::ExitCode;
use std::time::{Duration, Instant};

use duck_control::feetech::bench::{
    Devices, FailKind, Options, Stats, Stop, Tick, USAGE, classify, drifted, hold_goals, next_slot,
    parse_args, servo_ids, slot_time,
};
use duck_control::feetech::{
    self, BAUD_RATE, FEEDBACK_ADDR, FEEDBACK_LEN, GOAL_POSITION_ADDR, READ_TIMEOUT,
    TORQUE_ENABLE_ADDR,
};
use robotd_params::feetech::Calibration;
use rustypot::servo::feetech::sts3215::Sts3215Controller;

/// Seconds between the read+write warning and the first write: time to read it and Ctrl-C.
const WRITE_COUNTDOWN: u64 = 5;

/// Attempts at the one good read the hold positions are latched from.
const LATCH_ATTEMPTS: usize = 5;

fn main() -> ExitCode {
    let opts = match parse_args(std::env::args().skip(1)) {
        Ok(o) => o,
        Err(msg) => {
            eprintln!("{msg}");
            if msg != USAGE {
                eprintln!("\n{USAGE}");
            }
            return ExitCode::from(2);
        }
    };
    match run(&opts) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(msg) => {
            eprintln!("feetech-bench: {msg}");
            ExitCode::FAILURE
        }
    }
}

/// The read list, and which entry of it is the IMU node.
fn device_list(opts: &Options) -> Result<(Vec<u8>, Option<u8>), String> {
    let ids = match &opts.devices {
        Devices::Ids(ids) => ids.clone(),
        Devices::Calibration(path) => {
            let calibration = Calibration::load(path, opts.imu_id).map_err(|e| e.to_string())?;
            let mut ids = Vec::with_capacity(calibration.joints.len() + 1);
            if !opts.no_imu {
                ids.push(opts.imu_id);
            }
            ids.extend(calibration.joints.iter().map(|j| j.id));
            ids
        }
    };
    let imu = ids.contains(&opts.imu_id).then_some(opts.imu_id);
    Ok((ids, imu))
}

/// Returns `Ok(false)` when the run was cut short by the drift guard.
fn run(opts: &Options) -> Result<bool, String> {
    let (ids, imu_id) = device_list(opts)?;
    let servos = servo_ids(&ids, imu_id);
    let period = Duration::from_secs_f64(1.0 / opts.hz);

    let port = feetech::open_port(&opts.port).map_err(|e| e.to_string())?;
    // A second handle on the same descriptor, only ever asked how many bytes are waiting — a
    // FIONREAD, nothing on the wire. It tells a tick that will start by draining from one that
    // will not.
    let probe = port.try_clone().ok();
    let mut c = feetech::controller_on(port);

    println!(
        "port {}  {} baud  timeout {} ms  ids {:?}  imu {}  {:.1} Hz  mode {}",
        opts.port,
        BAUD_RATE,
        READ_TIMEOUT.as_millis(),
        ids,
        imu_id.map_or("none".to_owned(), |id| id.to_string()),
        opts.hz,
        if opts.write {
            "READ+WRITE (hold)"
        } else {
            "read-only"
        },
    );
    if probe.is_none() {
        println!("note: could not clone the port; bytes-waiting counts will be missing");
    }
    if opts.diagnose {
        println!("note: --diagnose is on; ticks right after a failure are not timed fairly");
    }

    let hold = if opts.write {
        Some(prepare_hold(&mut c, &ids, imu_id, &servos)?)
    } else {
        None
    };

    let mut stats = Stats::new(period);
    let start = Instant::now();
    let mut slot = 0u64;
    let mut last_brief = start;
    let mut after_diagnosis = false;
    let mut completed = true;

    loop {
        let done = match opts.stop {
            Stop::Ticks(n) => stats.ticks >= n,
            Stop::Seconds(s) => start.elapsed().as_secs_f64() >= s,
        };
        if done {
            break;
        }

        let due = start + slot_time(period, slot);
        let now = Instant::now();
        if due > now {
            std::thread::sleep(due - now);
        }
        let lateness = Instant::now().saturating_duration_since(due);

        let residual_bytes = probe.as_ref().and_then(|p| p.bytes_to_read().ok());
        let t0 = Instant::now();
        let result = c.sync_read_raw_data_with_error(&ids, FEEDBACK_ADDR, FEEDBACK_LEN);
        let read = t0.elapsed();
        let outcome = match result {
            Err(e) => Err(classify(&*e)),
            Ok(replies) => {
                let blocks: Vec<(Vec<u8>, u8)> =
                    replies.into_iter().map(|(b, e)| (b, e.byte())).collect();
                stats.inspect(&ids, imu_id, &blocks)
            }
        };

        let mut write = None;
        if let Some((latched, goals)) = &hold {
            if let Ok(present) = &outcome
                && let Some(i) = drifted(latched, present, opts.max_drift)
            {
                println!(
                    "STOPPING WRITES: servo {} is at {} counts, latched at {} (limit {}). \
                     Nothing more is written; torque was never touched.",
                    servos[i], present[i], latched[i], opts.max_drift
                );
                completed = false;
            }
            if !completed {
                stats.record(&tick(
                    lateness,
                    residual_bytes,
                    read,
                    &outcome,
                    None,
                    after_diagnosis,
                ));
                break;
            }
            // Written whatever the read did, as the loop writes every tick; the goal is constant,
            // so a failed read changes nothing about what is sent.
            let t1 = Instant::now();
            let r = c.sync_write_raw_data(&servos, GOAL_POSITION_ADDR, goals);
            write = Some((t1.elapsed(), r.map_err(|e| classify(&*e))));
        }

        let failed = outcome.is_err();
        let mut skipped_after = 0;
        let finished = start.elapsed();
        let next = next_slot(finished, period, slot);
        if !(failed && opts.diagnose) {
            skipped_after = next - slot - 1;
        }
        stats.record(&Tick {
            skipped_after,
            ..tick(
                lateness,
                residual_bytes,
                read,
                &outcome,
                write,
                after_diagnosis,
            )
        });
        after_diagnosis = false;

        if failed && opts.diagnose {
            diagnose(&mut c, &ids, &mut stats);
            after_diagnosis = true;
        }
        // Recomputed after a diagnosis, whose time is not the loop's: its slots are dropped
        // without being counted as skipped.
        slot = next_slot(start.elapsed(), period, slot);

        if last_brief.elapsed() >= opts.report_every {
            last_brief = Instant::now();
            println!("{}", stats.brief(start.elapsed()));
        }
    }

    print!("{}", stats.report(start.elapsed()));
    Ok(completed)
}

fn tick(
    lateness: Duration,
    residual_bytes: Option<u32>,
    read: Duration,
    outcome: &Result<Vec<i32>, FailKind>,
    write: Option<(Duration, Result<(), FailKind>)>,
    after_diagnosis: bool,
) -> Tick {
    Tick {
        lateness,
        residual_bytes,
        read,
        outcome: outcome.as_ref().map(|_| ()).map_err(|k| *k),
        write,
        skipped_after: 0,
        after_diagnosis,
    }
}

/// Read each id alone, to find which one failed the sync read. Read instructions only.
fn diagnose(c: &mut Sts3215Controller, ids: &[u8], stats: &mut Stats) {
    let t = Instant::now();
    let mut all = true;
    for &id in ids {
        let outcome = match c.read_raw_data(id, FEEDBACK_ADDR, FEEDBACK_LEN) {
            Ok(b) if b.len() == FEEDBACK_LEN as usize => Ok(()),
            Ok(_) => Err(FailKind::BlockShape),
            Err(e) => Err(classify(&*e)),
        };
        all &= outcome.is_ok();
        stats.record_diagnosis(id, outcome);
    }
    stats.record_diagnosis_round(t.elapsed(), all);
}

/// For read+write mode: latch every servo's present position from one good read, report torque,
/// warn, and wait. Returns the latched counts and the goal bytes that hold them.
///
/// Latched once, not echoed tick by tick: a servo holding a load sits short of its goal by its
/// steady-state error, so writing back each tick's present position would let it sag by that
/// much again every tick.
fn prepare_hold(
    c: &mut Sts3215Controller,
    ids: &[u8],
    imu_id: Option<u8>,
    servos: &[u8],
) -> Result<(Vec<i32>, Vec<Vec<u8>>), String> {
    let mut torque = Vec::with_capacity(servos.len());
    for &id in servos {
        let t = c
            .read_raw_data(id, TORQUE_ENABLE_ADDR, 1)
            .map_err(|e| format!("servo {id}: reading torque_enable failed ({e}); not writing"))?;
        torque.push(t.first().copied().unwrap_or(0));
    }

    let mut scratch = Stats::new(Duration::from_millis(20));
    let mut latched = None;
    for _ in 0..LATCH_ATTEMPTS {
        if let Ok(replies) = c.sync_read_raw_data_with_error(ids, FEEDBACK_ADDR, FEEDBACK_LEN) {
            let blocks: Vec<(Vec<u8>, u8)> =
                replies.into_iter().map(|(b, e)| (b, e.byte())).collect();
            if let Ok(p) = scratch.inspect(ids, imu_id, &blocks) {
                latched = Some(p);
                break;
            }
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    let latched = latched.ok_or(format!(
        "no complete read in {LATCH_ATTEMPTS} tries: cannot latch hold positions, not writing"
    ))?;

    println!();
    println!("!!! READ+WRITE MODE !!!");
    println!("Every tick, each servo below is sent a goal position equal to where it is NOW:");
    for ((&id, &counts), &t) in servos.iter().zip(&latched).zip(&torque) {
        println!(
            "  servo {id:>3}: hold at {counts:>6} counts   torque {}",
            if t != 0 { "ON" } else { "off" }
        );
    }
    println!("Torque is never written. Where torque is on, the servo holds this position.");
    println!("Where it is off, whether a goal write engages it depends on the servo firmware —");
    println!("unverified on the HD-1910. Support the robot so a joint that moves cannot drop it.");
    println!(
        "Writes stop (and the bench exits) if any servo moves more than the --max-drift limit."
    );
    for s in (1..=WRITE_COUNTDOWN).rev() {
        println!("first write in {s} s — Ctrl-C to abort");
        std::thread::sleep(Duration::from_secs(1));
    }
    let goals = hold_goals(&latched);
    Ok((latched, goals))
}
