//! Prints the registers that decide how hard an HD-1910 pushes, for every servo of the robot.
//! Reads only: no instruction but PING and READ is sent. `robotd` must be stopped — one owner
//! per bus.
//!
//!   sudo systemctl stop robotd
//!   sudo feetech-regs                      # a table
//!   sudo feetech-regs --json > regs.json   # the same, for a report
//!   feetech-regs --help
//!
//! Port, calibration (the IDs) and read settings come from the `robotd.toml` the daemon runs
//! with. Words are printed as the raw sixteen bits, low byte first on the wire.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use duck_control::feetech::{Direction, FeetechConfig, FeetechIo, JointCalibration};
use duck_control::{JOINT_NAMES, NUM_JOINTS};
use robotd_params::Params;
use robotd_params::feetech::Calibration;

const USAGE: &str = "\
usage: feetech-regs [--config FILE] [--json]

Reads, from each of the robot's 15 servos:
  16-17  EEPROM maximum torque        40     torque enable
  21-23  EEPROM P, D, I               41     acceleration
  9-12   EEPROM angle limits          42-43  goal position
  44-45  goal torque                  46-47  goal speed
  48-49  torque limit (SRAM)          50-52  running gains (SRAM)
  56-57  present position             62, 63 voltage (x0.1 V), temperature

  --config FILE   the robotd.toml to take the port and calibration from
                  (default /etc/robot/robotd.toml, with its user layer)
  --json          one JSON object instead of the table

Nothing is written. robotd must be stopped (sudo systemctl stop robotd).";

/// (address, bytes, column name). A two-byte entry is one little-endian word.
const REGISTERS: &[(u8, u8, &str)] = &[
    (16, 2, "ee_max_torque"),
    (21, 1, "ee_p"),
    (22, 1, "ee_d"),
    (23, 1, "ee_i"),
    (9, 2, "ee_min_angle"),
    (11, 2, "ee_max_angle"),
    (40, 1, "torque_en"),
    (41, 1, "acc"),
    (42, 2, "goal_pos"),
    (44, 2, "goal_torque"),
    (46, 2, "goal_speed"),
    (48, 2, "torque_limit"),
    (50, 1, "sram_50"),
    (51, 1, "sram_51"),
    (52, 1, "sram_52"),
    (56, 2, "present_pos"),
    (62, 1, "volts_x10"),
    (63, 1, "temp_c"),
];

fn run(config: &Path, json: bool) -> Result<(), String> {
    let params = Params::load(config, true).map_err(|e| e.to_string())?;
    let calibration = Calibration::load(
        Path::new(&params.bus.feetech_calibration),
        params.bus.feetech_imu_id,
    )
    .map_err(|e| e.to_string())?;
    let bus = &params.bus;
    let backend = FeetechConfig {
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
        // Nothing here does a sync read or a write; these only have to be valid.
        read_order: Vec::new(),
        speed_unit: bus.feetech_speed_unit,
        torque_limit: None,
        goal_clears_torque_speed: false,
        imu_mount: calibration.imu_mount,
        kp: bus.feetech_kp,
        kd: bus.feetech_kd,
        kp_limp: bus.feetech_kp_limp,
        limp_gain: params.safety.gain_limp,
    };
    let ids = backend.joints.map(|j| j.id);
    let mut io = FeetechIo::open(&bus.port, backend).map_err(|e| e.to_string())?;

    let mut rows: Vec<(usize, Vec<Result<u16, String>>)> = Vec::new();
    for joint in 0..NUM_JOINTS {
        let values = REGISTERS
            .iter()
            .map(|&(addr, len, _)| {
                let data = io
                    .read_registers(joint, addr, len)
                    .map_err(|e| e.to_string())?;
                match data[..] {
                    [value] if len == 1 => Ok(u16::from(value)),
                    [lo, hi] if len == 2 => Ok(u16::from_le_bytes([lo, hi])),
                    _ => Err(format!("answered {} bytes for {len}", data.len())),
                }
            })
            .collect();
        rows.push((joint, values));
    }

    if json {
        let servos: Vec<serde_json::Value> = rows
            .iter()
            .map(|(joint, values)| {
                let mut row = serde_json::Map::new();
                row.insert("id".into(), ids[*joint].into());
                row.insert("joint".into(), JOINT_NAMES[*joint].into());
                for (&(addr, len, name), value) in REGISTERS.iter().zip(values) {
                    let key = if len == 2 {
                        format!("{name}@{addr}-{}", addr + 1)
                    } else {
                        format!("{name}@{addr}")
                    };
                    row.insert(
                        key,
                        match value {
                            Ok(v) => (*v).into(),
                            Err(e) => serde_json::json!({ "error": e }),
                        },
                    );
                }
                row.into()
            })
            .collect();
        let out = serde_json::json!({
            "tool": "feetech-regs",
            "config": config.display().to_string(),
            "port": bus.port,
            "servos": servos,
        });
        println!(
            "{}",
            serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?
        );
    } else {
        print!("{:>3} {:<16}", "id", "joint");
        for &(addr, _, name) in REGISTERS {
            print!(" {:>w$}", format!("{name}@{addr}"), w = name.len() + 3);
        }
        println!();
        for (joint, values) in &rows {
            print!("{:>3} {:<16}", ids[*joint], JOINT_NAMES[*joint]);
            for (&(_, _, name), value) in REGISTERS.iter().zip(values) {
                let cell = value.as_ref().map_or("ERR".to_owned(), |v| v.to_string());
                print!(" {:>w$}", cell, w = name.len() + 3);
            }
            println!();
        }
    }
    let errors: Vec<String> = rows
        .iter()
        .flat_map(|(joint, values)| {
            values.iter().filter_map(move |v| {
                v.as_ref()
                    .err()
                    .map(|e| format!("{}: {e}", JOINT_NAMES[*joint]))
            })
        })
        .collect();
    if errors.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "{} reads failed, first: {}",
            errors.len(),
            errors[0]
        ))
    }
}

fn main() -> ExitCode {
    let mut config = PathBuf::from(robotd_params::DEFAULT_PATH);
    let mut json = false;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--json" => json = true,
            "--config" => match args.next() {
                Some(path) => config = PathBuf::from(path),
                None => {
                    eprintln!("--config needs a file\n\n{USAGE}");
                    return ExitCode::from(2);
                }
            },
            _ => {
                eprintln!("{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    match run(&config, json) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("feetech-regs: {msg}");
            ExitCode::FAILURE
        }
    }
}
