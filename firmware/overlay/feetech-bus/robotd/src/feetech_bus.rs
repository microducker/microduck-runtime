//! Opening the FeeTech bus — `bus.servo = "feetech"` — for the daemon and for `init`.
//!
//! A module of its own rather than branches through `open_bus`: that path is woven through with
//! what only XL330s have (replacement adoption at factory defaults, the impact guard, the board's
//! IMU mount), and keeping this beside it rather than inside it leaves the Dynamixel bring-up
//! exactly as it was. The shape is the same — wait, retry once a second, log on the first attempt
//! and every thirtieth, publish who is missing for `robot.health` — so a FeeTech robot waiting on
//! servo power reads like any other.
//!
//! The checks, in order, each one a reason to keep waiting: the calibration loads, every servo
//! answers a ping, the IMU node answers and identifies as the ft6 layout, and the servos'
//! registers pass [`FeetechIo::check_registers`]. The calibration is re-read on every attempt,
//! so fixing the file needs no restart.

use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::Ordering;

use duck_control::feetech::{Direction, FT6_IDENTITY, FeetechConfig, FeetechIo, JointCalibration};
use duck_control::{JOINT_IDS, JOINT_NAMES};
use robotd_params::feetech::Calibration;

use super::{RobotState, STARTUP_READ_LOG_EVERY, STARTUP_RETRY_INTERVAL};
use crate::params::Params;

/// What each servo's registers held when this process last opened the bus, before it wrote
/// anything. Kept here because the loop owns the bus by then and a recording's header is built
/// from config, with no handle on it.
static FOUND: std::sync::Mutex<Vec<duck_control::feetech::FoundRegisters>> =
    std::sync::Mutex::new(Vec::new());

/// See [`FOUND`]. Empty on a robot that is not FeeTech, or before the bus has been opened.
pub(crate) fn registers_found() -> Vec<duck_control::feetech::FoundRegisters> {
    FOUND.lock().map(|found| found.clone()).unwrap_or_default()
}

/// [`super::open_bus_waiting`] for a FeeTech bus. `None` only if shutdown is requested while
/// waiting, or on a platform with no bus at all.
pub(crate) async fn open_waiting(params: &Params, state: &RobotState) -> Option<FeetechIo> {
    let mut attempt = 0u32;
    while !state.shutdown.load(Ordering::Relaxed) {
        let loud = attempt == 0 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY);
        let mut missing = Vec::new();
        let mut imu_missing = false;
        if let Some(mut io) = open(params, loud, &mut missing) {
            match imu_is_ft6(&mut io, loud) {
                Some(true) => {
                    state.startup_bus_failures.store(0, Ordering::Relaxed);
                    state.bus_missing.store(Arc::new(Vec::new()));
                    state.imu_missing.store(false, Ordering::Relaxed);
                    return Some(io);
                }
                Some(false) => imu_missing = true,
                None => {}
            }
        }
        attempt += 1;
        state.bus_missing.store(Arc::new(missing));
        state.imu_missing.store(imu_missing, Ordering::Relaxed);
        state.startup_bus_failures.store(attempt, Ordering::Relaxed);
        if !cfg!(target_os = "linux") {
            return None;
        }
        tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
    }
    None
}

/// `robotd init` on a FeeTech bus: torque on, the running gain, a ramp to the home pose. As for
/// the Dynamixel `init`, the IMU is not needed for this and is not asked.
#[cfg(target_os = "linux")]
pub(crate) fn run_init(params: &Params, duration: std::time::Duration) -> std::process::ExitCode {
    use duck_control::RobotIo;
    use std::process::ExitCode;

    let Some(mut io) = open(params, true, &mut Vec::new()) else {
        return ExitCode::FAILURE;
    };
    if let Err(e) = io.set_torque(true) {
        tracing::error!(error = %e, "cannot enable torque");
        return ExitCode::FAILURE;
    }
    if let Err(e) = io.set_gain(params.policy.gain) {
        tracing::error!(error = %e, "cannot set the position gain");
        return ExitCode::FAILURE;
    }
    let step = std::time::Duration::from_millis(20);
    if let Err(e) = io.interpolate_to(&duck_control::DEFAULT_POSITION, duration, step) {
        tracing::error!(error = %e, "interpolation to the home pose failed");
        return ExitCode::FAILURE;
    }
    tracing::warn!(?duration, "at home pose, torque enabled");
    ExitCode::SUCCESS
}

/// Load the calibration, open the port, census the servos and check their registers.
///
/// `missing` gets the silent joints in [`JOINT_IDS`] terms, which is how `robot.health` names
/// them; the journal line carries the bus IDs, which are what is printed on the servos.
fn open(params: &Params, loud: bool, missing: &mut Vec<u8>) -> Option<FeetechIo> {
    let bus = &params.bus;
    let calibration = match Calibration::load(
        Path::new(&bus.feetech_calibration),
        bus.feetech_imu_id,
    ) {
        Ok(calibration) => calibration,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "no usable FeeTech calibration; not opening the bus");
            }
            return None;
        }
    };
    let config = config(params, &calibration);
    // A list that does not match the calibration is a mistake in one of the two files, and
    // reading in some other order than the one asked for would hide it.
    let order = match duck_control::feetech::read_order(&config) {
        Ok(order) => order,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "bus.feetech_read_order does not match the calibration; not opening the bus");
            }
            return None;
        }
    };
    let port = bus.port.as_str();
    let mut io = match FeetechIo::open(port, config.clone()) {
        Ok(io) => io,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, port, "cannot open the bus; waiting");
            }
            return None;
        }
    };
    if loud {
        tracing::info!(port, imu_id = bus.feetech_imu_id, read_order = ?order, "FeeTech bus (bus.servo)");
    }

    let silent = match io.silent_joints() {
        Ok(silent) => silent,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot ping the servos; waiting, is servo power on?");
            }
            return None;
        }
    };
    if !silent.is_empty() {
        missing.extend(silent.iter().map(|&joint| JOINT_IDS[joint]));
        if loud {
            let named: Vec<String> = silent
                .iter()
                .map(|&joint| format!("{} (id {})", JOINT_NAMES[joint], config.joints[joint].id))
                .collect();
            tracing::error!(
                silent = %named.join(", "),
                "servos do not answer; waiting, is servo power on and every servo plugged in?"
            );
        }
        return None;
    }

    let checked = io.check_registers();
    if checked.is_ok()
        && let Ok(mut found) = FOUND.lock()
    {
        *found = io.registers_found().to_vec();
    }
    match checked {
        Ok(_) if loud => tracing::info!(
            kp = bus.feetech_kp,
            kd = bus.feetech_kd,
            speed_unit = bus.feetech_speed_unit,
            "servo registers checked; nothing written — gains go to SRAM when torque is asked for"
        ),
        Ok(_) => {}
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "servo register check failed; waiting");
            }
            return None;
        }
    }
    Some(io)
}

/// Does the IMU node answer, and is it the ft6 layout? `None` when the question could not be
/// asked, or the answer is a board this backend must not read — neither says the board is
/// unplugged, so health keeps its generic wording.
fn imu_is_ft6(io: &mut FeetechIo, loud: bool) -> Option<bool> {
    match io.imu_answers() {
        Ok(true) => {}
        Ok(false) => {
            if loud {
                tracing::error!("every servo answered and the IMU node did not; waiting");
            }
            return Some(false);
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot ping the IMU node; waiting");
            }
            return None;
        }
    }
    match io.imu_identity() {
        Ok(identity) if identity == FT6_IDENTITY => Some(true),
        Ok(identity) => {
            if loud {
                tracing::error!(
                    ?identity,
                    expected = ?FT6_IDENTITY,
                    "the IMU node is not the ft6 layout; refusing to read it"
                );
            }
            None
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot read the IMU node's identity; waiting");
            }
            None
        }
    }
}

fn config(params: &Params, calibration: &Calibration) -> FeetechConfig {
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

#[cfg(test)]
mod tests {
    use duck_control::feetech::emulator::{Bus, Device};
    use duck_control::feetech::feetech_gain;

    use super::*;

    /// **Every gain the loop can ask for, under the official defaults, lands on the side it is
    /// meant to.** The FeeTech mapping is binary — at or below `safety.gain_limp` is limp,
    /// anything else is `bus.feetech_kp` — and the loop's requests are XL330 numbers scaled by
    /// ratios that live upstream. Each number is pinned, so an upstream change to any of them
    /// fails here and somebody looks at which side it now falls on, rather than a robot finding
    /// out by standing up at the limp gain or falling at the stiff one.
    ///
    /// Where each request comes from (`robotd/src/main.rs` and `control.rs` at the pinned
    /// upstream): the gait, a seated skill and the seat itself, homing, holding, being picked up,
    /// an inference failure and `robotd init` ask for `policy.gain`; the standing gait, a skill
    /// or the sit/stand network tuned for standing ask for `gain × standing_gain_ratio`; the
    /// ground pick for `gain × ground_pick_gain_ratio`; limp-fall for `safety.gain_limp` and its
    /// re-pose for `safety.limp_fall_pose_gain`; the end of a rest ramps at whatever was last
    /// written, one of these.
    #[test]
    fn every_default_gain_request_lands_on_the_intended_side() {
        let params = Params::default();
        let (policy, safety, bus) = (&params.policy, &params.safety, &params.bus);
        assert_eq!(policy.gain, 200);
        assert_eq!(policy.standing_gain_ratio, 0.8);
        assert_eq!(policy.ground_pick_gain_ratio, 1.0);
        assert_eq!(safety.gain_limp, 50);
        assert_eq!(safety.limp_fall_pose_gain, 160);
        assert_eq!((bus.feetech_kp, bus.feetech_kp_limp), (5, 1));
        // No built-in skill brings a ratio of its own, so they run at the two above.
        let skills = policy.resolved_skills_with(None);
        assert!(!skills.is_empty());
        for skill in &skills {
            assert_eq!(skill.params.gain_ratio, None, "{}", skill.name);
        }

        // `control.rs`'s formula for a scaled gain.
        let scaled = |ratio: f64| (f64::from(policy.gain) * ratio).round() as u16;
        let stiff = bus.feetech_kp;
        let limp = bus.feetech_kp_limp;
        let requests = [
            (
                "running: gait, seat, homing, hold, picked up, init",
                policy.gain,
                stiff,
            ),
            ("standing-tuned", scaled(policy.standing_gain_ratio), stiff),
            ("ground pick", scaled(policy.ground_pick_gain_ratio), stiff),
            ("limp-fall re-pose", safety.limp_fall_pose_gain, stiff),
            ("limp-fall", safety.gain_limp, limp),
        ];
        for (what, requested, want) in requests {
            assert_eq!(
                feetech_gain(
                    requested,
                    safety.gain_limp,
                    bus.feetech_kp,
                    bus.feetech_kp_limp
                ),
                want,
                "{what}: asks for {requested}"
            );
        }

        // A skill's own `gain_ratio` (a user setting) goes limp at a quarter of the running gain
        // or less. Pinned so the boundary is a known number rather than a surprise.
        let at = |ratio| {
            feetech_gain(
                scaled(ratio),
                safety.gain_limp,
                bus.feetech_kp,
                bus.feetech_kp_limp,
            )
        };
        assert_eq!(at(0.25), limp);
        assert_eq!(at(0.255), stiff);
    }

    fn bus_with_imu(identity: &[u8]) -> Bus {
        let bus = Bus::new();
        let mut imu = Device::new();
        imu.regs[..identity.len()].copy_from_slice(identity);
        bus.add(200, imu);
        bus
    }

    fn io_on(bus: &Bus) -> FeetechIo {
        let params = Params::default();
        let calibration = Calibration {
            imu_mount: [1.0, 0.0, 0.0, 0.0],
            joints: std::array::from_fn(|j| robotd_params::feetech::JointCalibration {
                id: 10 + j as u8,
                zero: 2048,
                reversed: false,
                min: -std::f64::consts::PI,
                max: std::f64::consts::PI,
            }),
        };
        FeetechIo::with_port(bus.port(), config(&params, &calibration))
    }

    /// The startup check `robotd` actually runs refuses an IMU node that answers but is not the
    /// ft6 layout, and accepts one that is — through the real read on an emulated bus. Starting
    /// against another board would decode its block into an orientation it never meant.
    #[test]
    fn the_startup_check_refuses_an_imu_node_that_is_not_ft6() {
        let ft6 = bus_with_imu(&FT6_IDENTITY);
        assert_eq!(imu_is_ft6(&mut io_on(&ft6), false), Some(true));

        let other = bus_with_imu(&[0x05, 0x00, 0x00, 0x00, 0xF2]);
        assert_eq!(imu_is_ft6(&mut io_on(&other), false), None);

        let silent = bus_with_imu(&FT6_IDENTITY);
        silent.device(200, |d| d.silent = true);
        assert_eq!(imu_is_ft6(&mut io_on(&silent), false), Some(false));
    }
}
