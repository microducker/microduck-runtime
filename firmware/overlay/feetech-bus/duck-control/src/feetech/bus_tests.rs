//! [`FeetechIo`] end to end on the emulated bus: `rustypot`'s real protocol-1 framing and parsing,
//! FeeTech-shaped devices behind it. See [`super::emulator`] for what is and is not modelled.
//!
//! Each test names the failure it is there to catch. The ones about faults on the wire document
//! what `rustypot` 1.8.0 actually does, including where that is fragile; the numbers they pin are
//! the emulator's virtual clock, which counts wire time, timeouts and `rustypot`'s drain sleeps,
//! and nothing else — no OS, no USB, no servo firmware.

use std::f64::consts::PI;
use std::time::Duration;

use super::emulator::{BYTE_TIME, Bus, Device, Fault, RUSTYPOT_DRAIN_SLEEP};
use super::*;
use crate::io::{JointTargets, RobotIo};
use crate::safety::{Safety, SafetyConfig};

const SERVO_IDS: [u8; NUM_JOINTS] = [20, 21, 22, 23, 24, 25, 26, 30, 31, 32, 33, 40, 41, 42, 43];
const IMU: u8 = 200;
const TICK: Duration = Duration::from_millis(20);
const KP: u8 = 5;
const KD: u8 = 0;
const KP_LIMP: u8 = 1;
const FACTORY_P: u8 = 32;
const FACTORY_D: u8 = 40;

fn zero(joint: usize) -> i32 {
    2048 + 10 * joint as i32
}

fn direction(joint: usize) -> Direction {
    if joint % 3 == 1 {
        Direction::Reversed
    } else {
        Direction::Same
    }
}

fn config() -> FeetechConfig {
    FeetechConfig {
        joints: std::array::from_fn(|j| JointCalibration {
            id: SERVO_IDS[j],
            zero: zero(j),
            direction: direction(j),
            min: -PI,
            max: PI,
        }),
        imu_id: IMU,
        read_order: Vec::new(),
        speed_unit: 50.0,
        torque_limit: None,
        goal_clears_torque_speed: false,
        imu_mount: [1.0, 0.0, 0.0, 0.0],
        kp: KP,
        kd: KD,
        kp_limp: KP_LIMP,
        limp_gain: 50,
    }
}

const POS: usize = FEEDBACK_ADDR as usize + POSITION_AT;
const SPEED: usize = FEEDBACK_ADDR as usize + SPEED_AT;
const VOLTS: usize = FEEDBACK_ADDR as usize + VOLTAGE_AT;
const TEMP: usize = FEEDBACK_ADDR as usize + TEMPERATURE_AT;
const STATUS: usize = FEEDBACK_ADDR as usize + STATUS_AT;
const CURRENT: usize = FEEDBACK_ADDR as usize + CURRENT_AT;
const P: usize = P_GAIN_ADDR as usize;
const D: usize = D_GAIN_ADDR as usize;
const TORQUE: usize = TORQUE_ENABLE_ADDR as usize;
const LOCK: usize = 55;
const GOAL: usize = GOAL_POSITION_ADDR as usize;

fn servo(joint: usize) -> Device {
    let mut d = Device::new();
    d.regs[BAUD_RATE_ADDR as usize] = BAUD_CODE;
    // As measured on the robot: EEPROM P 32 and D 40, SRAM 50/51/52 at 32/0/0.
    d.regs[EEPROM_P_GAIN_ADDR as usize] = FACTORY_P;
    d.regs[EEPROM_D_GAIN_ADDR as usize] = FACTORY_D;
    d.regs[P] = FACTORY_P;
    d.eeprom = d.regs;
    d.set_word(POS, to_sign_magnitude(zero(joint)));
    d.regs[VOLTS] = 74;
    d.regs[TEMP] = 30;
    d
}

/// An ft6 block whose gyro x carries `gyro_x`, so two blocks decode to different orientations.
fn ft6(seq: u8, status: u8, gyro_x: i16) -> [u8; FT6_BLOCK_LEN] {
    let mut b = [0u8; FT6_BLOCK_LEN];
    b[0..2].copy_from_slice(&gyro_x.to_le_bytes());
    b[6..8].copy_from_slice(&0x3000u16.to_le_bytes());
    b[12] = seq;
    b[13] = status;
    b
}

fn imu_node() -> Device {
    let mut d = Device::new();
    d.regs[..FT6_IDENTITY.len()].copy_from_slice(&FT6_IDENTITY);
    d.regs[FEEDBACK_ADDR as usize..][..FT6_BLOCK_LEN].copy_from_slice(&ft6(0, 0, 0));
    d
}

fn set_imu(bus: &Bus, block: [u8; FT6_BLOCK_LEN]) {
    bus.device(IMU, |d| {
        d.regs[FEEDBACK_ADDR as usize..][..FT6_BLOCK_LEN].copy_from_slice(&block)
    });
}

fn bus() -> Bus {
    let bus = Bus::new();
    bus.add(IMU, imu_node());
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        bus.add(id, servo(joint));
    }
    bus
}

fn rig() -> (Bus, FeetechIo) {
    let bus = bus();
    let io = FeetechIo::with_port(bus.port(), config());
    (bus, io)
}

/// Start the next tick on the 20 ms grid, as `robotd`'s interval with `Skip` does: a tick that
/// overran costs the slots it ran into, it does not run them late. Returns the slot number.
fn next_slot(bus: &Bus) -> u64 {
    let n = (bus.now().as_micros() as u64).div_ceil(TICK.as_micros() as u64);
    bus.advance_to(TICK * n as u32);
    n
}

/// Give every device values no other tick has: positions offset by the tick, the IMU's gyro and
/// sequence number set to it. Any read that returns another tick's values is caught by
/// [`assert_current`].
fn stamp(bus: &Bus, tick: u32) {
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        let counts = zero(joint) + (tick as i32 * 7 + joint as i32) % 400 - 200;
        bus.device(id, |d| d.set_word(POS, to_sign_magnitude(counts)));
    }
    set_imu(bus, ft6(tick as u8, 0, tick as i16 * 3 + 1));
}

/// What the registers say right now, decoded independently of the read path.
fn expected_positions(bus: &Bus) -> [f64; NUM_JOINTS] {
    let cfg = config();
    std::array::from_fn(|j| {
        let raw = bus.device(SERVO_IDS[j], |d| d.word(POS));
        cfg.joints[j].radians(from_sign_magnitude(raw))
    })
}

fn current_gyro_x(bus: &Bus) -> i16 {
    bus.device(IMU, |d| {
        i16::from_le_bytes([
            d.regs[FEEDBACK_ADDR as usize],
            d.regs[FEEDBACK_ADDR as usize + 1],
        ])
    })
}

/// A read that succeeded returned this tick's values, every one from the device it names.
/// `shadow` is a decoder fed the IMU block the node holds now, once per accepted read, exactly as
/// the backend's own is — the decoder keeps a three-sample median, so the comparison has to be
/// against the same history rather than against one block. Returns false rather than
/// panicking so the sweep can count.
fn is_current(bus: &Bus, sensors: &Sensors, shadow: &mut SflpDecoder) -> bool {
    let positions_ok = sensors.positions == expected_positions(bus);
    let mut block = [0u8; crate::imu::IMU_BLOCK_LEN];
    block[0..2].copy_from_slice(&current_gyro_x(bus).to_le_bytes());
    block[6..8].copy_from_slice(&0x3000u16.to_le_bytes());
    let imu_ok = sensors.imu == shadow.decode(&block);
    positions_ok && imu_ok
}

fn shadow() -> SflpDecoder {
    SflpDecoder::new([1.0, 0.0, 0.0, 0.0])
}

fn hold() -> JointTargets {
    JointTargets::new([0.0; NUM_JOINTS])
}

fn startup(io: &mut FeetechIo) {
    assert_eq!(io.silent_joints().unwrap(), Vec::<usize>::new());
    assert!(io.imu_answers().unwrap());
    assert_eq!(io.imu_identity().unwrap(), FT6_IDENTITY);
    io.check_registers().unwrap();
}

// ---------------------------------------------------------------------------------------------
// Startup

/// The whole startup sequence `robotd` runs — pings, IMU identity, register check — passes on a
/// healthy bus and writes nothing. A check that wrote on a healthy bus would be an EEPROM write
/// per start; one that failed here would keep a good robot waiting forever.
#[test]
fn startup_checks_pass_on_a_healthy_bus_and_write_nothing() {
    let (bus, mut io) = rig();
    assert_eq!(io.silent_joints().unwrap(), Vec::<usize>::new());
    assert!(io.imu_answers().unwrap());
    assert_eq!(io.imu_identity().unwrap(), FT6_IDENTITY);
    assert_eq!(io.check_registers().unwrap(), 0);
    assert!(bus.writes().is_empty(), "{:?}", bus.writes());
    // Pings and reads only — and the requests are well-formed, or the emulated devices
    // (which ignore a bad checksum like real ones) would not have answered.
    for i in bus.instructions() {
        assert!(matches!(i.inst, 0x01 | 0x02), "{i:?}");
    }
}

/// A node at the IMU's id that is not an ft6 board answers something else at 0–4, and the
/// identity read hands that back unchanged for `robotd` to refuse. Decoding another board's block
/// as ft6 would feed the policy a made-up orientation.
#[test]
fn a_wrong_imu_identity_is_reported_as_it_is() {
    let (bus, mut io) = rig();
    bus.device(IMU, |d| d.regs[..5].copy_from_slice(&[0x05, 0, 0, 0, 0xF2]));
    let identity = io.imu_identity().unwrap();
    assert_ne!(identity, FT6_IDENTITY);
    assert_eq!(identity, vec![0x05, 0, 0, 0, 0xF2]);
}

/// A servo whose baud register disagrees is refused, not rewritten.
#[test]
fn a_servo_with_the_wrong_baud_register_is_refused() {
    let (bus, mut io) = rig();
    bus.device(SERVO_IDS[0], |d| d.regs[BAUD_RATE_ADDR as usize] = 4);
    assert!(io.check_registers().is_err());
    assert!(bus.writes().is_empty());
}

/// Who is missing, in the wire's joint ids, and whether the IMU answers. The census is what
/// tells a cable from a reader bug after a run of failed reads.
#[test]
fn the_census_names_the_missing_joints_and_the_imu() {
    let (bus, mut io) = rig();
    bus.device(SERVO_IDS[4], |d| d.silent = true);
    bus.device(SERVO_IDS[12], |d| d.silent = true);
    bus.device(IMU, |d| d.silent = true);
    let census = io.census().unwrap().unwrap();
    assert_eq!(census.missing, vec![JOINT_IDS[4], JOINT_IDS[12]]);
    assert!(!census.imu_answers);
    // Each silent device costs one timeout, and only that.
    assert_eq!(bus.stats().timeouts, 3);
}

// ---------------------------------------------------------------------------------------------
// The tick

/// One read decodes every field from its own device with that joint's zero and direction:
/// sign-magnitude position, speed and current, voltage, temperature. A slipped offset or a
/// two's-complement decode gives plausible numbers that are wrong, which nothing downstream
/// would notice.
#[test]
fn a_tick_read_decodes_every_joint_with_its_zero_and_direction() {
    let (bus, mut io) = rig();
    startup(&mut io);
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        let j = joint as i32;
        bus.device(id, |d| {
            // Below the zero for some joints, so the sign bit and the direction both matter.
            d.set_word(POS, to_sign_magnitude(zero(joint) - 300 + 40 * j));
            d.set_word(SPEED, to_sign_magnitude(-50 + 7 * j));
            d.set_word(
                CURRENT,
                to_sign_magnitude(if j % 2 == 0 { -30 - j } else { 30 + j }),
            );
            d.regs[VOLTS] = 70 + joint as u8 % 3;
            d.regs[TEMP] = 25 + joint as u8;
        });
    }
    let s = io.read().unwrap();
    for joint in 0..NUM_JOINTS {
        let j = joint as i32;
        let sign = if direction(joint) == Direction::Reversed {
            -1.0
        } else {
            1.0
        };
        let step = 2.0 * PI / 4096.0;
        assert!(
            (s.positions[joint] - sign * f64::from(40 * j - 300) * step).abs() < 1e-12,
            "{joint}"
        );
        assert!(
            (s.velocities[joint] - sign * f64::from(7 * j - 50) * 50.0 * step).abs() < 1e-9,
            "{joint}"
        );
        assert!((s.currents_ma[joint] - f64::from(30 + j) * MA_PER_CURRENT_COUNT).abs() < 1e-9);
    }
    let slow = io.slow_sensors().unwrap();
    let mean = (0..NUM_JOINTS)
        .map(|j| f64::from(70 + j as u8 % 3) * VOLTS_PER_COUNT)
        .sum::<f64>()
        / NUM_JOINTS as f64;
    assert!((slow.volts - mean).abs() < 1e-9);
    assert_eq!(slow.temps_c[14], 39.0);
    // The IMU node's block came from the IMU node: the first accepted read, decoded fresh.
    assert!(is_current(&bus, &s, &mut shadow()));
}

/// The goal write is one SYNC WRITE of two bytes per servo at 42, sign and magnitude, zero and
/// direction applied — including a target whose counts are negative. Getting the sign wrong
/// drives a joint to the far side of its travel.
#[test]
fn a_goal_write_encodes_negative_and_positive_angles() {
    let bus = bus();
    let mut cfg = config();
    cfg.joints[0].zero = 100; // −π/2 from here is −924 counts
    let mut io = FeetechIo::with_port(bus.port(), cfg.clone());
    let mut targets = [0.0; NUM_JOINTS];
    for (joint, t) in targets.iter_mut().enumerate() {
        *t = (joint as f64 - 7.0) * 0.1;
    }
    targets[0] = -PI / 2.0;
    io.set_torque(true).unwrap();
    bus.clear_log();
    io.write(&JointTargets::new(targets)).unwrap();
    let writes = bus.writes();
    assert_eq!(writes.len(), NUM_JOINTS);
    assert!(
        writes
            .iter()
            .all(|w| w.sync && w.addr == GOAL_POSITION_ADDR && w.data.len() == 2)
    );
    assert_eq!(bus.instructions().len(), 1, "one transaction");
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        let want = cfg.joints[joint].counts(targets[joint]);
        let raw = bus.device(id, |d| d.word(GOAL));
        assert_eq!(from_sign_magnitude(raw), want, "{joint}");
    }
    assert_eq!(bus.device(SERVO_IDS[0], |d| d.word(GOAL)), 0x8000 | 924);
    assert_eq!(bus.in_flight(), 0, "a sync write draws no reply");
}

/// Torque on, as `robotd` asks for it, on a bus that passed startup.
fn armed_rig() -> (Bus, FeetechIo) {
    let (bus, mut io) = rig();
    io.set_torque(true).unwrap();
    bus.clear_log();
    (bus, io)
}

fn eeprom_untouched(bus: &Bus) {
    for &id in &SERVO_IDS {
        bus.device(id, |d| {
            assert_eq!(
                (
                    d.eeprom[EEPROM_P_GAIN_ADDR as usize],
                    d.eeprom[EEPROM_D_GAIN_ADDR as usize]
                ),
                (FACTORY_P, FACTORY_D),
                "servo {id}: EEPROM gains changed"
            );
            assert_eq!(d.regs[LOCK], 1, "servo {id}: EEPROM unlocked");
        });
    }
    assert!(
        bus.writes().iter().all(|w| w.addr >= 40),
        "a write below the SRAM: {:?}",
        bus.writes()
    );
}

fn goal_writes(bus: &Bus) -> usize {
    bus.instructions().iter().filter(|i| i.inst == 0x83).count()
}

/// A robot nobody asked torque of is sent nothing: no target, no gain. Measured on the robot,
/// the torque register went from 0 on all fifteen servos to 1 on all fifteen across a `robotd`
/// run that never enabled torque — the loop writes a target every tick, and something in that
/// stream turns a limp HD-1910 on. This is the loop's own per-tick call, through the safety layer.
#[test]
fn a_robot_not_asked_for_torque_is_sent_nothing() {
    let (bus, io) = rig();
    let mut safety = Safety::new(io, SafetyConfig::default());
    bus.clear_log();
    for _ in 0..10 {
        safety.read().unwrap();
        safety
            .apply([0.2; NUM_JOINTS], [0.0; NUM_JOINTS], 200)
            .unwrap();
    }
    assert!(bus.writes().is_empty(), "{:?}", bus.writes());
    for i in bus.instructions() {
        assert_eq!(i.inst, 0x82, "only the tick's sync read: {i:?}");
    }
    for &id in &SERVO_IDS {
        assert_eq!(bus.device(id, |d| d.regs[TORQUE]), 0);
    }
}

/// Asking for torque puts the trained gains in SRAM — 50 and 51, 52 left alone, the EEPROM not
/// touched — on every servo *before* the first servo gets torque, and only then do targets flow.
#[test]
fn torque_on_sets_and_verifies_the_trained_gains_first_and_leaves_the_eeprom() {
    let (bus, mut io) = rig();
    for &id in &SERVO_IDS {
        bus.device(id, |d| d.regs[52] = 7);
    }
    io.write(&hold()).unwrap();
    assert_eq!(goal_writes(&bus), 0, "a target before torque was asked for");

    io.set_torque(true).unwrap();
    assert!(io.armed());
    for &id in &SERVO_IDS {
        bus.device(id, |d| {
            assert_eq!(
                (d.regs[P], d.regs[D], d.regs[52]),
                (KP, KD, 7),
                "servo {id}"
            );
            assert_eq!(d.regs[TORQUE], 1);
        });
    }
    let writes = bus.writes();
    let first_torque = writes
        .iter()
        .position(|w| w.addr == TORQUE_ENABLE_ADDR)
        .unwrap();
    assert_eq!(
        first_torque,
        2 * NUM_JOINTS,
        "torque before every gain was set"
    );
    assert!(writes[..first_torque].iter().all(|w| !w.torque));
    eeprom_untouched(&bus);

    io.write(&hold()).unwrap();
    assert_eq!(goal_writes(&bus), 1);
}

/// One servo that will not take the gain keeps the whole robot limp, and is named. Standing on
/// fourteen trained servos and one at its factory gain is not the robot the policy was trained on.
#[test]
fn a_servo_that_does_not_take_the_gain_keeps_every_servo_limp() {
    let (bus, mut io) = rig();
    let id = SERVO_IDS[6];
    bus.device(id, |d| d.stuck = vec![P]);
    let e = io.set_torque(true).unwrap_err().to_string();
    assert!(e.contains(&format!("servo id {id}:")), "{e}");
    assert!(e.contains("P 32 D 0, not P 5 D 0"), "{e}");
    assert!(!io.armed());
    assert!(
        bus.writes()
            .iter()
            .all(|w| w.addr != TORQUE_ENABLE_ADDR || w.data == [0]),
        "torque was enabled somewhere"
    );
    io.write(&hold()).unwrap();
    assert_eq!(goal_writes(&bus), 0);
    eeprom_untouched(&bus);
}

/// A servo that does not answer while torque is being enabled: the others are released again,
/// and it is the one named.
#[test]
fn a_silent_servo_at_torque_on_leaves_the_robot_limp() {
    let (bus, mut io) = rig();
    let id = SERVO_IDS[11];
    bus.device(id, |d| d.silent = true);
    let e = io.set_torque(true).unwrap_err().to_string();
    assert!(e.contains(&format!("{id}")), "{e}");
    assert!(!io.armed());
    for &other in SERVO_IDS.iter().filter(|&&o| o != id) {
        assert_eq!(bus.device(other, |d| d.regs[TORQUE]), 0, "servo {other}");
    }
}

/// Torque on that reads back wrong afterwards — a servo that reloaded its gains on enable, say —
/// is undone.
#[test]
fn torque_that_does_not_read_back_is_undone() {
    let (bus, mut io) = rig();
    let id = SERVO_IDS[1];
    bus.device(id, |d| d.stuck = vec![TORQUE]);
    let e = io.set_torque(true).unwrap_err().to_string();
    assert!(e.contains(&format!("servo id {id}:")), "{e}");
    assert!(e.contains("torque_enable reads 0"), "{e}");
    assert!(!io.armed());
    for &other in &SERVO_IDS {
        assert_eq!(bus.device(other, |d| d.regs[TORQUE]), 0, "servo {other}");
    }
}

/// Relax: targets stop at once, every servo is written 0 and read back, and nothing follows —
/// the loop keeps calling `apply` every tick and none of it reaches the bus.
#[test]
fn torque_off_is_read_back_and_nothing_is_sent_after_it() {
    let (bus, io) = armed_rig();
    let mut safety = Safety::new(io, SafetyConfig::default());
    safety
        .apply([0.0; NUM_JOINTS], [0.0; NUM_JOINTS], 200)
        .unwrap();
    assert_eq!(goal_writes(&bus), 1);
    bus.clear_log();

    safety.set_torque(false).unwrap();
    let sent: Vec<u8> = bus.instructions().iter().map(|i| i.inst).collect();
    assert_eq!(sent.iter().filter(|&&i| i == 0x03).count(), NUM_JOINTS);
    assert_eq!(sent.iter().filter(|&&i| i == 0x02).count(), NUM_JOINTS);
    assert_eq!(sent.len(), 2 * NUM_JOINTS);
    for &id in &SERVO_IDS {
        assert_eq!(bus.device(id, |d| d.regs[TORQUE]), 0);
    }

    bus.clear_log();
    for _ in 0..10 {
        safety
            .apply([0.3; NUM_JOINTS], [0.0; NUM_JOINTS], 200)
            .unwrap();
    }
    assert!(bus.instructions().is_empty(), "{:?}", bus.instructions());
}

/// A servo that does not confirm torque off is named — one that did not answer, and one that
/// acknowledged and still reads 1 — and targets stay off either way.
#[test]
fn torque_off_names_the_servos_that_did_not_confirm() {
    let (bus, mut io) = armed_rig();
    bus.device(SERVO_IDS[9], |d| d.silent = true);
    bus.device(SERVO_IDS[4], |d| d.stuck = vec![TORQUE]);
    let e = io.set_torque(false).unwrap_err().to_string();
    assert!(
        e.contains(&format!("servo id {}, {}:", SERVO_IDS[9], SERVO_IDS[4])),
        "{e}"
    );
    assert!(!io.armed());
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        let want = u8::from(joint == 9 || joint == 4);
        assert_eq!(bus.device(id, |d| d.regs[TORQUE]), want, "{joint}");
    }
    bus.clear_log();
    io.write(&hold()).unwrap();
    assert!(bus.instructions().is_empty());
    // The IMU node is never written.
    assert!(bus.writes().iter().all(|w| w.id != IMU));
}

/// The running and the limp gain land on every armed servo's SRAM P register, and nothing else
/// is written.
#[test]
fn set_gain_writes_running_or_limp_to_every_servo() {
    let (bus, mut io) = armed_rig();
    for (requested, want) in [(200, KP), (50, KP_LIMP), (160, KP), (0, KP_LIMP)] {
        bus.clear_log();
        io.set_gain(requested).unwrap();
        let writes = bus.writes();
        assert_eq!(writes.len(), NUM_JOINTS, "{requested}");
        for w in &writes {
            assert_eq!((w.addr, w.data.as_slice()), (P_GAIN_ADDR, &[want][..]));
        }
        for &id in &SERVO_IDS {
            assert_eq!(bus.device(id, |d| d.regs[P]), want);
        }
    }
    eeprom_untouched(&bus);
}

/// A gain asked for while limp is not sent, and is the one written when torque comes on.
#[test]
fn a_gain_asked_for_while_limp_waits_for_torque() {
    let (bus, mut io) = rig();
    io.set_gain(50).unwrap();
    assert!(bus.writes().is_empty());
    io.set_torque(true).unwrap();
    for &id in &SERVO_IDS {
        assert_eq!(bus.device(id, |d| (d.regs[P], d.regs[D])), (KP_LIMP, KD));
    }
}

/// One servo missing its ack does not leave the ones after it at the old gain — this is how a
/// falling robot goes soft — and the failure is still reported, so the safety layer asks again.
#[test]
fn set_gain_writes_every_servo_past_a_silent_one() {
    let (bus, mut io) = armed_rig();
    bus.device(SERVO_IDS[2], |d| d.silent = true);
    let e = io.set_gain(50).unwrap_err();
    assert!(
        e.to_string().contains(&format!("on {}", SERVO_IDS[2])),
        "{e}"
    );
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        if joint != 2 {
            assert_eq!(
                bus.device(id, |d| d.regs[P]),
                KP_LIMP,
                "joint {joint} left stiff"
            );
        }
    }
}

// ---------------------------------------------------------------------------------------------
// The IMU across ticks

/// The board's own flags, through the real read path: "not ready" holds the last attitude and
/// counts as stale at once; a sequence number stuck for three reads counts as stale but is still
/// decoded; a fresh block ends the run. Getting this wrong either freezes orientation silently
/// or decodes a block the board said was not a measurement.
#[test]
fn imu_flags_and_a_stuck_sequence_hold_and_count_across_ticks() {
    let (bus, mut io) = armed_rig();
    set_imu(&bus, ft6(1, 0, 100));
    let good = io.read().unwrap().imu;

    set_imu(&bus, ft6(2, 0b001, 900)); // not ready
    let held = io.read().unwrap().imu;
    assert_eq!(held, good, "an unusable block was decoded");
    assert_eq!(io.imu_stale(), ImuStale { total: 1, run: 1 });

    set_imu(&bus, ft6(3, 0b010, 901)); // data too old
    assert_eq!(io.read().unwrap().imu, good);
    assert_eq!(io.imu_stale(), ImuStale { total: 2, run: 2 });

    set_imu(&bus, ft6(4, 0, 200));
    let fresh = io.read().unwrap().imu;
    assert_ne!(fresh, good);
    assert_eq!(io.imu_stale().run, 0);

    // Same sequence number three reads running: the third is stale, still decoded.
    set_imu(&bus, ft6(4, 0, 300));
    io.read().unwrap();
    assert_eq!(io.imu_stale().total, 2);
    set_imu(&bus, ft6(4, 0, 301));
    let stuck = io.read().unwrap().imu;
    assert_eq!(io.imu_stale(), ImuStale { total: 3, run: 1 });
    assert_ne!(stuck, fresh, "a stuck sequence is still decoded");

    // A corrupt block fails the read and leaves the tracker alone; so does the read after it,
    // which a failed read always costs (see `read`).
    let mut corrupt = ft6(5, 0, 0);
    corrupt[14] = 1;
    set_imu(&bus, corrupt);
    assert!(io.read().is_err());
    set_imu(&bus, ft6(5, 0, 400));
    assert!(io.read().is_err());
    assert_eq!(io.imu_stale(), ImuStale { total: 3, run: 1 });

    set_imu(&bus, ft6(6, 0, 401));
    io.read().unwrap();
    assert_eq!(io.imu_stale().run, 0);
}

// ---------------------------------------------------------------------------------------------
// Faults on the wire, and what rustypot 1.8.0 does with them

/// Run `ticks` ticks on the grid with fresh values each, read then write as `robotd` does
/// (it coasts over a failed read and still writes). Returns, per tick: the slot it ran in,
/// whether the read succeeded, and whether a successful read returned anything but that tick's
/// values.
fn run(
    bus: &Bus,
    io: &mut FeetechIo,
    shadow: &mut SflpDecoder,
    ticks: u32,
) -> Vec<(u64, bool, bool)> {
    let mut out = Vec::new();
    for _ in 0..ticks {
        let slot = next_slot(bus);
        stamp(bus, slot as u32);
        let read = io.read();
        let wrong = read.as_ref().is_ok_and(|s| !is_current(bus, s, shadow));
        let _ = io.write(&hold());
        out.push((slot, read.is_ok(), wrong));
    }
    out
}

/// One servo silent for one tick, in the middle of the list: that tick's read fails, and fails
/// fast — `rustypot` reads the next servo's reply in the silent one's turn and refuses the id
/// mismatch rather than waiting. The servos after it are still answering when it gives up, so:
///
/// - the goal write in the same tick goes out while they talk — on a half-duplex wire that is a
///   collision, and the write is lost **without an error** (a sync write has no reply to miss);
/// - the next tick's read finds their bytes waiting and pays `rustypot`'s drain: read them, sleep
///   5 ms, look again. 3.6 ms becomes 8.6 ms, still inside the tick — and that read is then
///   refused anyway, being the one right after a failure (see `read`).
///
/// The tick after that is clean: one silent reply costs two reads and one goal write. Pinned so a change in `rustypot`'s drain shows up here before it
/// shows up as missed ticks.
#[test]
fn one_silent_servo_costs_that_tick_its_write_and_a_drain_on_the_next() {
    let (bus, mut io) = armed_rig();
    next_slot(&bus);
    io.read().unwrap();
    io.write(&hold()).unwrap();
    let clean_read = BYTE_TIME * (24 + 16 * 21);

    let slot = next_slot(&bus);
    let start = bus.now();
    bus.script(vec![Fault::Silent(SERVO_IDS[7])]);
    let e = io.read().unwrap_err();
    assert!(e.to_string().contains("Parsing error"), "{e}");
    assert!(bus.now() - start < Duration::from_millis(3), "failed fast");
    assert_eq!(bus.stats().timeouts, 0);

    stamp(&bus, 1);
    let goals_before = bus.device(SERVO_IDS[0], |d| d.word(GOAL));
    io.write(&JointTargets::new([0.3; NUM_JOINTS]))
        .expect("the lost write is not reported");
    assert_eq!(bus.stats().collisions, 1);
    assert_eq!(
        bus.device(SERVO_IDS[0], |d| d.word(GOAL)),
        goals_before,
        "write landed"
    );

    assert_eq!(next_slot(&bus), slot + 1);
    let start = bus.now();
    let e = io.read().unwrap_err();
    assert!(e.to_string().contains("not used"), "{e}");
    assert_eq!(bus.stats().drain_sleeps, 1);
    assert_eq!(bus.now() - start, clean_read + RUSTYPOT_DRAIN_SLEEP);
    io.write(&hold()).unwrap();

    next_slot(&bus);
    let start = bus.now();
    io.read().unwrap();
    assert_eq!(bus.now() - start, clean_read, "the tick after is clean");
}

/// The last servo silent: nothing follows its turn, so `rustypot` waits out the whole 30 ms
/// timeout. That overruns the 20 ms tick, and the loop's next slot is skipped — one silent servo
/// at the end of the list costs two slots, one in the middle costs one.
#[test]
fn the_last_servo_silent_costs_a_full_timeout_and_a_skipped_slot() {
    let (bus, mut io) = armed_rig();
    let slot = next_slot(&bus);
    bus.script(vec![Fault::Silent(SERVO_IDS[14])]);
    let start = bus.now();
    let e = io.read().unwrap_err();
    assert!(e.to_string().contains("emulated timeout"), "{e}");
    assert!(bus.now() - start >= READ_TIMEOUT);
    assert_eq!(bus.stats().timeouts, 1);
    io.write(&hold()).unwrap();
    assert_eq!(bus.stats().drain_sleeps, 0, "nothing left to drain");
    assert_eq!(next_slot(&bus), slot + 2, "the overrun skips a slot");
    assert!(io.read().is_err(), "refused: right after a failure");
    next_slot(&bus);
    assert!(io.read().is_ok());
}

/// The IMU node first in the list and silent: the same fast failure as a servo in the middle.
#[test]
fn a_silent_imu_node_fails_the_tick_and_the_next_one_recovers() {
    let (bus, mut io) = rig();
    let mut sh = shadow();
    let r = run(&bus, &mut io, &mut sh, 1);
    assert!(r[0].1);
    bus.script(vec![Fault::Silent(IMU)]);
    let r = run(&bus, &mut io, &mut sh, 3);
    assert_eq!(
        r.iter().map(|t| t.1).collect::<Vec<_>>(),
        vec![false, false, true]
    );
}

/// A single stray byte before a reply fails the whole read: `rustypot` takes the first four
/// bytes it sees as the header and refuses it, rather than scanning for `FF FF` as the SDK's
/// `checkHead` does. One byte of line noise is one lost tick.
#[test]
fn one_stray_byte_before_a_reply_loses_the_tick() {
    let (bus, mut io) = rig();
    let mut sh = shadow();
    run(&bus, &mut io, &mut sh, 1);
    bus.script(vec![Fault::Junk {
        before: SERVO_IDS[5],
        bytes: vec![0x00],
    }]);
    let r = run(&bus, &mut io, &mut sh, 3);
    assert_eq!(
        r.iter().map(|t| t.1).collect::<Vec<_>>(),
        vec![false, false, true]
    );
    assert!(r.iter().all(|t| !t.2));
}

/// Two replies in each other's order fail the read: `rustypot` wants each id in its turn.
#[test]
fn replies_out_of_order_lose_the_tick() {
    let (bus, mut io) = rig();
    let mut sh = shadow();
    run(&bus, &mut io, &mut sh, 1);
    bus.script(vec![Fault::Swap(SERVO_IDS[3], SERVO_IDS[4])]);
    let r = run(&bus, &mut io, &mut sh, 3);
    assert_eq!(
        r.iter().map(|t| t.1).collect::<Vec<_>>(),
        vec![false, false, true]
    );
}

/// A bad checksum fails the read (and `rustypot` prints a line to stdout, unthrottled — in
/// `robotd` that is the journal).
#[test]
fn a_bad_checksum_loses_the_tick() {
    let (bus, mut io) = rig();
    let mut sh = shadow();
    run(&bus, &mut io, &mut sh, 1);
    bus.script(vec![Fault::BadChecksum(SERVO_IDS[10])]);
    let r = run(&bus, &mut io, &mut sh, 3);
    assert_eq!(
        r.iter().map(|t| t.1).collect::<Vec<_>>(),
        vec![false, false, true]
    );
}

/// **The sync-read verdict, as a test.** Every fault the emulator can put on one tick's replies,
/// on every device position it applies to, and late replies swept across three tick lengths in
/// steps finer than a reply: no read that `FeetechIo::read` returns may hold anything but the
/// current tick's values from the device each block is attributed to. The faults cost ticks — the
/// counts are pinned below — but never wrong data.
///
/// The same sweep on the bare `rustypot` controller is the evidence for the read's guard: there,
/// every fault on time still never yields wrong data (its framing checks the id and length of
/// each reply in turn and fails the whole read on any mismatch), but some late replies are
/// accepted as current. Those counts are pinned too, so a `rustypot` that changes either shows
/// here.
#[test]
fn no_single_reply_fault_feeds_the_loop_wrong_data() {
    let ids: Vec<u8> = std::iter::once(IMU).chain(SERVO_IDS).collect();
    let mut faults: Vec<Fault> = Vec::new();
    for &id in &ids {
        faults.push(Fault::Silent(id));
        faults.push(Fault::BadChecksum(id));
        for junk in [
            vec![0x00],
            vec![0xFF],
            vec![0xFF, 0xFF],
            vec![0xFF, 0xFF, id],
            vec![0xFE],
        ] {
            faults.push(Fault::Junk {
                before: id,
                bytes: junk,
            });
        }
        for keep in [3, 4, 5, 12, 20] {
            faults.push(Fault::Truncate { id, keep });
        }
        for at in [0, 2, 3, 4, 10, 20] {
            faults.push(Fault::DropByte { id, at });
        }
    }
    for pair in ids.windows(2) {
        faults.push(Fault::Swap(pair[0], pair[1]));
    }
    for &id in &[IMU, SERVO_IDS[0], SERVO_IDS[7], SERVO_IDS[14]] {
        for us in (500..=60_000).step_by(1_500) {
            faults.push(Fault::Late {
                id,
                by: Duration::from_micros(us),
            });
        }
    }
    for us in (500..=60_000).step_by(500) {
        faults.push(Fault::AllLate(Duration::from_micros(us)));
    }

    let mut wrong = Vec::new();
    // (lost reads, skipped slots), worst case, for faults on time and for late replies.
    let mut worst_on_time = (0, 0);
    let mut worst_late = (0, 0);
    let mut unrecovered = Vec::new();
    let mut bare_wrong_on_time = 0;
    let mut bare_wrong_late = 0;
    for fault in &faults {
        let late = matches!(fault, Fault::Late { .. } | Fault::AllLate(_));
        let bus = bus();
        let mut c = controller_on(bus.port());
        run_bare(&bus, &mut c, 1);
        bus.script(vec![fault.clone()]);
        if run_bare(&bus, &mut c, 7) {
            *(if late {
                &mut bare_wrong_late
            } else {
                &mut bare_wrong_on_time
            }) += 1;
        }

        let (bus, mut io) = rig();
        let mut sh = shadow();
        run(&bus, &mut io, &mut sh, 1);
        bus.script(vec![fault.clone()]);
        let r = run(&bus, &mut io, &mut sh, 7);
        if r.iter().any(|t| t.2) {
            wrong.push(fault.clone());
        }
        let lost = r.iter().filter(|t| !t.1).count();
        let skipped = (r[6].0 - r[0].0) as usize - 6;
        let worst = if late {
            &mut worst_late
        } else {
            &mut worst_on_time
        };
        *worst = (worst.0.max(lost), worst.1.max(skipped));
        if !r[5].1 || !r[6].1 {
            unrecovered.push(fault.clone());
        }
    }
    assert!(wrong.is_empty(), "accepted wrong data under: {wrong:?}");
    assert!(
        unrecovered.is_empty(),
        "still failing five ticks on: {unrecovered:?}"
    );
    // What one fault costs at worst, as (reads lost, slots skipped). On time — silence, junk,
    // a bad checksum, a cut or shortened reply, two swapped: the faulted read and the refused
    // one after it, and one skipped slot when the fault is a full timeout. A reply up to 60 ms
    // late keeps its device deaf for up to three ticks: four reads, two slots.
    assert_eq!(worst_on_time, (2, 1), "{} faults", faults.len());
    assert_eq!(worst_late, (4, 2));
    // Bare `rustypot`: never on time; late, 54 of the 280 — the whole set 40–60 ms late, and
    // the last servo alone 41–59 ms late. Every one of them is the read right after a failed one.
    assert_eq!(bare_wrong_on_time, 0);
    assert_eq!(bare_wrong_late, 54);
}

/// [`run`] on the bare controller, with the tick's request in a fixed order: whether any read it
/// accepted held a value other than what the devices hold now.
fn run_bare(
    bus: &Bus,
    c: &mut rustypot::servo::feetech::sts3215::Sts3215Controller,
    ticks: u32,
) -> bool {
    let ids: Vec<u8> = std::iter::once(IMU).chain(SERVO_IDS).collect();
    let mut wrong = false;
    for _ in 0..ticks {
        let slot = next_slot(bus);
        stamp(bus, slot as u32);
        if let Ok(blocks) = c.sync_read_raw_data(&ids, FEEDBACK_ADDR, FEEDBACK_LEN) {
            for (block, &id) in blocks.iter().zip(&ids) {
                let now = bus.device(id, |d| {
                    d.regs[FEEDBACK_ADDR as usize..][..FT6_BLOCK_LEN].to_vec()
                });
                wrong |= *block != now;
            }
        }
        let goals = vec![vec![0u8, 8]; NUM_JOINTS];
        let _ = c.sync_write_raw_data(&SERVO_IDS, GOAL_POSITION_ADDR, &goals);
    }
    wrong
}

/// A whole set of replies that arrives after its read gave up — every device late by more than
/// the timeout, as when the IMU node stalls and the servos wait their turn behind it — lands on
/// the next request. At 40 ms late it arrives just as the next tick's request goes out: the
/// request is lost in the collision, and what the host receives is sixteen well-formed replies,
/// right ids, right lengths, right checksums, holding the values of two slots ago.
///
/// The same with the last servo alone, 41 ms late: every other block in the next read is fresh,
/// and its old one arrives in its own turn at the end, where nobody else is talking.
///
/// `rustypot` on its own accepts both: shown on the bare controller. `FeetechIo::read` refuses
/// the read that follows a failed one, which is the only read either can land in, so each costs a
/// tick instead of feeding the loop old values as new.
#[test]
fn stale_replies_are_accepted_by_rustypot_and_refused_by_the_read() {
    stale_case(Fault::AllLate(Duration::from_millis(40)), IMU);
    stale_case(
        Fault::Late {
            id: SERVO_IDS[14],
            by: Duration::from_millis(41),
        },
        SERVO_IDS[14],
    );
}

fn stale_case(fault: Fault, check: u8) {
    let stale_set = |bus: &Bus| {
        next_slot(bus);
        stamp(bus, 1);
        bus.script(vec![fault.clone()]);
    };
    let ids: Vec<u8> = std::iter::once(IMU).chain(SERVO_IDS).collect();

    // Bare rustypot, the same request every tick.
    let bus = bus();
    let mut c = controller_on(bus.port());
    stale_set(&bus);
    assert!(
        c.sync_read_raw_data(&ids, FEEDBACK_ADDR, FEEDBACK_LEN)
            .is_err(),
        "timed out"
    );
    let slot = next_slot(&bus);
    stamp(&bus, slot as u32);
    let accepted = c
        .sync_read_raw_data(&ids, FEEDBACK_ADDR, FEEDBACK_LEN)
        .expect("rustypot accepts the stale set");
    let slot_of = ids.iter().position(|&i| i == check).unwrap();
    let now = bus.device(check, |d| d.regs[FEEDBACK_ADDR as usize..][..2].to_vec());
    assert_ne!(accepted[slot_of][..2], now[..], "it is the old value");

    // The backend's read, alternating.
    let (bus, mut io) = rig();
    let mut sh = shadow();
    run(&bus, &mut io, &mut sh, 1);
    stale_set(&bus);
    assert!(io.read().is_err());
    let r = run(&bus, &mut io, &mut sh, 3);
    assert!(r.iter().all(|t| !t.2), "old data accepted: {r:?}");
    assert!(!r[0].1, "the stale set is refused");
    assert!(r[1].1 && r[2].1, "and the read recovers");
}

/// The SDK's own reader would not have saved us from that: `SCS::syncReadPacketRx` flushes, sends,
/// collects whatever arrives within the timeout, and scans it for `FF FF id` with a matching length
/// and checksum, per id, in any order. That tolerates junk, gaps and reordering — and accepts the
/// stale set just the same, because every frame in it is valid. Reproduced here byte for byte on
/// the emulated port, so the reason the backend does not switch to a tolerant reader for this is a
/// test rather than a claim.
#[test]
fn an_sdk_style_scan_also_accepts_stale_replies() {
    use std::io::{Read, Write};
    let ids: Vec<u8> = std::iter::once(IMU).chain(SERVO_IDS).collect();
    let request = {
        // `syncReadPacketTx`: FF FF FE len 82 addr n ids.. ~sum
        let mut p = vec![
            0xFF,
            0xFF,
            0xFE,
            ids.len() as u8 + 4,
            0x82,
            FEEDBACK_ADDR,
            FEEDBACK_LEN,
        ];
        p.extend_from_slice(&ids);
        let sum = p[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        p.push(!sum);
        p
    };
    let collect = |port: &mut Box<dyn serialport::SerialPort>| {
        let mut buf = Vec::new();
        let mut chunk = [0u8; 512];
        while let Ok(n) = port.read(&mut chunk) {
            buf.extend_from_slice(&chunk[..n]);
        }
        buf
    };
    // `syncReadPacketRx` for one id, from the start of the buffer each time.
    let scan = |buf: &[u8], id: u8| -> Option<Vec<u8>> {
        let n = FEEDBACK_LEN as usize;
        (2..buf.len()).find_map(|i| {
            let ok = buf[i - 2] == 0xFF && buf[i - 1] == 0xFF && buf[i] == id;
            let frame = buf.get(i..i + n + 4).filter(|_| ok)?;
            let sum = frame[..n + 3].iter().fold(0u8, |a, &b| a.wrapping_add(b));
            (frame[1] as usize == n + 2 && !sum == frame[n + 3]).then(|| frame[3..3 + n].to_vec())
        })
    };

    let bus = bus();
    let mut port = bus.port();
    next_slot(&bus);
    stamp(&bus, 1);
    bus.script(vec![Fault::AllLate(Duration::from_millis(40))]);
    port.clear(serialport::ClearBuffer::Input).unwrap();
    port.write_all(&request).unwrap();
    assert!(collect(&mut port).is_empty(), "nothing within the timeout");

    let slot = next_slot(&bus);
    stamp(&bus, slot as u32);
    port.clear(serialport::ClearBuffer::Input).unwrap(); // `rFlushSCS`
    port.write_all(&request).unwrap();
    let buf = collect(&mut port);
    let blocks: Vec<Vec<u8>> = ids
        .iter()
        .map(|&id| scan(&buf, id).expect("found"))
        .collect();
    let joint0_now = bus.device(SERVO_IDS[0], |d| d.word(POS));
    assert_ne!(
        u16::from_le_bytes([blocks[1][0], blocks[1][1]]),
        joint0_now,
        "old value"
    );
}

/// With the host's own bytes echoed back — the case the board is assumed not to have — `rustypot`
/// takes the echo for the reply. A ping's echo is a valid empty reply from that id, so a bus with
/// nothing on it pings as complete; a 1-byte read's echo is a valid 2-byte reply carrying
/// `[addr, 1]`. The register check now refuses that by length instead of believing it, and the
/// tick's sync read fails on the echo's broadcast id every time. So an echoing board fails at
/// startup with a message that names the echo, rather than running on made-up registers.
#[test]
fn an_echoing_bus_fails_at_startup_and_says_why() {
    let bus = Bus::new();
    bus.set_echo(true);
    let mut io = FeetechIo::with_port(bus.port(), config());
    // Nobody on the bus at all, and every ping "answers".
    assert_eq!(io.silent_joints().unwrap(), Vec::<usize>::new());
    let e = io.check_registers().unwrap_err().to_string();
    assert!(e.contains("receiving its own transmission"), "{e}");

    let bus = bus_with_echo();
    let mut io = FeetechIo::with_port(bus.port(), config());
    assert!(io.check_registers().is_err());
    // The identity read's echo is two bytes, which is not the identity.
    assert_ne!(io.imu_identity().unwrap_or_default(), FT6_IDENTITY);
    for _ in 0..3 {
        next_slot(&bus);
        assert!(
            io.read().is_err(),
            "a sync read on an echoing bus must fail"
        );
    }
}

fn bus_with_echo() -> Bus {
    let bus = bus();
    bus.set_echo(true);
    bus
}

// ---------------------------------------------------------------------------------------------
// Reboot and the hardware error byte

/// `reboot` sends nothing and says so. Through the safety layer as `robot.rebootMotors` drives
/// it — torque off first, then the reboot — the robot ends limp, the gain cache is kept (the
/// gains really are unchanged), and no instruction FeeTech does not define (0x08, rustypot's
/// REBOOT) or that the SDK leaves unexplained (0x06 recovery, 0x0A reset) reaches the bus.
#[test]
fn a_reboot_request_leaves_the_robot_limp_and_sends_nothing_unknown() {
    let (bus, io) = rig();
    let mut safety = Safety::new(io, SafetyConfig::default());
    safety.set_torque(true).unwrap();
    safety
        .apply([0.0; NUM_JOINTS], [0.0; NUM_JOINTS], 200)
        .unwrap();
    assert_eq!(safety.gain(), Some(200));
    bus.clear_log();

    // `robotd`'s handling of `robot.rebootMotors`, in order.
    safety.set_torque(false).unwrap();
    let e = safety.reboot_motors(&JOINT_IDS).unwrap_err();
    assert!(e.to_string().contains("not rebooted"), "{e}");

    assert!(
        SERVO_IDS
            .iter()
            .all(|&id| bus.device(id, |d| d.regs[TORQUE]) == 0),
        "not limp"
    );
    assert_eq!(safety.gain(), Some(200));
    let sent: Vec<u8> = bus.instructions().iter().map(|i| i.inst).collect();
    assert!(
        sent.iter().all(|&i| matches!(i, 0x02 | 0x03)),
        "{sent:02x?}"
    );
    assert_eq!(
        sent.len(),
        2 * NUM_JOINTS,
        "only the torque-off writes and their read-backs"
    );
}

/// The alarm byte is not offered as the trait's hardware error byte, whatever it holds: the vet
/// book would count its bits under the XL330's names. Its changes are journalled instead, once
/// per change.
#[test]
fn the_status_byte_is_not_reported_as_hardware_errors() {
    let (bus, mut io) = rig();
    bus.device(SERVO_IDS[1], |d| {
        d.regs[STATUS] = 0x24;
        d.reply_status = 0x20;
    });
    io.read().unwrap();
    assert_eq!(io.hardware_errors().unwrap(), None);
    assert_eq!(io.status.unwrap()[1], (0x24, 0x20), "the read did see it");
}

/// Which status changes reach the journal: a change, either way, once; and on the first read
/// only what is not clear. Every tick would flood it; never would hide a servo's fault.
#[test]
fn status_changes_are_reported_once_each() {
    let clear = [(0u8, 0u8); NUM_JOINTS];
    assert!(status_changes(None, &clear).is_empty());
    let mut tripped = clear;
    tripped[4] = (0x20, 0);
    assert_eq!(status_changes(None, &tripped), vec![4]);
    assert_eq!(status_changes(Some(&clear), &tripped), vec![4]);
    assert!(status_changes(Some(&tripped), &tripped).is_empty());
    assert_eq!(status_changes(Some(&tripped), &clear), vec![4]);
    assert_eq!(set_bits(0x24), vec![2, 5]);
}

/// Sanity for the emulator's clock, which the costs above are read from: a 16-device read of 15
/// bytes is the request plus sixteen 21-byte replies on the wire, nothing more.
#[test]
fn a_clean_read_takes_its_wire_time() {
    let (bus, mut io) = rig();
    let start = bus.now();
    io.read().unwrap();
    let request = 4 + 1 + 2 + 16 + 1; // FF FF id len, inst, addr+len, ids, crc
    let replies = 16 * (6 + FT6_BLOCK_LEN);
    assert_eq!(bus.now() - start, BYTE_TIME * (request + replies) as u32);
}

/// A read order that is nothing like the joint order: right leg before left, the IMU node in the
/// middle, the head last and backwards.
fn shuffled_order() -> Vec<u8> {
    vec![
        40, 41, 42, 43, 33, 20, 21, 22, IMU, 23, 24, 32, 31, 30, 26, 25,
    ]
}

fn sync_reads(bus: &Bus) -> Vec<Vec<u8>> {
    bus.instructions()
        .into_iter()
        .filter(|i| i.inst == 0x82)
        .map(|i| i.params)
        .collect()
}

/// `bus.feetech_read_order` changes the order on the wire and nothing else. The mistake this is
/// here to catch is the obvious one: asking in the new order and still decoding the replies by
/// position, which would hand each joint another joint's angle — with its own zero and direction
/// applied, so nothing would look out of range.
#[test]
fn a_set_read_order_is_the_wire_order_and_every_reading_stays_with_its_joint() {
    let bus = bus();
    let order = shuffled_order();
    let mut io = FeetechIo::with_port(
        bus.port(),
        FeetechConfig {
            read_order: order.clone(),
            ..config()
        },
    );
    startup(&mut io);
    let mut shadow = shadow();
    for tick in 1..=5 {
        stamp(&bus, tick);
        for (joint, &id) in SERVO_IDS.iter().enumerate() {
            bus.device(id, |d| d.regs[TEMP] = 20 + joint as u8);
        }
        bus.clear_log();
        let s = io.read().unwrap();
        assert!(is_current(&bus, &s, &mut shadow), "tick {tick}");
        let reads = sync_reads(&bus);
        assert_eq!(reads.len(), 1);
        assert_eq!(reads[0][..2], [FEEDBACK_ADDR, FEEDBACK_LEN]);
        assert_eq!(reads[0][2..], order[..]);
    }
    // The slow sensors are per joint too.
    let slow = io.slow_sensors().unwrap();
    for joint in 0..NUM_JOINTS {
        assert_eq!(slow.temps_c[joint], f64::from(20 + joint as u8), "{joint}");
    }

    // The servo-only read keeps the same relative order, without the IMU node.
    bus.clear_log();
    assert_eq!(io.present_positions().unwrap(), expected_positions(&bus));
    let servos_only: Vec<u8> = order.iter().copied().filter(|&id| id != IMU).collect();
    assert_eq!(sync_reads(&bus)[0][2..], servos_only[..]);
}

/// A servo's alarm byte is journalled against the joint it belongs to under a set read order.
#[test]
fn a_set_read_order_keeps_each_status_byte_with_its_joint() {
    let bus = bus();
    let mut io = FeetechIo::with_port(
        bus.port(),
        FeetechConfig {
            read_order: shuffled_order(),
            ..config()
        },
    );
    startup(&mut io);
    bus.device(SERVO_IDS[3], |d| d.regs[STATUS] = 0x20);
    io.read().unwrap();
    let status = io.status.expect("a read was committed");
    for joint in 0..NUM_JOINTS {
        assert_eq!(
            status[joint].0,
            if joint == 3 { 0x20 } else { 0 },
            "{joint}"
        );
    }
}

/// The default is unchanged — the IMU node, then joint order — and a list that is not exactly
/// the robot's sixteen devices is refused with the ID that is wrong.
#[test]
fn a_read_order_must_name_every_device_once() {
    let mut default = vec![IMU];
    default.extend_from_slice(&SERVO_IDS);
    assert_eq!(read_order(&config()).unwrap(), default);

    let with = |order: Vec<u8>| {
        read_order(&FeetechConfig {
            read_order: order,
            ..config()
        })
    };
    assert_eq!(with(shuffled_order()).unwrap(), shuffled_order());

    let mut missing = shuffled_order();
    missing.pop();
    assert!(with(missing).unwrap_err().contains("id 25 is missing"));

    let mut twice = shuffled_order();
    twice[15] = 26;
    assert!(with(twice).unwrap_err().contains("id 26 is listed twice"));

    let mut stranger = shuffled_order();
    stranger[0] = 99;
    assert!(with(stranger).unwrap_err().contains("id 99"));
}

/// A target outside a joint's travel goes out as the edge of it — on a reversed joint too, where
/// the edge is on the other side in counts — and its neighbours are untouched. The layer above
/// only knows the actuator's half turn; this is the only place a knee is stopped at a knee's limit.
#[test]
fn a_target_past_a_joints_limit_is_sent_as_the_limit() {
    let bus = bus();
    let mut cfg = config();
    for joint in [3, 4] {
        cfg.joints[joint].min = -0.5;
        cfg.joints[joint].max = 1.0;
    }
    assert_eq!(cfg.joints[3].direction, Direction::Same);
    assert_eq!(cfg.joints[4].direction, Direction::Reversed);
    let mut io = FeetechIo::with_port(bus.port(), cfg.clone());
    io.set_torque(true).unwrap();

    let sent = |io: &mut FeetechIo, joint: usize, target: f64| {
        let mut targets = [0.1; NUM_JOINTS];
        targets[joint] = target;
        io.write(&JointTargets::new(targets)).unwrap();
        let goal = |j: usize| bus.device(SERVO_IDS[j], |d| from_sign_magnitude(d.word(GOAL)));
        // Everyone else got exactly what was asked.
        for other in (0..NUM_JOINTS).filter(|&o| o != joint) {
            assert_eq!(goal(other), cfg.joints[other].counts(0.1), "joint {other}");
        }
        goal(joint)
    };
    for joint in [3, 4] {
        let j = &cfg.joints[joint];
        assert_eq!(
            sent(&mut io, joint, 2.0),
            j.counts(1.0),
            "joint {joint} past max"
        );
        assert_eq!(
            sent(&mut io, joint, -2.0),
            j.counts(-0.5),
            "joint {joint} past min"
        );
        assert_eq!(
            sent(&mut io, joint, 0.7),
            j.counts(0.7),
            "joint {joint} inside"
        );
    }
}

const TORQUE_LIMIT: usize = TORQUE_LIMIT_ADDR as usize;
const GOAL_TORQUE: usize = GOAL_TORQUE_ADDR as usize;
const GOAL_SPEED: usize = GOAL_SPEED_ADDR as usize;

/// Servos that powered up capped: a torque limit of 600 and a goal torque of 300 left in SRAM.
fn capped_bus() -> Bus {
    let bus = bus();
    for &id in &SERVO_IDS {
        bus.device(id, |d| {
            d.set_word(EEPROM_MAX_TORQUE_ADDR as usize, 600);
            d.eeprom = d.regs;
            d.set_word(TORQUE_LIMIT, 600);
            d.set_word(GOAL_TORQUE, 300);
            d.set_word(GOAL_SPEED, 40);
        });
    }
    bus
}

/// Startup reports what each servo was running with and writes nothing; and with neither
/// setting on, torque and targets leave the torque limit, goal torque and goal speed exactly as
/// found — the behaviour every earlier build had.
#[test]
fn the_registers_found_at_startup_are_reported_and_left_alone_by_default() {
    let bus = capped_bus();
    let mut io = FeetechIo::with_port(bus.port(), config());
    startup(&mut io);
    assert!(bus.writes().is_empty());
    let found = io.registers_found();
    assert_eq!(found.len(), NUM_JOINTS);
    for (joint, f) in found.iter().enumerate() {
        assert_eq!((f.id, f.joint), (SERVO_IDS[joint], JOINT_NAMES[joint]));
        assert_eq!((f.eeprom_max_torque, f.torque_limit), (600, 600));
        assert_eq!((f.goal_torque, f.goal_speed, f.acceleration), (300, 40, 0));
        assert_eq!((f.eeprom_p, f.eeprom_d), (FACTORY_P, FACTORY_D));
        assert_eq!(f.sram_gains, [FACTORY_P, 0, 0]);
    }

    io.set_torque(true).unwrap();
    io.write(&hold()).unwrap();
    for &id in &SERVO_IDS {
        bus.device(id, |d| {
            assert_eq!(
                (
                    d.word(TORQUE_LIMIT),
                    d.word(GOAL_TORQUE),
                    d.word(GOAL_SPEED)
                ),
                (600, 300, 40)
            )
        });
    }
}

/// `torque_limit` goes to SRAM 48 on every servo, read back, before the first servo gets
/// torque; `goal_clears_torque_speed` sends each target as six bytes from 42 with the last four
/// zero. The EEPROM's own maximum is not touched by either.
#[test]
fn a_configured_torque_limit_and_cleared_goal_block_reach_every_servo() {
    let bus = capped_bus();
    let cfg = FeetechConfig {
        torque_limit: Some(1000),
        goal_clears_torque_speed: true,
        ..config()
    };
    let mut io = FeetechIo::with_port(bus.port(), cfg.clone());
    startup(&mut io);
    io.set_torque(true).unwrap();
    let writes = bus.writes();
    let first_torque = writes
        .iter()
        .position(|w| w.addr == TORQUE_ENABLE_ADDR)
        .unwrap();
    assert_eq!(
        writes[..first_torque]
            .iter()
            .filter(|w| w.addr == TORQUE_LIMIT_ADDR && w.data == [0xE8, 0x03])
            .count(),
        NUM_JOINTS,
        "every torque limit before any torque"
    );

    bus.clear_log();
    io.write(&JointTargets::new([0.2; NUM_JOINTS])).unwrap();
    let sent: Vec<_> = bus.writes();
    assert_eq!(sent.len(), NUM_JOINTS);
    for (joint, &id) in SERVO_IDS.iter().enumerate() {
        let w = sent.iter().find(|w| w.id == id).unwrap();
        assert_eq!(
            (w.addr, w.data.len()),
            (GOAL_POSITION_ADDR, 6),
            "servo {id}"
        );
        bus.device(id, |d| {
            assert_eq!(
                from_sign_magnitude(d.word(GOAL)),
                cfg.joints[joint].counts(0.2)
            );
            assert_eq!((d.word(GOAL_TORQUE), d.word(GOAL_SPEED)), (0, 0));
            assert_eq!(d.word(TORQUE_LIMIT), 1000);
            assert_eq!(
                d.eeprom[EEPROM_MAX_TORQUE_ADDR as usize],
                600u16.to_le_bytes()[0]
            );
        });
    }
    assert!(bus.writes().iter().all(|w| w.addr >= 40));
}

/// A servo that will not take the torque limit keeps the whole robot limp and is named, as one
/// that will not take the gain does.
#[test]
fn a_servo_that_does_not_take_the_torque_limit_keeps_every_servo_limp() {
    let bus = capped_bus();
    let id = SERVO_IDS[12];
    bus.device(id, |d| d.stuck = vec![TORQUE_LIMIT, TORQUE_LIMIT + 1]);
    let mut io = FeetechIo::with_port(
        bus.port(),
        FeetechConfig {
            torque_limit: Some(1000),
            ..config()
        },
    );
    let e = io.set_torque(true).unwrap_err().to_string();
    assert!(e.contains(&format!("servo id {id}:")), "{e}");
    assert!(e.contains("torque limit reads back 600, not 1000"), "{e}");
    assert!(!io.armed());
    for &other in &SERVO_IDS {
        assert_eq!(bus.device(other, |d| d.regs[TORQUE]), 0, "servo {other}");
    }
}
