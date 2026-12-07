//! The FeeTech HD-1910 bus: the same robot as [`crate::bus`], on FeeTech servos.
//!
//! Chosen by `bus.servo = "feetech"` in `robotd.toml`; the Dynamixel backend stays the default.
//! The shape is [`crate::bus`]'s on purpose: one combined `sync_read` per tick covering the IMU
//! node and all 15 servos, IMU first, and one `sync_write` of goal positions. What differs is
//! underneath:
//!
//! - **Protocol 1**, through `rustypot`'s FeeTech controller, and only through its raw
//!   `read`/`write`/`sync_read`/`sync_write`/`ping`. The register addresses are ours, from
//!   FeeTech's own SDK (`HLSCL.h`), not `rustypot`'s STS3215 table: a different model, and a
//!   table that agrees on most addresses is how the one that does not goes unnoticed.
//! - **Sign and magnitude**, not two's complement, for position, speed and current: bit 15 is
//!   the sign (`HLSCL::ReadPos`, `ReadSpeed`, `ReadCurrent`, and `WritePosEx` on the way out).
//! - **Zero and direction on the host.** Nothing writes a servo's offset register. Each joint
//!   has a zero (in counts) and a direction from a per-robot calibration file, so swapping a
//!   servo is one number re-measured rather than an EEPROM write.
//! - **Voltage and temperature come free.** They sit inside the 15-byte block the tick already
//!   reads, so [`RobotIo::slow_sensors`] answers from the last tick instead of a transaction.
//! - **The IMU node speaks the ft6 layout**: [`Ft6Block`] — the v2 board's twelve bytes, then a
//!   sequence number, a status byte and a zero trailer that lets a corrupt block be told apart.
//!
//! Every number marked **UNVERIFIED** below is a best value that no HD-1910 has confirmed yet.
//! Each says what has to be measured; until then, believe the code's structure and not its units.

use std::f64::consts::PI;
use std::time::Duration;

use rustypot::servo::feetech::sts3215::Sts3215Controller;

use crate::imu::{IMU_BLOCK_LEN, ImuData, SflpDecoder};
use crate::io::{Census, ImuStale, IoError, JointTargets, Result, RobotIo, Sensors, SlowSensors};
use crate::model::{JOINT_IDS, JOINT_NAMES, NUM_JOINTS};

pub mod bench;
#[cfg(test)]
mod bus_tests;
pub mod emulator;
pub mod measure;

/// `HLSCL_BAUD_RATE`: the bus speed, as one of `INST.h`'s codes. Asserted at startup, never
/// written — a servo told a new speed is a servo this port can no longer reach.
const BAUD_RATE_ADDR: u8 = 6;

/// `HLSCL_TORQUE_ENABLE`, one byte, 0 or 1.
pub const TORQUE_ENABLE_ADDR: u8 = 40;

/// `HLSCL_GOAL_POSITION_L`: two bytes, sign and magnitude.
///
/// The SDK never writes this on its own: `WritePosEx` and `SyncWritePosEx` write seven bytes from
/// 41 — acceleration, position, goal torque, goal speed — with torque and speed defaulting to 0.
/// By default this writes the position alone, which moves an HD-1910 (seen on the robot) with
/// 44–47 left at whatever they hold; `goal_clears_torque_speed` widens the write to 42–47 with
/// those four bytes zero. 41, the acceleration, is not written either way.
pub const GOAL_POSITION_ADDR: u8 = 42;

/// `HLSCL_ACC` and `HLSCL_GOAL_SPEED_L`: read once at startup and reported, never written — see
/// [`FeetechIo::check_registers`].
const ACCELERATION_ADDR: u8 = 41;
const GOAL_SPEED_ADDR: u8 = 46;
/// `HLSCL_GOAL_TORQUE_L`: the word between the goal position and the goal speed. The SDK's
/// `WritePosEx` sends it with every position, as the move's torque (its example: "T=500*6.5=
/// 3250mA"); this backend never did, so it holds whatever the servo powered up with. Read at
/// startup and reported; zeroed with every target when `goal_clears_torque_speed` is set.
const GOAL_TORQUE_ADDR: u8 = 44;
/// `HLSCL_TORQUE_LIMIT_L`: SRAM, loaded at power-up from the EEPROM's maximum torque. Read at
/// startup and reported; written when `torque_limit` is set, never otherwise.
const TORQUE_LIMIT_ADDR: u8 = 48;
/// Maximum torque in EEPROM — `max_torque_limit` in `rustypot`'s STS3215 table, not in
/// `HLSCL.h`. **UNVERIFIED** on an HD-1910. Read and reported, never written.
const EEPROM_MAX_TORQUE_ADDR: u8 = 16;
/// The largest value the torque limit takes: per mille.
pub const TORQUE_LIMIT_MAX: u16 = 1000;

/// `HLSCL_PRESENT_POSITION_L` through `HLSCL_PRESENT_CURRENT_H`: fifteen bytes, 56–70, read
/// every tick. The same length as `HLSCL::FeedBack`'s buffer, which is the SDK's own "everything
/// a servo reports" read.
pub const FEEDBACK_ADDR: u8 = 56;
pub const FEEDBACK_LEN: u8 = 15;

/// Offsets into that block — the `HLSCL_*` address minus 56.
pub const POSITION_AT: usize = 0;
const SPEED_AT: usize = 2;
// 4..6 is present load, which nothing here wants.
const VOLTAGE_AT: usize = 6;
const TEMPERATURE_AT: usize = 7;
/// Address 65: taken to be the servo's alarm byte. **UNVERIFIED**: `HLSCL.h` names nothing
/// between 63 and 66; 65 is `status` in `rustypot`'s STS3215 table, a different model, and no
/// allowed document says what its bits mean. Confirm on an HD-1910 by provoking a fault (overheat
/// or a stalled load) and watching which byte of the block moves.
///
/// Deliberately **not** handed to [`RobotIo::hardware_errors`]: the vet book counts that byte's
/// bits under the XL330's Hardware Error Status names (overheat, encoder, shock, overload), and
/// a count labelled "overload" that means "bit 5 of a byte nobody has decoded" is worse than no
/// count. [`FeetechIo::read`] journals each change of it instead, by bit number.
const STATUS_AT: usize = 9;
const CURRENT_AT: usize = 13;

/// The running P and D gains, in SRAM. **Measured on this robot's fifteen HD-1910s, not from a
/// FeeTech document**: `HLSCL.h` does not list them. 50, 51 and 52 read 32, 0 and 0 on servos
/// whose EEPROM 21 and 22 (`p_coefficient` and `d_coefficient` in `rustypot`'s STS3215 table)
/// read 32 and 40 — so 51 is not simply a copy of 22, and which of 51 and 52 is D and which is I
/// rests on the bench report this was written from, not on a register table. If limp-fall does
/// not soften a servo, or a servo oscillates at D = 0, this is the first thing to check.
///
/// Written only here, never to the EEPROM: a robot that has run this daemon powers up with the
/// gains it shipped with. 52 is never written.
const P_GAIN_ADDR: u8 = 50;
const D_GAIN_ADDR: u8 = 51;
/// The same two in EEPROM, per the STS3215 table. Read at startup and journalled, never written.
const EEPROM_P_GAIN_ADDR: u8 = 21;
const EEPROM_D_GAIN_ADDR: u8 = 22;

/// The IMU node's identity, registers 0–4: what an ft6-layout board answers.
const IMU_IDENTITY_ADDR: u8 = 0;
pub const FT6_IDENTITY: [u8; 5] = [0x06, 0x00, 0x00, 0x00, 0xF2];

/// The bus speed, and its `INST.h` code (`_1M`). **UNVERIFIED** that the HD-1910s and the IMU
/// node are set to 1 Mbps; the startup check refuses a servo whose register says otherwise.
pub const BAUD_RATE: u32 = 1_000_000;
const BAUD_CODE: u8 = 0;

/// Encoder counts per revolution. **UNVERIFIED** for the HD-1910: 4096 is the SDK family's
/// (`rustypot`'s STS3215 conversions use it). Measure by commanding a servo a known number of
/// counts and checking the horn turned the matching fraction of a turn.
pub const COUNTS_PER_REV: f64 = 4096.0;
const RAD_PER_COUNT: f64 = 2.0 * PI / COUNTS_PER_REV;

/// Encoder counts per second in one unit of present speed, unless `bus.feetech_speed_unit` says
/// otherwise. The SDK's HLS examples give the speed unit as 0.732 rpm (`WriteSpe`: "V=60*0.732"),
/// which at 4096 counts a turn is 49.97 counts per second. **UNVERIFIED** that present speed uses
/// the unit goal speed does: with torque off, turn a joint by hand and compare the reading with
/// the position's rate of change. This is fourteen of the policy's sixty-one inputs.
pub const DEFAULT_SPEED_UNIT: f64 = 50.0;

/// Present current, mA per count. **UNVERIFIED**: no allowed document gives the HD-1910's unit.
/// 6.5 is a guess to make the number plausible, not a measurement — compare against a bench
/// supply's ammeter with one servo holding a load.
pub const MA_PER_CURRENT_COUNT: f64 = 6.5;

/// Present voltage, volts per count. **UNVERIFIED**; compare against a meter on the servo's
/// supply. This one matters more than it looks: the loop's battery percentage, its empty-pack
/// shutdown and voltage adaptation all read it.
pub const VOLTS_PER_COUNT: f64 = 0.1;

/// How often a target that stays outside a joint's travel is journalled again, in ticks: once a
/// second at 50 Hz, as the safety layer's own limits are.
const LIMIT_LOG_EVERY: u64 = 50;

/// `HLSCL_MIN_ANGLE_LIMIT_L`: the servo's own travel limits, two words in EEPROM. Read at startup
/// and journalled; never written, like the rest of the EEPROM.
const ANGLE_LIMITS_ADDR: u8 = 9;

/// Same bound as [`crate::bus`]: a missing device costs a bounded hiccup, not the serial
/// driver's default.
pub const READ_TIMEOUT: Duration = Duration::from_millis(30);

/// Run of stale IMU reads at which the journal speaks — the same half second as `bus.rs`'s
/// `STALE_RUN_WARN`, which is private to that module; kept in step by hand.
const STALE_RUN_WARN: u64 = 25;

/// How many reads in a row must carry the same quaternion sequence number before they count
/// as stale. Not 2: the board and the loop keep their own clocks, and one tick landing between
/// two quaternions is ordinary. Three is 40 ms at 50 Hz without a new quaternion, past the
/// board's own 30 ms "data too old" flag.
const SEQ_STALE_READS: u32 = 3;

/// Which way a joint turns relative to its servo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Counts increase as the joint angle does.
    Same,
    /// Counts decrease as the joint angle increases: the servo is mounted the other way round.
    Reversed,
}

impl Direction {
    fn sign(self) -> f64 {
        match self {
            Direction::Same => 1.0,
            Direction::Reversed => -1.0,
        }
    }
}

/// One joint's servo and where its zero is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointCalibration {
    /// Bus ID of the servo driving this joint.
    pub id: u8,
    /// Present position, in counts, when the joint is at 0 rad in the model's frame.
    pub zero: i32,
    pub direction: Direction,
    /// The joint's travel, radians. [`RobotIo::write`] sends nothing outside it.
    pub min: f64,
    pub max: f64,
}

impl JointCalibration {
    /// Counts as reported by the servo → joint angle in radians.
    pub fn radians(&self, counts: i32) -> f64 {
        self.direction.sign() * f64::from(counts.saturating_sub(self.zero)) * RAD_PER_COUNT
    }

    /// Joint angle in radians → the counts to command, rounded to the nearest. Saturates rather
    /// than wrapping: an angle nobody can reach must not come out as one on the other side.
    pub fn counts(&self, radians: f64) -> i32 {
        let offset = (self.direction.sign() * radians / RAD_PER_COUNT).round() as i32;
        self.zero.saturating_add(offset)
    }
}

/// Everything the backend needs that is a property of this robot rather than of the servo.
#[derive(Debug, Clone, PartialEq)]
pub struct FeetechConfig {
    /// Indexed as [`JOINT_NAMES`].
    pub joints: [JointCalibration; NUM_JOINTS],
    pub imu_id: u8,
    /// The order the tick's sync read asks the devices in, as bus IDs, which is the order they
    /// answer in. Empty means the IMU node first, then the servos in [`JOINT_NAMES`] order.
    /// Otherwise it must name the IMU node and every servo exactly once — see [`read_order`].
    /// It changes nothing but the order on the wire: which block is which joint follows the IDs.
    pub read_order: Vec<u8>,
    /// Encoder counts per second in one unit of present speed — [`DEFAULT_SPEED_UNIT`].
    pub speed_unit: f64,
    /// Written to every servo's SRAM torque limit (48) when torque is asked for, and read back
    /// before any servo gets torque. `None` leaves the register as the servo loaded it.
    pub torque_limit: Option<u16>,
    /// Send each target as six bytes from 42 — the position, then goal torque and goal speed as
    /// zero — instead of the position alone. See [`GOAL_TORQUE_ADDR`].
    pub goal_clears_torque_speed: bool,
    /// Sensor→trunk rotation for [`SflpDecoder`], scalar-first.
    pub imu_mount: [f64; 4],
    /// P and D written to every servo: what the policy was trained against.
    pub kp: u8,
    pub kd: u8,
    /// P written while the robot is meant to yield.
    pub kp_limp: u8,
    /// The XL330-scale gain at or below which [`RobotIo::set_gain`] means "limp" —
    /// `safety.gain_limp`. See [`feetech_gain`].
    pub limp_gain: u16,
}

/// The IDs of the tick's sync read, in wire order: `config.read_order` when it is set, else the
/// IMU node then the servos in [`JOINT_NAMES`] order.
///
/// A set order that is not exactly the robot's sixteen devices is refused rather than patched
/// up: a list missing a servo would leave a joint unread, and one naming a stranger would make
/// every tick wait out a timeout for it.
pub fn read_order(config: &FeetechConfig) -> std::result::Result<Vec<u8>, String> {
    let mut all = Vec::with_capacity(NUM_JOINTS + 1);
    all.push(config.imu_id);
    all.extend(config.joints.iter().map(|j| j.id));
    if config.read_order.is_empty() {
        return Ok(all);
    }
    let order = &config.read_order;
    for (at, id) in order.iter().enumerate() {
        if !all.contains(id) {
            return Err(format!(
                "id {id} is neither the IMU node ({}) nor a servo of the calibration",
                config.imu_id
            ));
        }
        if order[..at].contains(id) {
            return Err(format!("id {id} is listed twice"));
        }
    }
    if let Some(missing) = all.iter().find(|id| !order.contains(id)) {
        return Err(format!(
            "id {missing} is missing: the list must name the IMU node and all {NUM_JOINTS} servos"
        ));
    }
    Ok(order.clone())
}

/// What one servo's registers held when the bus was opened, before this process wrote
/// anything — the answer to "what was it running with" when a robot is weaker than its model.
/// Words are the raw sixteen bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
pub struct FoundRegisters {
    pub id: u8,
    pub joint: &'static str,
    /// EEPROM 16: maximum torque.
    pub eeprom_max_torque: u16,
    /// EEPROM 21, 22.
    pub eeprom_p: u8,
    pub eeprom_d: u8,
    /// 40.
    pub torque_enable: u8,
    /// 41.
    pub acceleration: u8,
    /// 44, 46, 48.
    pub goal_torque: u16,
    pub goal_speed: u16,
    pub torque_limit: u16,
    /// 50, 51, 52.
    pub sram_gains: [u8; 3],
}

/// What the P gain register should hold when the loop asks for `requested`.
///
/// The loop speaks XL330 gains — 200 walking, 160 standing (`policy.standing_gain_ratio`) and
/// re-posing after a fall (`safety.limp_fall_pose_gain`), 50 limp — and the HD-1910's are a
/// different register on a different scale, trained at one value. Scaling would invent
/// stiffnesses the policy never saw, so there are exactly two answers: limp, or what training
/// used. Limp is anything at or below the configured limp gain; everything else is `kp`, so
/// standing does not run at the limp gain just because it is not the walking gain.
pub fn feetech_gain(requested: u16, limp_gain: u16, kp: u8, kp_limp: u8) -> u8 {
    if requested <= limp_gain { kp_limp } else { kp }
}

/// Sign and magnitude → signed: bit 15 is the sign, bits 0–14 the size (`HLSCL::ReadPos`).
///
/// Read as two's complement, `0x8001` would be −32767 rather than −1: a joint one count below
/// its zero would report itself most of eight turns away.
pub fn from_sign_magnitude(raw: u16) -> i32 {
    let magnitude = i32::from(raw & 0x7FFF);
    if raw & 0x8000 != 0 {
        -magnitude
    } else {
        magnitude
    }
}

/// Signed → sign and magnitude, saturating at the largest magnitude 15 bits hold
/// (`HLSCL::WritePosEx`).
pub fn to_sign_magnitude(value: i32) -> u16 {
    let magnitude = value.unsigned_abs().min(0x7FFF) as u16;
    if value < 0 {
        magnitude | 0x8000
    } else {
        magnitude
    }
}

/// One servo's 15-byte block, in the loop's units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoSample {
    /// Joint angle, rad, zero and direction applied.
    pub position: f64,
    /// Joint velocity, rad/s, direction applied.
    pub velocity: f64,
    /// Present current magnitude, mA — the sign dropped, as [`Sensors::currents_ma`] wants.
    pub current_ma: f64,
    pub volts: f64,
    pub temp_c: f64,
    /// The alarm byte at 65 — see `STATUS_AT`.
    pub status: u8,
}

/// Decode a servo's block from address 56. Fails on any other length rather than reading what
/// is there: a short block decoded anyway puts one joint's current into another's position.
///
/// `speed_unit` is [`FeetechConfig::speed_unit`].
pub fn decode_servo_block(
    block: &[u8],
    joint: &JointCalibration,
    speed_unit: f64,
) -> Result<ServoSample> {
    if block.len() != FEEDBACK_LEN as usize {
        return Err(IoError::ShortRead {
            what: "servo block",
            expected: FEEDBACK_LEN as usize,
            got: block.len(),
        });
    }
    let word = |at: usize| from_sign_magnitude(u16::from_le_bytes([block[at], block[at + 1]]));
    Ok(ServoSample {
        position: joint.radians(word(POSITION_AT)),
        velocity: joint.direction.sign() * f64::from(word(SPEED_AT)) * speed_unit * RAD_PER_COUNT,
        current_ma: f64::from(word(CURRENT_AT)).abs() * MA_PER_CURRENT_COUNT,
        volts: f64::from(block[VOLTAGE_AT]) * VOLTS_PER_COUNT,
        temp_c: f64::from(block[TEMPERATURE_AT]),
        status: block[STATUS_AT],
    })
}

/// The goal-position bytes for one joint.
pub fn goal_bytes(radians: f64, joint: &JointCalibration) -> [u8; 2] {
    to_sign_magnitude(joint.counts(radians)).to_le_bytes()
}

/// The ft6 IMU block's length: the same fifteen bytes a servo answers at address 56.
pub const FT6_BLOCK_LEN: usize = 15;

/// Status byte, low three bits: not ready (0), data older than 30 ms (1), sensor error (2).
/// Any of them means this block's orientation is not a measurement.
const FT6_UNUSABLE: u8 = 0b0000_0111;
/// Bit 3: the board thinks the host reads it too slowly. Logged, never acted on.
const FT6_HOST_SLOW: u8 = 0b0000_1000;
/// The high four bits are reserved and always clear on a good block.
const FT6_RESERVED: u8 = 0b1111_0000;

/// The IMU node's block, checked.
///
/// | offset | contents |
/// |---|---|
/// | 0..6   | gyro x/y/z, `i16` LE — [`SflpDecoder`]'s layout |
/// | 6..12  | quaternion x/y/z, half precision — [`SflpDecoder`]'s layout |
/// | 12     | quaternion sequence number, +1 per new quaternion |
/// | 13     | status: see `FT6_UNUSABLE`, `FT6_HOST_SLOW`, `FT6_RESERVED` |
/// | 14     | always 0 |
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ft6Block {
    /// The first twelve bytes, for [`SflpDecoder::decode`] unchanged.
    pub sflp: [u8; IMU_BLOCK_LEN],
    pub seq: u8,
    pub status: u8,
}

/// Why an IMU block was refused outright.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum Ft6Fault {
    #[error("ft6 block is {0} bytes, expected {FT6_BLOCK_LEN}")]
    Length(usize),
    #[error("ft6 block trailer is {0:#04x}, expected 0 — corrupt block")]
    Trailer(u8),
    #[error("ft6 status {0:#04x} has reserved bits set — corrupt block")]
    Reserved(u8),
}

impl Ft6Block {
    /// Check a block's frame. Refuses anything a real board would not send, so a corrupt one
    /// fails the read rather than being decoded into a plausible orientation.
    pub fn parse(block: &[u8]) -> std::result::Result<Self, Ft6Fault> {
        if block.len() != FT6_BLOCK_LEN {
            return Err(Ft6Fault::Length(block.len()));
        }
        if block[14] != 0 {
            return Err(Ft6Fault::Trailer(block[14]));
        }
        let status = block[13];
        if status & FT6_RESERVED != 0 {
            return Err(Ft6Fault::Reserved(status));
        }
        let mut sflp = [0u8; IMU_BLOCK_LEN];
        sflp.copy_from_slice(&block[..IMU_BLOCK_LEN]);
        Ok(Self {
            sflp,
            seq: block[12],
            status,
        })
    }

    /// Whether the orientation in this block is a measurement.
    pub fn usable(&self) -> bool {
        self.status & FT6_UNUSABLE == 0
    }

    pub fn host_slow(&self) -> bool {
        self.status & FT6_HOST_SLOW != 0
    }
}

/// Counts IMU blocks that carry nothing new, from what the board says about itself.
///
/// [`crate::bus`] has to infer staleness from a block repeating byte for byte; the ft6 board
/// says so outright, in its status bits and its sequence number, so this reads those instead.
/// Split out from the read path, like `bus.rs`'s tracker, so it is testable without a port.
#[derive(Debug, Default)]
pub struct Ft6Tracker {
    last_seq: Option<u8>,
    /// Reads in a row carrying the same sequence number, counting the first of them.
    same_seq: u32,
    stale: ImuStale,
}

impl Ft6Tracker {
    /// Record one block. Returns whether its orientation may be decoded.
    pub fn observe(&mut self, block: &Ft6Block) -> bool {
        self.same_seq = if self.last_seq == Some(block.seq) {
            self.same_seq.saturating_add(1)
        } else {
            1
        };
        self.last_seq = Some(block.seq);
        let usable = block.usable();
        if !usable || self.seq_stuck() {
            self.stale.total = self.stale.total.saturating_add(1);
            self.stale.run = self.stale.run.saturating_add(1);
        } else {
            self.stale.run = 0;
        }
        usable
    }

    /// Whether the last block observed repeats a sequence number long enough to count as
    /// stale. Exposed so the bus bench can tell a frozen sequence from the board flagging its
    /// own data, which the stale count lumps together.
    pub fn seq_stuck(&self) -> bool {
        self.same_seq >= SEQ_STALE_READS
    }
}

/// The bit numbers set in a status byte, for the journal: the bits have no names anyone has
/// confirmed (see `STATUS_AT`), so they are reported as numbers rather than given guessed ones.
pub fn set_bits(byte: u8) -> Vec<u8> {
    (0..8).filter(|bit| byte & (1 << bit) != 0).collect()
}

/// What each servo said about itself on one read: the alarm byte at address 65, and the error
/// byte of its reply (`SCS::u8Status`, "servo state" in the SDK, bits undocumented).
pub type ServoStatus = [(u8, u8); NUM_JOINTS];

/// Joints whose status differs from the previous read — or, on the first read, is not zero.
/// Split out so which changes reach the journal is testable without a log capture.
pub fn status_changes(previous: Option<&ServoStatus>, now: &ServoStatus) -> Vec<usize> {
    (0..NUM_JOINTS)
        .filter(|&joint| match previous {
            Some(previous) => previous[joint] != now[joint],
            None => now[joint] != (0, 0),
        })
        .collect()
}

/// The port as the backend opens it: [`BAUD_RATE`], [`READ_TIMEOUT`]. Public so the bus bench
/// (`examples/feetech-bench.rs`) times the same port settings the loop runs on, not a copy.
pub fn open_port(port: &str) -> Result<Box<dyn serialport::SerialPort>> {
    serialport::new(port, BAUD_RATE)
        .timeout(READ_TIMEOUT)
        .open()
        .map_err(|e| IoError::Port {
            path: port.to_owned(),
            source: std::io::Error::other(e),
        })
}

/// The protocol-1 controller [`FeetechIo`] drives, on an already open port.
pub fn controller_on(serial: Box<dyn serialport::SerialPort>) -> Sts3215Controller {
    Sts3215Controller::new()
        .with_protocol_v1()
        .with_serial_port(serial)
}

pub struct FeetechIo {
    controller: Sts3215Controller,
    config: FeetechConfig,
    /// The tick's sync read in wire order — [`read_order`] — which is the order blocks come
    /// back in.
    ids: Vec<u8>,
    /// Where the IMU node's block is in a reply to `ids`.
    imu_at: usize,
    /// Where each joint's block is in a reply to `ids`, indexed as [`JOINT_NAMES`].
    joint_at: [usize; NUM_JOINTS],
    /// `ids` without the IMU node: the servos in the same relative order, for the reads that
    /// leave the IMU out.
    servo_read_ids: Vec<u8>,
    /// Where each joint's block is in a reply to `servo_read_ids`.
    joint_at_servo: [usize; NUM_JOINTS],
    /// The last read failed, so the next is not believed — see [`RobotIo::read`].
    after_failure: bool,
    /// Whether goal positions and gains may go out: true only between a [`RobotIo::set_torque`]
    /// `(true)` that this process saw succeed on every servo and the next `(false)`.
    ///
    /// The loop above writes a target every tick whatever the torque state, because on the
    /// official robot torque decides whether a servo acts on it. On this robot's HD-1910s the
    /// torque register was measured 0 on all fifteen before `robotd` started and 1 on all fifteen
    /// after it stopped, with nobody having asked for torque — something in the stream turns a
    /// limp servo on. So a limp robot is sent nothing at all.
    armed: bool,
    /// How many ticks running a target has been outside a joint's travel, for a journal line
    /// that says so once and then every [`LIMIT_LOG_EVERY`] ticks rather than fifty times a
    /// second.
    limited_run: u64,
    /// From the last [`Self::check_registers`].
    found: Vec<FoundRegisters>,
    /// The P gain the loop last asked for, already mapped by [`feetech_gain`]. Written when the
    /// robot is armed; until then it is only remembered.
    wanted_p: u8,
    servo_ids: [u8; NUM_JOINTS],
    imu: SflpDecoder,
    /// The last orientation decoded, reported again while the board says its data is unusable.
    imu_held: ImuData,
    imu_tracker: Ft6Tracker,
    /// Whether the board last said the host reads too slowly, so the journal hears each change
    /// rather than each tick.
    imu_host_slow: bool,
    /// From the last successful read: see [`RobotIo::slow_sensors`].
    slow: Option<SlowSensors>,
    /// From the last successful read, so the journal hears each change rather than each tick.
    status: Option<ServoStatus>,
}

impl FeetechIo {
    /// Open the port. Talks to nothing yet: [`Self::silent_joints`], [`Self::imu_identity`] and
    /// [`Self::check_registers`] are the startup checks, and the caller runs them.
    pub fn open(port: &str, config: FeetechConfig) -> Result<Self> {
        Ok(Self::with_port(open_port(port)?, config))
    }

    /// On a port already open — [`open_port`]'s, or the emulated bus the tests drive this
    /// through, so they run the same `rustypot` framing and parsing a robot does.
    pub fn with_port(serial: Box<dyn serialport::SerialPort>, config: FeetechConfig) -> Self {
        let controller = controller_on(serial);

        let servo_ids = config.joints.map(|j| j.id);
        // The caller checks `read_order` before opening (robotd refuses to open the bus on a
        // bad one). Should an unchecked one arrive anyway, the default order still reads every
        // device, which a partial list would not.
        let ids = read_order(&config).unwrap_or_else(|error| {
            tracing::error!(%error, "bus.feetech_read_order is not usable; reading in the default order");
            read_order(&FeetechConfig {
                read_order: Vec::new(),
                ..config.clone()
            })
            .expect("the default order is always valid")
        });
        let at = |list: &[u8], id: u8| {
            list.iter()
                .position(|&x| x == id)
                .expect("the read order names every device")
        };
        let imu_at = at(&ids, config.imu_id);
        let joint_at = servo_ids.map(|id| at(&ids, id));
        let servo_read_ids: Vec<u8> = ids
            .iter()
            .copied()
            .filter(|&id| id != config.imu_id)
            .collect();
        let joint_at_servo = servo_ids.map(|id| at(&servo_read_ids, id));

        Self {
            controller,
            imu: SflpDecoder::new(config.imu_mount),
            wanted_p: config.kp,
            config,
            ids,
            imu_at,
            joint_at,
            servo_read_ids,
            joint_at_servo,
            after_failure: false,
            limited_run: 0,
            found: Vec::new(),
            armed: false,
            servo_ids,
            imu_held: ImuData::default(),
            imu_tracker: Ft6Tracker::default(),
            imu_host_slow: false,
            slow: None,
            status: None,
        }
    }

    /// Joints whose servo does not answer a ping, as indexes into [`JOINT_NAMES`].
    ///
    /// Fifteen pings, each bounded by [`READ_TIMEOUT`]. `rustypot`'s ping reports any failure to
    /// read an answer — silence, a checksum, a wrong id — as "did not answer", which is the
    /// right reading here.
    pub fn silent_joints(&mut self) -> Result<Vec<usize>> {
        let mut silent = Vec::new();
        for (joint, &id) in self.servo_ids.iter().enumerate() {
            let answered = self
                .controller
                .ping(id)
                .map_err(|e| IoError::Bus(format!("ping {id}: {e}")))?;
            if !answered {
                silent.push(joint);
            }
        }
        Ok(silent)
    }

    /// Does the IMU node answer a ping?
    pub fn imu_answers(&mut self) -> Result<bool> {
        let id = self.config.imu_id;
        self.controller
            .ping(id)
            .map_err(|e| IoError::Bus(format!("ping imu {id}: {e}")))
    }

    /// The IMU node's registers 0–4. [`FT6_IDENTITY`] is what a board speaking the layout
    /// [`Ft6Block`] decodes answers; anything else must not be read as one.
    pub fn imu_identity(&mut self) -> Result<Vec<u8>> {
        let id = self.config.imu_id;
        self.controller
            .read_raw_data(id, IMU_IDENTITY_ADDR, FT6_IDENTITY.len() as u8)
            .map_err(|e| IoError::Bus(format!("read imu {id} identity: {e}")))
    }

    /// Assert the registers the loop depends on. Reads only: nothing is written at startup.
    ///
    /// The baud rate is checked and never written: a servo answering on this port at
    /// [`BAUD_RATE`] whose register says otherwise is not the register map this file assumes,
    /// and that is worth refusing over. The gains are read and journalled, not corrected here —
    /// they are set in SRAM when torque is asked for ([`RobotIo::set_torque`]), and the EEPROM
    /// keeps what the servo shipped with.
    ///
    /// Return delay is not checked: `HLSCL.h` has no such register (address 7, where the
    /// STS3215 keeps it, is `HLSCL_SECOND_ID`).
    ///
    /// Always returns 0 — the count of registers corrected, kept for the caller's sake.
    pub fn check_registers(&mut self) -> Result<usize> {
        let mut torqued = Vec::new();
        self.found.clear();
        for joint in 0..NUM_JOINTS {
            if self.check_registers_of(joint)? {
                torqued.push(self.servo_ids[joint]);
            }
        }
        // Two registers that cap what a servo will do whatever its gain: said once, by ID, so a
        // robot that is weaker under load than its model has the first thing to look at.
        let capped: Vec<String> = self
            .found
            .iter()
            .filter(|f| f.torque_limit < TORQUE_LIMIT_MAX || f.goal_torque != 0)
            .map(|f| {
                format!(
                    "{} torque_limit {} goal_torque {}",
                    f.id, f.torque_limit, f.goal_torque
                )
            })
            .collect();
        if !capped.is_empty() {
            tracing::warn!(
                servos = %capped.join("; "),
                torque_limit_is_set = self.config.torque_limit.is_some(),
                goal_clears_torque_speed = self.config.goal_clears_torque_speed,
                "servos powered up with a torque limit below 1000 or a non-zero goal torque \
                 (bus.feetech_torque_limit and bus.feetech_goal_clears_torque_speed act on these)"
            );
        }
        if !torqued.is_empty() {
            tracing::warn!(
                ids = ?torqued,
                "servos already have torque on at startup; no target is sent until torque is \
                 asked for (enable or init), so they hold what they were last told"
            );
        }
        Ok(0)
    }

    /// Returns whether the servo's torque is on.
    fn check_registers_of(&mut self, joint: usize) -> Result<bool> {
        let id = self.servo_ids[joint];
        let name = JOINT_NAMES[joint];
        let baud = self.read_byte(id, BAUD_RATE_ADDR, "baud_rate")?;
        if baud != BAUD_CODE {
            return Err(IoError::Bus(format!(
                "servo {id} ({name}) answers at {BAUD_RATE} baud but its baud register reads \
                 {baud}, not {BAUD_CODE}: not the HLS register map this backend assumes"
            )));
        }

        // The loop writes the goal position alone, so whatever sits in the servo's own acceleration
        // and goal-speed registers is what shapes every move. The policies were trained against a
        // servo with neither limit. **UNVERIFIED** what a non-zero value does on an HD-1910, and
        // whether zero means "no limit" as it does elsewhere in the family, so this only reports:
        // a robot that moves sluggishly has its answer in the journal rather than in a guess.
        for (addr, register) in [
            (ACCELERATION_ADDR, "acceleration"),
            (GOAL_SPEED_ADDR, "goal_speed_l"),
            (GOAL_SPEED_ADDR + 1, "goal_speed_h"),
        ] {
            let got = self.read_byte(id, addr, register)?;
            if got != 0 {
                tracing::warn!(
                    id,
                    joint = name,
                    register,
                    got,
                    "servo motion-profile register is not zero; the policies assume no limit"
                );
            }
        }

        let eeprom_p = self.read_byte(id, EEPROM_P_GAIN_ADDR, "eeprom p_gain")?;
        let eeprom_d = self.read_byte(id, EEPROM_D_GAIN_ADDR, "eeprom d_gain")?;
        let p = self.read_byte(id, P_GAIN_ADDR, "p_gain")?;
        let d = self.read_byte(id, D_GAIN_ADDR, "d_gain")?;
        let torque = self.read_byte(id, TORQUE_ENABLE_ADDR, "torque_enable")?;
        let found = FoundRegisters {
            id,
            joint: name,
            eeprom_max_torque: self.read_word(id, EEPROM_MAX_TORQUE_ADDR, "eeprom max torque")?,
            eeprom_p,
            eeprom_d,
            torque_enable: torque,
            acceleration: self.read_byte(id, ACCELERATION_ADDR, "acceleration")?,
            goal_torque: self.read_word(id, GOAL_TORQUE_ADDR, "goal torque")?,
            goal_speed: self.read_word(id, GOAL_SPEED_ADDR, "goal speed")?,
            torque_limit: self.read_word(id, TORQUE_LIMIT_ADDR, "torque limit")?,
            sram_gains: [p, d, self.read_byte(id, D_GAIN_ADDR + 1, "sram 52")?],
        };
        self.found.push(found);
        let mut servo_limits = [0u8; 4];
        for (i, byte) in servo_limits.iter_mut().enumerate() {
            *byte = self.read_byte(id, ANGLE_LIMITS_ADDR + i as u8, "angle limit")?;
        }
        tracing::debug!(
            id,
            joint = name,
            servo_min_counts = u16::from_le_bytes([servo_limits[0], servo_limits[1]]),
            servo_max_counts = u16::from_le_bytes([servo_limits[2], servo_limits[3]]),
            limit_min_rad = self.config.joints[joint].min,
            limit_max_rad = self.config.joints[joint].max,
            eeprom_p,
            eeprom_d,
            p,
            d,
            torque,
            "servo gains as found (set in SRAM when torque is asked for)"
        );
        Ok(torque != 0)
    }

    /// What each servo's registers held at the last [`Self::check_registers`], in joint order.
    pub fn registers_found(&self) -> &[FoundRegisters] {
        &self.found
    }

    /// A little-endian word, or an error — two bytes exactly, for [`Self::read_byte`]'s reason.
    fn read_word(&mut self, id: u8, addr: u8, register: &str) -> Result<u16> {
        let data = self
            .controller
            .read_raw_data(id, addr, 2)
            .map_err(|e| IoError::Bus(format!("read {register} on {id}: {e}")))?;
        match data[..] {
            [lo, hi] => Ok(u16::from_le_bytes([lo, hi])),
            _ => Err(IoError::Bus(format!(
                "read {register} on {id}: a 2-byte read answered {} bytes ({data:02x?})",
                data.len()
            ))),
        }
    }

    /// Write the running gains — and the torque limit, when one is configured — to one servo's
    /// SRAM and read them back. The I gain is left alone.
    fn write_gains(&mut self, id: u8, p: u8) -> Result<()> {
        let d = self.config.kd;
        self.write_byte(id, P_GAIN_ADDR, p, "p_gain")?;
        self.write_byte(id, D_GAIN_ADDR, d, "d_gain")?;
        self.gains_are(id, p)?;
        let Some(limit) = self.config.torque_limit else {
            return Ok(());
        };
        self.controller
            .write_raw_data(id, TORQUE_LIMIT_ADDR, limit.to_le_bytes().to_vec())
            .map_err(|e| IoError::Bus(format!("write torque limit {limit} on {id}: {e}")))?;
        self.torque_limit_is(id, limit)
    }

    fn torque_limit_is(&mut self, id: u8, limit: u16) -> Result<()> {
        let got = self.read_word(id, TORQUE_LIMIT_ADDR, "torque limit")?;
        if got == limit {
            Ok(())
        } else {
            Err(IoError::Bus(format!(
                "servo {id}: torque limit reads back {got}, not {limit}"
            )))
        }
    }

    /// Does this servo's SRAM hold `p` and the configured D?
    fn gains_are(&mut self, id: u8, p: u8) -> Result<()> {
        let d = self.config.kd;
        let got = (
            self.read_byte(id, P_GAIN_ADDR, "p_gain")?,
            self.read_byte(id, D_GAIN_ADDR, "d_gain")?,
        );
        if got == (p, d) {
            Ok(())
        } else {
            Err(IoError::Bus(format!(
                "servo {id}: gains read back P {} D {}, not P {p} D {d}",
                got.0, got.1
            )))
        }
    }

    /// Torque off on every servo, then each one asked whether it is. The IDs that did not
    /// confirm — a write that was not acknowledged, a read that failed, a register still at 1.
    fn release(&mut self) -> Vec<(u8, String)> {
        let mut unconfirmed: Vec<(u8, String)> = Vec::new();
        for id in self.servo_ids {
            if let Err(e) = self.write_byte(id, TORQUE_ENABLE_ADDR, 0, "torque_enable") {
                unconfirmed.push((id, e.to_string()));
            }
        }
        for id in self.servo_ids {
            let reason = match self.read_byte(id, TORQUE_ENABLE_ADDR, "torque_enable") {
                Ok(0) => continue,
                Ok(got) => format!("servo {id}: torque_enable reads {got} after being written 0"),
                Err(e) => e.to_string(),
            };
            if !unconfirmed.iter().any(|(i, _)| *i == id) {
                unconfirmed.push((id, reason));
            }
        }
        unconfirmed
    }

    /// Any register block of one joint's servo, as the servo answers it. A read: for the
    /// register dump tool, and nothing in the loop calls it.
    pub fn read_registers(&mut self, joint: usize, addr: u8, len: u8) -> Result<Vec<u8>> {
        let id = self.servo_ids[joint];
        self.controller
            .read_raw_data(id, addr, len)
            .map_err(|e| IoError::Bus(format!("read {len} bytes at {addr} on {id}: {e}")))
    }

    /// One joint's servo read on its own: a single READ of the block the tick's sync read
    /// takes from every device. For sampling one joint faster than the loop runs — nothing in
    /// the loop calls it.
    pub fn read_joint(&mut self, joint: usize) -> Result<ServoSample> {
        let id = self.servo_ids[joint];
        let block = self
            .controller
            .read_raw_data(id, FEEDBACK_ADDR, FEEDBACK_LEN)
            .map_err(|e| IoError::Bus(format!("read servo {id}: {e}")))?;
        decode_servo_block(&block, &self.config.joints[joint], self.config.speed_unit)
    }

    /// Whether targets and gains are going out — see the `armed` field.
    pub fn armed(&self) -> bool {
        self.armed
    }

    /// Exactly one byte, or an error. `rustypot` hands back whatever length the reply declared,
    /// and taking the first byte of a longer one is how a bus that echoes the host's own request
    /// gets believed: the echo of `READ id addr 1` parses as a valid reply from `id` whose data is
    /// `[addr, 1]`, and its first byte would pass for the register's value.
    fn read_byte(&mut self, id: u8, addr: u8, register: &str) -> Result<u8> {
        let data = self
            .controller
            .read_raw_data(id, addr, 1)
            .map_err(|e| IoError::Bus(format!("read {register} on {id}: {e}")))?;
        match data[..] {
            [value] => Ok(value),
            [] => Err(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            }),
            _ => Err(IoError::Bus(format!(
                "read {register} on {id}: a 1-byte read answered {} bytes ({data:02x?}) — \
                 is the port receiving its own transmission back?",
                data.len()
            ))),
        }
    }

    fn write_byte(&mut self, id: u8, addr: u8, value: u8, register: &str) -> Result<()> {
        self.controller
            .write_raw_data(id, addr, vec![value])
            .map_err(|e| IoError::Bus(format!("write {register} {value} on {id}: {e}")))
    }

    /// Present positions only, for `robotd init`'s ramp.
    pub fn present_positions(&mut self) -> Result<[f64; NUM_JOINTS]> {
        let blocks = self
            .controller
            .sync_read_raw_data(&self.servo_read_ids, FEEDBACK_ADDR, 2)
            .map_err(|e| IoError::Bus(format!("read present positions: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "present positions",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }
        let mut out = [0.0; NUM_JOINTS];
        for (j, (slot, joint)) in out.iter_mut().zip(&self.config.joints).enumerate() {
            let block = &blocks[self.joint_at_servo[j]];
            let [lo, hi] = block[..] else {
                return Err(IoError::ShortRead {
                    what: "present position",
                    expected: 2,
                    got: block.len(),
                });
            };
            *slot = joint.radians(from_sign_magnitude(u16::from_le_bytes([lo, hi])));
        }
        Ok(out)
    }

    /// Ramp every joint from where it is to `target`, linearly — [`crate::bus`]'s
    /// `interpolate_to`, for `robotd init`. Blocking, deliberately.
    pub fn interpolate_to(
        &mut self,
        target: &[f64; NUM_JOINTS],
        duration: Duration,
        step: Duration,
    ) -> Result<()> {
        let start = self.present_positions()?;
        let steps = (duration.as_secs_f64() / step.as_secs_f64())
            .ceil()
            .max(1.0) as u32;
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let mut next = [0.0; NUM_JOINTS];
            for j in 0..NUM_JOINTS {
                next[j] = start[j] + (target[j] - start[j]) * t;
            }
            self.write(&JointTargets::new(next))?;
            std::thread::sleep(step);
        }
        Ok(())
    }
}

/// An error that leads with the bus IDs, which are what is printed on the servos.
fn not_confirmed(what: &str, servos: &[(u8, String)]) -> IoError {
    let ids: Vec<String> = servos.iter().map(|(id, _)| id.to_string()).collect();
    let reasons: Vec<&str> = servos.iter().map(|(_, r)| r.as_str()).collect();
    IoError::Bus(format!(
        "{what} on servo id {}: {}",
        ids.join(", "),
        reasons.join("; ")
    ))
}

/// One read off the wire, checked and decoded, not yet remembered: the IMU node's block, each
/// servo's sample in joint order, and each reply's error byte — the IMU node's, then each
/// servo's in joint order, whatever order they were asked in.
type Fetched = (Ft6Block, Vec<ServoSample>, Vec<u8>);

impl FeetechIo {
    /// The tick's transaction, and every check on what came back. Nothing is remembered here,
    /// so a read that fails — or is refused — leaves the IMU tracker, the cached slow sensors
    /// and the status journal as the last good read left them.
    fn fetch(&mut self) -> Result<Fetched> {
        // The variant that keeps each reply's error byte: the same framing and parsing in
        // `rustypot` (one `read_status_packet` per id), and the byte is the servo's own state.
        let replies = self
            .controller
            .sync_read_raw_data_with_error(&self.ids, FEEDBACK_ADDR, FEEDBACK_LEN)
            .map_err(|e| IoError::Bus(format!("combined imu+servo sync_read: {e}")))?;
        let (blocks, wire_status): (Vec<Vec<u8>>, Vec<u8>) =
            replies.into_iter().map(|(b, e)| (b, e.byte())).unzip();
        if blocks.len() != self.ids.len() {
            return Err(IoError::ShortRead {
                what: "sync_read blocks",
                expected: self.ids.len(),
                got: blocks.len(),
            });
        }
        // From here on nothing knows the wire order: blocks and error bytes are picked out by
        // device.
        let imu_block = Ft6Block::parse(&blocks[self.imu_at])
            .map_err(|e| IoError::Bus(format!("imu {}: {e}", self.config.imu_id)))?;
        let mut samples = Vec::with_capacity(NUM_JOINTS);
        let mut reply_status = Vec::with_capacity(NUM_JOINTS + 1);
        reply_status.push(wire_status[self.imu_at]);
        for (joint, &at) in self.config.joints.iter().zip(&self.joint_at) {
            samples.push(decode_servo_block(
                &blocks[at],
                joint,
                self.config.speed_unit,
            )?);
            reply_status.push(wire_status[at]);
        }
        Ok((imu_block, samples, reply_status))
    }

    /// Remember a read that is being used, and turn it into the loop's sample.
    fn commit(
        &mut self,
        imu_block: Ft6Block,
        samples: &[ServoSample],
        reply_status: &[u8],
    ) -> Sensors {
        let mut sensors = Sensors::default();
        if self.imu_tracker.observe(&imu_block) {
            self.imu_held = self.imu.decode(&imu_block.sflp);
        }
        sensors.imu = self.imu_held;
        let run = self.imu_tracker.stale.run;
        if run == STALE_RUN_WARN || (run > STALE_RUN_WARN && run.is_multiple_of(500)) {
            tracing::warn!(
                consecutive = run,
                total = self.imu_tracker.stale.total,
                status = imu_block.status,
                "imu node has had nothing new for {run} reads running — orientation is frozen"
            );
        }
        if imu_block.host_slow() != self.imu_host_slow {
            self.imu_host_slow = imu_block.host_slow();
            tracing::info!(
                host_slow = self.imu_host_slow,
                "imu node: the host is reading it too slowly"
            );
        }

        let mut temps_c = [0.0; NUM_JOINTS];
        let mut status = [(0u8, 0u8); NUM_JOINTS];
        let mut volts = Vec::with_capacity(NUM_JOINTS);
        for (joint, sample) in samples.iter().enumerate() {
            sensors.positions[joint] = sample.position;
            sensors.velocities[joint] = sample.velocity;
            sensors.currents_ma[joint] = sample.current_ma;
            temps_c[joint] = sample.temp_c;
            status[joint] = (sample.status, reply_status[joint + 1]);
            // A servo answering 0 V is answering nonsense, not reporting a flat pack —
            // `bus.rs` filters its average the same way.
            if sample.volts > 0.0 {
                volts.push(sample.volts);
            }
        }
        if !volts.is_empty() {
            self.slow = Some(SlowSensors {
                volts: volts.iter().sum::<f64>() / volts.len() as f64,
                temps_c,
            });
        }
        self.journal_status(status);
        sensors
    }

    /// Each change of a servo's alarm byte or reply error byte, once. Warned when a bit comes
    /// up, informed when it clears; the bits are numbers because nobody has confirmed their
    /// meaning on an HD-1910 (see `STATUS_AT`).
    fn journal_status(&mut self, now: ServoStatus) {
        for joint in status_changes(self.status.as_ref(), &now) {
            let (alarm, reply) = now[joint];
            let id = self.servo_ids[joint];
            let joint = JOINT_NAMES[joint];
            if (alarm, reply) == (0, 0) {
                tracing::info!(id, joint, "servo status clear again");
            } else {
                tracing::warn!(
                    id,
                    joint,
                    alarm = format!("{alarm:#04x}"),
                    alarm_bits = ?set_bits(alarm),
                    reply_error = format!("{reply:#04x}"),
                    reply_error_bits = ?set_bits(reply),
                    "servo status changed — bit meanings UNVERIFIED on the HD-1910"
                );
            }
        }
        self.status = Some(now);
    }
}

impl RobotIo for FeetechIo {
    /// One sync read of the IMU node and every servo — **and never the one right after a read
    /// that failed**: that one fails too, with nothing remembered from it.
    ///
    /// Replies carry no tag saying which request they answer. A reply that arrives after its
    /// read gave up, from a device that ignores requests until it has sent it, lands in that
    /// device's turn of the next read as a valid answer: right id, right length, right checksum,
    /// old values. On the emulated bus `rustypot` accepted exactly that in two shapes — a whole
    /// set 40 ms late (the chain stalled behind one device), and the last servo's reply alone,
    /// 41–59 ms late, at the end of a read whose other blocks were fresh. The SDK's
    /// `syncReadPacketRx`, which scans the same bytes by id, accepts them too, so a tolerant
    /// reader would not help (`bus_tests`: `stale_replies_*`, `an_sdk_style_scan_*`).
    ///
    /// What every such case has in common is the read before it: a device that is late is
    /// missing from its own request's read, and from every read until its old reply turns up,
    /// so the read that swallows it always follows a failed one. Refusing that read turns an
    /// old value into a lost tick, which the loop coasts over and labels as such; the cost is
    /// one more lost tick per bus fault, and nothing on a healthy bus.
    fn read(&mut self) -> Result<Sensors> {
        let fetched = self.fetch();
        let distrusted = std::mem::replace(&mut self.after_failure, fetched.is_err());
        let (imu_block, samples, reply_status) = fetched?;
        if distrusted {
            return Err(IoError::Bus(
                "read right after a failed one is not used: a late reply to the failed request \
                 would look exactly like a fresh one"
                    .to_owned(),
            ));
        }
        Ok(self.commit(imu_block, &samples, &reply_status))
    }

    /// Nothing is sent, and `Ok` comes back, unless the robot is armed — see the `armed` field.
    /// `Ok` because it is not a fault: the loop writes every tick by design and a limp robot
    /// declining the target is the intended outcome, not something to journal fifty times a
    /// second.
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        if !self.armed {
            return Ok(());
        }
        // Each joint's own travel, which the layer above does not have: its clamp is the
        // actuator's half turn either way (`safety::ACTUATOR_MIN`), and says so. A target outside
        // a joint's range is sent as the range's edge — the joint goes as far as it may in the
        // direction asked, rather than not moving or the whole tick being dropped.
        let mut limited = Vec::new();
        let data: Vec<Vec<u8>> = targets
            .positions
            .iter()
            .zip(&self.config.joints)
            .enumerate()
            .map(|(index, (&radians, joint))| {
                let allowed = radians.clamp(joint.min, joint.max);
                if allowed != radians {
                    limited.push((JOINT_NAMES[index], radians, allowed));
                }
                let mut bytes = goal_bytes(allowed, joint).to_vec();
                if self.config.goal_clears_torque_speed {
                    // 44–47: goal torque and goal speed, zero.
                    bytes.extend_from_slice(&[0; 4]);
                }
                bytes
            })
            .collect();
        if limited.is_empty() {
            self.limited_run = 0;
        } else {
            self.limited_run += 1;
            if self.limited_run == 1 || self.limited_run.is_multiple_of(LIMIT_LOG_EVERY) {
                let joints: Vec<String> = limited
                    .iter()
                    .map(|(name, asked, sent)| format!("{name} {asked:.3} -> {sent:.3}"))
                    .collect();
                tracing::warn!(
                    joints = %joints.join(", "),
                    ticks = self.limited_run,
                    "joint targets held at the joint's limit (rad, asked -> sent)"
                );
            }
        }
        self.controller
            .sync_write_raw_data(&self.servo_ids, GOAL_POSITION_ADDR, &data)
            .map_err(|e| IoError::Bus(format!("sync_write goal positions: {e}")))
    }

    /// P only, mapped by [`feetech_gain`], to SRAM; D is written when torque comes on.
    ///
    /// On a robot that is not armed nothing is sent: the gain is remembered and written, with
    /// D, when torque is asked for. Armed, it is a plain write per servo with no read-back —
    /// this runs as a robot falls, and fifteen more transactions is time it does not have.
    ///
    /// Every servo is written whatever the others said, as in [`RobotIo::set_torque`]: this is
    /// how a falling robot goes soft, and one servo that misses its ack must not leave the
    /// fourteen after it in the list stiff. The error still comes back, so the safety layer
    /// does not cache the gain and asks again next tick.
    fn set_gain(&mut self, kp: u16) -> Result<()> {
        let want = feetech_gain(
            kp,
            self.config.limp_gain,
            self.config.kp,
            self.config.kp_limp,
        );
        self.wanted_p = want;
        if !self.armed {
            return Ok(());
        }
        let mut failed = Vec::new();
        for id in self.servo_ids {
            if let Err(e) = self.write_byte(id, P_GAIN_ADDR, want, "p_gain") {
                failed.push(e.to_string());
            }
        }
        if failed.is_empty() {
            Ok(())
        } else {
            Err(IoError::Bus(failed.join("; ")))
        }
    }

    /// Off: targets stop first, then every servo is written 0 and asked whether it is — the
    /// error names each one that did not confirm.
    ///
    /// On: the gains go into SRAM and are read back on all fifteen *before* any servo gets
    /// torque, then torque, then torque and gains are read back once more (nobody has shown that
    /// enabling torque leaves the SRAM gains alone). Any servo failing any step puts the whole
    /// robot back to torque off and the error names it; targets flow only after all of it passed.
    /// A robot that stands on fourteen trained servos and one at its factory gain is not the
    /// robot the policy was trained on.
    fn set_torque(&mut self, on: bool) -> Result<()> {
        // Before anything else, either way: no target may follow a request to go limp, and none
        // may go out while the gains are being set.
        self.armed = false;
        if !on {
            let unconfirmed = self.release();
            return if unconfirmed.is_empty() {
                Ok(())
            } else {
                Err(not_confirmed("torque off not confirmed", &unconfirmed))
            };
        }

        let p = self.wanted_p;
        let mut failed: Vec<(u8, String)> = Vec::new();
        for id in self.servo_ids {
            if let Err(e) = self.write_gains(id, p) {
                failed.push((id, e.to_string()));
            }
        }
        if failed.is_empty() {
            for id in self.servo_ids {
                if let Err(e) = self.write_byte(id, TORQUE_ENABLE_ADDR, 1, "torque_enable") {
                    failed.push((id, e.to_string()));
                }
            }
        }
        if failed.is_empty() {
            for id in self.servo_ids {
                let checked = match self.read_byte(id, TORQUE_ENABLE_ADDR, "torque_enable") {
                    Ok(1) => self
                        .gains_are(id, p)
                        .and_then(|()| match self.config.torque_limit {
                            Some(limit) => self.torque_limit_is(id, limit),
                            None => Ok(()),
                        }),
                    Ok(got) => Err(IoError::Bus(format!(
                        "servo {id}: torque_enable reads {got} after being written 1"
                    ))),
                    Err(e) => Err(e),
                };
                if let Err(e) = checked {
                    failed.push((id, e.to_string()));
                }
            }
        }
        if failed.is_empty() {
            self.armed = true;
            return Ok(());
        }
        let unconfirmed = self.release();
        let mut error = not_confirmed("torque not enabled", &failed);
        if !unconfirmed.is_empty() {
            error = IoError::Bus(format!(
                "{error}; and {}",
                not_confirmed("torque off not confirmed", &unconfirmed)
            ));
        }
        Err(error)
    }

    /// Refused, and nothing is sent. FeeTech's instruction set (`INST.h`) has no reboot: 0x06 is
    /// `INST_RECOVERY` and 0x0A `INST_RESET`, and the SDK says no more about either than their
    /// names — nothing that they keep the ID, baud rate and calibration, which a Dynamixel REBOOT
    /// does. Nor does the SDK describe a latched fault at all, so no torque-off/torque-on
    /// sequence can be claimed to clear one either. Sending rustypot's REBOOT (0x08) would put an
    /// instruction on the bus that FeeTech does not define.
    ///
    /// What the callers do with this — every one of them is `robot.rebootMotors` (directly, or
    /// as the end of `robot.rest`, which Select held for two seconds asks for) — is safe as it
    /// stands: `robotd` cuts torque on every joint *before* asking for the reboot, and goes back
    /// to limp whether the reboot worked or not. So the robot ends limp, the journal says the
    /// reboot failed and why, and there is no retry. What is lost is only the reboot's own
    /// purpose, clearing a latched fault, which on this backend needs the servo power cycled.
    fn reboot(&mut self, id: u8) -> Result<()> {
        Err(IoError::Bus(format!(
            "servo {id}: not rebooted — FeeTech servos have no reboot instruction; \
             power-cycle the servos to clear a latched fault"
        )))
    }

    /// From the last tick's read: voltage and temperature are inside the block it already
    /// fetches, so asking the bus again would buy nothing.
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.slow.ok_or(IoError::ShortRead {
            what: "servo voltage",
            expected: NUM_JOINTS,
            got: 0,
        })
    }

    fn imu_stale(&self) -> ImuStale {
        self.imu_tracker.stale
    }

    fn imu_ready(&self) -> bool {
        self.imu.ready()
    }

    /// `None`: this backend has no byte that means what the trait's does (the XL330's Hardware
    /// Error Status, whose bits the vet book names). See `STATUS_AT`; changes of the byte that
    /// might are journalled by [`RobotIo::read`] instead.
    fn hardware_errors(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        Ok(None)
    }

    /// Who answers. `missing` is in [`JOINT_IDS`] terms, as the wire defines it, so a client
    /// names the right joint whatever bus IDs this robot's calibration uses; the bus IDs
    /// themselves are in the journal, from the startup census.
    fn census(&mut self) -> Result<Option<Census>> {
        let missing = self
            .silent_joints()?
            .into_iter()
            .map(|joint| JOINT_IDS[joint])
            .collect();
        Ok(Some(Census {
            missing,
            imu_answers: self.imu_answers()?,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn joint(zero: i32, direction: Direction) -> JointCalibration {
        JointCalibration {
            id: 1,
            zero,
            direction,
            min: -PI,
            max: PI,
        }
    }

    /// Sign and magnitude, not two's complement. Read the other way, one count below zero is
    /// most of eight turns away and the loop sees a joint flung to the far side of its travel.
    #[test]
    fn sign_magnitude_decodes_bit_15_as_the_sign() {
        assert_eq!(from_sign_magnitude(0x0000), 0);
        assert_eq!(from_sign_magnitude(0x0001), 1);
        assert_eq!(from_sign_magnitude(0x7FFF), 32767);
        assert_eq!(from_sign_magnitude(0x8001), -1);
        assert_eq!(from_sign_magnitude(0xFFFF), -32767);
        // Negative zero is zero, not −32768.
        assert_eq!(from_sign_magnitude(0x8000), 0);
    }

    /// The encoder is the decoder's inverse, and saturates: a target past what 15 bits hold
    /// must not wrap into a small number of the wrong sign.
    #[test]
    fn sign_magnitude_encodes_and_saturates() {
        for v in [-32767, -2048, -1, 0, 1, 2048, 32767] {
            assert_eq!(from_sign_magnitude(to_sign_magnitude(v)), v, "{v}");
        }
        assert_eq!(to_sign_magnitude(-1), 0x8001);
        assert_eq!(to_sign_magnitude(40_000), 0x7FFF);
        assert_eq!(to_sign_magnitude(-40_000), 0xFFFF);
        assert_eq!(to_sign_magnitude(i32::MIN), 0xFFFF);
    }

    /// What is commanded must come back as what was commanded, both directions and any zero —
    /// or the loop believes the joint is somewhere it never asked it to be.
    #[test]
    fn counts_and_radians_round_trip_with_zero_and_direction() {
        for direction in [Direction::Same, Direction::Reversed] {
            for zero in [0, 2048, 3000, -500] {
                let j = joint(zero, direction);
                for counts in [zero - 1024, zero - 1, zero, zero + 1, zero + 1000] {
                    assert_eq!(j.counts(j.radians(counts)), counts, "{zero} {direction:?}");
                }
                assert_eq!(j.radians(zero), 0.0, "zero counts is zero radians");
            }
        }
    }

    /// Reversed means reversed: the same counts above zero read as the opposite angle. A
    /// calibration that ignored direction would drive half the joints the wrong way.
    #[test]
    fn direction_flips_the_angle() {
        let same = joint(2048, Direction::Same);
        let reversed = joint(2048, Direction::Reversed);
        let quarter = 2048 + 1024;
        assert!((same.radians(quarter) - PI / 2.0).abs() < 1e-12);
        assert!((reversed.radians(quarter) + PI / 2.0).abs() < 1e-12);
        assert_eq!(reversed.counts(PI / 2.0), 2048 - 1024);
    }

    /// A commanded angle no servo can reach saturates rather than wrapping into one it can.
    #[test]
    fn unreachable_targets_saturate() {
        let j = joint(2048, Direction::Same);
        assert_eq!(goal_bytes(1.0e9, &j), 0x7FFFu16.to_le_bytes());
        assert_eq!(goal_bytes(-1.0e9, &j), 0xFFFFu16.to_le_bytes());
    }

    /// Goal bytes are little-endian sign and magnitude: `HLSCL()` sets `End = 0`, and
    /// `Host2SCS` then puts the low byte first.
    #[test]
    fn goal_bytes_are_little_endian_sign_magnitude() {
        let j = joint(0, Direction::Same);
        assert_eq!(goal_bytes(-RAD_PER_COUNT, &j), [0x01, 0x80]);
        assert_eq!(goal_bytes(RAD_PER_COUNT * 258.0, &j), [0x02, 0x01]);
    }

    /// A block with every field set to something distinguishable, decoded at the offsets
    /// `HLSCL.h` gives. If an offset slipped, two fields would swap and every one of them is a
    /// plausible number, so nothing downstream would notice.
    #[test]
    fn a_servo_block_decodes_each_field_from_its_own_address() {
        let mut block = [0u8; FEEDBACK_LEN as usize];
        block[0..2].copy_from_slice(&(2048u16 + 1024).to_le_bytes()); // 56: position
        block[2..4].copy_from_slice(&to_sign_magnitude(-100).to_le_bytes()); // 58: speed
        block[4..6].copy_from_slice(&0x0400u16.to_le_bytes()); // 60: load, ignored
        block[6] = 74; // 62: voltage
        block[7] = 41; // 63: temperature
        block[9] = 0x20; // 65: status
        block[13..15].copy_from_slice(&to_sign_magnitude(-200).to_le_bytes()); // 69: current

        let s = decode_servo_block(&block, &joint(2048, Direction::Same), 50.0).unwrap();
        assert!((s.position - PI / 2.0).abs() < 1e-12);
        assert!((s.velocity + 100.0 * 50.0 * RAD_PER_COUNT).abs() < 1e-12);
        assert!((s.current_ma - 200.0 * MA_PER_CURRENT_COUNT).abs() < 1e-9);
        assert!((s.volts - 7.4).abs() < 1e-9);
        assert_eq!(s.temp_c, 41.0);
        assert_eq!(s.status, 0x20);

        // Reversed: position and velocity flip, current stays a magnitude.
        let r = decode_servo_block(&block, &joint(2048, Direction::Reversed), 50.0).unwrap();
        assert!((r.position + PI / 2.0).abs() < 1e-12);
        assert!((r.velocity - 100.0 * 50.0 * RAD_PER_COUNT).abs() < 1e-12);
        assert_eq!(r.current_ma, s.current_ma);
    }

    /// A short block is refused, never decoded: a servo that answered a truncated block must
    /// fail the read, not lend its neighbour's bytes to the joint array.
    #[test]
    fn a_servo_block_of_the_wrong_length_is_refused() {
        let j = joint(0, Direction::Same);
        assert!(matches!(
            decode_servo_block(&[0u8; 14], &j, 50.0),
            Err(IoError::ShortRead { got: 14, .. })
        ));
        assert!(decode_servo_block(&[0u8; 16], &j, 50.0).is_err());
    }

    /// The register block and the IMU block are read in one transaction at one length, so the
    /// two layouts have to agree on it, and the servo decoder has to fit inside it.
    #[test]
    fn the_tick_read_fits_both_layouts() {
        assert_eq!(FEEDBACK_LEN as usize, FT6_BLOCK_LEN);
        assert_eq!(FEEDBACK_ADDR as usize + FEEDBACK_LEN as usize - 1, 70);
        const { assert!(CURRENT_AT + 2 <= FEEDBACK_LEN as usize) };
    }

    fn ft6(seq: u8, status: u8) -> [u8; FT6_BLOCK_LEN] {
        let mut b = [0u8; FT6_BLOCK_LEN];
        b[6..8].copy_from_slice(&0x3000u16.to_le_bytes()); // a quaternion x the chip could emit
        b[12] = seq;
        b[13] = status;
        b
    }

    /// A good block passes, and its first twelve bytes are handed on untouched — they are
    /// `SflpDecoder`'s layout, which is the reason the decoder can be reused at all.
    #[test]
    fn an_ft6_block_hands_its_first_twelve_bytes_to_the_decoder() {
        let raw = ft6(7, 0);
        let b = Ft6Block::parse(&raw).unwrap();
        assert_eq!(b.sflp[..], raw[..IMU_BLOCK_LEN]);
        assert_eq!(b.seq, 7);
        assert!(b.usable());
        assert!(!b.host_slow());
    }

    /// The trailer and the reserved bits are how a corrupt block is told from a real one; a
    /// block failing either must fail the read rather than be decoded into an orientation.
    #[test]
    fn a_corrupt_ft6_block_is_refused() {
        let mut raw = ft6(1, 0);
        raw[14] = 0x01;
        assert_eq!(Ft6Block::parse(&raw), Err(Ft6Fault::Trailer(0x01)));
        for status in [0x10, 0x80, 0xF0] {
            assert_eq!(
                Ft6Block::parse(&ft6(1, status)),
                Err(Ft6Fault::Reserved(status))
            );
        }
        assert_eq!(Ft6Block::parse(&[0u8; 12]), Err(Ft6Fault::Length(12)));
    }

    /// Each of the three low status bits on its own makes the orientation unusable. Bit 3 does
    /// not: it is the board's opinion of the host, and the data is still good.
    #[test]
    fn low_status_bits_make_a_block_unusable_and_bit_3_does_not() {
        for status in [0b001, 0b010, 0b100, 0b111] {
            assert!(
                !Ft6Block::parse(&ft6(1, status)).unwrap().usable(),
                "{status}"
            );
        }
        let slow = Ft6Block::parse(&ft6(1, 0b1000)).unwrap();
        assert!(slow.usable());
        assert!(slow.host_slow());
    }

    fn observe(t: &mut Ft6Tracker, seq: u8, status: u8) -> bool {
        t.observe(&Ft6Block::parse(&ft6(seq, status)).unwrap())
    }

    /// Fresh blocks count for nothing; the first block has no predecessor to repeat.
    #[test]
    fn a_counting_sequence_is_never_stale() {
        let mut t = Ft6Tracker::default();
        for seq in 0..=255u8 {
            assert!(observe(&mut t, seq, 0));
        }
        observe(&mut t, 0, 0); // wraps
        assert_eq!(t.stale, ImuStale { total: 0, run: 0 });
    }

    /// One repeated sequence number is two clocks drifting past each other, not a frozen board;
    /// the third read in a row with it is the first stale one, and a new quaternion ends the run.
    #[test]
    fn a_sequence_number_stuck_for_three_reads_is_stale() {
        let mut t = Ft6Tracker::default();
        observe(&mut t, 5, 0);
        observe(&mut t, 5, 0);
        assert_eq!(t.stale.total, 0, "one repeat is ordinary");
        assert!(
            observe(&mut t, 5, 0),
            "stale is counted, but the data is still decoded"
        );
        observe(&mut t, 5, 0);
        assert_eq!(t.stale, ImuStale { total: 2, run: 2 });
        observe(&mut t, 6, 0);
        assert_eq!(t.stale, ImuStale { total: 2, run: 0 });
    }

    /// The board saying its data is not usable is stale on the first read, and is not decoded:
    /// that is what holds the last attitude rather than decoding whatever the bytes hold.
    #[test]
    fn an_unusable_block_is_stale_at_once_and_not_decoded() {
        let mut t = Ft6Tracker::default();
        assert!(!observe(&mut t, 1, 0b001));
        assert!(!observe(&mut t, 2, 0b010));
        assert_eq!(t.stale, ImuStale { total: 2, run: 2 });
        assert!(observe(&mut t, 3, 0));
        assert_eq!(t.stale.run, 0);
    }

    /// The identity a board must answer before its blocks are read as ft6, pinned: changing it
    /// changes which boards this backend will start against.
    #[test]
    fn the_ft6_identity_is_pinned() {
        assert_eq!(FT6_IDENTITY, [0x06, 0x00, 0x00, 0x00, 0xF2]);
    }

    /// Two answers and no scaling: what training used, or limp. Standing (160 against 200
    /// walking) and the fall's re-pose must get the trained gain — a rule of "only the walking
    /// gain is stiff" would stand the robot up at the limp gain.
    #[test]
    fn the_gain_is_trained_or_limp() {
        let (limp_gain, kp, kp_limp) = (50, 5, 1);
        assert_eq!(feetech_gain(200, limp_gain, kp, kp_limp), kp, "walking");
        assert_eq!(
            feetech_gain(160, limp_gain, kp, kp_limp),
            kp,
            "standing, re-posing"
        );
        assert_eq!(feetech_gain(51, limp_gain, kp, kp_limp), kp);
        assert_eq!(feetech_gain(50, limp_gain, kp, kp_limp), kp_limp, "limp");
        assert_eq!(feetech_gain(0, limp_gain, kp, kp_limp), kp_limp);
    }
}
