//! Which servos the bus drives, and — for FeeTech — the per-robot calibration file.
//!
//! `bus.servo` picks the backend; the Dynamixel one is the default, so a file that never names
//! it is the official robot. The FeeTech backend's settings are `bus.feetech_*` keys beside it,
//! like `bus.impact_guard_*` beside `bus.impact_guard`.
//!
//! The calibration is a **file of its own**, not keys in `robotd.toml`: it is fifteen measured
//! zeros, one per servo, written by a calibration procedure rather than typed, and specific to
//! the servos fitted to this one robot. Only `robotd` reads it, and only when it opens a FeeTech
//! bus, so a daemon that loads `robotd.toml` for its own section never fails over it.
//!
//! **There is no default calibration.** A missing file, a missing zero or the wrong number of
//! joints is refused: a guessed zero is a joint commanded somewhere nobody measured.

use std::collections::HashSet;
use std::path::Path;

use duck_ipc_proto::JOINT_NAMES;
use serde::{Deserialize, Serialize};

/// The servos on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Servo {
    /// ROBOTIS XL330s, protocol 2 — the official robot.
    #[default]
    Dynamixel,
    /// FeeTech HD-1910s, protocol 1, with the ft6 IMU node.
    Feetech,
}

/// `bus.servo`'s values, in the order an editor cycles them.
pub const SERVO_LABELS: &[&str] = &["dynamixel", "feetech"];

/// Where a provisioned FeeTech robot keeps its calibration: `bus.feetech_calibration`'s default.
pub const DEFAULT_CALIBRATION_PATH: &str = "/etc/robot/feetech-calibration.toml";

/// One joint's line in the calibration, in the loop's terms.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointCalibration {
    /// Bus ID of the servo driving the joint.
    pub id: u8,
    /// Present position, in counts, with the joint at 0 rad.
    pub zero: i32,
    /// The servo counts down as the joint angle goes up.
    pub reversed: bool,
    /// The joint's travel, radians: no target outside it is sent. The file's `min_deg` and
    /// `max_deg`, else [`DEFAULT_LIMITS_DEG`].
    pub min: f64,
    pub max: f64,
}

/// Each joint's travel in degrees, indexed as [`JOINT_NAMES`], when the calibration does not
/// narrow it.
///
/// The `range` of each joint in the model the policies were trained on
/// (`pollen-robotics/microduck_rl` @8d0db749, `robot/microduck/robot_allcollisions.xml`), so a
/// policy inside its training distribution never meets one. The mouth is not in that model: its
/// row is `duck_control::model`'s `MOUTH_CLOSED`..`MOUTH_OPEN`, the only two angles it is ever
/// sent between.
///
/// These are the *model's* limits. A robot built differently — a heavier leg, another head —
/// may reach a hard stop sooner; that is what `min_deg` and `max_deg` are for.
pub const DEFAULT_LIMITS_DEG: [(f64, f64); JOINT_NAMES.len()] = [
    (-25.0, 30.0),   // left_hip_yaw
    (-22.0, 22.0),   // left_hip_roll
    (-90.0, 90.0),   // left_hip_pitch
    (-90.0, 90.0),   // left_knee
    (-90.0, 90.0),   // left_ankle
    (-90.0, 60.0),   // neck_pitch
    (-90.0, 90.0),   // head_pitch
    (-170.0, 170.0), // head_yaw
    (-25.0, 25.0),   // head_roll
    (-5.0, 30.0),    // mouth
    (-30.0, 25.0),   // right_hip_yaw
    (-22.0, 22.0),   // right_hip_roll
    (-90.0, 90.0),   // right_hip_pitch
    (-90.0, 90.0),   // right_knee
    (-90.0, 90.0),   // right_ankle
];

/// A loaded, validated calibration file.
#[derive(Debug, Clone, PartialEq)]
pub struct Calibration {
    /// The IMU node's sensor→trunk rotation, scalar-first `[w, x, y, z]`, unit norm.
    pub imu_mount: [f64; 4],
    /// Indexed as [`JOINT_NAMES`], whatever order the file lists them in.
    pub joints: [JointCalibration; JOINT_NAMES.len()],
}

#[derive(Debug, thiserror::Error)]
pub enum CalibrationError {
    #[error("reading the FeeTech calibration {path}: {source}")]
    Read {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("parsing the FeeTech calibration {path}: {source}")]
    Parse {
        path: String,
        #[source]
        source: toml::de::Error,
    },
    #[error("the FeeTech calibration {path} is invalid: {reason}")]
    Invalid { path: String, reason: String },
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    imu_mount: [f64; 4],
    joint: Vec<Joint>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Joint {
    name: String,
    id: u8,
    zero: i32,
    direction: i8,
    min_deg: Option<f64>,
    max_deg: Option<f64>,
}

/// The largest zero a goal position can be expressed around: positions go on the wire as
/// 15 bits of magnitude and a sign.
const ZERO_LIMIT: i32 = 0x7FFF;

impl Calibration {
    /// Load the file at `path`. `imu_id` is `bus.feetech_imu_id`, which no servo may share.
    pub fn load(path: &Path, imu_id: u8) -> Result<Self, CalibrationError> {
        let text = std::fs::read_to_string(path).map_err(|source| CalibrationError::Read {
            path: path.display().to_string(),
            source,
        })?;
        Self::parse(&text, imu_id).map_err(|e| match e {
            ParseError::Toml(source) => CalibrationError::Parse {
                path: path.display().to_string(),
                source,
            },
            ParseError::Invalid(reason) => CalibrationError::Invalid {
                path: path.display().to_string(),
                reason,
            },
        })
    }

    fn parse(text: &str, imu_id: u8) -> Result<Self, ParseError> {
        let file: File = toml::from_str(text).map_err(ParseError::Toml)?;
        let invalid = |reason: String| Err(ParseError::Invalid(reason));

        let norm = file.imu_mount.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !file.imu_mount.iter().all(|v| v.is_finite()) || (norm - 1.0).abs() > 0.01 {
            return invalid(format!(
                "imu_mount {:?} is not a unit quaternion [w, x, y, z]",
                file.imu_mount
            ));
        }
        if file.joint.len() != JOINT_NAMES.len() {
            return invalid(format!(
                "{} [[joint]] entries, expected {} — one per joint, no defaults",
                file.joint.len(),
                JOINT_NAMES.len()
            ));
        }

        let mut joints: [Option<JointCalibration>; JOINT_NAMES.len()] = [None; JOINT_NAMES.len()];
        let mut ids = HashSet::new();
        for j in &file.joint {
            let Some(index) = JOINT_NAMES.iter().position(|&n| n == j.name) else {
                return invalid(format!(
                    "no joint is called {:?}; the names are {JOINT_NAMES:?}",
                    j.name
                ));
            };
            if joints[index].is_some() {
                return invalid(format!("{} is listed twice", j.name));
            }
            // 254 is the broadcast address: a servo there would answer every write meant for
            // all of them, and could never be read on its own.
            if j.id >= 254 || j.id == imu_id || !ids.insert(j.id) {
                return invalid(format!(
                    "{}: id {} is the broadcast address, the IMU node's ({imu_id}) or another \
                     joint's",
                    j.name, j.id
                ));
            }
            if !(-ZERO_LIMIT..=ZERO_LIMIT).contains(&j.zero) {
                return invalid(format!(
                    "{}: zero {} is outside ±{ZERO_LIMIT}",
                    j.name, j.zero
                ));
            }
            let reversed = match j.direction {
                1 => false,
                -1 => true,
                other => {
                    return invalid(format!("{}: direction {other} must be 1 or -1", j.name));
                }
            };
            let (default_min, default_max) = DEFAULT_LIMITS_DEG[index];
            let (min_deg, max_deg) = (
                j.min_deg.unwrap_or(default_min),
                j.max_deg.unwrap_or(default_max),
            );
            // Half a turn either way is all a position servo has; and a range that does not
            // hold the joint's 0 would refuse the pose the zero was measured in.
            if !(min_deg.is_finite() && max_deg.is_finite())
                || min_deg < -180.0
                || max_deg > 180.0
                || min_deg >= max_deg
            {
                return invalid(format!(
                    "{}: limits {min_deg}..{max_deg} degrees must be a range inside -180..180",
                    j.name
                ));
            }
            joints[index] = Some(JointCalibration {
                id: j.id,
                zero: j.zero,
                reversed,
                min: min_deg.to_radians(),
                max: max_deg.to_radians(),
            });
        }
        // Fifteen entries, none twice, every name known: so every joint is present.
        Ok(Self {
            imu_mount: file.imu_mount,
            joints: joints.map(|j| j.expect("fifteen distinct known names cover every joint")),
        })
    }
}

enum ParseError {
    Toml(toml::de::Error),
    Invalid(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The example this repository ships, which is real syntax with the measurements left out.
    const EXAMPLE: &str = include_str!("../../deploy/feetech-calibration.toml");

    /// The example with its measurements filled in — what a calibration procedure writes.
    fn measured() -> String {
        EXAMPLE
            .replace("# imu_mount = ", "imu_mount = ")
            .replace("# zero = ", "zero = ")
    }

    fn parse(text: &str) -> Result<Calibration, String> {
        Calibration::parse(text, 200).map_err(|e| match e {
            ParseError::Toml(e) => e.to_string(),
            ParseError::Invalid(reason) => reason,
        })
    }

    /// The shipped example, copied as it is, must not start a robot: its zeros are not this
    /// robot's measurements, and there is no default zero to fall back on.
    #[test]
    fn the_shipped_example_is_refused_until_measured() {
        let refused = parse(EXAMPLE).expect_err("an unmeasured calibration must not load");
        assert!(
            refused.contains("imu_mount") || refused.contains("zero"),
            "{refused}"
        );
    }

    /// Filled in, the example loads — which is what keeps it in step with this schema.
    #[test]
    fn the_shipped_example_loads_once_measured() {
        let c = parse(&measured()).expect("the measured example loads");
        assert_eq!(c.joints.len(), JOINT_NAMES.len());
    }

    /// Joints land at their name's index whatever order the file lists them in. Matched by
    /// position instead, one reordered line would swap two joints' zeros.
    #[test]
    fn joints_are_placed_by_name_not_by_order() {
        let text = measured();
        let c = parse(&text).unwrap();
        let reversed_order = {
            let (head, rest) = text.split_once("[[joint]]").unwrap();
            let mut blocks: Vec<&str> = rest.split("[[joint]]").collect();
            blocks.reverse();
            format!("{head}[[joint]]{}", blocks.join("[[joint]]"))
        };
        assert_eq!(parse(&reversed_order).unwrap(), c);
    }

    fn with_joints(joints: &[(&str, u8, i32, i8)]) -> String {
        let mut s = String::from("imu_mount = [1.0, 0.0, 0.0, 0.0]\n");
        for (name, id, zero, direction) in joints {
            s.push_str(&format!(
                "[[joint]]\nname = \"{name}\"\nid = {id}\nzero = {zero}\ndirection = {direction}\n"
            ));
        }
        s
    }

    fn all_joints() -> Vec<(&'static str, u8, i32, i8)> {
        JOINT_NAMES
            .iter()
            .enumerate()
            .map(|(i, &n)| (n, i as u8 + 1, 2048, 1))
            .collect()
    }

    /// Fourteen is not fifteen with a default for the last: refused.
    #[test]
    fn a_missing_joint_is_refused() {
        let mut joints = all_joints();
        assert!(parse(&with_joints(&joints)).is_ok());
        joints.pop();
        assert!(parse(&with_joints(&joints)).unwrap_err().contains("14"));
    }

    /// A joint without a zero is refused by the parser itself, not given one.
    #[test]
    fn a_joint_without_a_zero_is_refused() {
        let text = with_joints(&all_joints()).replacen("zero = 2048\n", "", 1);
        assert!(parse(&text).unwrap_err().contains("zero"));
    }

    /// Every way two lines could end up driving one servo, or one name twice, is refused.
    #[test]
    fn duplicate_names_and_ids_are_refused() {
        let mut joints = all_joints();
        joints[1].0 = joints[0].0;
        assert!(parse(&with_joints(&joints)).unwrap_err().contains("twice"));

        let mut joints = all_joints();
        joints[1].1 = joints[0].1;
        assert!(parse(&with_joints(&joints)).is_err());

        let mut joints = all_joints();
        joints[3].1 = 200; // the IMU node's
        assert!(parse(&with_joints(&joints)).is_err());

        let mut joints = all_joints();
        joints[3].1 = 254; // broadcast
        assert!(parse(&with_joints(&joints)).is_err());
    }

    /// A name that is not a joint — a typo — is refused rather than ignored.
    #[test]
    fn an_unknown_name_is_refused() {
        let mut joints = all_joints();
        joints[0].0 = "left_hip_yawn";
        assert!(
            parse(&with_joints(&joints))
                .unwrap_err()
                .contains("left_hip_yawn")
        );
    }

    /// Direction is a sign, so anything but ±1 — 0 especially, which would pin a joint at its
    /// zero whatever it was asked — is refused.
    #[test]
    fn direction_must_be_a_sign() {
        for bad in [0, 2, -2] {
            let mut joints = all_joints();
            joints[0].3 = bad;
            assert!(
                parse(&with_joints(&joints))
                    .unwrap_err()
                    .contains("direction")
            );
        }
        let mut joints = all_joints();
        joints[0].3 = -1;
        assert!(parse(&with_joints(&joints)).unwrap().joints[0].reversed);
    }

    /// A zero the wire cannot carry is refused, not silently clamped.
    #[test]
    fn a_zero_outside_the_wire_range_is_refused() {
        let mut joints = all_joints();
        joints[0].2 = 40_000;
        assert!(parse(&with_joints(&joints)).unwrap_err().contains("zero"));
    }

    /// A mount that is not a rotation would scale gravity rather than turn it.
    #[test]
    fn the_imu_mount_must_be_a_unit_quaternion() {
        let text =
            with_joints(&all_joints()).replace("[1.0, 0.0, 0.0, 0.0]", "[1.0, 1.0, 0.0, 0.0]");
        assert!(parse(&text).unwrap_err().contains("imu_mount"));
    }

    /// No file is an error naming the path, not an empty calibration.
    #[test]
    fn a_missing_file_is_an_error() {
        let e =
            Calibration::load(Path::new("/nonexistent/feetech-calibration.toml"), 200).unwrap_err();
        assert!(
            e.to_string()
                .contains("/nonexistent/feetech-calibration.toml")
        );
    }

    fn load_params(text: &str) -> Result<crate::Params, String> {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, text).unwrap();
        crate::Params::load(&path, true).map_err(|e| e.to_string())
    }

    /// A file that never names the servos is the official robot: the Dynamixel backend. This is
    /// what keeps every robot that does not opt in exactly where it was.
    #[test]
    fn the_default_servo_is_dynamixel() {
        assert_eq!(crate::Params::default().bus.servo, Servo::Dynamixel);
        assert_eq!(load_params("").unwrap().bus.servo, Servo::Dynamixel);
        assert_eq!(
            load_params("[bus]\nport = \"/dev/ttyS2\"\n")
                .unwrap()
                .bus
                .servo,
            Servo::Dynamixel
        );
        let feetech = load_params("[bus]\nservo = \"feetech\"\n").unwrap().bus;
        assert_eq!(feetech.servo, Servo::Feetech);
        assert_eq!(feetech.feetech_calibration, DEFAULT_CALIBRATION_PATH);
        assert!(load_params("[bus]\nservo = \"xl330\"\n").is_err());
    }

    /// FeeTech settings that cannot work are refused by name — on a FeeTech robot only. A
    /// Dynamixel robot never reads them, so it must not refuse to start over them.
    #[test]
    fn feetech_settings_that_cannot_work_are_refused_on_a_feetech_robot_only() {
        for (keys, key) in [
            ("feetech_kp = 0", "bus.feetech_kp"),
            ("feetech_kp = 3\nfeetech_kp_limp = 4", "bus.feetech_kp_limp"),
            ("feetech_imu_id = 254", "bus.feetech_imu_id"),
            ("feetech_calibration = \"\"", "bus.feetech_calibration"),
            ("feetech_speed_unit = 0.0", "bus.feetech_speed_unit"),
            ("feetech_torque_limit = 1001", "bus.feetech_torque_limit"),
            ("feetech_torque_limit = 0", "bus.feetech_torque_limit"),
            ("feetech_read_order = [200, 1, 2]", "bus.feetech_read_order"),
            (
                "feetech_read_order = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]",
                "bus.feetech_read_order",
            ),
            (
                "feetech_read_order = [200, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 14]",
                "bus.feetech_read_order",
            ),
        ] {
            let error = load_params(&format!("[bus]\nservo = \"feetech\"\n{keys}\n")).unwrap_err();
            assert!(error.contains(key), "{error}");
            assert!(load_params(&format!("[bus]\n{keys}\n")).is_ok(), "{keys}");
        }
        assert!(
            load_params("[bus]\nservo = \"feetech\"\nfeetech_kp = 8\nfeetech_kd = 2\n").is_ok()
        );
        let ordered = load_params(
            "[bus]\nservo = \"feetech\"\nfeetech_read_order = [1, 2, 3, 4, 5, 200, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]\n",
        )
        .unwrap();
        assert_eq!(ordered.bus.feetech_read_order[5], 200);
    }

    /// The labels an editor offers are exactly what the type accepts.
    #[test]
    fn every_servo_label_round_trips() {
        for label in SERVO_LABELS {
            let servo: Servo = toml::Value::String((*label).to_owned()).try_into().unwrap();
            assert_eq!(toml::Value::try_from(servo).unwrap().as_str(), Some(*label));
        }
    }

    /// With no limits written, every joint gets the trained model's range; a written one
    /// replaces its side only; and a range that is not one is refused by joint name.
    #[test]
    fn joint_limits_default_to_the_model_and_can_be_narrowed() {
        let c = parse(&with_joints(&all_joints())).unwrap();
        for (joint, (min, max)) in c.joints.iter().zip(DEFAULT_LIMITS_DEG) {
            assert!((joint.min - min.to_radians()).abs() < 1e-12);
            assert!((joint.max - max.to_radians()).abs() < 1e-12);
        }
        // The home pose a robot is ramped to is inside every default.
        let knee = JOINT_NAMES.iter().position(|&n| n == "left_knee").unwrap();
        let narrowed = with_joints(&all_joints()).replacen(
            "name = \"left_knee\"\n",
            "name = \"left_knee\"\nmax_deg = 70.0\n",
            1,
        );
        let c = parse(&narrowed).unwrap();
        assert!((c.joints[knee].max - 70f64.to_radians()).abs() < 1e-12);
        assert!((c.joints[knee].min + 90f64.to_radians()).abs() < 1e-12);

        for bad in [
            "min_deg = 80.0\nmax_deg = 70.0",
            "max_deg = 200.0",
            "min_deg = -181.0",
        ] {
            let text = with_joints(&all_joints()).replacen(
                "name = \"left_knee\"\n",
                &format!("name = \"left_knee\"\n{bad}\n"),
                1,
            );
            let e = parse(&text).unwrap_err();
            assert!(e.contains("left_knee") && e.contains("limits"), "{e}");
        }
    }
}
