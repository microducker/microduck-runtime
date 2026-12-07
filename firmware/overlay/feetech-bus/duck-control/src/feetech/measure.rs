//! Target schedules for `examples/feetech-measure.rs`: one joint moved about the home pose on a
//! timetable while the rest hold, for identifying how a servo follows a target.
//!
//! Only the timetables are here, as pure functions of time, so that the simulation that is
//! fitted against a recording can be given exactly the targets the robot was — the recording
//! carries them tick by tick, and these are what produced them.

use std::f64::consts::PI;

/// Seconds each step is held.
pub const STEP_HOLD_S: f64 = 1.5;
/// A step run, degrees from home: out and back at 10°, then at 20°, each side.
pub const STEP_DEG: [f64; 9] = [0.0, 10.0, 0.0, -10.0, 0.0, 20.0, 0.0, -20.0, 0.0];

/// Sine amplitude, degrees, and the frequencies run in order.
pub const SINE_DEG: f64 = 8.0;
pub const SINE_HZ: [f64; 4] = [1.0, 2.0, 3.0, 4.0];
/// Seconds of each frequency, and of home between them (and before the first, after the last).
pub const SINE_S: f64 = 5.0;
pub const SINE_REST_S: f64 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Schedule {
    /// Home, for this many seconds.
    Hold(f64),
    /// [`STEP_DEG`], this many times over.
    Step {
        runs: u32,
    },
    Sine,
}

/// Where the joint under test should be at one moment: its offset from home in radians, and a
/// label for the stretch of the timetable it belongs to.
#[derive(Debug, Clone, PartialEq)]
pub struct Point {
    pub offset: f64,
    pub segment: String,
}

impl Schedule {
    pub fn duration(&self) -> f64 {
        match *self {
            Schedule::Hold(seconds) => seconds,
            Schedule::Step { runs } => f64::from(runs) * STEP_DEG.len() as f64 * STEP_HOLD_S,
            Schedule::Sine => SINE_REST_S + SINE_HZ.len() as f64 * (SINE_S + SINE_REST_S),
        }
    }

    /// The largest offset either way, radians — checked against the joint's limits before
    /// anything moves.
    pub fn extent(&self) -> f64 {
        match self {
            Schedule::Hold(_) => 0.0,
            Schedule::Step { .. } => STEP_DEG
                .iter()
                .fold(0.0f64, |m, d| m.max(d.abs()))
                .to_radians(),
            Schedule::Sine => SINE_DEG.to_radians(),
        }
    }

    /// The target at `t` seconds into the schedule. Past the end it is home.
    pub fn at(&self, t: f64) -> Point {
        let home = |segment: &str| Point {
            offset: 0.0,
            segment: segment.to_owned(),
        };
        if t < 0.0 || t >= self.duration() {
            return home("end");
        }
        match *self {
            Schedule::Hold(_) => home("hold"),
            Schedule::Step { .. } => {
                let index = (t / STEP_HOLD_S) as usize;
                let (run, step) = (index / STEP_DEG.len(), index % STEP_DEG.len());
                let deg = STEP_DEG[step];
                Point {
                    offset: deg.to_radians(),
                    segment: format!("run{}-step{}-{deg:+}deg", run + 1, step + 1),
                }
            }
            Schedule::Sine => {
                let block = SINE_S + SINE_REST_S;
                let Some(t) = Some(t - SINE_REST_S).filter(|t| *t >= 0.0) else {
                    return home("rest");
                };
                let (index, within) = ((t / block) as usize, t % block);
                if within >= SINE_S {
                    return home("rest");
                }
                let hz = SINE_HZ[index];
                Point {
                    // Starts at zero and a whole number of cycles later ends there, so neither
                    // end of a block is a step.
                    offset: SINE_DEG.to_radians() * (2.0 * PI * hz * within).sin(),
                    segment: format!("sine-{hz}hz"),
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The step timetable is the one the measurement plan gives: nine 1.5 s holds a run, out to
    /// ±10° and ±20° with home between, repeated.
    #[test]
    fn the_step_schedule_is_nine_holds_a_run() {
        let s = Schedule::Step { runs: 3 };
        assert!((s.duration() - 40.5).abs() < 1e-9);
        assert!((s.extent() - 20f64.to_radians()).abs() < 1e-12);
        let deg = |t: f64| s.at(t).offset.to_degrees().round();
        assert_eq!(
            [0.1, 1.6, 3.1, 4.6, 6.1, 7.6, 9.1, 10.6, 12.1].map(deg),
            [0.0, 10.0, 0.0, -10.0, 0.0, 20.0, 0.0, -20.0, 0.0]
        );
        assert_eq!(s.at(1.6).segment, "run1-step2-+10deg");
        assert_eq!(s.at(13.5 + 10.6).segment, "run2-step8--20deg");
        assert_eq!(s.at(40.5).segment, "end");
        assert_eq!(s.at(40.5).offset, 0.0);
    }

    /// Four frequencies, five seconds each, a second of home around every one, and no jump at
    /// either end of a block — a step there would be a second experiment inside the first.
    #[test]
    fn the_sine_schedule_runs_each_frequency_between_rests() {
        let s = Schedule::Sine;
        assert!((s.duration() - 25.0).abs() < 1e-9);
        assert_eq!(s.at(0.5).segment, "rest");
        assert_eq!(s.at(1.0).segment, "sine-1hz");
        assert_eq!(s.at(6.5).segment, "rest");
        assert_eq!(s.at(7.0).segment, "sine-2hz");
        assert_eq!(s.at(19.5).segment, "sine-4hz");
        // A quarter cycle into 1 Hz is the peak.
        assert!((s.at(1.25).offset - 8f64.to_radians()).abs() < 1e-9);
        for start in [1.0, 7.0, 13.0, 19.0] {
            assert!(s.at(start).offset.abs() < 1e-9);
            assert!(s.at(start + SINE_S - 1e-6).offset.abs() < 1e-3);
        }
        let peak = (0..25_000)
            .map(|i| s.at(f64::from(i) * 0.001).offset.abs())
            .fold(0.0, f64::max);
        assert!(peak <= s.extent() + 1e-12);
    }
}
