//! Explicit, torque-preserving HD1910 parking. Progress follows fresh feedback.
use std::time::{Duration, Instant};

use duck_control::io::Sensors;
use duck_control::model::{DEFAULT_POSITION, JOINT_NAMES, MOUTH_INDEX, NUM_JOINTS};

type Pose = [f64; NUM_JOINTS];

const TRACKING_LIMIT: f64 = 5_f64.to_radians();
// Leave a degree between the planned lead and the measured-error trip point.
const STAND_LEAD: f64 = 4_f64.to_radians();
const STAND_STALL: Duration = Duration::from_millis(1500);

pub enum Step {
    Holding(Pose),
    Home,
    Abort(&'static str),
}

pub struct Park {
    start: Instant,
    previous_tick: Instant,
    last_advance: Instant,
    anchor: Pose,
    target: Pose,
    settled: u8,
    progress: Duration,
    ramp_duration: Duration,
    confirmed: u8,
    keep_anchor: bool,
}

impl Park {
    pub fn new(now: Instant, measured: Pose) -> Self {
        Self {
            start: now,
            previous_tick: now,
            last_advance: now,
            anchor: measured,
            target: measured,
            settled: 0,
            progress: Duration::ZERO,
            ramp_duration: super::HOME_RAMP,
            confirmed: 0,
            keep_anchor: false,
        }
    }

    pub fn from_stand_hold(now: Instant, target: Pose) -> Self {
        Self {
            keep_anchor: true,
            ..Self::new(now, target)
        }
    }

    pub fn tracking(target: &Pose, measured: &Pose) -> bool {
        measured
            .iter()
            .zip(target)
            .enumerate()
            .all(|(i, (q, goal))| i == MOUTH_INDEX || (q - goal).abs() <= TRACKING_LIMIT)
    }

    pub fn report_divergence(target: &Pose, measured: &Pose) {
        for (i, (&goal, &actual)) in target.iter().zip(measured).enumerate() {
            if i != MOUTH_INDEX && (goal - actual).abs() > TRACKING_LIMIT {
                tracing::warn!(
                    joint = JOINT_NAMES[i],
                    target_deg = goal.to_degrees(),
                    measured_deg = actual.to_degrees(),
                    "HOME tracking limit reached"
                );
            }
        }
    }

    pub fn step(&mut self, now: Instant, fresh: Option<&Sensors>) -> Step {
        let Some(s) = fresh else {
            return Step::Abort("parking lost fresh feedback");
        };
        let [gx, gy, gz] = s.imu.gravity;
        if !super::trial_safety::observation_valid(s)
            || gx.hypot(gy).atan2(-gz) > 10_f64.to_radians()
        {
            return Step::Abort("parking needs an upright robot with valid joint and IMU feedback");
        }
        let dt = now.saturating_duration_since(self.previous_tick);
        self.previous_tick = now;
        let timeout = if self.keep_anchor {
            Duration::from_secs(8)
        } else {
            super::HOME_RAMP * 2
        };
        if dt > Duration::from_millis(100) || now.duration_since(self.start) > timeout {
            return Step::Abort("parking paused or HOME feedback did not settle");
        }
        // Check the entry hold as well as the ramp so a sagging joint does not
        // fight its entry target while we wait for the gait to stop.
        if !Self::tracking(&self.target, &s.positions) {
            Self::report_divergence(&self.target, &s.positions);
            return Step::Abort("joint feedback diverged during parking");
        }
        let body_still = s.imu.gyro.iter().map(|v| v * v).sum::<f64>() <= 0.5 * 0.5;
        if self.settled < 3 {
            // Hold the entry measurement while the gait stops. Never queue a later
            // re-home on a moving robot that fails to settle in this short window.
            let still = body_still
                && s.velocities
                    .iter()
                    .enumerate()
                    .all(|(i, v)| i == MOUTH_INDEX || v.abs() <= 0.5);
            self.settled = if still { self.settled + 1 } else { 0 };
            if now.duration_since(self.start) > Duration::from_millis(500) {
                return Step::Abort("joint motion did not settle for parking");
            }
            if self.settled == 3 {
                if !self.keep_anchor {
                    self.anchor = s.positions;
                    self.target = self.anchor;
                }
                // At most 1 rad/s even if the gait stopped far from HOME.
                let max_travel = self
                    .anchor
                    .iter()
                    .zip(DEFAULT_POSITION)
                    .map(|(q, home)| (q - home).abs())
                    .fold(0.0_f64, f64::max);
                self.ramp_duration = super::HOME_RAMP.max(Duration::from_secs_f64(max_travel));
                self.last_advance = now;
            }
            return Step::Holding(self.target);
        }
        if !body_still {
            return Step::Abort("body rotation interrupted parking");
        }
        let mut advance = dt
            .min(Duration::from_millis(40))
            .min(self.ramp_duration - self.progress);
        let mut limiting_joint = None;
        if self.keep_anchor {
            for (i, (&home, &anchor)) in DEFAULT_POSITION.iter().zip(&self.anchor).enumerate() {
                let travel = home - anchor;
                if i == MOUTH_INDEX || travel == 0.0 {
                    continue;
                }
                // Use the remaining headroom even when a full tick would not fit.
                // A proportional actuator under gravity can hold a small, steady error.
                let lead = (self.target[i] - s.positions[i]) * travel.signum();
                let speed = travel.abs() / self.ramp_duration.as_secs_f64();
                let seconds = (STAND_LEAD - lead).max(0.0) / speed;
                if seconds < advance.as_secs_f64() {
                    advance = Duration::from_secs_f64(seconds);
                    limiting_joint = Some(i);
                }
            }
        }
        if advance.is_zero()
            && let Some(i) = limiting_joint
        {
            if now.duration_since(self.last_advance) >= STAND_STALL {
                tracing::warn!(
                    joint = JOINT_NAMES[i],
                    target_deg = self.target[i].to_degrees(),
                    measured_deg = s.positions[i].to_degrees(),
                    home_deg = DEFAULT_POSITION[i].to_degrees(),
                    "stand-up HOME trajectory stalled waiting for joint"
                );
                return Step::Abort("joint feedback diverged during parking");
            }
            return Step::Holding(self.target);
        }
        self.progress += advance;
        let blend = self.progress.as_secs_f64() / self.ramp_duration.as_secs_f64();
        self.target = std::array::from_fn(|i| {
            self.anchor[i] + blend * (DEFAULT_POSITION[i] - self.anchor[i])
        });
        self.last_advance = now;
        if self.progress == self.ramp_duration && super::trial_safety::home_measured(s) {
            self.confirmed += 1;
            if self.confirmed == 3 {
                return Step::Home;
            }
        } else {
            self.confirmed = 0;
        }
        Step::Holding(self.target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folded_stand_sample() -> Sensors {
        // Measured on the supported robot after the failed upright request.
        let degrees: Pose = [
            -18.46, -22.41, -15.47, -9.14, 64.51, -66.18, -82.27, -55.46, 8.17, -0.79, 11.69,
            -0.35, -17.67, -67.32, -73.48,
        ];
        Sensors {
            positions: degrees.map(f64::to_radians),
            ..Default::default()
        }
    }

    #[test]
    fn stand_from_a_folded_pose_waits_for_delayed_feedback_then_reaches_home() {
        let start = Instant::now();
        let mut s = folded_stand_sample();
        let mut park = Park::from_stand_hold(start, s.positions);
        // Six ticks of simulated servo lag. A time-only ramp from these angles
        // already exceeds the five-degree tracking guard before the head moves.
        let mut delay = std::collections::VecDeque::from([s.positions; 6]);
        let mut waited = false;
        for tick in 0..400 {
            let old = park.target;
            let previous_progress = park.progress;
            match park.step(start + Duration::from_millis(20 * tick), Some(&s)) {
                Step::Holding(q) => {
                    assert!(Park::tracking(&q, &s.positions));
                    waited |= park.progress < park.ramp_duration
                        && !previous_progress.is_zero()
                        && q == old;
                    delay.push_back(q);
                    let measured = delay.pop_front().unwrap();
                    s.velocities = std::array::from_fn(|i| (measured[i] - s.positions[i]) / 0.02);
                    s.positions = measured;
                }
                Step::Home => {
                    assert!(waited && super::super::trial_safety::home_measured(&s));
                    return;
                }
                Step::Abort(reason) => panic!("tick {tick}: {reason}"),
            }
        }
        panic!("HOME never confirmed");
    }

    #[test]
    fn loaded_head_uses_a_partial_waypoint_and_does_not_block_both_legs() {
        let start = Instant::now();
        let mut s = folded_stand_sample();
        // The real head held -69.96 degrees against a -66.78 degree command.
        // Apply that measured offset as a synthetic steady load, not as a motor model.
        let head = duck_control::model::joint_index("head_pitch").unwrap();
        let load = 3.18_f64.to_radians();
        s.positions[head] = -66.78_f64.to_radians();
        let mut park = Park::from_stand_hold(start, s.positions);
        s.positions[head] -= load;
        for tick in 0..400 {
            match park.step(start + Duration::from_millis(20 * tick), Some(&s)) {
                Step::Holding(q) => {
                    assert!((q[head] - s.positions[head]).abs() <= STAND_LEAD + 1e-8);
                    s.positions = q;
                    s.positions[head] -= load;
                }
                Step::Home => {
                    assert!((s.positions[13] - DEFAULT_POSITION[13]).abs() < 1e-8);
                    return;
                }
                Step::Abort(reason) => panic!("tick {tick}: {reason}"),
            }
        }
        panic!("a steady head offset prevented HOME");
    }

    #[test]
    fn blocked_joint_stops_the_stand_ramp_and_cannot_confirm_home() {
        let start = Instant::now();
        let mut s = folded_stand_sample();
        let fixed = s.positions[13];
        let mut park = Park::from_stand_hold(start, s.positions);
        for tick in 0..105 {
            match park.step(start + Duration::from_millis(20 * tick), Some(&s)) {
                Step::Holding(q) => {
                    assert!((q[13] - fixed).abs() <= STAND_LEAD + 1e-8);
                    s.positions = q;
                    s.positions[13] = fixed;
                }
                Step::Abort("joint feedback diverged during parking") => return,
                _ => panic!("blocked knee should prevent standing"),
            }
        }
        panic!("stalled joint did not stop recovery");
    }

    #[test]
    fn stationary_upright_feedback_ramps_from_the_measured_pose_and_confirms_home() {
        let start = Instant::now();
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        s.positions[3] += 0.5;
        let first = s.positions;
        let mut park = Park::new(start, first);
        for i in 0..120 {
            match park.step(start + Duration::from_millis(20 * i), Some(&s)) {
                Step::Holding(target) => {
                    if i <= 2 {
                        assert_eq!(target, first);
                    }
                    assert!((target[3] - s.positions[3]).abs() < 0.011);
                    s.positions = target;
                }
                Step::Home => {
                    assert!(i >= 100);
                    return;
                }
                Step::Abort(reason) => panic!("{reason}"),
            }
        }
        panic!("the ramp did not finish");
    }

    #[test]
    fn lost_feedback_tilt_motion_and_blocked_joint_abort_parking() {
        let start = Instant::now();
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        assert!(matches!(
            Park::new(start, s.positions).step(start, None),
            Step::Abort(_)
        ));
        s.imu.gravity = [1.0, 0.0, 0.0];
        assert!(matches!(
            Park::new(start, s.positions).step(start, Some(&s)),
            Step::Abort(_)
        ));
        s.imu.gravity = [0.0, 0.0, -1.0];
        s.velocities[3] = 1.0;
        let mut park = Park::new(start, s.positions);
        for i in 0..=25 {
            assert!(matches!(
                park.step(start + Duration::from_millis(20 * i), Some(&s)),
                Step::Holding(_)
            ));
        }
        assert!(matches!(
            park.step(start + Duration::from_millis(520), Some(&s)),
            Step::Abort(_)
        ));
        s.velocities[3] = 0.0;
        let mut park = Park::new(start, s.positions);
        for i in 0..3 {
            park.step(start + Duration::from_millis(20 * i), Some(&s));
        }
        s.positions[3] += 0.4;
        assert!(matches!(
            park.step(start + Duration::from_millis(60), Some(&s)),
            Step::Abort(_)
        ));
    }

    #[test]
    fn a_long_tick_cannot_jump_the_ramp_or_resume_stale_parking() {
        let start = Instant::now();
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        s.positions[3] += 3.0;
        let mut park = Park::new(start, s.positions);
        for i in 0..3 {
            park.step(start + Duration::from_millis(i * 20), Some(&s));
        }
        let Step::Holding(q) = park.step(start + Duration::from_millis(120), Some(&s)) else {
            panic!("ramp")
        };
        assert!((q[3] - s.positions[3]).abs() <= 0.040001);
        assert!(matches!(
            park.step(start + Duration::from_millis(240), Some(&s)),
            Step::Abort(_)
        ));
    }
}
