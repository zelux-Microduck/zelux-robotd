//! Explicit, torque-preserving HD1910 parking. Progress follows fresh feedback.
use std::time::{Duration, Instant};

use duck_control::io::Sensors;
use duck_control::model::{DEFAULT_POSITION, MOUTH_INDEX, NUM_JOINTS};

type Pose = [f64; NUM_JOINTS];

pub enum Step {
    Holding(Pose),
    Home,
    Abort(&'static str),
}

pub struct Park {
    start: Instant,
    previous_tick: Instant,
    anchor: Pose,
    target: Pose,
    settled: u8,
    progress: Duration,
    ramp_duration: Duration,
    confirmed: u8,
}

impl Park {
    pub fn new(now: Instant, measured: Pose) -> Self {
        Self {
            start: now,
            previous_tick: now,
            anchor: measured,
            target: measured,
            settled: 0,
            progress: Duration::ZERO,
            ramp_duration: super::HOME_RAMP,
            confirmed: 0,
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
        if dt > Duration::from_millis(100) || now.duration_since(self.start) > super::HOME_RAMP * 2
        {
            return Step::Abort("parking paused or HOME feedback did not settle");
        }
        // Check the entry hold as well as the ramp so a sagging joint does not
        // fight its entry target while we wait for the gait to stop.
        if !s
            .positions
            .iter()
            .zip(self.target)
            .enumerate()
            .all(|(i, (q, goal))| i == MOUTH_INDEX || (q - goal).abs() <= 5_f64.to_radians())
        {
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
                self.anchor = s.positions;
                self.target = self.anchor;
                // At most 1 rad/s even if the gait stopped far from HOME.
                let max_travel = self
                    .anchor
                    .iter()
                    .zip(DEFAULT_POSITION)
                    .map(|(q, home)| (q - home).abs())
                    .fold(0.0_f64, f64::max);
                self.ramp_duration = super::HOME_RAMP.max(Duration::from_secs_f64(max_travel));
            }
            return Step::Holding(self.target);
        }
        if !body_still {
            return Step::Abort("body rotation interrupted parking");
        }
        self.progress = (self.progress + dt.min(Duration::from_millis(40))).min(self.ramp_duration);
        let blend = self.progress.as_secs_f64() / self.ramp_duration.as_secs_f64();
        self.target = std::array::from_fn(|i| {
            self.anchor[i] + blend * (DEFAULT_POSITION[i] - self.anchor[i])
        });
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
