//! Conservative bench-trial gates. Not a stability or current-limit guarantee.
use duck_control::{DEFAULT_POSITION, NUM_JOINTS, Sensors};
use std::time::Duration;

#[path = "walk_guard.rs"]
mod walk_guard;
pub use walk_guard::{WalkFrame, WalkGuard, WalkLimits, WalkTrace};

/// Bring policy output in over the same two-second scale as the verified home ramp.
pub const POLICY_ACTIVATION_RAMP: Duration = Duration::from_secs(2);

/// Blend the first policy targets from the already-issued hold pose over a bounded interval.
/// Finite-value checks still run on the resulting targets.
pub fn activation_ramp_targets(
    proposed: &[f64; NUM_JOINTS],
    anchor: &[f64; NUM_JOINTS],
    elapsed: Duration,
    duration: Duration,
) -> [f64; NUM_JOINTS] {
    let alpha = (elapsed.as_secs_f64() / duration.as_secs_f64()).clamp(0.0, 1.0);
    std::array::from_fn(|i| anchor[i] + alpha * (proposed[i] - anchor[i]))
}

/// Signed tracking error in model order; caller supplies the last issued target.
pub fn tracking_errors(
    previous_targets: &[f64; NUM_JOINTS],
    measured: &[f64; NUM_JOINTS],
) -> [f64; NUM_JOINTS] {
    std::array::from_fn(|i| previous_targets[i] - measured[i])
}

pub fn observation_valid(s: &Sensors) -> bool {
    s.positions
        .iter()
        .chain(s.velocities.iter())
        .chain(s.imu.gyro.iter())
        .chain(s.imu.gravity.iter())
        .chain(s.imu.quat.iter())
        .all(|v| v.is_finite())
        && s.positions.iter().all(|v| v.abs() <= std::f64::consts::TAU)
        && s.velocities.iter().all(|v| v.abs() < 150.0)
        && {
            let n = s.imu.quat.iter().map(|v| v * v).sum::<f64>();
            (0.8..=1.2).contains(&n)
        }
        && {
            let n = s.imu.gravity.iter().map(|v| v * v).sum::<f64>();
            (0.8..=1.2).contains(&n)
        }
}
pub fn home_measured(s: &Sensors) -> bool {
    s.positions
        .iter()
        .zip(DEFAULT_POSITION)
        .enumerate()
        .all(|(i, (&v, home))| {
            i == duck_control::model::MOUTH_INDEX
                || ((v - home).abs() <= 5.0_f64.to_radians()
                    && s.velocities[i].is_finite()
                    && s.velocities[i].abs() <= 0.5)
        })
}
pub fn targets_valid(targets: &[f64; NUM_JOINTS], previous: &[f64; NUM_JOINTS]) -> bool {
    target_violation(targets, previous).is_none()
}

/// Keep the rejected proposal, not the replacement hold pose, in fault reports.
pub fn target_violation(
    targets: &[f64; NUM_JOINTS],
    previous: &[f64; NUM_JOINTS],
) -> Option<String> {
    for i in 0..NUM_JOINTS {
        let (target, old, home) = (targets[i], previous[i], DEFAULT_POSITION[i]);
        let reason = if !target.is_finite() || !old.is_finite() {
            "non-finite target or previous target"
        } else {
            continue;
        };
        return Some(format!(
            "{} (id={}, index={}): {}; target={target:.6}, previous={old:.6}, home={home:.6}",
            duck_control::JOINT_NAMES[i],
            duck_control::model::JOINT_IDS[i],
            i,
            reason
        ));
    }
    None
}
/// Require distinct, recent low samples, not repeated polling of one cached measurement.
#[derive(Default)]
pub struct BatteryGate {
    last_stamp: u64,
    since: Option<Duration>,
    count: u32,
    last_at: Option<Duration>,
}
impl BatteryGate {
    pub fn update(&mut self, now: Duration, stamp: u64, raw: f64, smoothed: f64) -> bool {
        let fresh = stamp > 0
            && now.as_micros() as u64 >= stamp
            && (now.as_micros() as u64 - stamp) <= 2_000_000;
        if !fresh
            || !raw.is_finite()
            || !smoothed.is_finite()
            || raw <= 0.0
            || smoothed <= 0.0
            || raw > duck_control::BATTERY_EMPTY_V
            || smoothed > duck_control::BATTERY_EMPTY_V
        {
            self.since = None;
            self.count = 0;
            self.last_at = None;
            return false;
        }
        if stamp != self.last_stamp {
            if self
                .last_at
                .is_some_and(|at| now.saturating_sub(at) > Duration::from_secs(2))
            {
                self.since = None;
                self.count = 0;
            }
            self.since.get_or_insert(now);
            self.count += 1;
            self.last_stamp = stamp;
            self.last_at = Some(now);
        }
        self.count >= 3
            && self
                .since
                .is_some_and(|at| now.saturating_sub(at) >= Duration::from_secs(2))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tracking_preserves_joint_order_and_error_sign() {
        let targets = std::array::from_fn(|i| i as f64 * 0.1);
        let measured = std::array::from_fn(|i| targets[i] + if i % 2 == 0 { 0.02 } else { -0.03 });
        let errors = tracking_errors(&targets, &measured);
        for (i, error) in errors.into_iter().enumerate() {
            assert!((error - if i % 2 == 0 { -0.02 } else { 0.03 }).abs() < 1e-12);
        }
        assert_eq!(tracking_errors(&targets, &targets), [0.0; NUM_JOINTS]);
    }
    #[test]
    fn cached_low_or_stale_voltage_never_acts_like_three_samples() {
        let mut g = BatteryGate::default();
        for ms in [1, 500, 1000, 2000, 3000] {
            assert!(!g.update(Duration::from_millis(ms), 1, 5.9, 5.9));
        }
    }
    #[test]
    fn sustained_fresh_low_voltage_still_shuts_down() {
        let mut g = BatteryGate::default();
        for n in 1..=3 {
            assert_eq!(
                g.update(Duration::from_secs(n), n * 1_000_000, 5.9, 5.9),
                n == 3
            );
        }
    }
    #[test]
    fn recovery_or_invalid_voltage_clears_low_run() {
        let mut g = BatteryGate::default();
        assert!(!g.update(Duration::from_secs(1), 1_000_000, 5.9, 5.9));
        assert!(!g.update(Duration::from_secs(2), 2_000_000, f64::NAN, 5.9));
        assert!(!g.update(Duration::from_secs(3), 3_000_000, 5.9, 5.9));
        assert!(!g.update(Duration::from_secs(4), 4_000_000, 8.0, 7.0));
    }
    #[test]
    fn finite_actions_are_not_rejected_by_home_offset() {
        let mut t = DEFAULT_POSITION;
        assert!(targets_valid(&t, &t));
        t[0] = DEFAULT_POSITION[0] + 0.81;
        assert!(targets_valid(&t, &DEFAULT_POSITION));
        t[0] = f64::NAN;
        assert!(!targets_valid(&t, &DEFAULT_POSITION));
    }
    #[test]
    fn rejected_proposal_identifies_nonfinite_joint() {
        let mut target = DEFAULT_POSITION;
        target[0] = f64::INFINITY;
        let fault = target_violation(&target, &DEFAULT_POSITION).unwrap();
        assert!(fault.contains("id=20"));
        assert!(fault.contains("non-finite"));
        assert!(
            target_violation(&target, &target)
                .unwrap()
                .contains("non-finite")
        );
        target[0] = f64::NAN;
        assert!(
            target_violation(&target, &DEFAULT_POSITION)
                .unwrap()
                .contains("non-finite")
        );
    }
    #[test]
    fn recorded_home_deviations_do_not_disable_policy() {
        for (index, value) in [(13, 0.823818), (2, -1.269263), (3, -0.880421)] {
            let mut target = DEFAULT_POSITION;
            target[index] = value;
            assert!(targets_valid(&target, &DEFAULT_POSITION));
        }
    }
    #[test]
    fn large_steps_inside_home_envelope_are_not_rejected() {
        let mut previous = DEFAULT_POSITION;
        let mut target = DEFAULT_POSITION;
        previous[12] = -0.065008;
        target[12] = 0.279048;
        assert!(targets_valid(&target, &previous));
        previous[2] = -0.744045;
        target[2] = -0.404971;
        assert!(targets_valid(&target, &previous));
        target[0] += 0.8;
        previous[0] -= 0.8;
        assert!(targets_valid(&target, &previous));
        previous[0] = f64::NAN;
        assert!(!targets_valid(&target, &previous));
    }
    #[test]
    fn policy_activation_ramp_preserves_start_and_end_targets() {
        let mut proposed = DEFAULT_POSITION;
        proposed[3] = 0.287021;
        let at_start = activation_ramp_targets(
            &proposed,
            &DEFAULT_POSITION,
            Duration::ZERO,
            POLICY_ACTIVATION_RAMP,
        );
        assert_eq!(at_start, DEFAULT_POSITION);
        assert!(targets_valid(&at_start, &DEFAULT_POSITION));

        let after_one_tick = activation_ramp_targets(
            &proposed,
            &DEFAULT_POSITION,
            Duration::from_millis(20),
            POLICY_ACTIVATION_RAMP,
        );
        assert!((after_one_tick[3] - DEFAULT_POSITION[3]) < 0.25);
        assert!(targets_valid(&after_one_tick, &DEFAULT_POSITION));

        let complete = activation_ramp_targets(
            &proposed,
            &DEFAULT_POSITION,
            POLICY_ACTIVATION_RAMP,
            POLICY_ACTIVATION_RAMP,
        );
        assert_eq!(complete, proposed);
        assert!(target_violation(&proposed, &proposed).is_none());
    }
    #[test]
    fn home_requires_measured_stationary_joints_not_just_elapsed_time() {
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Sensors::default()
        };
        assert!(home_measured(&s));
        s.velocities[0] = 0.6;
        assert!(!home_measured(&s));
        s.velocities[0] = 0.0;
        s.positions[0] += 6.0_f64.to_radians();
        assert!(!home_measured(&s));
        s.positions[0] = f64::NAN;
        assert!(!home_measured(&s));
    }
}
