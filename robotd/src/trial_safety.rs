//! Conservative bench-trial gates. Not a stability or current-limit guarantee.
use duck_control::{DEFAULT_POSITION, NUM_JOINTS, Sensors};
use std::time::Duration;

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
    targets
        .iter()
        .zip(previous)
        .zip(DEFAULT_POSITION)
        .all(|((&v, &old), home)| {
            v.is_finite() && (v - old).abs() <= 0.25 && (v - home).abs() <= 0.8
        })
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
    fn nonfinite_or_large_actions_are_refused() {
        let mut t = DEFAULT_POSITION;
        assert!(targets_valid(&t, &t));
        t[0] = 0.26;
        assert!(!targets_valid(&t, &DEFAULT_POSITION));
        t[0] = f64::NAN;
        assert!(!targets_valid(&t, &DEFAULT_POSITION));
    }
    #[test]
    fn home_requires_measured_stationary_joints_not_just_elapsed_time() {
        let mut s = Sensors::default();
        s.positions = DEFAULT_POSITION;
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
