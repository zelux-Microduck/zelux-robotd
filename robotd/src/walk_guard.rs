//! HD1910 walk output guard. All angles, thresholds and bits use logical joint order.
use duck_control::{JOINT_NAMES, NUM_JOINTS};
use serde::Serialize;
use std::{collections::VecDeque, time::Duration};

type Joints = [f64; NUM_JOINTS];

/// An unset joint has no measured rate or tracking threshold. Absolute position
/// limits are enforced independently by the bus owner on every write.
#[derive(Debug, Default, Clone)]
pub struct WalkLimits {
    pub max_velocity_rad_s: [Option<f64>; NUM_JOINTS],
    pub max_tracking_error_rad: [Option<f64>; NUM_JOINTS],
    pub tracking_duration: Duration,
}

impl WalkLimits {
    pub fn validate(&self) -> Result<(), WalkViolation> {
        for i in 0..NUM_JOINTS {
            for limit in [self.max_velocity_rad_s[i], self.max_tracking_error_rad[i]]
                .into_iter()
                .flatten()
            {
                if !limit.is_finite() || limit <= 0.0 {
                    return Err(WalkViolation::InvalidLimit { joint: i });
                }
            }
        }
        if self.tracking_duration.is_zero()
            && self.max_tracking_error_rad.iter().any(Option::is_some)
        {
            return Err(WalkViolation::InvalidDuration);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, thiserror::Error)]
#[serde(tag = "reason", rename_all = "snake_case")]
pub enum WalkViolation {
    #[error("invalid walk limit for {}", JOINT_NAMES[*.joint])]
    InvalidLimit { joint: usize },
    #[error("walk tracking protection requires a positive duration")]
    InvalidDuration,
    #[error("walk guard requires a positive control period")]
    InvalidPeriod,
    #[error("non-finite walk target for {}", JOINT_NAMES[*.joint])]
    InvalidTarget { joint: usize },
    #[error("non-finite walk feedback for {}", JOINT_NAMES[*.joint])]
    InvalidFeedback { joint: usize },
    #[error("no fresh feedback or previously issued walk target")]
    NoFreshAnchor,
    #[error("walk tracking error for {}: {error_rad:.3} rad over {elapsed_ms} ms", JOINT_NAMES[*.joint])]
    Tracking {
        joint: usize,
        error_rad: f64,
        elapsed_ms: u64,
    },
}

#[derive(Debug)]
pub struct WalkStep {
    pub targets: Joints,
    pub rate_limited_mask: u16,
}

#[derive(Default)]
pub struct WalkGuard {
    last_sample_ns: Option<u64>,
    tracking_since_ns: [Option<u64>; NUM_JOINTS],
}

impl WalkGuard {
    /// Call when leaving walk, releasing torque, or entering maintenance.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// A failed write or a missing measurement breaks a consecutive series.
    pub fn interrupt_tracking(&mut self) {
        self.tracking_since_ns.fill(None);
    }

    /// Compare fresh feedback with the last successful, encoded write. This
    /// method never treats the new target it returns as a successful bus write.
    pub fn prepare(
        &mut self,
        now_ns: u64,
        period: Duration,
        feedback: Option<&Joints>,
        previous_issued: Option<&Joints>,
        requested: &Joints,
        limits: &WalkLimits,
    ) -> Result<WalkStep, WalkViolation> {
        if period.is_zero() {
            return Err(WalkViolation::InvalidPeriod);
        }
        limits.validate()?;
        for i in 0..NUM_JOINTS {
            if !requested[i].is_finite() || previous_issued.is_some_and(|p| !p[i].is_finite()) {
                return Err(WalkViolation::InvalidTarget { joint: i });
            }
            if feedback.is_some_and(|q| !q[i].is_finite()) {
                return Err(WalkViolation::InvalidFeedback { joint: i });
            }
        }
        let Some(feedback) =
            feedback.filter(|_| self.last_sample_ns.is_none_or(|stamp| now_ns > stamp))
        else {
            self.interrupt_tracking();
            return Ok(WalkStep {
                targets: *previous_issued.ok_or(WalkViolation::NoFreshAnchor)?,
                rate_limited_mask: 0,
            });
        };
        let elapsed = self
            .last_sample_ns
            .map(|stamp| Duration::from_nanos(now_ns - stamp));
        self.last_sample_ns = Some(now_ns);
        // A skipped cycle must neither accumulate extra travel budget nor count
        // as time spent continuously outside the tracking tolerance.
        if elapsed.is_none_or(|dt| dt >= period.saturating_mul(2)) || previous_issued.is_none() {
            self.interrupt_tracking();
        }
        let anchor = if elapsed.is_none() {
            feedback
        } else {
            previous_issued.unwrap_or(feedback)
        };
        let dt = elapsed.unwrap_or(period).min(period).as_secs_f64();
        let mut step = WalkStep {
            targets: *requested,
            rate_limited_mask: 0,
        };
        for i in 0..NUM_JOINTS {
            if let (Some(tolerance), Some(previous), Some(_)) =
                (limits.max_tracking_error_rad[i], previous_issued, elapsed)
            {
                let error = previous[i] - feedback[i];
                if error.abs() > tolerance {
                    let start = *self.tracking_since_ns[i].get_or_insert(now_ns);
                    let duration = Duration::from_nanos(now_ns - start);
                    if duration >= limits.tracking_duration {
                        return Err(WalkViolation::Tracking {
                            joint: i,
                            error_rad: error,
                            elapsed_ms: duration.as_millis() as u64,
                        });
                    }
                } else {
                    self.tracking_since_ns[i] = None;
                }
            }
            if let Some(rate) = limits.max_velocity_rad_s[i] {
                let travel = rate * dt;
                let bounded = requested[i].clamp(anchor[i] - travel, anchor[i] + travel);
                if bounded != requested[i] {
                    step.rate_limited_mask |= 1 << i;
                    step.targets[i] = bounded;
                }
            }
        }
        Ok(step)
    }
}

/// The sensor was sampled before this tick's write. Comparing feedback with
/// `previous_issued` avoids falsely treating the next requested goal as a miss.
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct WalkFrame {
    pub t_ns: u64,
    pub imu_ready: bool,
    pub requested_twist: [f64; 3],
    pub applied_twist: [f64; 3],
    pub requested: Joints,
    pub feedback: Option<Joints>,
    pub previous_issued: Option<Joints>,
    pub issued: Option<Joints>,
    pub rate_limited_mask: u16,
    pub range_limited_mask: u16,
    pub clamps_total: Option<u64>,
    pub violation: Option<WalkViolation>,
}

/// Five seconds at 50 Hz. Only requested RPC snapshots allocate after start.
pub struct WalkTrace(VecDeque<WalkFrame>);

impl WalkTrace {
    pub const CAPACITY: usize = 250;

    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn push(&mut self, frame: WalkFrame) {
        if self.0.len() == Self::CAPACITY {
            self.0.pop_front();
        }
        self.0.push_back(frame);
    }

    /// Use the oldest returned timestamp as the exclusive cursor for older samples.
    pub fn page(&self, before_ns: Option<u64>, limit: usize) -> Vec<WalkFrame> {
        let end = before_ns.map_or(self.0.len(), |before| {
            self.0.partition_point(|frame| frame.t_ns < before)
        });
        self.0
            .range(end.saturating_sub(limit)..end)
            .copied()
            .collect()
    }
}

impl Default for WalkTrace {
    fn default() -> Self {
        Self(VecDeque::with_capacity(Self::CAPACITY))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD: Duration = Duration::from_millis(20);
    const MS: u64 = 1_000_000;
    const ANKLE: usize = 4;
    const KNEE: usize = 13;

    fn joints(i: usize, value: f64) -> Joints {
        let mut q = [0.0; NUM_JOINTS];
        q[i] = value;
        q
    }

    // 05:56:33 of the Orange Pi walk trace. Synthetic thresholds below exercise
    // the mechanism only; none are calibration defaults for a real actuator.
    #[test]
    fn recorded_ankle_jump_is_bounded_from_the_encoded_goal() {
        let mut guard = WalkGuard::default();
        let mut limits = WalkLimits::default();
        limits.max_velocity_rad_s[ANKLE] = Some(2.0);
        let issued = joints(ANKLE, -0.6769074141114197);
        let request = joints(ANKLE, 0.14381218993874662);
        let feedback = joints(ANKLE, 0.7669903939428205);
        guard
            .prepare(10 * MS, PERIOD, Some(&issued), None, &issued, &limits)
            .unwrap();
        let step = guard
            .prepare(
                30 * MS,
                PERIOD,
                Some(&feedback),
                Some(&issued),
                &request,
                &limits,
            )
            .unwrap();
        assert!((step.targets[ANKLE] - (issued[ANKLE] + 0.04)).abs() < 1e-12);
        assert_eq!(step.rate_limited_mask, 1 << ANKLE);

        // A failed write left 'issued' in the servo. Do not advance from the
        // last proposed step, even after an arbitrarily long scheduler pause.
        guard.interrupt_tracking();
        let next = guard
            .prepare(
                350 * MS,
                PERIOD,
                Some(&feedback),
                Some(&issued),
                &request,
                &limits,
            )
            .unwrap();
        assert_eq!(next.targets, step.targets);
        let early = guard
            .prepare(
                355 * MS,
                PERIOD,
                Some(&feedback),
                Some(&issued),
                &request,
                &limits,
            )
            .unwrap();
        assert!((early.targets[ANKLE] - (issued[ANKLE] + 0.01)).abs() < 1e-12);
    }

    #[test]
    fn entering_walk_anchors_at_measured_pose_and_stale_frames_do_not_advance() {
        let q = joints(ANKLE, 0.5);
        let old = joints(ANKLE, -0.9);
        let request = [1.0; NUM_JOINTS];
        let mut limits = WalkLimits::default();
        limits.max_velocity_rad_s[ANKLE] = Some(1.0);
        let mut guard = WalkGuard::default();
        assert_eq!(
            guard
                .prepare(10 * MS, PERIOD, None, None, &request, &limits)
                .unwrap_err(),
            WalkViolation::NoFreshAnchor
        );
        let start = guard
            .prepare(20 * MS, PERIOD, Some(&q), Some(&old), &request, &limits)
            .unwrap();
        assert!((start.targets[ANKLE] - 0.52).abs() < 1e-12);
        assert_eq!(start.targets[KNEE], 1.0);
        for (ms, fresh) in [(20, true), (19, true), (40, false)] {
            let step = guard
                .prepare(
                    ms * MS,
                    PERIOD,
                    fresh.then_some(&q),
                    Some(&old),
                    &request,
                    &limits,
                )
                .unwrap();
            assert_eq!(step.targets, old);
        }
        guard.reset();
        let restart = guard
            .prepare(60 * MS, PERIOD, Some(&q), Some(&old), &request, &limits)
            .unwrap();
        assert_eq!(start.targets, restart.targets);
    }

    #[test]
    fn knee_tracking_trip_needs_continuous_fresh_errors_against_actual_writes() {
        let mut limits = WalkLimits::default();
        limits.max_tracking_error_rad[KNEE] = Some(0.8);
        limits.tracking_duration = Duration::from_millis(40);
        let mut guard = WalkGuard::default();
        let issued = joints(KNEE, 1.159549400251417);
        let feedback = joints(KNEE, -0.5583690067903734);
        // Request equals feedback each time; the earlier successful write was
        // elsewhere. Holding a stale sample, losing a write, or recovering
        // inside tolerance must not add time to this trip.
        for (ms, fresh, at_goal) in [
            (0, true, false),
            (20, true, false),
            (40, false, false),
            (60, true, false),
            (80, true, false),
            (100, true, true),
            (120, true, false),
            (160, true, false),
            (180, true, false),
        ] {
            let q = if at_goal { issued } else { feedback };
            guard
                .prepare(
                    ms * MS,
                    PERIOD,
                    fresh.then_some(&q),
                    Some(&issued),
                    &q,
                    &limits,
                )
                .unwrap();
        }
        guard.interrupt_tracking();
        for ms in [200, 220] {
            guard
                .prepare(
                    ms * MS,
                    PERIOD,
                    Some(&feedback),
                    Some(&issued),
                    &feedback,
                    &limits,
                )
                .unwrap();
        }
        let violation = guard
            .prepare(
                240 * MS,
                PERIOD,
                Some(&feedback),
                Some(&issued),
                &feedback,
                &limits,
            )
            .unwrap_err();
        assert_eq!(
            violation,
            WalkViolation::Tracking {
                joint: KNEE,
                error_rad: issued[KNEE] - feedback[KNEE],
                elapsed_ms: 40
            }
        );
    }

    #[test]
    fn invalid_numeric_inputs_and_unmeasured_limits_are_distinct() {
        let mut limits = WalkLimits::default();
        let q = [0.0; NUM_JOINTS];
        let mut guard = WalkGuard::default();
        assert_eq!(
            guard
                .prepare(0, PERIOD, Some(&q), None, &joints(KNEE, f64::NAN), &limits)
                .unwrap_err(),
            WalkViolation::InvalidTarget { joint: KNEE }
        );
        assert_eq!(
            guard
                .prepare(
                    0,
                    PERIOD,
                    Some(&joints(KNEE, f64::INFINITY)),
                    None,
                    &q,
                    &limits
                )
                .unwrap_err(),
            WalkViolation::InvalidFeedback { joint: KNEE }
        );
        assert_eq!(
            guard
                .prepare(
                    0,
                    PERIOD,
                    Some(&q),
                    Some(&joints(KNEE, f64::INFINITY)),
                    &q,
                    &limits
                )
                .unwrap_err(),
            WalkViolation::InvalidTarget { joint: KNEE }
        );
        let requested = [2.0; NUM_JOINTS];
        let passthrough = guard
            .prepare(0, PERIOD, Some(&q), None, &requested, &limits)
            .unwrap();
        assert_eq!(passthrough.targets, requested);
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            limits.max_velocity_rad_s[KNEE] = Some(value);
            assert_eq!(
                limits.validate(),
                Err(WalkViolation::InvalidLimit { joint: KNEE })
            );
        }
        limits.max_velocity_rad_s[KNEE] = None;
        limits.max_tracking_error_rad[KNEE] = Some(1.0);
        assert_eq!(limits.validate(), Err(WalkViolation::InvalidDuration));
    }

    #[test]
    fn trace_is_bounded_and_pages_do_not_repeat_frames() {
        let mut trace = WalkTrace::default();
        for n in 0..WalkTrace::CAPACITY + 7 {
            trace.push(WalkFrame {
                t_ns: n as u64,
                ..WalkFrame::default()
            });
        }
        let all = trace.page(None, usize::MAX);
        assert_eq!(all.len(), WalkTrace::CAPACITY);
        assert_eq!(all[0].t_ns, 7);
        assert_eq!(
            trace
                .page(Some(9), 5)
                .iter()
                .map(|s| s.t_ns)
                .collect::<Vec<_>>(),
            [7, 8]
        );
        assert!(trace.page(Some(7), 5).is_empty());
        assert!(trace.page(None, 0).is_empty());
    }
}
