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
    /// Set only for legs using the default lying-recovery tracking threshold.
    pub ground_catch_up_mask: u16,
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
    pub recovery_paced_mask: u16,
}

pub struct WalkGuard {
    last_sample_ns: Option<u64>,
    tracking_since_ns: [Option<u64>; NUM_JOINTS],
    catch_up_history: VecDeque<TrackingSample>,
    catch_up_since_ns: [Option<u64>; NUM_JOINTS],
    recovery_paced_mask: u16,
}

struct TrackingSample {
    ns: u64,
    feedback: Joints,
    issued: Joints,
}

// At 50 Hz, eight samples cover the 100 ms window including scheduling jitter.
const HISTORY_SAMPLES: usize = 8;
const PROGRESS_WINDOW_NS: u64 = 100_000_000;
const PROGRESS_RAD: f64 = 2f64.to_radians();

impl Default for WalkGuard {
    fn default() -> Self {
        Self {
            last_sample_ns: None,
            tracking_since_ns: [None; NUM_JOINTS],
            catch_up_history: VecDeque::with_capacity(HISTORY_SAMPLES),
            catch_up_since_ns: [None; NUM_JOINTS],
            recovery_paced_mask: 0,
        }
    }
}

impl TrackingSample {
    fn progressing(&self, joint: usize, since: u64, actual: f64, error: f64) -> bool {
        let old_error = self.issued[joint] - self.feedback[joint];
        self.ns >= since
            && old_error.signum() == error.signum()
            && old_error.abs() - error.abs() >= PROGRESS_RAD
            && (actual - self.feedback[joint]) * error.signum() >= PROGRESS_RAD
    }
}

impl WalkGuard {
    /// Call when leaving walk, releasing torque, or entering maintenance.
    pub fn reset(&mut self) {
        self.last_sample_ns = None;
        self.interrupt_tracking();
    }

    /// A failed write or a missing measurement breaks a consecutive series.
    pub fn interrupt_tracking(&mut self) {
        self.tracking_since_ns.fill(None);
        self.catch_up_history.clear();
        self.catch_up_since_ns.fill(None);
        self.recovery_paced_mask = 0;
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
                recovery_paced_mask: 0,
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
            recovery_paced_mask: 0,
        };
        if limits.ground_catch_up_mask == 0 {
            self.catch_up_history.clear();
            self.catch_up_since_ns.fill(None);
            self.recovery_paced_mask = 0;
        }
        let window = self
            .catch_up_history
            .iter()
            .rposition(|s| now_ns - s.ns >= PROGRESS_WINDOW_NS);
        for i in 0..NUM_JOINTS {
            if let (Some(tolerance), Some(previous), Some(_)) =
                (limits.max_tracking_error_rad[i], previous_issued, elapsed)
            {
                let error = previous[i] - feedback[i];
                let allow_catch_up = limits.ground_catch_up_mask & (1 << i) != 0;
                if error.abs() > tolerance {
                    let start = *self.tracking_since_ns[i].get_or_insert(now_ns);
                    let start = self.catch_up_since_ns[i].unwrap_or(start);
                    let duration = Duration::from_nanos(now_ns - start);
                    if allow_catch_up
                        && duration + Duration::from_nanos(PROGRESS_WINDOW_NS)
                            >= limits.tracking_duration
                    {
                        self.recovery_paced_mask |= 1 << i;
                    }
                    if duration >= limits.tracking_duration {
                        let progressing = allow_catch_up
                            && duration < limits.tracking_duration.saturating_mul(2)
                            && window.is_some_and(|k| {
                                self.catch_up_history[k].progressing(i, start, feedback[i], error)
                            });
                        if !progressing {
                            return Err(WalkViolation::Tracking {
                                joint: i,
                                error_rad: error,
                                elapsed_ms: duration.as_millis() as u64,
                            });
                        }
                        self.catch_up_since_ns[i] = Some(start);
                    }
                } else {
                    self.tracking_since_ns[i] = None;
                    // A shallow dip breaks a strict streak, but cannot renew a grace period.
                    if self.catch_up_since_ns[i].is_some()
                        && (tolerance - error.abs() >= PROGRESS_RAD
                            || window.is_some_and(|k| {
                                self.catch_up_history
                                    .iter()
                                    .skip(k)
                                    .all(|s| (s.issued[i] - s.feedback[i]).abs() <= tolerance)
                            }))
                    {
                        self.catch_up_since_ns[i] = None;
                    }
                }
                if self.recovery_paced_mask & (1 << i) != 0 {
                    // Hold an already lagging goal when the policy asks for more travel
                    // in the same direction. On resumption leave a small lead above
                    // tolerance so a stationary servo still trips the tracking timer.
                    let advance = requested[i] - previous[i];
                    let room = if error.abs() > tolerance {
                        0.0
                    } else {
                        tolerance + PROGRESS_RAD - error.abs()
                    };
                    if advance * error >= 0.0 && advance.abs() > room {
                        step.targets[i] = previous[i] + advance.signum() * room;
                        step.recovery_paced_mask |= 1 << i;
                    } else {
                        self.recovery_paced_mask &= !(1 << i);
                    }
                }
            }
            if let Some(rate) = limits.max_velocity_rad_s[i] {
                let travel = rate * dt;
                let bounded = step.targets[i].clamp(anchor[i] - travel, anchor[i] + travel);
                if bounded != step.targets[i] {
                    step.rate_limited_mask |= 1 << i;
                    step.targets[i] = bounded;
                }
            }
        }
        if limits.ground_catch_up_mask != 0
            && let Some(issued) = previous_issued
        {
            if self.catch_up_history.len() == HISTORY_SAMPLES {
                self.catch_up_history.pop_front();
            }
            self.catch_up_history.push_back(TrackingSample {
                ns: now_ns,
                feedback: *feedback,
                issued: *issued,
            });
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
    pub recovery_paced_mask: u16,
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

    #[test]
    fn left_side_replay_allows_the_moving_hip_but_stops_the_same_commands_with_a_stuck_hip() {
        const HIP: usize = 2; // STS ID 22
        let trace = include_str!("../tests/fixtures/left-side-recovery-tracking.csv");
        let mut rows = trace.lines();
        let mut header = rows.next().unwrap().split(',');
        assert_eq!(header.next(), Some("elapsed_ns"));
        for field in ["feedback", "previous_issued"] {
            for joint in JOINT_NAMES {
                assert_eq!(header.next().unwrap(), format!("{field}_{joint}"));
            }
        }
        let rising = crate::ground_recovery::limits(&WalkLimits::default(), true);
        let strict = crate::ground_recovery::limits(&WalkLimits::default(), false);
        let mut moving = WalkGuard::default();
        let mut original = WalkGuard::default();
        let mut jammed = WalkGuard::default();
        let mut frozen_hip = None;
        assert_eq!(rows.clone().count(), 73);
        for (frame, row) in rows.enumerate() {
            let mut fields = row.split(',');
            let ns = fields.next().unwrap().parse::<u64>().unwrap();
            let mut angles = || -> Joints {
                std::array::from_fn(|_| {
                    fields.next().unwrap().parse::<f64>().unwrap() * std::f64::consts::TAU / 4096.0
                })
            };
            let q = angles();
            let issued = angles();
            assert!(fields.next().is_none());
            let mut stuck = q;
            if frame >= 57 {
                stuck[HIP] = *frozen_hip.get_or_insert(q[HIP]);
            }
            moving
                .prepare(ns, PERIOD, Some(&q), Some(&issued), &issued, &rising)
                .unwrap();
            let baseline = original.prepare(ns, PERIOD, Some(&q), Some(&issued), &issued, &strict);
            let frozen = jammed.prepare(ns, PERIOD, Some(&stuck), Some(&issued), &issued, &rising);
            for result in [baseline, frozen] {
                if frame == 72 {
                    assert!(matches!(
                        result,
                        Err(WalkViolation::Tracking {
                            joint: HIP,
                            elapsed_ms: 300,
                            ..
                        })
                    ));
                } else {
                    result.unwrap();
                }
            }
        }
    }

    fn first_recovery_fault(
        sample: impl Fn(usize) -> (f64, f64),
        strict_from: Option<usize>,
    ) -> (usize, u64) {
        let rising = crate::ground_recovery::limits(&WalkLimits::default(), true);
        let strict = crate::ground_recovery::limits(&WalkLimits::default(), false);
        let mut guard = WalkGuard::default();
        for tick in 0..45 {
            let (position, error) = sample(tick);
            let q = joints(KNEE, position);
            let issued = joints(KNEE, position + error);
            let limits = if strict_from.is_some_and(|at| tick >= at) {
                &strict
            } else {
                &rising
            };
            if let Err(e) = guard.prepare(
                tick as u64 * 20 * MS,
                PERIOD,
                Some(&q),
                Some(&issued),
                &issued,
                limits,
            ) {
                let WalkViolation::Tracking {
                    joint: KNEE,
                    elapsed_ms,
                    ..
                } = e
                else {
                    panic!("{e}")
                };
                return (tick, elapsed_ms);
            }
        }
        panic!("no tracking fault");
    }

    #[test]
    fn moving_hip_replay_paces_the_next_write_and_still_detects_a_jam() {
        const HIP: usize = 2;
        const TICK: f64 = std::f64::consts::TAU / 4096.0;
        let limits = crate::ground_recovery::limits(&WalkLimits::default(), true);
        let trace = include_str!("../tests/fixtures/left-hip-moving-target.csv");
        // Compare the former real receipts and a replay feeding the newly encoded
        // writes back to the guard. Sensor positions remain the measured trace.
        for sign in [1.0, -1.0] {
            let mut recorded = WalkGuard::default();
            let mut paced = WalkGuard::default();
            let mut jammed = WalkGuard::default();
            let (mut receipt, mut jammed_receipt) = (None, None);
            let mut paced_frames = 0;
            let mut frozen = None;
            for (i, row) in trace.lines().skip(1).enumerate() {
                let mut fields = row.split(',');
                let ns = fields.next().unwrap().parse().unwrap();
                let q = joints(
                    HIP,
                    sign * TICK * fields.next().unwrap().parse::<f64>().unwrap(),
                );
                let old = fields
                    .next()
                    .unwrap()
                    .parse::<f64>()
                    .ok()
                    .map(|v| joints(HIP, sign * TICK * v));
                let want = joints(HIP, sign * fields.next().unwrap().parse::<f64>().unwrap());
                let baseline = recorded.prepare(ns, PERIOD, Some(&q), old.as_ref(), &want, &limits);
                let step = paced
                    .prepare(ns, PERIOD, Some(&q), receipt.as_ref(), &want, &limits)
                    .unwrap();
                paced_frames += usize::from(step.recovery_paced_mask != 0);
                let encode =
                    |step: WalkStep| joints(HIP, (step.targets[HIP] / TICK).round() * TICK);
                receipt = Some(encode(step));
                let stuck = if i >= 35 { *frozen.get_or_insert(q) } else { q };
                let stall = jammed.prepare(
                    ns,
                    PERIOD,
                    Some(&stuck),
                    jammed_receipt.as_ref(),
                    &want,
                    &limits,
                );
                if i == 51 {
                    for result in [baseline, stall] {
                        assert!(matches!(
                            result,
                            Err(WalkViolation::Tracking {
                                joint: HIP,
                                elapsed_ms: 319,
                                ..
                            })
                        ));
                    }
                } else {
                    baseline.unwrap();
                    jammed_receipt = Some(encode(stall.unwrap()));
                }
            }
            assert!(paced_frames > 0);
        }
    }

    #[test]
    fn recovery_requires_both_directed_travel_and_closing_error() {
        let closing = |i: usize| 1.2 - 0.01 * i as f64;
        assert_eq!(first_recovery_fault(|i| (0., closing(i)), None), (16, 300));
        assert_eq!(
            first_recovery_fault(|i| (-0.02 * i as f64, closing(i)), None),
            (16, 300)
        );
        assert_eq!(
            first_recovery_fault(|i| (0.02 * i as f64, 0.5 + 0.01 * i as f64), None),
            (16, 300)
        );
        // A jam developing mid-grace is caught as soon as the recent window loses progress.
        assert_eq!(
            first_recovery_fault(|i| (0.02 * i.min(16) as f64, closing(i)), None),
            (20, 380)
        );
    }

    #[test]
    fn grace_expires_even_with_progress_and_ends_on_confirmation() {
        let progressing = |i: usize| (0.02 * i as f64, 1.2 - 0.01 * i as f64);
        assert_eq!(first_recovery_fault(progressing, None), (31, 600));
        assert_eq!(first_recovery_fault(progressing, Some(17)), (17, 320));
        // Briefly crossing the tolerance cannot buy another 300 ms.
        let shallow_dip = |i| {
            if i == 17 {
                (0.34, 0.34)
            } else {
                progressing(i)
            }
        };
        assert_eq!(first_recovery_fault(shallow_dip, None), (22, 420));
        assert_eq!(first_recovery_fault(shallow_dip, Some(18)), (33, 300));
        // Settling just inside tolerance for 100 ms earns a fresh tracking interval.
        let settled = |i| match i {
            17..=23 => (0.34, 0.34),
            24.. => (0.34, 0.5),
            _ => progressing(i),
        };
        assert_eq!(first_recovery_fault(settled, None), (39, 300));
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
