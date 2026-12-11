//! Operator-requested ground recovery. Only the control loop advances physical transitions.
use super::{park, trial_safety};
use crate::params;
use duck_control::{DEFAULT_POSITION, NUM_JOINTS, Sensors};
use duck_ipc_proto::GroundRecoveryStatus;
use std::time::{Duration, Instant};

pub fn limits(walk: &trial_safety::WalkLimits, rising: bool) -> trial_safety::WalkLimits {
    let mut limits = walk.clone();
    let bound = Duration::from_millis(300);
    limits.tracking_duration = if limits.tracking_duration.is_zero() {
        bound
    } else {
        limits.tracking_duration.min(bound)
    };
    limits.ground_catch_up_mask = 0;
    for leg in [0, 1, 2, 3, 4, 10, 11, 12, 13, 14] {
        let tolerance = limits.max_tracking_error_rad[leg].unwrap_or(0.35).min(0.35);
        limits.max_tracking_error_rad[leg] = Some(tolerance);
        if rising && tolerance == 0.35 && limits.tracking_duration == bound {
            limits.ground_catch_up_mask |= 1 << leg;
        }
    }
    limits
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    Assessing,
    Recovering,
    Confirming,
    Standing,
    Failed,
}

pub enum Step {
    None,
    Hold([f64; NUM_JOINTS]),
    Policy,
    HandOff,
    Abort,
}

pub struct Recovery {
    id: u64,
    phase: Phase,
    posture: Option<&'static str>,
    reason: Option<String>,
    handoff: bool,
    walk_ready: bool,
    policy_active: bool,
    policy_settled: bool,
    started: Instant,
    last_tick: Option<Instant>,
    stable_from: Option<Instant>,
    park: Option<park::Park>,
    pub(super) entry_hold: Option<[f64; NUM_JOINTS]>,
    pub(super) activation_duration: Duration,
}

// Body frame: +X forward, +Y left, +Z up. Match unambiguous faces only.
fn posture(s: &Sensors) -> &'static str {
    let [x, y, z] = s.imu.gravity;
    let norm = x.hypot(y).hypot(z);
    if -z / norm >= 10f64.to_radians().cos() {
        return "upright";
    }
    use params::GroundPosture::{LeftSide, Prone, RightSide, Supine};
    for face in [Prone, Supine, LeftSide, RightSide] {
        if face.alignment(s.imu.gravity) / norm >= 30f64.to_radians().cos() {
            return face.name();
        }
    }
    "unknown"
}

fn still(s: &Sensors) -> bool {
    s.imu.gyro.iter().map(|v| v * v).sum::<f64>() <= 0.25
        && s.velocities.iter().all(|v| v.abs() <= 0.5)
}

impl Recovery {
    pub fn stopped_static_hold(
        &self,
        now: Instant,
        issued: Option<[f64; NUM_JOINTS]>,
        feedback: Option<&(Instant, Sensors)>,
        current: Option<&Sensors>,
    ) -> Option<[f64; NUM_JOINTS]> {
        if self.entry_hold.is_some() {
            return self.entry_hold;
        }
        let (at, sample) = feedback?;
        issued.filter(|goal| {
            now.saturating_duration_since(*at) <= Duration::from_millis(100)
                && trial_safety::observation_valid(sample)
                && posture(sample) == "upright"
                && still(sample)
                && park::Park::tracking(goal, &sample.positions)
                && current.is_none_or(|s| park::Park::tracking(goal, &s.positions))
        })
    }
}

impl Default for Recovery {
    fn default() -> Self {
        Self {
            id: 0,
            phase: Phase::Idle,
            posture: None,
            reason: None,
            handoff: false,
            walk_ready: false,
            policy_active: false,
            policy_settled: false,
            started: Instant::now(),
            last_tick: None,
            stable_from: None,
            park: None,
            entry_hold: None,
            activation_duration: trial_safety::POLICY_ACTIVATION_RAMP,
        }
    }
}

impl Recovery {
    pub fn status(&self) -> GroundRecoveryStatus {
        GroundRecoveryStatus {
            request_id: self.id,
            phase: match self.phase {
                Phase::Idle => "idle",
                Phase::Assessing => "assessing",
                Phase::Recovering => "recovering",
                Phase::Confirming => "confirming",
                Phase::Standing => "standing",
                Phase::Failed => "failed",
            }
            .into(),
            posture: self.posture.map(str::to_owned),
            reason: if self.standing() && !self.walk_ready {
                Some("walking requires a loaded HD1910 walking policy at 50 Hz".into())
            } else {
                self.reason.clone()
            },
            walk_ready: self.walk_ready,
            policy_active: self.policy_active,
        }
    }
    pub fn id(&self) -> u64 {
        self.id
    }
    pub fn standing(&self) -> bool {
        self.phase == Phase::Standing
    }
    pub fn recovering_from_ground(&self) -> bool {
        self.phase == Phase::Recovering
    }
    pub fn policy_issued(&mut self, id: u64, issued: bool, settled: bool) {
        if self.id != id {
            return;
        }
        self.policy_active = issued && self.active();
        self.policy_settled = self.policy_active && settled;
    }

    pub fn active(&self) -> bool {
        !matches!(self.phase, Phase::Idle | Phase::Failed)
    }

    pub fn blocks_drive(&self) -> bool {
        self.phase != Phase::Idle
    }

    pub fn expire_stale_feedback(&mut self, now: Instant) {
        if self.active()
            && now.saturating_duration_since(self.last_tick.unwrap_or(self.started))
                > Duration::from_millis(100)
        {
            self.fail("ground recovery control samples interrupted");
        }
    }

    pub fn begin(&mut self, now: Instant) -> Result<GroundRecoveryStatus, &'static str> {
        if !self.active() {
            // Fit JavaScript's exact integer range and distinguish requests across daemon restarts.
            if self.id == 0 {
                let mut seed = [0u8; 8];
                getrandom::fill(&mut seed).map_err(|_| "cannot allocate stand-up request ID")?;
                self.id = u64::from_le_bytes(seed) & ((1u64 << 48) - 1);
            }
            self.id += 1;
            self.phase = Phase::Assessing;
            self.activation_duration = trial_safety::POLICY_ACTIVATION_RAMP;
            self.reason = None;
            self.posture = None;
            self.started = now;
            self.last_tick = None;
            self.stable_from = None;
            self.handoff = false;
            self.walk_ready = false;
            self.policy_active = false;
            self.policy_settled = false;
            self.park = None;
            self.entry_hold = None;
        }
        Ok(self.status())
    }

    pub fn fail(&mut self, reason: &str) {
        if self.active() {
            tracing::warn!(request_id = self.id, phase = self.status().phase, posture = ?self.posture, reason, "stand-up request stopped");
            self.phase = Phase::Failed;
            self.reason = Some(reason.into());
            self.park = None;
            self.handoff = false;
            self.walk_ready = false;
            self.policy_active = false;
        }
    }

    pub fn fail_request(&mut self, id: u64, reason: &str) {
        if id == self.id {
            self.fail(reason);
        }
    }

    pub fn clear(&mut self) {
        self.entry_hold = None;
        self.phase = Phase::Idle;
        self.reason = None;
        self.posture = None;
        self.park = None;
        self.handoff = false;
        self.walk_ready = false;
        self.policy_active = false;
    }

    pub fn request_drive(&mut self, id: Option<u64>) -> bool {
        self.expire_stale_feedback(Instant::now());
        if !self.walk_ready || self.handoff || id != Some(self.id) {
            return false;
        }
        self.handoff = true;
        true
    }

    // Called only for a successful write of this request's first zero-speed walk frame.
    pub fn complete_handoff(&mut self, id: u64) -> bool {
        self.expire_stale_feedback(Instant::now());
        if id == self.id && self.standing() && self.handoff && self.walk_ready {
            self.clear();
            return true;
        }
        false
    }

    fn sustained(&mut self, now: Instant, condition: bool, window: Duration) -> bool {
        if !condition {
            self.stable_from = None;
            return false;
        }
        now.saturating_duration_since(*self.stable_from.get_or_insert(now)) >= window
    }

    fn abort(&mut self, why: &str) -> Step {
        self.fail(why);
        Step::Abort
    }

    pub fn step(
        &mut self,
        now: Instant,
        sample: Option<&Sensors>,
        policy_ready: bool,
        config: &params::GroundRecoveryParams,
    ) -> Step {
        if !self.active() {
            return Step::None;
        }
        let Some(s) = sample.filter(|s| trial_safety::observation_valid(s)) else {
            return self.abort("ground recovery lost fresh IMU or joint feedback");
        };
        self.expire_stale_feedback(now);
        if !self.active() {
            return Step::Abort;
        }
        self.last_tick = Some(now);
        if self.phase != Phase::Standing
            && now.saturating_duration_since(self.started) > Duration::from_secs(15)
        {
            return self.abort("ground recovery timed out");
        }
        let p = posture(s);
        let balance = config.active_balance();
        if balance && !policy_ready {
            return self.abort("active balance requires a loaded HD1910 walking policy at 50 Hz");
        }
        let support_stable = if balance {
            let legs = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14];
            legs.into_iter()
                .all(|i| (s.positions[i] - DEFAULT_POSITION[i]).abs() <= 0.35)
        } else {
            trial_safety::home_measured(s)
        };
        match self.phase {
            Phase::Assessing => {
                let require_match = config
                    .measured_starts
                    .iter()
                    .any(|(face, start)| face.name() == p && start.require_match);
                let measured = if p == "unknown" || require_match {
                    config.measured_start(s.imu.gravity)
                } else {
                    None
                };
                let fallback = if require_match { "unknown" } else { p };
                let p = measured.map_or(fallback, params::GroundPosture::name);
                if self.posture != Some(p) {
                    self.stable_from = None;
                    self.posture = Some(p);
                }
                if !self.sustained(now, still(s), Duration::from_millis(200)) {
                    return Step::None;
                }
                self.stable_from = None;
                if p != "upright" {
                    if config.verified_postures.is_empty() {
                        return self.abort("no ground recovery posture is enabled");
                    }
                    if !config.supports(p) {
                        return self.abort("this starting posture has no verified ground recovery");
                    }
                    if !policy_ready {
                        return self.abort("ground recovery requires the HD1910 walking policy");
                    }
                    self.phase = Phase::Recovering;
                    if let Some(ms) =
                        measured.and_then(|face| config.measured_starts[&face].activation_ms)
                    {
                        self.activation_duration = Duration::from_millis(ms);
                    }
                    self.entry_hold = None;
                    return Step::Policy;
                }
                self.start_standby(now, s, balance)
            }
            Phase::Recovering => {
                if !policy_ready {
                    return self.abort("ground recovery policy unavailable");
                }
                if self.sustained(now, p == "upright" && still(s), Duration::from_millis(200)) {
                    self.start_standby(now, s, balance)
                } else {
                    Step::Policy
                }
            }
            Phase::Confirming => {
                if p != "upright" {
                    return self.abort("body tilted before standing was confirmed");
                }
                if let Some(park) = self.park.as_mut() {
                    match park.step(now, Some(s)) {
                        park::Step::Holding(q) => return Step::Hold(q),
                        park::Step::Abort(why) => return self.abort(why),
                        park::Step::Home => {
                            self.park = None;
                            self.stable_from = None;
                        }
                    }
                }
                if !balance && !support_stable {
                    return self.abort("joint feedback moved away from the confirmed HOME hold");
                }
                if self.sustained(
                    now,
                    still(s) && support_stable && (!balance || self.policy_settled),
                    Duration::from_millis(500),
                ) {
                    self.phase = Phase::Standing;
                    self.walk_ready = policy_ready && (!balance || self.policy_active);
                }
                if balance {
                    Step::Policy
                } else {
                    Step::Hold(DEFAULT_POSITION)
                }
            }
            Phase::Standing => {
                if p != "upright" || !still(s) || !support_stable {
                    return self.abort("standing posture lost; stand up again");
                }
                if balance && !self.policy_settled {
                    return self.abort("balance policy interrupted before handoff");
                }
                // A continuously issued zero-speed velstand is already the walking
                // controller. This handoff grants fresh input, not a new policy start.
                self.walk_ready = policy_ready
                    && if balance {
                        self.policy_active
                    } else {
                        trial_safety::home_measured(s)
                    };
                if self.handoff {
                    if !self.walk_ready {
                        return self
                            .abort("standing controller or measured stance lost before handoff");
                    }
                    Step::HandOff
                } else if balance {
                    Step::Policy
                } else {
                    Step::Hold(DEFAULT_POSITION)
                }
            }
            Phase::Idle | Phase::Failed => Step::None,
        }
    }

    fn start_standby(&mut self, now: Instant, s: &Sensors, balance: bool) -> Step {
        self.phase = Phase::Confirming;
        self.stable_from = None;
        if balance {
            self.entry_hold = None;
            return Step::Policy;
        }
        // This sample can precede torque enable. Even joints already near HOME must
        // settle under torque and follow the measured-to-HOME ramp before confirmation.
        let target = self.entry_hold.unwrap_or(s.positions);
        if !park::Park::tracking(&target, &s.positions) {
            park::Park::report_divergence(&target, &s.positions);
            self.entry_hold = None;
            return self.abort("joint feedback diverged during parking");
        }
        self.entry_hold = None;
        self.park = Some(park::Park::from_stand_hold(now, target));
        Step::Hold(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use params::{GroundPosture, GroundRecoveryParams, GroundStandby};

    fn stand_config(balance: bool) -> GroundRecoveryParams {
        GroundRecoveryParams {
            standby: if balance {
                GroundStandby::ActiveBalance
            } else {
                GroundStandby::JointHold
            },
            ..Default::default()
        }
    }

    #[test]
    fn fresh_samples_gate_each_transition_and_ground_permissions_are_per_posture() {
        let t = Instant::now();
        for (gravity, name) in [
            ([1., 0., 0.], "prone"),
            ([-1., 0., 0.], "supine"),
            ([0., 1., 0.], "left_side"),
            ([0., -1., 0.], "right_side"),
            ([0., 0., 1.], "unknown"),
        ] {
            let mut s = Sensors {
                positions: DEFAULT_POSITION,
                ..Default::default()
            };
            s.imu.gravity = gravity;
            for allowed in [false, true] {
                let mut config = stand_config(false);
                if allowed {
                    let face = match name {
                        "prone" => GroundPosture::Prone,
                        "supine" => GroundPosture::Supine,
                        "left_side" => GroundPosture::LeftSide,
                        _ => GroundPosture::RightSide,
                    };
                    config.verified_postures.insert(face);
                }
                let mut r = Recovery::default();
                let id = r.begin(t).unwrap().request_id;
                assert!(!r.request_drive(Some(id)));
                for i in 0..=11 {
                    let step = r.step(t + Duration::from_millis(i * 20), Some(&s), true, &config);
                    if i < 10 {
                        assert!(matches!(step, Step::None));
                    }
                }
                let status = r.status();
                assert_eq!(status.posture.as_deref(), Some(name));
                if !allowed {
                    assert_eq!(
                        status.reason.as_deref(),
                        Some("no ground recovery posture is enabled")
                    );
                } else if name == "unknown" {
                    assert_eq!(
                        status.reason.as_deref(),
                        Some("this starting posture has no verified ground recovery")
                    );
                }
                assert_eq!(
                    status.phase,
                    if allowed && name != "unknown" {
                        "recovering"
                    } else {
                        "failed"
                    }
                );
            }
        }
    }

    fn standing(t: Instant, balance: bool) -> (Recovery, Sensors, u64) {
        let mut r = Recovery::default();
        let start = t - Duration::from_secs(3);
        let id = r.begin(start).unwrap().request_id;
        let s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        for i in 0..=150 {
            let now = start + Duration::from_millis(20 * i);
            let step = r.step(now, Some(&s), true, &stand_config(balance));
            r.policy_issued(id, matches!(step, Step::Policy), true);
            assert_eq!(r.begin(now).unwrap().request_id, id);
        }
        assert_eq!(r.status().phase, "standing");
        assert!(r.status().walk_ready);
        (r, s, id)
    }

    #[test]
    fn measured_natural_right_side_starts_only_after_stillness_and_cannot_confirm_standing() {
        let t = Instant::now();
        let g = [-0.613107, -0.776095, 0.147568];
        let mut sample = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        sample.imu.gravity = g;
        assert_eq!(posture(&sample), "unknown");
        let mut config = stand_config(true);
        config.verified_postures.insert(GroundPosture::RightSide);
        config.measured_starts.insert(
            GroundPosture::RightSide,
            params::MeasuredGroundStart {
                gravity: g,
                activation_ms: Some(1000),
                require_match: false,
            },
        );
        let mut r = Recovery::default();
        let id = r.begin(t).unwrap().request_id;
        for tick in 0..35 {
            sample.imu.gyro[0] = if tick < 3 { 1.0 } else { 0.0 };
            let step = r.step(
                t + Duration::from_millis(tick * 20),
                Some(&sample),
                true,
                &config,
            );
            if tick < 13 {
                assert!(matches!(step, Step::None));
            } else {
                assert!(matches!(step, Step::Policy));
            }
            r.policy_issued(id, matches!(step, Step::Policy), true);
        }
        let status = r.status();
        assert_eq!(status.posture.as_deref(), Some("right_side"));
        assert_eq!(r.activation_duration, Duration::from_secs(1));
        assert_eq!(status.phase, "recovering");
        assert!(!status.walk_ready);
    }

    #[test]
    fn a_required_supine_reference_controls_admission_and_blend_only_for_that_face() {
        let t = Instant::now();
        let reference = [-0.996878, -0.026720, -0.074299];
        let mut cfg = stand_config(true);
        cfg.verified_postures
            .extend([GroundPosture::Supine, GroundPosture::Prone]);
        cfg.measured_starts.insert(
            GroundPosture::Supine,
            params::MeasuredGroundStart {
                gravity: reference,
                activation_ms: Some(1000),
                require_match: true,
            },
        );
        for (gravity, phase, ms) in [
            (reference, "recovering", 1000),
            ([-0.98, 0.2, 0.], "failed", 2000),
            ([1., 0., 0.], "recovering", 2000),
        ] {
            let mut s = Sensors {
                positions: DEFAULT_POSITION,
                ..Default::default()
            };
            s.imu.gravity = gravity;
            let mut r = Recovery::default();
            r.begin(t).unwrap();
            for tick in 0..=10 {
                r.step(t + Duration::from_millis(tick * 20), Some(&s), true, &cfg);
            }
            assert_eq!(r.status().phase, phase);
            assert_eq!(r.activation_duration, Duration::from_millis(ms));
        }
    }

    #[test]
    fn retry_under_load_keeps_the_issued_target_across_settling_and_a_dropped_frame() {
        let mut recovery = Recovery::default();
        let mut now = Instant::now();
        let mut issued = DEFAULT_POSITION;
        issued[3] += 15_f64.to_radians();
        let mut sample = Sensors {
            positions: issued,
            ..Default::default()
        };
        for _ in 0..4 {
            recovery.begin(now).unwrap();
            recovery.entry_hold = Some(issued);
            sample.positions = issued;
            sample.positions[3] += 3_f64.to_radians();
            for tick in 0..14 {
                match recovery.step(now, Some(&sample), true, &stand_config(false)) {
                    Step::None => assert!(tick < 10),
                    Step::Hold(target) => assert_eq!(target, issued),
                    _ => panic!("unexpected step while settling"),
                }
                now += Duration::from_millis(20);
            }
            let last_good = (now - Duration::from_millis(20), sample);
            assert!(matches!(
                recovery.step(now, None, true, &stand_config(false)),
                Step::Abort
            ));
            assert!(!recovery.status().walk_ready);
            assert!(!recovery.request_drive(Some(recovery.id())));
            assert_eq!(
                recovery.stopped_static_hold(now, Some(issued), Some(&last_good), None),
                Some(issued)
            );
            assert_eq!(
                recovery.stopped_static_hold(
                    now + Duration::from_millis(120),
                    Some(issued),
                    Some(&last_good),
                    None
                ),
                None
            );
            sample.positions[3] += 5_f64.to_radians();
            assert_eq!(
                recovery.stopped_static_hold(now, Some(issued), Some(&last_good), Some(&sample)),
                None
            );
        }
        recovery.begin(now).unwrap();
        recovery.entry_hold = Some(issued);
        for _ in 0..150 {
            sample.positions = issued;
            sample.positions[3] += 3_f64.to_radians();
            match recovery.step(now, Some(&sample), true, &stand_config(false)) {
                Step::None => {}
                Step::Hold(target) => issued = target,
                _ => panic!("uninterrupted retry must reach HOME"),
            }
            now += Duration::from_millis(20);
        }
        assert_eq!(issued, DEFAULT_POSITION);
        assert!(recovery.status().walk_ready);
    }

    #[test]
    fn upright_start_near_home_settles_after_torque_before_confirming() {
        let start = Instant::now();
        let mut r = Recovery::default();
        r.begin(start).unwrap();
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        let knee = 3;
        s.positions[knee] += 3_f64.to_radians();
        assert!(trial_safety::home_measured(&s));
        for tick in 0..150 {
            // Enabling torque can briefly change velocity and move a joint outside
            // the HOME window while it is still tracking its entry hold.
            if tick == 11 {
                s.positions[knee] += 3_f64.to_radians();
                s.velocities[knee] = 0.6;
                assert!(!trial_safety::home_measured(&s));
            }
            let step = r.step(
                start + Duration::from_millis(20 * tick),
                Some(&s),
                true,
                &stand_config(false),
            );
            match step {
                Step::None if tick < 10 => {}
                Step::Hold(q) => {
                    assert!((q[knee] - s.positions[knee]).abs() <= 4_f64.to_radians());
                    s.positions = q;
                }
                _ => panic!("unexpected recovery step at {tick}: {:?}", r.status()),
            }
            if tick < 100 {
                assert!(!r.status().walk_ready);
            }
            s.velocities[knee] = 0.0;
        }
        assert_eq!(r.status().phase, "standing");
        assert!(r.status().walk_ready);
        assert_eq!(s.positions, DEFAULT_POSITION);
    }

    #[test]
    fn standing_is_monitored_and_only_matching_new_drive_transfers() {
        let t = Instant::now();
        for balance in [false, true] {
            let (mut r, s, id) = standing(t, balance);
            assert!(!r.request_drive(None));
            assert!(!r.request_drive(Some(id - 1)));
            assert!(r.request_drive(Some(id)));
            assert!(matches!(
                r.step(
                    t + Duration::from_millis(20),
                    Some(&s),
                    true,
                    &stand_config(balance)
                ),
                Step::HandOff
            ));
            assert!(!r.complete_handoff(id - 1));
            assert!(r.complete_handoff(id));
            assert_eq!(r.status().phase, "idle");
            assert!(!r.request_drive(Some(id)));
            let (mut r, mut s, id) = standing(t, balance);
            assert!(r.request_drive(Some(id)));
            s.imu.gravity = [0., 1., 0.];
            assert!(matches!(
                r.step(
                    t + Duration::from_millis(20),
                    Some(&s),
                    true,
                    &stand_config(balance)
                ),
                Step::Abort
            ));
            assert!(!r.status().walk_ready);
            assert!(matches!(
                r.step(
                    t + Duration::from_millis(40),
                    Some(&s),
                    true,
                    &stand_config(balance)
                ),
                Step::None
            ));
            assert_ne!(r.begin(t + Duration::from_secs(1)).unwrap().request_id, id);
        }
    }

    #[test]
    fn missing_feedback_and_an_interrupted_balance_policy_revoke_readiness() {
        let t = Instant::now();
        let (mut r, s, id) = standing(t, true);
        assert!(r.request_drive(Some(id)));
        r.policy_issued(id, false, false);
        assert!(matches!(
            r.step(
                t + Duration::from_millis(20),
                Some(&s),
                true,
                &stand_config(true)
            ),
            Step::Abort
        ));
        let (mut r, _, _) = standing(t, false);
        assert!(matches!(
            r.step(
                t + Duration::from_millis(20),
                None,
                true,
                &stand_config(false)
            ),
            Step::Abort
        ));
        let (mut stalled, _, id) = standing(t - Duration::from_secs(2), true);
        assert!(!stalled.request_drive(Some(id)));
        assert_eq!(stalled.status().phase, "failed");
        let (mut writing, s, id) = standing(t, true);
        assert!(writing.request_drive(Some(id)));
        assert!(matches!(
            writing.step(
                t + Duration::from_millis(20),
                Some(&s),
                true,
                &stand_config(true)
            ),
            Step::HandOff
        ));
        writing.fail_request(id, "driver session released before write receipt");
        assert!(!writing.complete_handoff(id));
    }

    #[test]
    fn side_start_runs_zero_command_policy_before_home_and_keeps_it_through_handoff() {
        let start = Instant::now();
        for (face, sign) in [
            (GroundPosture::LeftSide, 1.0),
            (GroundPosture::RightSide, -1.0),
        ] {
            let mut config = stand_config(true);
            config.verified_postures.insert(face);
            let mut r = Recovery::default();
            let id = r.begin(start).unwrap().request_id;
            let mut s = Sensors {
                positions: DEFAULT_POSITION,
                ..Default::default()
            };
            s.positions[3] += 0.2;
            s.imu.gravity = [0., sign, 0.];
            for tick in 0..170 {
                let now = start + Duration::from_millis(tick * 20);
                if tick == 120 {
                    s.imu.gravity = [0., 0., -1.];
                }
                let step = r.step(now, Some(&s), true, &config);
                if tick < 10 {
                    assert!(matches!(step, Step::None));
                } else {
                    assert!(matches!(step, Step::Policy));
                    r.policy_issued(id, true, tick >= 110);
                }
                if tick < 150 {
                    assert!(!r.status().walk_ready);
                }
            }
            assert!(!trial_safety::home_measured(&s));
            assert!(r.status().walk_ready && r.status().policy_active);
            assert!(r.request_drive(Some(id)));
            assert!(matches!(
                r.step(start + Duration::from_millis(3400), Some(&s), true, &config),
                Step::HandOff
            ));
        }
    }

    #[test]
    fn active_balance_can_hand_the_same_running_gait_a_stable_non_home_pose() {
        let t = Instant::now();
        let mut s = Sensors {
            positions: DEFAULT_POSITION,
            ..Default::default()
        };
        s.positions[3] += 0.11;
        assert!(!trial_safety::home_measured(&s));
        let mut r = Recovery::default();
        let id = r.begin(t).unwrap().request_id;
        for i in 0..110 {
            let step = r.step(
                t + Duration::from_millis(20 * i),
                Some(&s),
                true,
                &stand_config(true),
            );
            r.policy_issued(id, matches!(step, Step::Policy), i >= 80);
            if i < 105 {
                assert!(
                    !r.status().walk_ready,
                    "readiness must follow a full window at unblended policy output"
                );
            }
        }
        assert!(r.request_drive(Some(id)));
        assert!(matches!(
            r.step(
                t + Duration::from_millis(2200),
                Some(&s),
                true,
                &stand_config(true)
            ),
            Step::HandOff
        ));
        assert!(r.complete_handoff(id));
        assert!(!r.request_drive(Some(id)));
    }

    #[test]
    fn recovery_tracking_is_per_leg_joint_and_retains_stricter_walk_limits() {
        let mut walk = trial_safety::WalkLimits::default();
        walk.max_tracking_error_rad[4] = Some(0.2);
        walk.tracking_duration = Duration::from_millis(200);
        assert_eq!(limits(&walk, true).ground_catch_up_mask, 0);
        walk.tracking_duration = Duration::from_millis(300);
        let limits = limits(&walk, true);
        assert_eq!(limits.max_tracking_error_rad[4], Some(0.2));
        assert_eq!(limits.ground_catch_up_mask & (1 << 4), 0);
        let feedback = DEFAULT_POSITION;
        let mut guard = trial_safety::WalkGuard::default();
        for i in 0..30 {
            let mut receipt = feedback;
            receipt[if i < 12 { 3 } else { 4 }] += 0.36;
            let result = guard.prepare(
                i * 20_000_000,
                Duration::from_millis(20),
                Some(&feedback),
                Some(&receipt),
                &receipt,
                &limits,
            );
            if i < 27 {
                assert!(
                    result.is_ok(),
                    "different joints cannot accumulate one tracking error"
                );
            } else {
                assert!(result.is_err());
                break;
            }
        }
    }
}
