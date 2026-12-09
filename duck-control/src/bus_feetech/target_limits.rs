use std::collections::BTreeMap;
use std::f64::consts::TAU;

use super::{STEPS_PER_REV, raw_to_rad};
use crate::io::{IoError, JointTargets, JointWriteReceipt, Result};
use crate::model::{JOINT_NAMES, MOUTH_CLOSED, MOUTH_INDEX, MOUTH_OPEN, NUM_JOINTS};

#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct JointRange {
    min_rad: f64,
    max_rad: f64,
    min_step: i32,
    max_step: i32,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Hd1910JointLimits([JointRange; NUM_JOINTS]);

impl Hd1910JointLimits {
    pub(super) fn new(
        measured_deg: &BTreeMap<String, [f64; 2]>,
    ) -> std::result::Result<Self, String> {
        for name in measured_deg.keys() {
            if !JOINT_NAMES.contains(&name.as_str()) {
                return Err(format!(
                    "unknown joint in bus.feetech.measured_limits_deg: {name}"
                ));
            }
        }
        let model = kinematics::Model::alpha();
        let mut ranges = [JointRange::default(); NUM_JOINTS];
        for (i, &name) in JOINT_NAMES.iter().enumerate() {
            let (mut min_rad, mut max_rad) = if i == MOUTH_INDEX {
                (MOUTH_CLOSED, MOUTH_OPEN)
            } else {
                model
                    .joint_index(name)
                    .and_then(|j| model.joint_range(j))
                    .ok_or_else(|| format!("missing alpha joint range for {name}"))?
            };
            if let Some(&[lower, upper]) = measured_deg.get(name) {
                if !lower.is_finite() || !upper.is_finite() || lower >= upper {
                    return Err(format!(
                        "invalid measured limits for {name}: {lower}..{upper} degrees"
                    ));
                }
                min_rad = min_rad.max(lower.to_radians());
                max_rad = max_rad.min(upper.to_radians());
            }
            // Round the endpoints inward. Rounding a limited angle to its nearest
            // count can otherwise place the actual command outside the measured travel.
            let min_step = (min_rad * (STEPS_PER_REV / TAU)).ceil() as i32;
            let max_step = (max_rad * (STEPS_PER_REV / TAU)).floor() as i32;
            if min_rad >= max_rad || min_step > max_step || min_step < -2047 || max_step > 2047 {
                return Err(format!(
                    "no usable single-turn joint travel for {name}: {min_rad}..{max_rad} rad"
                ));
            }
            ranges[i] = JointRange {
                min_rad,
                max_rad,
                min_step,
                max_step,
            };
        }
        Ok(Self(ranges))
    }

    pub(super) fn encode(
        &self,
        targets: &JointTargets,
        directions: &[f64; NUM_JOINTS],
        clamps_total: u64,
    ) -> Result<([u16; NUM_JOINTS], JointWriteReceipt)> {
        let mut raw = [0; NUM_JOINTS];
        let mut written = JointWriteReceipt {
            positions: [0.0; NUM_JOINTS],
            clamped: [false; NUM_JOINTS],
            clamps_total,
        };
        for (i, &requested) in targets.positions.iter().enumerate() {
            if !requested.is_finite() {
                return Err(IoError::Bus(format!(
                    "non-finite HD1910 goal for {}",
                    JOINT_NAMES[i]
                )));
            }
            let range = self.0[i];
            let bounded = requested.clamp(range.min_rad, range.max_rad);
            let desired_step = (bounded * (STEPS_PER_REV / TAU)).round() as i32;
            let step = desired_step.clamp(range.min_step, range.max_step);
            raw[i] = (2048 + step * directions[i] as i32) as u16;
            written.positions[i] = raw_to_rad(raw[i], directions[i]);
            written.clamped[i] = bounded != requested;
            written.clamps_total = written
                .clamps_total
                .saturating_add(u64::from(written.clamped[i]));
        }
        Ok((raw, written))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incident_hip_and_ankle_are_limited_and_knee_tracking_is_a_separate_fault() {
        let measured = BTreeMap::from([("right_ankle".to_owned(), [-70.0, 70.0])]);
        let limits = Hd1910JointLimits::new(&measured).unwrap();
        let mut target = JointTargets::new([0.0; NUM_JOINTS]);
        target.positions[1] = -59.5_f64.to_radians();
        target.positions[13] = 66.4_f64.to_radians();
        target.positions[14] = -120.2_f64.to_radians();
        for direction in [-1.0, 1.0] {
            let (raw, receipt) = limits
                .encode(&target, &[direction; NUM_JOINTS], 11)
                .unwrap();
            for (i, limit_deg) in [(1, -22.0), (14, -70.0)] {
                assert!(receipt.clamped[i]);
                let actual_deg = receipt.positions[i].to_degrees();
                assert!((limit_deg..limit_deg + 360.0 / STEPS_PER_REV).contains(&actual_deg));
                assert_eq!(receipt.positions[i], raw_to_rad(raw[i], direction));
            }
            assert!(!receipt.clamped[13]);
            assert_eq!(receipt.clamps_total, 13);
        }
        target.positions[14] = f64::NAN;
        assert!(limits.encode(&target, &[1.0; NUM_JOINTS], 0).is_err());
    }

    #[test]
    fn measured_bounds_can_only_narrow_model_travel_and_must_contain_a_count() {
        let named = |name: &str, bounds| BTreeMap::from([(name.to_owned(), bounds)]);
        for bounds in [[2.0, 1.0], [30.0, 40.0], [0.01, 0.02], [0.0, f64::NAN]] {
            assert!(Hd1910JointLimits::new(&named("left_hip_roll", bounds)).is_err());
        }
        assert!(Hd1910JointLimits::new(&named("left_side", [-1.0, 1.0])).is_err());
        assert_eq!(
            Hd1910JointLimits::new(&named("left_hip_roll", [-180.0, 180.0])).unwrap(),
            Hd1910JointLimits::new(&BTreeMap::new()).unwrap()
        );
    }

    // Previously issued targets from one drive session, sampled once a second.
    // This replays the wire encoder; it is not a simulation of the robot's response.
    #[test]
    fn logged_walk_targets_are_bounded_by_model_and_optional_measured_travel() {
        let fixture = include_str!("../../tests/fixtures/hd1910-gait-targets-deg.csv");
        let mut lines = fixture.lines();
        let slots: Vec<_> = lines
            .next()
            .unwrap()
            .split(',')
            .map(|name| crate::model::joint_index(name).unwrap())
            .collect();
        assert_eq!(slots.len(), 10);
        for (measured, ankle_min) in [
            (BTreeMap::new(), -90.0),
            (
                BTreeMap::from([("right_ankle".to_owned(), [-70.0, 70.0])]),
                -70.0,
            ),
        ] {
            let limits = Hd1910JointLimits::new(&measured).unwrap();
            let mut clamps_total = 0;
            let mut clipped_frames = 0;
            let mut frames = 0;
            for line in lines.clone() {
                let values: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
                assert_eq!(values.len(), slots.len());
                let mut targets = JointTargets::new([0.0; NUM_JOINTS]);
                for (&slot, deg) in slots.iter().zip(values) {
                    targets.positions[slot] = deg.to_radians();
                }
                let (raw, written) = limits
                    .encode(&targets, &[-1.0; NUM_JOINTS], clamps_total)
                    .unwrap();
                assert!(written.positions[14].to_degrees() >= ankle_min - 1e-10);
                for (i, &count) in raw.iter().enumerate() {
                    assert_eq!(raw_to_rad(count, -1.0), written.positions[i]);
                }
                if written.clamped.contains(&true) {
                    clipped_frames += 1;
                }
                clamps_total = written.clamps_total;
                frames += 1;
            }
            assert_eq!((frames, clipped_frames, clamps_total), (39, 9, 11));
        }
    }
}
