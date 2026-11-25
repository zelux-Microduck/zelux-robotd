//! Pins the reviewed HD1910 export semantics without copying licensed model weights here.
use duck_control::imu::ImuData;
use duck_control::model::{DEFAULT_POSITION, JOINT_NAMES, MOUTH_INDEX};
use duck_control::obs::{Command, Observation};

#[test]
fn hd1910_export_joint_order_and_home_match_the_runtime() {
    let expected = [
        "left_hip_yaw",
        "left_hip_roll",
        "left_hip_pitch",
        "left_knee",
        "left_ankle",
        "neck_pitch",
        "head_pitch",
        "head_yaw",
        "head_roll",
        "right_hip_yaw",
        "right_hip_roll",
        "right_hip_pitch",
        "right_knee",
        "right_ankle",
    ];
    let home = [
        0.0, -0.0873, -0.4579, -0.0049, 0.453, 0.3491, 0.3491, 0.0, 0.0, 0.0, 0.0873, 0.4579,
        0.0049, -0.453,
    ];
    let indices: Vec<_> = (0..15).filter(|&i| i != MOUTH_INDEX).collect();
    for (a, &joint) in indices.iter().enumerate() {
        assert_eq!(JOINT_NAMES[joint], expected[a]);
        assert_eq!(DEFAULT_POSITION[joint], home[a]);
    }
    let previous = std::array::from_fn(|i| i as f32 / 10.0);
    let observation = Observation::build(
        &ImuData {
            gyro: [1.0, 2.0, 3.0],
            gravity: [0.0, 0.0, -1.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        },
        &DEFAULT_POSITION,
        &[0.0; 15],
        &DEFAULT_POSITION,
        &previous,
        &Command::default(),
    );
    assert_eq!(
        &observation.as_slice()[0..6],
        &[1.0, 2.0, 3.0, 0.0, 0.0, -1.0]
    );
    assert_eq!(&observation.as_slice()[6..34], &[0.0; 28]);
    assert_eq!(&observation.as_slice()[34..48], &previous);
    let scattered = Observation::scatter_action(&previous);
    assert_eq!(scattered[MOUTH_INDEX], 0.0);
    for (a, &joint) in indices.iter().enumerate() {
        assert_eq!(scattered[joint], f64::from(previous[a]));
    }
}

#[test]
fn wrong_model_cannot_pass_the_profile_digest_gate() {
    let fixture = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/lstm.onnx");
    assert!(
        duck_control::policy::validate_digest(
            &fixture,
            robotd_params::policy_profile::HD1910_WALK_SHA256
        )
        .is_err()
    );
}
