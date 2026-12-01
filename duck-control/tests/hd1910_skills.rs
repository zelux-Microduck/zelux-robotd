//! Compact export fixtures pin the observation/action contract, without model weights.
#[allow(dead_code)]
#[path = "../../robotd/src/control.rs"]
mod control;
use duck_control::{
    Observation,
    deployment::Contract,
    obs::{BodyPose, Command},
};
use serde_json::{Value, json};

fn fixture(name: &str) -> Value {
    serde_json::from_str(match name {
        "walk" => include_str!("fixtures/hd1910-walk.json"),
        "sitstand" => include_str!("fixtures/hd1910-sitstand.json"),
        "roulade" => include_str!("fixtures/hd1910-roulade.json"),
        "ground_pick" => include_str!("fixtures/hd1910-ground_pick.json"),
        "kick_left" => include_str!("fixtures/hd1910-kick_left.json"),
        _ => unreachable!(),
    })
    .unwrap()
}

#[test]
fn exported_models_use_distinct_timing_and_filter_contracts() {
    for name in ["walk", "sitstand", "roulade", "ground_pick", "kick_left"] {
        let c = Contract::parse(&fixture(name)).unwrap();
        assert_eq!(c.slot, name);
        assert_eq!(c.firmware_p, 5);
        assert_eq!(c.scale, 1.0);
        assert_eq!(c.ema_old_weight, 0.0);
        assert_eq!(c.target_filter_passthrough, name != "sitstand");
        if name == "sitstand" {
            assert_eq!(c.sit_ramp_s, 2.0);
        }
        if name == "ground_pick" {
            assert_eq!(c.command_period_s, Some(4.0));
        }
    }
}

#[test]
fn skill_encoding_survives_walk_velocity_limits() {
    let sit = Contract::parse(&fixture("sitstand")).unwrap();
    let pick = Contract::parse(&fixture("ground_pick")).unwrap();
    let command = Command {
        twist: [1.0, 0.0, 0.0],
        ..Default::default()
    };
    assert_eq!(sit.clamp_command(command, false).twist[0], 1.0);
    assert_eq!(pick.clamp_command(command, false).twist[0], 1.0);
    let walking = Contract::parse(&fixture("walk")).unwrap();
    assert_eq!(walking.clamp_command(command, true).twist[0], 0.4);
}

#[test]
fn skill_padding_never_receives_live_body_or_head_commands() {
    let kick = Contract::parse(&fixture("kick_left")).unwrap();
    let cmd = kick.clamp_command(
        Command {
            head: [1.0; 4],
            body: BodyPose {
                z: 0.1,
                roll: 0.2,
                pitch: 0.3,
            },
            ..Default::default()
        },
        false,
    );
    assert_eq!(cmd.head, [0.0; 4]);
    assert_eq!(cmd.body, BodyPose::default());
    assert_eq!(
        &Observation::zeroed().with_body_padding().as_slice()[55..61],
        &[0.0; 6]
    );
}

#[test]
fn malformed_joint_order_and_filter_cannot_silently_run() {
    let mut v = fixture("roulade");
    v["onnx_metadata"]["joint_names"] = json!("wrong");
    assert!(Contract::parse(&v).is_err());
    let mut v = fixture("roulade");
    v["action_filter"]["head_alpha"] = json!(0.5);
    assert!(Contract::parse(&v).is_err());
    let mut v = fixture("ground_pick");
    v["required_policy_settings"]["ground_pick_period"] = json!(3.0);
    assert!(Contract::parse(&v).is_err());
}
