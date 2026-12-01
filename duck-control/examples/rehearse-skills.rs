//! Offline execution through the production scheduler, with synthetic sensors and no IO.
#[allow(dead_code)]
#[path = "../../robotd/src/control.rs"]
mod control;
use control::{Controller, SkillTuning, Tuning};
use duck_control::policy::{Policy, PolicyPaths};
use duck_control::{Command, DEFAULT_POSITION, Sensors};
use robotd_params::{SkillDef, SkillOverrides};
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = PathBuf::from(std::env::args_os().nth(1).ok_or("model root required")?);
    let path = |name: &str| root.join("models").join(name).join("policy.onnx");
    let skills: Vec<_> = ["roulade", "kick_left"]
        .into_iter()
        .map(|name| SkillDef {
            name: name.into(),
            path: Some(path(name)),
            duration: if name == "roulade" { 1.0 } else { 0.5 },
            chain: name == "roulade",
            params: SkillOverrides {
                action_scale: Some(1.0),
                gain_ratio: Some(1.0),
                ..Default::default()
            },
            ..Default::default()
        })
        .collect();
    let policy = Policy::load(
        &PolicyPaths {
            walk: path("walk"),
            stand: None,
            sitstand: Some(path("sitstand")),
            ground_pick: Some(path("ground_pick")),
            skills: skills
                .iter()
                .filter_map(|skill| skill.resolved_path())
                .collect(),
        },
        0.05,
    )?;
    let mut controller = Controller::new(
        policy,
        Tuning {
            action_scale: 1.0,
            ..Default::default()
        },
        SkillTuning {
            skills,
            ..Default::default()
        },
    );
    let sensors = Sensors {
        positions: DEFAULT_POSITION,
        ..Default::default()
    };
    let mut counts = std::collections::BTreeMap::<String, usize>::new();
    for tick in 0..800 {
        match tick {
            50 | 200 => {
                controller.sit_toggle()?;
            }
            300 => {
                controller.start_ground_pick()?;
            }
            500 => {
                controller.start_skill(0)?;
            }
            620 => {
                controller.start_skill(1)?;
            }
            700 => controller.reset_for_home(),
            _ => {}
        }
        let step = controller.step(&sensors, &Command::default(), false, 0.02, 1.0)?;
        assert!(step.targets.iter().all(|value| value.is_finite()));
        let expected = match tick {
            50..200 => "sit",
            200..249 => "rise",
            300..440 => "ground_pick",
            500..550 => "roulade",
            620..645 => "kick_left",
            _ => "walk",
        };
        // Floating-point phase/rise expiry can fall on an adjacent tick.
        if ![249, 250, 439, 440, 549, 550, 644, 645].contains(&tick) {
            assert_eq!(step.label, expected, "wrong scheduler state at tick {tick}");
        }
        *counts.entry(step.label.to_string()).or_default() += 1;
    }
    println!(
        "{}",
        serde_json::json!({"scope":"synthetic scheduler only; no hardware IO", "ticks":800, "states":counts})
    );
    Ok(())
}
