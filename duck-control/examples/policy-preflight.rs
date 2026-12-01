//! Offline HD1910 policy preflight. Opens models and config, never a serial port or IPC socket.
use duck_control::obs::Observation;
use duck_control::policy::{Net, Policy, PolicyPaths, validate_digest};
use robotd_params::{
    Params, PolicyProfile,
    policy_profile::{HD1910_WALK_SHA256, skill_sha256},
};
use std::path::PathBuf;
use std::time::Instant;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let config = PathBuf::from(
        args.next()
            .ok_or("usage: policy-preflight /path/to/candidate.toml")?,
    );
    if args.next().is_some() {
        return Err("expected exactly one config path".into());
    }
    let params = Params::load(&config, true)?;
    let cfg = params.policy.resolved();
    if !cfg.profile.is_hd1910() {
        return Err("this preflight requires an explicit HD1910 profile".into());
    }
    cfg.validate_profile()?;
    validate_digest(&cfg.walk, HD1910_WALK_SHA256)?;
    let mut networks = vec![("walk".to_string(), Net::Walk)];
    let mut paths = PolicyPaths {
        walk: cfg.walk.clone(),
        sitstand: cfg.sitstand.clone(),
        ground_pick: cfg.ground_pick.clone(),
        ..Default::default()
    };
    if cfg.profile == PolicyProfile::Hd1910SkillsV1 {
        for (name, path, net) in [
            ("sitstand", cfg.sitstand.as_ref(), Net::SitStand),
            ("ground_pick", cfg.ground_pick.as_ref(), Net::GroundPick),
        ] {
            if let Some(path) = path {
                validate_skill(path, name)?;
                networks.push((name.to_string(), net));
            }
        }
        for (index, skill) in cfg.skills.iter().enumerate() {
            let path = skill.resolved_path().ok_or("missing skill path")?;
            validate_skill(&path, &skill.name)?;
            paths.skills.push(path);
            networks.push((skill.name.clone(), Net::Skill(index)));
        }
    }
    let mut policy = Policy::load(&paths, 0.05)?;
    let mut previous = [0.0; 14];
    let mut max_action = 0.0f32;
    let mut latencies = Vec::new();
    let mut models = serde_json::Map::new();
    for (name, net) in &networks {
        previous.fill(0.0);
        policy.reset();
        let mut model_max = 0.0f32;
        for tick in 0..1000 {
            if tick % 100 == 0 {
                previous.fill(0.0);
                policy.reset();
            }
            let mut obs = [0.0; 61];
            obs[5] = -1.0;
            obs[34..48].copy_from_slice(&previous);
            if name == "sitstand" {
                obs[48] = if tick < 500 { 1.0 } else { 0.0 };
            } else if name == "ground_pick" {
                let angle = ((tick % 140) as f64 / 200.0) * std::f64::consts::TAU;
                obs[48] = angle.cos() as f32;
                obs[49] = angle.sin() as f32;
            } else if name == "walk" && tick % 200 >= 100 {
                obs[48] = 0.02;
            }
            let now = Instant::now();
            previous = policy.infer(&Observation::from(obs), *net)?;
            latencies.push(now.elapsed().as_secs_f64() * 1000.0);
            max_action = previous.iter().fold(max_action, |m, a| m.max(a.abs()));
            model_max = previous.iter().fold(model_max, |m, a| m.max(a.abs()));
        }
        models.insert(
            name.clone(),
            serde_json::json!({"steps":1000,"max_abs_action_rad":model_max}),
        );
    }
    latencies.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::json!({
            "schema":"zelux.policy-preflight/v1", "api_version":duck_ipc_proto::API_VERSION,
            "profile": if cfg.profile == PolicyProfile::Hd1910SkillsV1 { "hd1910-skills-v1" } else { "hd1910-walk-v2" },
            "model_sha256":HD1910_WALK_SHA256, "models":models,
            "steps":1000, "max_abs_action_rad":max_action,
            "latency_ms":{"p50":latencies[latencies.len()/2], "p99":latencies[latencies.len()*99/100], "max":latencies.last()},
            "scope":"offline synthetic inference; no motor I/O; not motion approval"
        })
    );
    Ok(())
}

fn validate_skill(path: &std::path::Path, name: &str) -> Result<(), Box<dyn std::error::Error>> {
    validate_digest(path, skill_sha256(name).ok_or("unsupported skill")?)?;
    let contract = duck_control::deployment::Contract::load(path)?;
    if contract.slot != name
        || contract.firmware_p != 5
        || (name == "sitstand" && contract.sit_ramp_s != 2.0)
        || (name == "ground_pick" && contract.command_period_s != Some(4.0))
    {
        return Err("exported skill slot/gain/timing mismatch".into());
    }
    Ok(())
}
