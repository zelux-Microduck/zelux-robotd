//! Offline HD1910 policy preflight. Opens models and config, never a serial port or IPC socket.
use duck_control::obs::Observation;
use duck_control::policy::{Net, Policy, PolicyPaths, validate_digest};
use robotd_params::{Params, PolicyProfile, policy_profile::HD1910_WALK_SHA256};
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
    if cfg.profile != PolicyProfile::Hd1910WalkV2 {
        return Err("this preflight requires explicit hd1910-walk-v2".into());
    }
    cfg.validate_profile()?;
    validate_digest(&cfg.walk, HD1910_WALK_SHA256)?;
    let mut policy = Policy::load(
        &PolicyPaths {
            walk: cfg.walk,
            ..Default::default()
        },
        0.05,
    )?;
    let mut previous = [0.0; 14];
    let mut max_action = 0.0f32;
    let mut latencies = Vec::new();
    for tick in 0..1000 {
        if tick % 100 == 0 {
            previous.fill(0.0);
            policy.reset();
        }
        let mut obs = [0.0; 61];
        obs[5] = -1.0;
        obs[34..48].copy_from_slice(&previous);
        if tick % 200 >= 100 {
            obs[48] = 0.02;
        }
        let now = Instant::now();
        previous = policy.infer(&Observation::from(obs), Net::Walk)?;
        latencies.push(now.elapsed().as_secs_f64() * 1000.0);
        max_action = previous.iter().fold(max_action, |m, a| m.max(a.abs()));
    }
    latencies.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::json!({
            "schema":"zelux.policy-preflight/v1", "api_version":duck_ipc_proto::API_VERSION,
            "profile":"hd1910-walk-v2", "model_sha256":HD1910_WALK_SHA256,
            "steps":1000, "max_abs_action_rad":max_action,
            "latency_ms":{"p50":latencies[499], "p99":latencies[989], "max":latencies[999]},
            "scope":"offline synthetic inference; no motor I/O; not motion approval"
        })
    );
    Ok(())
}
