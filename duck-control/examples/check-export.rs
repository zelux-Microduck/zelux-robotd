//! Read exported model contracts without opening hardware or enabling a policy.
use duck_control::deployment::Contract;
use std::path::PathBuf;

fn main() {
    let mut failed = false;
    for path in std::env::args_os().skip(1).map(PathBuf::from) {
        match Contract::load(&path) {
            Ok(contract) => println!(
                "{}: slot={} scale={} ema={} passthrough={} ramp={} period={:?}",
                path.display(),
                contract.slot,
                contract.scale,
                contract.ema_old_weight,
                contract.target_filter_passthrough,
                contract.sit_ramp_s,
                contract.command_period_s
            ),
            Err(error) => {
                eprintln!("{}: {error}", path.display());
                failed = true;
            }
        }
    }
    if failed {
        std::process::exit(1);
    }
}
