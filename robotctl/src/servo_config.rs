//! Offline, fixed-path protocol configuration. No serial IO, service start or restart.
use std::path::Path;

pub fn run(protocol: Option<&str>, expected: Option<&str>, confirmed: bool) -> Result<(), String> {
    let report = edit(
        Path::new(robotd_params::DEFAULT_PATH),
        Path::new(duck_ipc_proto::socket::ROBOT),
        protocol,
        expected,
        confirmed,
    )?;
    println!("{report}");
    Ok(())
}

fn edit(
    file: &Path,
    socket: &Path,
    protocol: Option<&str>,
    expected: Option<&str>,
    confirmed: bool,
) -> Result<serde_json::Value, String> {
    // The exact same kernel lock robotd claims before any bus access, held through validation
    // and atomic config replacement. Do not unlink: that would split the inode/lock domain.
    let mut lock_path = socket.as_os_str().to_os_string();
    lock_path.push(".lock");
    let owner = std::fs::OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(lock_path)
        .map_err(|e| e.to_string())?;
    owner
        .try_lock()
        .map_err(|_| "robotd is running or starting; refresh and use its live endpoint")?;
    if let Some(protocol) = protocol {
        if !confirmed {
            return Err("operator confirmation is required".into());
        }
        robotd_params::edit::set_servo_protocol(
            file,
            protocol,
            expected.ok_or("expected protocol is required")?,
        )?;
    }
    let params = robotd_params::Params::load(file, true).map_err(|e| e.to_string())?;
    let options = params.servo_protocol_options(file);
    let requires_feetech = options
        .iter()
        .any(|o| o.value == robotd_params::BusProtocol::Dynamixel2 && o.disabled);
    Ok(
        serde_json::json!({"accepted": true, "schema": "zelux.servo-protocol/v1",
        "daemon_running": false, "runtime": null, "saved": params.bus.protocol,
        "pending_restart": false, "pending_start": true, "restart_supported": false,
        "maintenance_supported": false,
        "requires_feetech": requires_feetech, "options": options,
        "note": "robotd 未运行；配置将在下次启动加载。未启动服务，未访问舵机。"}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[test]
    fn cli_requires_explicit_save_confirmation_and_has_no_path_override() {
        assert!(crate::Cli::try_parse_from(["robotctl", "servo-config"]).is_ok());
        assert!(
            crate::Cli::try_parse_from(["robotctl", "servo-config", "--protocol", "feetech-sts"])
                .is_err()
        );
        assert!(
            crate::Cli::try_parse_from([
                "robotctl",
                "servo-config",
                "--protocol",
                "feetech-sts",
                "--expected",
                "dynamixel2",
                "--confirmed"
            ])
            .is_ok()
        );
        assert!(
            crate::Cli::try_parse_from(["robotctl", "servo-config", "--file", "/tmp/other.toml"])
                .is_err()
        );
    }

    #[test]
    fn offline_selection_is_validated_and_preserves_other_settings() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("robotd.toml");
        let socket = dir.path().join("robotd.sock");
        std::fs::write(&file, "# keep\n[bus]\nport = '/dev/ttyS0'\n").unwrap();
        assert_eq!(
            edit(&file, &socket, None, None, false).unwrap()["saved"],
            "dynamixel2"
        );
        assert!(
            edit(
                &file,
                &socket,
                Some("feetech-sts"),
                Some("dynamixel2"),
                false
            )
            .is_err()
        );
        let saved = edit(
            &file,
            &socket,
            Some("feetech-sts"),
            Some("dynamixel2"),
            true,
        )
        .unwrap();
        assert!(saved["runtime"].is_null());
        assert_eq!(saved["pending_start"], true);
        let text = std::fs::read_to_string(&file).unwrap();
        assert!(text.contains("# keep") && text.contains("/dev/ttyS0"));
        assert!(edit(&file, &socket, Some("dynamixel2"), Some("dynamixel2"), true).is_err());
        let lock = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(dir.path().join("robotd.sock.lock"))
            .unwrap();
        lock.try_lock().unwrap();
        assert!(edit(&file, &socket, None, None, false).is_err());
        assert_eq!(std::fs::read_to_string(&file).unwrap(), text);
    }

    #[test]
    fn offline_options_reflect_the_same_b1_constraint_as_saving() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("robotd.toml");
        let socket = dir.path().join("robotd.sock");
        std::fs::write(
            &file,
            "[bus]\nprotocol='feetech-sts'\n[bus.imu]\nsource='imu-dxl'\nmodel='qingmu-b1'\n",
        )
        .unwrap();
        let status = edit(&file, &socket, None, None, false).unwrap();
        assert_eq!(status["requires_feetech"], true);
        let options = status["options"].as_array().unwrap();
        let dxl = options.iter().find(|o| o["value"] == "dynamixel2").unwrap();
        assert_eq!(dxl["disabled"], true);
        assert!(dxl["reason"].as_str().unwrap().contains("qingmu-b1"));
        assert!(
            edit(
                &file,
                &socket,
                Some("dynamixel2"),
                Some("feetech-sts"),
                true
            )
            .is_err()
        );
    }
}
