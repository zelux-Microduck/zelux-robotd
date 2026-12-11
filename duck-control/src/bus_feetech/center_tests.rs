use super::*;
use serialport::SerialPort;
use std::io::{Read, Write};

const ID: u8 = 20;

fn profile() -> Vec<u8> {
    let mut registers = vec![0; 34];
    registers[..5].copy_from_slice(&[3, 46, 0, 10, 31]);
    registers[11..13].copy_from_slice(&4095u16.to_le_bytes());
    registers[18] = 52;
    registers[33] = 4;
    registers
}

#[test]
fn extended_center_profile_requires_model_firmware_mode_limits_and_full_feedback() {
    assert!(validate_studio_center_profile(ID, &profile(), true).is_ok());
    for (register, value) in [(1, 45), (2, 1), (3, 11), (18, 36), (33, 3), (12, 16)] {
        let mut registers = profile();
        registers[register] = value;
        assert!(validate_studio_center_profile(ID, &registers, true).is_err());
        assert_eq!(
            validate_studio_center_profile(ID, &registers, false).is_ok(),
            !matches!(register, 2 | 3 | 33 | 12)
        );
    }
    let mut registers = profile();
    registers[33] = 0;
    assert!(validate_studio_center_profile(ID, &registers, true).is_ok());
    registers[9..11].copy_from_slice(&4095u16.to_le_bytes());
    assert!(validate_studio_center_profile(ID, &registers, true).is_err());
    assert!(validate_studio_center_profile(ID, &registers[..33], false).is_err());
}

// The PTY emulates a single servo and checks the actual bytes on the wire.
// Requests contain an instruction and its parameters. Replies contain register data.
type Exchange = (Vec<u8>, Vec<u8>);

fn frame(body: &[u8]) -> Vec<u8> {
    let mut packet = vec![0xff, 0xff, ID, (body.len() + 1) as u8];
    packet.extend(body);
    packet.push(!packet[2..].iter().copied().fold(0u8, u8::wrapping_add));
    packet
}

fn on_bus(
    exchanges: Vec<Exchange>,
    operation: impl FnOnce(&mut FeetechIo) -> Result<Vec<u8>>,
) -> Result<Vec<u8>> {
    let (mut host, mut servo) = serialport::TTYPort::pair().unwrap();
    host.set_timeout(Duration::from_secs(1)).unwrap();
    servo.set_timeout(Duration::from_secs(2)).unwrap();
    let (finish, keep_open) = std::sync::mpsc::channel();
    let responder = std::thread::spawn(move || {
        for (instruction, data) in exchanges {
            let expected = frame(&instruction);
            let mut incoming = vec![0; expected.len()];
            servo.read_exact(&mut incoming).unwrap();
            assert_eq!(incoming, expected);
            let mut reply = vec![0];
            reply.extend(data);
            servo.write_all(&frame(&reply)).unwrap();
        }
        keep_open.recv().unwrap();
        assert_eq!(
            servo.bytes_to_read().unwrap(),
            0,
            "unexpected servo command"
        );
    });
    let mut bus = test_bus(host, FeetechConfig::default());
    let result = operation(&mut bus);
    finish.send(()).unwrap();
    responder.join().unwrap();
    result
}

fn test_bus(host: serialport::TTYPort, config: FeetechConfig) -> FeetechIo {
    FeetechIo {
        controller: Sts3215Controller::new()
            .with_protocol_v1()
            .with_serial_port(Box::new(host)),
        config,
        studio_hd1910: [true; NUM_JOINTS],
        speed_steps_per_count: 1.0,
        last_slow: None,
        imu_dxl: None,
        native: Default::default(),
        clamps_total: 0,
        last_slow_at: None,
    }
}

#[test]
fn studio_torque_on_refuses_a_lost_hold_write_before_enabling() {
    let (mut host, mut servo) = serialport::TTYPort::pair().unwrap();
    host.set_timeout(Duration::from_millis(250)).unwrap();
    servo.set_timeout(Duration::from_secs(2)).unwrap();
    let (finish, keep_open) = std::sync::mpsc::channel();
    let responder = std::thread::spawn(move || {
        let mut read = [0; 9];
        servo.read_exact(&mut read).unwrap();
        assert_eq!(&read[4..8], &[0x82, 56, 2, ID]);
        servo.write_all(&frame(&[0, 0x78, 0x05])).unwrap();
        let mut write = [0; 11];
        servo.read_exact(&mut write).unwrap();
        assert_eq!(&write[4..10], &[0x83, 42, 2, ID, 0x78, 0x05]);
        servo.read_exact(&mut read).unwrap();
        assert_eq!(&read[4..8], &[0x82, 42, 2, ID]);
        // The device dropped the broadcast and still has its previous goal.
        servo.write_all(&frame(&[0, 0, 8])).unwrap();
        keep_open.recv().unwrap();
        assert_eq!(servo.bytes_to_read().unwrap(), 0, "unexpected torque write");
    });
    let mut bus = test_bus(host, FeetechConfig::default());
    let result = bus.servo_maintenance(&duck_ipc_proto::ServoSessionCommand::SetTorque {
        on: true,
        servo_ids: vec![ID],
    });
    finish.send(()).unwrap();
    responder.join().unwrap();
    assert!(
        result
            .unwrap_err()
            .to_string()
            .contains("hold position readback mismatch")
    );
}

#[test]
fn native_receipt_matches_broadcast_counts_with_mirrored_legs_and_only_commits_on_success() {
    let (mut peer, host) = serialport::TTYPort::pair().unwrap();
    peer.set_timeout(Duration::from_secs(2)).unwrap();
    let mut directions = [1; NUM_JOINTS];
    directions[11] = -1;
    let config = FeetechConfig::new(0.16, &directions)
        .unwrap()
        .with_leg_mapping(true)
        .with_hd1910_limits(&std::collections::BTreeMap::from([(
            "left_hip_roll".into(),
            [-14.0, 20.0],
        )]))
        .unwrap();
    let mut bus = test_bus(host, config);
    let mut goal = JointTargets::new([0.0; NUM_JOINTS]);
    goal.positions[1] = (-50_f64).to_radians();
    let receipt = bus.write_with_receipt(&goal).unwrap().unwrap();
    let mut frame = [0; 8 + 7 * NUM_JOINTS];
    peer.read_exact(&mut frame).unwrap();
    assert_eq!(&frame[..3], &[0xff, 0xff, 0xfe]);
    assert_eq!(&frame[4..7], &[0x83, GOAL_POSITION_ADDR, 6]);
    let (rows, remainder) = frame[7..frame.len() - 1].as_chunks::<7>();
    assert!(remainder.is_empty());
    for (i, row) in rows.iter().enumerate() {
        let raw = u16::from_le_bytes([row[1], row[2]]);
        assert_eq!(row[0], bus.config.joint_ids[i]);
        assert_eq!(
            raw_to_rad(raw, bus.config.directions[i]),
            receipt.positions[i]
        );
        assert_eq!(&row[3..], &[0; 4]);
    }
    assert_eq!(bus.config.joint_ids[1], 11);
    assert_eq!(bus.config.directions[1], -1.0);
    assert!((-14.0..-13.9).contains(&receipt.positions[1].to_degrees()));
    assert!(receipt.clamped[1]);
    assert_eq!(receipt.clamps_total, 1);
    drop(peer);
    assert!(bus.write_with_receipt(&goal).is_err());
    assert_eq!(bus.clamps_total, 1);
}

fn center_with(preview: u16, offset: i16, exchanges: Vec<Exchange>) -> Result<Vec<u8>> {
    on_bus(exchanges, |bus| {
        bus.studio_set_offset(ID, 0, offset, Some(preview))
    })
}

fn preflight(current: u16) -> Vec<Exchange> {
    let [lo, hi] = current.to_le_bytes();
    vec![
        (vec![2, 40, 1], vec![0]),
        (vec![2, 31, 2], vec![0, 0]),
        (vec![2, 56, 4], vec![lo, hi, 0, 0]),
    ]
}

fn preview(id: u8) -> duck_ipc_proto::ServoSessionCommand {
    duck_ipc_proto::ServoSessionCommand::CenterPreview {
        servo_id: id,
        expected_position: None,
        expected_offset: None,
    }
}

#[test]
fn extended_center_uses_native_calibration_and_checks_unfolded_readback() {
    // -64 ticks and 4032 ticks share a physical angle, but never a CAS preview.
    let raw = 0x8040;
    let offset = 1984;
    assert!(
        center_with(raw, offset, preflight(4032))
            .unwrap_err()
            .to_string()
            .contains("stale")
    );
    assert_eq!(studio_center_offset(0, 4099).unwrap(), -2045);
    assert!(studio_center_offset(0, 8192).is_err()); // ambiguous half-turn
    for after in [2048u16, 6144] {
        let mut exchanges = preflight(raw);
        exchanges.extend([
            (vec![2, 0, 34], profile()),
            (vec![3, 55, 0], vec![]),
            (vec![0x0b, 0, 8], vec![]),
            (vec![2, 31, 2], (offset as u16).to_le_bytes().to_vec()),
            (vec![2, 56, 2], after.to_le_bytes().to_vec()),
        ]);
        if after != 2048 {
            exchanges.extend([
                (vec![3, 31, 0, 0], vec![]),
                (vec![2, 31, 2], vec![0, 0]),
                (vec![2, 56, 2], raw.to_le_bytes().to_vec()),
            ]);
        }
        exchanges.push((vec![3, 55, 1], vec![]));
        let result = center_with(raw, offset, exchanges);
        if after == 2048 {
            result.unwrap();
        } else {
            let error = result.unwrap_err().to_string();
            assert!(
                error.contains("center position readback mismatch")
                    && error.contains("rollback: verified")
            );
        }
    }
}

#[test]
fn single_turn_center_keeps_verified_register_write() {
    let mut exchanges = preflight(2173);
    let mut legacy = profile();
    legacy[1] = 42;
    legacy[18] = 0;
    exchanges.extend([
        (vec![2, 0, 34], legacy),
        (vec![3, 55, 0], vec![]),
        (vec![3, 31, 125, 0], vec![]),
        (vec![2, 31, 2], vec![125, 0]),
        (vec![2, 56, 2], 2048u16.to_le_bytes().to_vec()),
        (vec![3, 55, 1], vec![]),
    ]);
    center_with(2173, 125, exchanges).unwrap();
}

#[test]
fn center_preview_is_read_only_and_matches_the_offset_cas_inputs() {
    for (raw, pos, planned) in [(2173, 2173, 125), (0x8040, 4032, 1984), (4099, 3, -2045)] {
        let mut exchanges = preflight(raw);
        exchanges.push((vec![2, 0, 34], profile()));
        let bytes = on_bus(exchanges, |bus| bus.servo_maintenance(&preview(ID))).unwrap();
        let row: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(row["id"], ID);
        assert_eq!(row["raw_pos"], raw);
        assert_eq!(row["pos"], pos);
        assert_eq!(row["offset"], 0);
        assert_eq!(row["planned_offset"], planned);
        assert_eq!(row["target"], 2048);
        assert_eq!(row["torque"], false);
        assert!(row["diff_deg"].is_number());
    }
}

#[test]
fn center_preview_and_write_refuse_unsafe_feedback_before_unlocking() {
    for (reason, exchanges) in [
        ("torque off", {
            let mut v = preflight(2173);
            v[0].1[0] = 1;
            v
        }),
        ("moving", {
            let mut v = preflight(2173);
            v[2].1[2..].copy_from_slice(&0x8006u16.to_le_bytes());
            v
        }),
        ("model", {
            let mut v = preflight(2173);
            let mut p = profile();
            p[4] = 32;
            v.push((vec![2, 0, 34], p));
            v
        }),
        ("single-turn", {
            let mut v = preflight(2173);
            let mut p = profile();
            p[33] = 3;
            v.push((vec![2, 0, 34], p));
            v
        }),
    ] {
        let read =
            on_bus(exchanges.clone(), |bus| bus.servo_maintenance(&preview(ID))).unwrap_err();
        let write = center_with(2173, 125, exchanges).unwrap_err();
        for error in [read, write] {
            let text = error.to_string();
            assert!(text.contains(reason) && text.contains("ID 20"), "{text}");
        }
    }
    let invalid = on_bus(vec![], |bus| bus.servo_maintenance(&preview(254))).unwrap_err();
    assert!(invalid.to_string().contains("not a configured joint"));
}

#[test]
fn center_preview_rechecks_the_original_plan_with_unfolded_cas_tolerance() {
    use duck_ipc_proto::ServoSessionCommand::CenterPreview;
    for (original, current) in [(2173u16, 2174u16), (2173, 2172), (0x8001, 1)] {
        let mut exchanges = preflight(current);
        exchanges.push((vec![2, 0, 34], profile()));
        let bytes = on_bus(exchanges, |bus| {
            bus.servo_maintenance(&CenterPreview {
                servo_id: ID,
                expected_position: Some(original),
                expected_offset: Some(0),
            })
        })
        .unwrap();
        let row: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(row["raw_pos"], original);
        assert_eq!(row["pos"], sign_magnitude(original).rem_euclid(4096));
        assert_eq!(
            row["planned_offset"],
            studio_center_offset(0, original).unwrap()
        );
    }
    for (original, current, expected_offset) in
        [(2173u16, 2176u16, 0), (0x8040, 4032, 0), (2173, 2173, -1)]
    {
        let error = on_bus(preflight(current), |bus| {
            bus.servo_maintenance(&CenterPreview {
                servo_id: ID,
                expected_position: Some(original),
                expected_offset: Some(expected_offset),
            })
        })
        .unwrap_err();
        assert!(error.to_string().contains("stale"));
    }
    for (position, offset) in [(Some(2173), None), (None, Some(0))] {
        let error = on_bus(vec![], |bus| {
            bus.servo_maintenance(&CenterPreview {
                servo_id: ID,
                expected_position: position,
                expected_offset: offset,
            })
        })
        .unwrap_err();
        assert!(error.to_string().contains("together"));
    }
}

#[test]
fn center_restore_uses_the_saved_offset_only_after_recognizing_the_model() {
    let mut unknown = preflight(2173);
    unknown.push((vec![2, 0, 5], vec![3, 46, 0, 10, 32]));
    assert!(
        on_bus(unknown, |bus| bus.studio_set_offset(ID, 0, -25, None))
            .unwrap_err()
            .to_string()
            .contains("model")
    );
    let mut known = preflight(2173);
    known.extend([
        (vec![2, 0, 5], vec![3, 42, 0, 10, 31]),
        (vec![3, 55, 0], vec![]),
        (vec![3, 31, 25, 128], vec![]),
        (vec![2, 31, 2], vec![25, 128]),
        (vec![3, 55, 1], vec![]),
    ]);
    on_bus(known, |bus| bus.studio_set_offset(ID, 0, -25, None)).unwrap();
}

#[test]
fn center_profile_uses_mirrored_runtime_ids_and_reports_mixed_models_without_bus_io() {
    use duck_ipc_proto::ServoSessionCommand::CenterProfile;
    let bytes = on_bus(vec![], |bus| {
        bus.config = bus.config.clone().with_leg_mapping(true);
        bus.servo_maintenance(&CenterProfile {})
    })
    .unwrap();
    let profile: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    assert_eq!(
        profile["joints"][0],
        serde_json::json!({"id": 10, "name": "left_hip_yaw"})
    );
    assert_eq!(profile["layout_id"], "microduck-15");
    assert_eq!(profile["register_map"], "feetech-sts-hd1910/v1");
    assert_eq!(profile["profile_id"], "feetech-hd1910");
    for known in [true, false] {
        let bytes = on_bus(vec![], |bus| {
            bus.studio_hd1910 = [false; NUM_JOINTS];
            bus.studio_hd1910[0] = known;
            bus.servo_maintenance(&CenterProfile {})
        })
        .unwrap();
        let mixed: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert!(mixed["layout_id"].is_null());
        assert_eq!(mixed.get("register_map"), Some(&serde_json::Value::Null));
        assert_eq!(mixed["capabilities"]["center"], known);
        assert_eq!(mixed["capabilities"]["restore"], known);
        assert_eq!(mixed["capabilities"]["read"], true);
    }
}
