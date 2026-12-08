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
            !matches!(register, 33 | 12)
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

fn center_with(preview: u16, offset: i16, exchanges: Vec<Exchange>) -> Result<Vec<u8>> {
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
    let mut bus = FeetechIo {
        controller: Sts3215Controller::new()
            .with_protocol_v1()
            .with_serial_port(Box::new(host)),
        config: FeetechConfig::default(),
        speed_steps_per_count: 1.0,
        last_slow: None,
        imu_dxl: None,
        native: Default::default(),
        last_slow_at: None,
    };
    let result = bus.studio_set_offset(ID, 0, offset, Some(preview));
    finish.send(()).unwrap();
    responder.join().unwrap();
    result
}

fn preflight(current: u16) -> Vec<Exchange> {
    let [lo, hi] = current.to_le_bytes();
    vec![
        (vec![2, 40, 1], vec![0]),
        (vec![2, 31, 2], vec![0, 0]),
        (vec![2, 56, 4], vec![lo, hi, 0, 0]),
    ]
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
