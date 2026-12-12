use super::*;
use robotd_params::ImuModel;

const MD1030: [u8; 5] = [6, 4, 0x4d, 0x44, 0];
const FT6: [u8; 5] = [6, 0, 0, 0, 0xf2];
const TICK: Duration = Duration::from_millis(20);

fn adapter(model: Option<ImuModel>) -> ImuDxl {
    let mount = model.unwrap_or(ImuModel::QingmuA1).mount_wxyz();
    match model {
        Some(ImuModel::QingmuB1) => ImuDxl::b1(mount, Duration::from_millis(100)),
        _ => ImuDxl::md1030(mount, Duration::from_millis(100)),
    }
    .unwrap()
}

fn frame(raw: i16, seq: u8) -> Result<Frame> {
    let mut block = [0u8; 15];
    for axis in 0..3 {
        block[axis * 2..axis * 2 + 2].copy_from_slice(&raw.to_le_bytes());
    }
    block[12] = seq;
    Frame::feetech(&block)
}

fn probe(imu: &mut ImuDxl, now: Instant, reply: Result<Vec<u8>>) {
    let mut requests = Vec::new();
    assert!(!imu.prepare_feetech(now, |id, address, length| {
        requests.push((id, address, length));
        reply
    }));
    assert_eq!(requests, [(200, 0, 5)]);
}

fn data_tick(imu: &mut ImuDxl, now: Instant, sample: Result<Frame>) -> ImuSample {
    assert!(imu.prepare_feetech(now, |_, _, _| panic!("unexpected extra identity read")));
    imu.observe(sample, now);
    imu.sample(now)
}

#[test]
fn both_b1_firmware_identities_decode_signed_gyro_with_the_physical_mount() {
    for (identity, scale) in [(MD1030, 1.0 / 16.4), (FT6, 0.0175)] {
        let mut imu = adapter(Some(ImuModel::QingmuB1));
        let t = Instant::now();
        probe(&mut imu, t, Ok(identity.to_vec()));
        for (i, raw) in [0i16, 1, -1, 1000, -1000, i16::MIN, i16::MAX]
            .into_iter()
            .enumerate()
        {
            let sample = data_tick(&mut imu, t + TICK * (i as u32 + 1), frame(raw, i as u8));
            assert!(sample.ready);
            let expected = (f64::from(raw) * scale).to_radians();
            for (got, want) in sample
                .data
                .gyro
                .into_iter()
                .zip([-expected, -expected, expected])
            {
                assert!((got - want).abs() < 1e-10);
            }
        }
    }
}

#[test]
fn unknown_short_and_failed_identity_block_samples_and_allow_spaced_retries() {
    let t = Instant::now();
    let mut imu = adapter(Some(ImuModel::QingmuB1));
    for (n, reply) in [
        Ok(vec![6, 4, 0x4d, 0x44, 1]),
        Ok(vec![6, 4]),
        Err(IoError::Simulated),
    ]
    .into_iter()
    .enumerate()
    {
        let now = t + PROBE_INTERVAL * n as u32;
        probe(&mut imu, now, reply);
        imu.observe(frame(1000, 0), now);
        assert!(!imu.sample(now).ready);
        assert!(!imu.prepare_feetech(now + TICK, |_, _, _| panic!("early retry")));
    }
    let now = t + PROBE_INTERVAL * 3;
    probe(&mut imu, now, Ok(FT6.to_vec()));
    assert!(data_tick(&mut imu, now + TICK, frame(1, 1)).ready);
}

#[test]
fn probe_expires_even_if_the_bus_pauses_before_the_first_data_frame() {
    let mut imu = adapter(Some(ImuModel::QingmuB1));
    let now = Instant::now();
    probe(&mut imu, now, Ok(MD1030.to_vec()));
    let resume = now + PROBE_INTERVAL;
    probe(&mut imu, resume, Ok(vec![0; 5]));
    imu.observe(frame(1000, 1), resume + TICK);
    assert!(!imu.sample(resume + TICK).ready);
}

#[test]
fn expired_feedback_and_lost_transactions_require_reidentification() {
    let t = Instant::now();
    let mut imu = adapter(Some(ImuModel::QingmuB1));
    probe(&mut imu, t, Ok(FT6.to_vec()));
    assert!(data_tick(&mut imu, t + TICK, frame(1000, 1)).ready);
    let reconnect = t + PROBE_INTERVAL;
    probe(&mut imu, reconnect, Ok(MD1030.to_vec()));
    assert!(
        !data_tick(&mut imu, reconnect + TICK, frame(164, 1)).ready,
        "a frozen counter must not become fresh after probing"
    );
    let later = reconnect + PROBE_INTERVAL;
    probe(&mut imu, later, Ok(MD1030.to_vec()));
    let sample = data_tick(&mut imu, later + TICK, frame(164, 2));
    assert!(sample.ready);
    assert!((sample.data.gyro[2] - 10f64.to_radians()).abs() < 1e-10);
    assert!(!data_tick(&mut imu, later + TICK * 2, Err(IoError::Simulated)).ready);
    probe(&mut imu, later + TICK * 3, Ok(FT6.to_vec()));
    assert!(!imu.sample(later + TICK * 3).ready);
    assert!(!data_tick(&mut imu, later + TICK * 4, frame(164, 2)).ready);
    let restored = data_tick(&mut imu, later + TICK * 5, frame(100, 3));
    assert!(restored.ready);
    assert!((restored.data.gyro[2] - 1.75f64.to_radians()).abs() < 1e-10);
    assert!(!data_tick(&mut imu, later + TICK * 6, Err(IoError::Simulated)).ready);
    probe(&mut imu, later + TICK * 7, Err(IoError::Simulated));
    assert!(!imu.prepare_feetech(later + TICK * 8, |_, _, _| panic!("early identity retry")));
}

#[test]
fn a1_and_anonymous_legacy_keep_the_fixed_scale_without_probing() {
    for model in [None, Some(ImuModel::QingmuA1)] {
        let mut imu = adapter(model);
        let sample = data_tick(&mut imu, Instant::now(), frame(164, 1));
        assert!(sample.ready);
        assert!((sample.data.gyro[0] + 10f64.to_radians()).abs() < 1e-10);
    }
}
