//! HD1910 native RAM contract. No model paths, IMU decoding, EEPROM or second UART owner.
use crate::io::{IoError, Result};
use crate::model::{JOINT_IDS, NUM_JOINTS};
use std::time::{Duration, Instant};

pub const SPEED_STEPS_PER_COUNT: f64 = 50.0;
/// Register addresses belong to this driver, not to an ONNX package.
pub const P: u8 = 50;
pub const D: u8 = 51;
pub const LIMIT: u8 = 48;
pub const REQUIRED_P: u8 = 5;

pub trait Registers {
    fn read(&mut self, id: u8, address: u8, len: u8) -> Result<Vec<u8>>;
    fn write(&mut self, id: u8, address: u8, data: &[u8]) -> Result<()>;
    fn write_torques(&mut self, ids: &[u8], on: bool) -> Result<()> {
        let mut errors = Vec::new();
        for &id in ids {
            if let Err(error) = self.write(id, 40, &[u8::from(on)]) {
                errors.push(format!("torque {on} on {id}: {error}"));
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(IoError::Bus(errors.join("; ")))
        }
    }
}

/// Attempt every joint, then read every joint. An acknowledgement is not torque proof.
pub fn torque_all(io: &mut impl Registers, on: bool) -> Result<()> {
    torque_ids(io, &JOINT_IDS, on)
}

/// Use the same transport for runtime and Studio, then verify every selected servo.
pub fn torque_ids(io: &mut impl Registers, ids: &[u8], on: bool) -> Result<()> {
    let mut errors = Vec::new();
    if let Err(error) = io.write_torques(ids, on) {
        errors.push(error.to_string());
    }
    for &id in ids {
        match io.read(id, 40, 1) {
            Ok(raw) if raw == [u8::from(on)] => {}
            result => errors.push(format!("HD1910 torque readback {id}: {result:?}")),
        }
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(IoError::Bus(errors.join("; ")))
    }
}

fn read<const N: usize>(io: &mut impl Registers, id: u8, addr: u8) -> Result<[u8; N]> {
    io.read(id, addr, N as u8)?
        .try_into()
        .map_err(|_| IoError::Bus(format!("HD1910 ID {id} register {addr}: short read")))
}
fn verified(io: &mut impl Registers, id: u8, addr: u8, data: &[u8]) -> Result<()> {
    io.write(id, addr, data)?;
    if io.read(id, addr, data.len() as u8)? != data {
        return Err(IoError::Bus(format!(
            "HD1910 ID {id} register {addr}: readback mismatch"
        )));
    }
    Ok(())
}
#[derive(Clone)]
struct Saved {
    id: u8,
    p: [u8; 3],
    limit: [u8; 2],
}
#[derive(Default)]
pub struct NativeState {
    saved: Vec<Saved>,
    armed: bool,
    previous_velocity: Option<(Instant, [f64; NUM_JOINTS])>,
}
impl NativeState {
    /// Explicit initialization starts its own OFF barrier, not a historical relax request.
    pub fn prepare(&mut self, io: &mut impl Registers) -> Result<()> {
        if self.armed {
            return Ok(());
        }
        if self.restore_pending() {
            return Err(IoError::Bus(
                "HD1910 restoration pending; relax before retry".into(),
            ));
        }
        torque_all(io, false)?;
        self.arm(io)
    }

    /// Used after EVERY failed enable stage, including snapshot and target priming failures.
    pub fn abort(&mut self, io: &mut impl Registers) -> Result<()> {
        self.armed = false;
        torque_all(io, false)?;
        self.restore(io)
    }
    pub fn armed(&self) -> bool {
        self.armed
    }
    pub fn restore_pending(&self) -> bool {
        !self.saved.is_empty()
    }
    /// Snapshot ALL joints before the first write. Partial writes keep every restoration row.
    pub fn arm(&mut self, io: &mut impl Registers) -> Result<()> {
        if self.armed {
            return Ok(());
        }
        if self.restore_pending() {
            return Err(IoError::Bus(
                "HD1910 restoration pending; relax before retry".into(),
            ));
        }
        let mut saved = Vec::new();
        for id in JOINT_IDS {
            if read::<1>(io, id, 40)? != [0] {
                return Err(IoError::Bus(format!(
                    "HD1910 ID {id}: torque must be confirmed OFF before native setup"
                )));
            }
            if read::<1>(io, id, 33)? != [4] {
                return Err(IoError::Bus(format!(
                    "HD1910 ID {id}: native setup requires mode 4; EEPROM not changed"
                )));
            }
            saved.push(Saved {
                id,
                p: read(io, id, P)?,
                limit: read(io, id, LIMIT)?,
            });
        }
        self.saved = saved;
        for id in JOINT_IDS {
            verified(io, id, P, &[REQUIRED_P])?;
            verified(io, id, D, &[0])?;
            verified(io, id, LIMIT, &1000u16.to_le_bytes())?;
        }
        self.armed = true;
        Ok(())
    }
    /// Caller must verify torque OFF first. Retain rollback data until every readback succeeds.
    pub fn restore(&mut self, io: &mut impl Registers) -> Result<()> {
        self.armed = false;
        self.previous_velocity = None;
        for row in &self.saved {
            if read::<1>(io, row.id, 40)? != [0] {
                return Err(IoError::Bus(
                    "HD1910 restore requires confirmed torque OFF".into(),
                ));
            }
        }
        for row in &self.saved {
            verified(io, row.id, P, &row.p)?;
            verified(io, row.id, LIMIT, &row.limit)?;
        }
        self.saved.clear();
        Ok(())
    }
    pub fn delay_velocity(
        &mut self,
        now: Instant,
        current: [f64; NUM_JOINTS],
    ) -> [f64; NUM_JOINTS] {
        let out = self
            .previous_velocity
            .filter(|(at, _)| now.duration_since(*at) <= Duration::from_millis(100))
            .map_or(current, |(_, v)| v);
        self.previous_velocity = Some((now, current));
        out
    }
    pub fn invalidate_velocity(&mut self) {
        self.previous_velocity = None;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    struct Fake {
        regs: BTreeMap<(u8, u8), u8>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        fail: bool,
        ignore_write: bool,
    }
    impl Fake {
        fn new() -> Self {
            let mut f = Self {
                regs: BTreeMap::new(),
                writes: vec![],
                fail: false,
                ignore_write: false,
            };
            for id in JOINT_IDS {
                for (a, v) in [
                    (33, 4),
                    (40, 0),
                    (48, 77),
                    (49, 2),
                    (50, 9),
                    (51, 8),
                    (52, 7),
                ] {
                    f.regs.insert((id, a), v);
                }
            }
            f
        }
    }
    impl Registers for Fake {
        fn read(&mut self, id: u8, a: u8, n: u8) -> Result<Vec<u8>> {
            Ok((0..n)
                .map(|i| *self.regs.get(&(id, a + i)).unwrap_or(&0))
                .collect())
        }
        fn write(&mut self, id: u8, a: u8, d: &[u8]) -> Result<()> {
            self.writes.push((id, a, d.to_vec()));
            if self.ignore_write {
                return Ok(());
            }
            for (i, v) in d.iter().enumerate() {
                self.regs.insert((id, a + i as u8), *v);
            }
            if self.fail {
                self.fail = false;
                return Err(IoError::Bus("injected partial write".into()));
            }
            Ok(())
        }
    }
    #[test]
    fn native_ram_setup_restores_all_changed_settings() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        s.arm(&mut io).unwrap();
        assert!(s.armed());
        for id in JOINT_IDS {
            assert_eq!(io.read(id, 50, 3).unwrap(), vec![5, 0, 7]);
            assert_eq!(io.read(id, 48, 2).unwrap(), 1000u16.to_le_bytes());
        }
        assert!(io.writes.iter().all(|(_, a, _)| [48, 50, 51].contains(a)));
        s.restore(&mut io).unwrap();
        assert_eq!(io.regs, original);
        assert!(!s.restore_pending());
    }
    #[test]
    fn partial_write_retains_restore_and_refuses_rearm() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        io.fail = true;
        assert!(s.arm(&mut io).is_err());
        assert!(s.restore_pending());
        assert!(s.arm(&mut io).is_err());
        s.restore(&mut io).unwrap();
        assert_eq!(io.regs, original);
    }
    #[test]
    fn torque_on_refuses_before_any_parameter_write() {
        let mut io = Fake::new();
        io.regs.insert((24, 40), 1);
        let mut s = NativeState::default();
        assert!(s.arm(&mut io).is_err());
        assert!(io.writes.is_empty());
    }
    #[test]
    fn acknowledgement_without_readback_never_arms_or_discards_restore() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        io.ignore_write = true;
        assert!(
            s.arm(&mut io)
                .unwrap_err()
                .to_string()
                .contains("readback mismatch")
        );
        assert!(!s.armed());
        assert!(s.restore_pending());
        io.ignore_write = false;
        s.restore(&mut io).unwrap();
        s.arm(&mut io).unwrap();
        io.ignore_write = true;
        assert!(s.restore(&mut io).is_err());
        assert!(s.restore_pending());
        io.ignore_write = false;
        s.restore(&mut io).unwrap();
        assert_eq!(io.regs, original);
    }
    #[test]
    fn failed_restore_retains_snapshot_until_successful_retry() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        s.arm(&mut io).unwrap();
        io.fail = true;
        assert!(s.restore(&mut io).is_err());
        assert!(s.restore_pending());
        assert!(!s.armed());
        assert!(s.arm(&mut io).is_err());
        s.restore(&mut io).unwrap();
        assert_eq!(io.regs, original);
        assert!(!s.restore_pending());
    }
    #[test]
    fn velocity_delay_resets_on_failure_and_long_gap() {
        let mut s = NativeState::default();
        let t = Instant::now();
        assert_eq!(s.delay_velocity(t, [1.; NUM_JOINTS]), [1.; NUM_JOINTS]);
        assert_eq!(
            s.delay_velocity(t + Duration::from_millis(20), [2.; NUM_JOINTS]),
            [1.; NUM_JOINTS]
        );
        s.invalidate_velocity();
        assert_eq!(
            s.delay_velocity(t + Duration::from_millis(40), [3.; NUM_JOINTS]),
            [3.; NUM_JOINTS]
        );
        assert_eq!(
            s.delay_velocity(t + Duration::from_millis(200), [4.; NUM_JOINTS]),
            [4.; NUM_JOINTS]
        );
    }

    #[test]
    fn prepare_turns_off_previously_powered_joint_before_any_ram_write() {
        let mut io = Fake::new();
        io.regs.insert((20, 40), 1);
        let mut s = NativeState::default();
        s.prepare(&mut io).unwrap();
        assert!(s.armed());
        assert_eq!(
            io.writes[..NUM_JOINTS]
                .iter()
                .map(|(id, a, d)| (*id, *a, d.clone()))
                .collect::<Vec<_>>(),
            JOINT_IDS
                .iter()
                .map(|id| (*id, 40, vec![0]))
                .collect::<Vec<_>>()
        );
        for id in JOINT_IDS {
            assert_eq!(io.regs[&(id, 40)], 0);
        }
    }

    #[test]
    fn ignored_off_write_blocks_setup_without_parameter_changes() {
        let mut io = Fake::new();
        io.regs.insert((20, 40), 1);
        io.ignore_write = true;
        let mut s = NativeState::default();
        assert!(
            s.prepare(&mut io)
                .unwrap_err()
                .to_string()
                .contains("readback 20")
        );
        assert!(!s.armed());
        assert!(!s.restore_pending());
        assert_eq!(io.writes.len(), NUM_JOINTS);
        assert!(io.writes.iter().all(|(_, a, _)| *a == 40));
    }

    #[test]
    fn abort_covers_priming_failure_and_retries_failed_off_without_losing_backup() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        s.prepare(&mut io).unwrap();
        torque_all(&mut io, true).unwrap();
        io.ignore_write = true;
        assert!(s.abort(&mut io).is_err());
        assert!(!s.armed());
        assert!(s.restore_pending());
        io.ignore_write = false;
        s.abort(&mut io).unwrap();
        assert_eq!(io.regs, original);
        assert!(!s.restore_pending());
    }

    #[test]
    fn torque_write_error_still_attempts_every_other_joint() {
        let mut io = Fake::new();
        for id in JOINT_IDS {
            io.regs.insert((id, 40), 1);
        }
        io.fail = true;
        assert!(torque_all(&mut io, false).is_err());
        assert_eq!(io.writes.len(), NUM_JOINTS);
        for id in JOINT_IDS {
            assert_eq!(io.regs[&(id, 40)], 0);
        }
    }

    #[test]
    fn abort_after_partial_parameter_setup_restores_snapshot() {
        let mut io = Fake::new();
        let original = io.regs.clone();
        let mut s = NativeState::default();
        io.fail = true;
        assert!(s.arm(&mut io).is_err());
        assert!(s.restore_pending());
        s.abort(&mut io).unwrap();
        assert_eq!(io.regs, original);
        assert!(!s.armed());
        assert!(!s.restore_pending());
    }
}
