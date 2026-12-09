//! The seam between the control loop and the physical world.
//!
//! Everything between [`RobotIo::read`] and [`RobotIo::write`] is pure computation over
//! plain data, which is what makes the loop testable without a robot.
//!
//! [`Sensors`] carries joints *and* IMU together to keep one control-loop sample shape. A bus
//! backend fills orientation only when the legacy embedded source is selected; the source
//! adapter can replace those fields with an independent process's sample without changing the
//! motor transaction or doubling bus traffic.

use crate::imu::ImuData;
use crate::model::NUM_JOINTS;

/// The maintenance adapter offered by the active bus. A profile identifies an adapter;
/// each center operation independently verifies the selected physical servo.
pub(crate) enum StudioServoProfile<'a> {
    Feetech { hd1910: &'a [bool; NUM_JOINTS] },
    Dynamixel,
}

impl StudioServoProfile<'_> {
    pub(crate) fn describe(&self, ids: &[u8]) -> Result<Vec<u8>> {
        use crate::model::{JOINT_IDS, JOINT_NAMES, joint_ids};
        let available = matches!(self, Self::Feetech { .. });
        let center = matches!(self, Self::Feetech { hd1910 } if hd1910.contains(&true));
        let all_hd1910 =
            matches!(self, Self::Feetech { hd1910 } if hd1910.iter().all(|&known| known));
        let layout =
            if all_hd1910 && (ids == JOINT_IDS.as_slice() || ids == joint_ids(true).as_slice()) {
                Some("microduck-15")
            } else {
                None
            };
        let joints = ids
            .iter()
            .zip(JOINT_NAMES)
            .map(|(id, name)| serde_json::json!({ "id": id, "name": name }))
            .collect::<Vec<_>>();
        let (profile_id, reason) = match self {
            Self::Feetech { .. } if center => ("feetech-hd1910", None),
            Self::Feetech { .. } => (
                "feetech-sts",
                Some("No recognized HD-1910 center adapter for these servos"),
            ),
            Self::Dynamixel => (
                "dynamixel2",
                Some("Studio maintenance has no Dynamixel adapter"),
            ),
        };
        serde_json::to_vec(&serde_json::json!({
            "schema": "zelux.servo-maintenance/v1", "profile_id": profile_id,
            "available": available, "reason": reason, "layout_id": layout, "joints": joints,
            "register_map": all_hd1910.then_some("feetech-sts-hd1910/v1"),
            "target": 2048, "unit": "ticks", "ticks_per_turn": 4096,
            "position_min": 0, "position_max": 4095,
            "offset_min": if center { -2047 } else { 0 },
            "offset_max": if center { 2047 } else { 0 },
            "capabilities": {
                "center": center, "restore": center, "goal": available,
                "torque": available, "read": available, "registers": available,
                "software_direction": available
            }
        }))
        .map_err(|e| IoError::Bus(format!("encode servo maintenance profile: {e}")))
    }
}

/// Validate common Studio servo write safety before delegating to a bus backend.
pub fn validate_servo_maintenance(command: &duck_ipc_proto::ServoSessionCommand) -> Result<()> {
    if let duck_ipc_proto::ServoSessionCommand::SetOffset {
        expected_offset,
        offset,
        confirmed,
        ..
    } = command
    {
        if !confirmed || expected_offset.unsigned_abs() > 2047 || offset.unsigned_abs() > 2047 {
            return Err(IoError::Bus(
                "offset change requires confirmation and bounded HD-1910 values".into(),
            ));
        }
        return Ok(());
    }
    use duck_ipc_proto::ServoSessionCommand::WriteRegister;
    let WriteRegister {
        address,
        data,
        eeprom,
        confirmed,
        ..
    } = command
    else {
        return Ok(());
    };
    if !(1..=4).contains(&data.len()) {
        return Err(IoError::Bus(
            "servo register payload length must be 1..=4".into(),
        ));
    }
    if usize::from(*address) + data.len() > 256 {
        return Err(IoError::Bus(
            "servo register write exceeds address space".into(),
        ));
    }
    // Persistent writes and shared dangerous addresses require operator confirmation.
    // Persistence is protocol-specific; backends validate the marker against their own map.
    if (*eeprom || matches!(*address, 5 | 6 | 8 | 9 | 11 | 18 | 19 | 33)) && !confirmed {
        return Err(IoError::Bus(format!(
            "servo register {address} requires explicit operator confirmation"
        )));
    }
    Ok(())
}

/// One atomic sample of the robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sensors {
    /// Joint angles in radians, indexed as [`crate::model::JOINT_NAMES`].
    pub positions: [f64; NUM_JOINTS],
    /// Joint velocities, rad/s.
    pub velocities: [f64; NUM_JOINTS],
    /// Present current magnitude, mA. Sign is dropped — direction is inferable from
    /// velocity, and every consumer so far wants load, not direction.
    pub currents_ma: [f64; NUM_JOINTS],
    pub imu: ImuData,
}

impl Default for Sensors {
    fn default() -> Self {
        Self {
            positions: [0.0; NUM_JOINTS],
            velocities: [0.0; NUM_JOINTS],
            currents_ma: [0.0; NUM_JOINTS],
            imu: ImuData::default(),
        }
    }
}

/// What the loop commands. Position control only — alpha has no velocity-mode joints.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointTargets {
    pub positions: [f64; NUM_JOINTS],
}

/// Model-space angles sent by a successful goal write. Hardware reports the angles
/// represented by its encoded counts. Joint feedback is sampled separately.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointWriteReceipt {
    pub positions: [f64; NUM_JOINTS],
    pub clamped: [bool; NUM_JOINTS],
    pub clamps_total: u64,
}

impl JointWriteReceipt {
    /// Floating-point goals are transmitted directly by the simulated backends.
    pub(crate) fn simulated(targets: &JointTargets) -> Self {
        Self {
            positions: targets.positions,
            clamped: [false; NUM_JOINTS],
            clamps_total: 0,
        }
    }
}

impl JointTargets {
    pub fn new(positions: [f64; NUM_JOINTS]) -> Self {
        Self { positions }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum IoError {
    #[error("serial port {path}: {source}")]
    Port {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("bus transaction failed: {0}")]
    Bus(String),
    /// A `sync_read` that returns the wrong number of blocks, or a block of the wrong
    /// length, means a device did not answer. Reported rather than papered over: a
    /// silently short read would leave stale values in half the joint array.
    #[error("{what}: expected {expected}, got {got}")]
    ShortRead {
        what: &'static str,
        expected: usize,
        got: usize,
    },
    #[error("simulated failure")]
    Simulated,
}

pub type Result<T> = std::result::Result<T, IoError>;

/// What the servos report about their own supply and case, rather than their motion.
///
/// Sampled about once a second rather than every tick — see [`RobotIo::slow_sensors`]. A pack
/// does not drain and a motor does not heat up in 20 ms, so the tick would be paying for a
/// second bus transaction to learn nothing new.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlowSensors {
    /// Mean supply voltage across the servos, in volts — the only battery measurement the
    /// robot has, since there is no fuel gauge anywhere on the hat.
    pub volts: f64,
    /// Per-joint case temperature in °C, indexed as [`crate::model::JOINT_NAMES`].
    ///
    /// Per-joint rather than an average because the interesting case is one joint carrying
    /// the load — a knee holding a squat runs far hotter than the mouth, and a mean over
    /// fifteen servos hides exactly the servo about to latch its overheat shutdown.
    pub temps_c: [f64; NUM_JOINTS],
}

/// IMU reads that came back byte-for-byte identical to their predecessor.
///
/// Two numbers, because they answer two different questions and only one of them is worth
/// waking someone for. The *total* says how often the board has repeated itself over the whole
/// run: sporadic hits are ordinary, since the loop and the board keep their own clocks and a
/// tick landing inside one board refresh legitimately sees the same bytes twice. The *run* says
/// whether orientation is frozen right now — a board that has stopped fusing repeats on every
/// single tick, so its run climbs without bound while a total on its own looks the same as a
/// handful of hiccups.
///
/// Reported together so no backend can offer one without the other; a run with no total to
/// scale it against is how the count came to be read as an alarm in the first place.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ImuStale {
    /// Stale reads since startup, cumulative and never reset.
    pub total: u64,
    /// Length of the current unbroken run of stale reads. Any fresh block resets it to zero.
    pub run: u64,
}

pub trait RobotIo {
    /// One transaction for the motor backend, optionally including its legacy embedded IMU.
    fn read(&mut self) -> Result<Sensors>;
    fn write(&mut self, targets: &JointTargets) -> Result<()>;

    /// Backends which know the transmitted joint goals return the receipt for this write.
    fn write_with_receipt(&mut self, targets: &JointTargets) -> Result<Option<JointWriteReceipt>> {
        self.write(targets)?;
        Ok(None)
    }

    /// Set the position P gain on every joint.
    ///
    /// Here rather than in the bus layer alone because it is what makes "go limp" mean
    /// something. Refusing to command a fallen robot only freezes it in the pose it fell
    /// in; dropping the gain lets it yield. The prototype does the same, at kP 50 against
    /// a running value of 200.
    fn set_gain(&mut self, kp: u16) -> Result<()>;

    /// Torque on or off, every joint.
    ///
    /// On the trait — rather than only on the bus — because bringing the robot up is now something
    /// the control loop does when a human asks, and everything that reaches a motor goes through
    /// [`crate::safety::Safety`], which owns the only handle.
    ///
    /// **Nothing calls this at startup, and that part has not changed.** A `robotd` restarted by an
    /// update must leave a standing robot standing: torque comes on when someone enables the policy,
    /// never because a process began.
    fn set_torque(&mut self, on: bool) -> Result<()>;

    /// Reboot one servo: the Protocol 2 REBOOT instruction.
    ///
    /// The way out of a latched hardware error — overload, overheating, electrical shock, the
    /// `shutdown` mask — which otherwise holds torque off until the battery is pulled. The servo is
    /// off the bus for a few hundred milliseconds and comes back with torque off and its RAM
    /// registers, the gains among them, at their EEPROM defaults; the caller owns putting them back.
    fn reboot(&mut self, id: u8) -> Result<()>;

    /// Supply voltage and case temperatures, in one extra transaction.
    ///
    /// Not part of [`Sensors`], and not on the tick's critical path: these registers sit at
    /// 144–146, past the end of the contiguous block [`Self::read`] fetches, so reaching them
    /// costs a transaction of its own — about a millisecond. Negligible once a second, 5% of
    /// the budget at 50 Hz.
    fn slow_sensors(&mut self) -> Result<SlowSensors>;

    /// One explicitly typed Studio operation, executed by robotd's control-thread bus owner.
    /// Backends must validate IDs, address ranges and values before touching the bus.
    fn servo_maintenance(
        &mut self,
        _command: &duck_ipc_proto::ServoSessionCommand,
    ) -> Result<Vec<u8>> {
        Err(IoError::Bus(
            "this servo backend does not implement Studio maintenance".into(),
        ))
    }

    /// Diagnostics the bus keeps about itself. Default to "nothing to report" so a fake or a
    /// future backend is not obliged to invent them.
    ///
    /// `sync_read` blocks identical to their predecessor: the board answered but did not
    /// refresh, which means the policy would be fed dead orientation. Invisible unless
    /// someone counts it, which is why it is counted.
    fn execution_status(&self) -> Option<duck_ipc_proto::DriverExecutionStatus> {
        None
    }

    fn imu_stale(&self) -> ImuStale {
        ImuStale::default()
    }

    /// Has the orientation filter converged? False for the first moments after startup.
    fn imu_ready(&self) -> bool {
        true
    }
}

/// A robot made of nothing, for tests.
///
/// Always compiled — it is what the test suite runs against, and it is why `cargo test`
/// needs no hardware, no network and no Docker. Positions echo back whatever was last
/// written, so a loop driving it behaves like a servo that tracks perfectly.
pub struct FakeIo {
    sensors: Sensors,
    /// Set to make the next [`RobotIo::read`] fail, then cleared. For exercising the
    /// loop's error path without a flaky bus.
    pub fail_next_read: bool,
    /// Reads still to fail before this one starts answering, decremented per read. Models a
    /// robot whose servos are not powered yet, and then are.
    pub fail_reads: u32,
    pub last_written: Option<JointTargets>,
    pub reads: usize,
    pub writes: usize,
    /// Last gain commanded, so a test can tell "went limp" from "stopped commanding".
    pub last_gain: Option<u16>,
    /// Whether the orientation filter reports converged. False models the first seconds after
    /// startup, when projected gravity is not yet a measurement.
    pub imu_ready: bool,
    /// What [`RobotIo::slow_sensors`] reports. Mid-pack and hand-warm by default so `--fake`
    /// shows a plausible robot; set it to exercise a flat pack or a cooking servo. `None`
    /// fails the read, which is what a robot with no bus does.
    pub slow: Option<SlowSensors>,
    /// When true, `read` reports the last written targets as the present positions.
    track_targets: bool,
    /// Last torque state commanded, or `None` if nothing ever asked. `None` is the assertion that
    /// matters most: it is what "a restart did not move the robot" looks like.
    pub torque: Option<bool>,
    /// How many times torque was written, so a test can tell "brought up once" from "written every
    /// tick" — the latter being a bus transaction per joint per tick.
    pub torque_writes: usize,
    /// Inject a rejected torque request without claiming a hardware state change.
    pub fail_next_torque: bool,
    /// Every servo id rebooted, in order.
    pub reboots: Vec<u8>,
}

impl Default for FakeIo {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeIo {
    pub fn new() -> Self {
        Self {
            sensors: Sensors::default(),
            fail_next_read: false,
            fail_reads: 0,
            last_written: None,
            reads: 0,
            writes: 0,
            last_gain: None,
            imu_ready: true,
            slow: Some(SlowSensors {
                volts: 7.4,
                temps_c: [32.0; NUM_JOINTS],
            }),
            track_targets: true,
            torque: None,
            torque_writes: 0,
            fail_next_torque: false,
            reboots: Vec::new(),
        }
    }

    /// Start from a known pose — typically [`crate::model::DEFAULT_POSITION`].
    pub fn at(positions: [f64; NUM_JOINTS]) -> Self {
        let mut io = Self::new();
        io.sensors.positions = positions;
        io
    }

    /// Freeze reported positions so they ignore what is written. Models a robot whose
    /// servos are limp, or one being pushed around by hand.
    pub fn frozen(mut self) -> Self {
        self.track_targets = false;
        self
    }

    /// Fail the next `n` reads, then behave normally. Models a board that comes up before
    /// its servo power does.
    pub fn failing_reads(mut self, n: u32) -> Self {
        self.fail_reads = n;
        self
    }

    pub fn set_imu(&mut self, imu: ImuData) {
        self.sensors.imu = imu;
    }

    pub fn positions(&self) -> [f64; NUM_JOINTS] {
        self.sensors.positions
    }
}

impl RobotIo for FakeIo {
    fn read(&mut self) -> Result<Sensors> {
        if self.fail_next_read {
            self.fail_next_read = false;
            return Err(IoError::Simulated);
        }
        if self.fail_reads > 0 {
            self.fail_reads -= 1;
            return Err(IoError::Simulated);
        }
        self.reads += 1;
        Ok(self.sensors)
    }

    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.writes += 1;
        self.last_written = Some(*targets);
        if self.track_targets {
            self.sensors.positions = targets.positions;
        }
        Ok(())
    }

    fn write_with_receipt(&mut self, targets: &JointTargets) -> Result<Option<JointWriteReceipt>> {
        self.write(targets)?;
        Ok(Some(JointWriteReceipt::simulated(targets)))
    }

    fn set_gain(&mut self, kp: u16) -> Result<()> {
        self.last_gain = Some(kp);
        Ok(())
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        if std::mem::take(&mut self.fail_next_torque) {
            return Err(IoError::Bus("injected torque failure".into()));
        }
        self.torque = Some(on);
        self.torque_writes += 1;
        Ok(())
    }

    fn reboot(&mut self, id: u8) -> Result<()> {
        self.reboots.push(id);
        Ok(())
    }

    fn imu_ready(&self) -> bool {
        self.imu_ready
    }

    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.slow.ok_or(IoError::Simulated)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::DEFAULT_POSITION;

    #[test]
    fn servo_write_requires_confirmation_for_eeprom_and_dangerous_registers() {
        use duck_ipc_proto::ServoSessionCommand::WriteRegister;
        let command = |address, eeprom, confirmed| WriteRegister {
            servo_id: 20,
            address,
            data: vec![1],
            eeprom,
            confirmed,
        };
        assert!(validate_servo_maintenance(&command(31, true, false)).is_err());
        assert!(validate_servo_maintenance(&command(18, false, false)).is_err());
        assert!(validate_servo_maintenance(&command(21, false, false)).is_ok());
        assert!(validate_servo_maintenance(&command(21, true, true)).is_ok());
    }

    #[test]
    fn servo_write_rejects_invalid_payload_bounds() {
        use duck_ipc_proto::ServoSessionCommand::WriteRegister;
        for (address, data) in [(0, vec![]), (255, vec![1, 2]), (20, vec![0; 5])] {
            let command = WriteRegister {
                servo_id: 20,
                address,
                data,
                eeprom: true,
                confirmed: true,
            };
            assert!(validate_servo_maintenance(&command).is_err());
        }
    }

    /// The loop's whole contract in slice 1: whatever it writes, it reads back. A FakeIo
    /// that ignored writes would make every hold-pose test pass vacuously.
    #[test]
    fn fake_io_tracks_what_was_written() {
        let mut io = FakeIo::at(DEFAULT_POSITION);
        assert_eq!(io.read().unwrap().positions, DEFAULT_POSITION);

        let mut moved = DEFAULT_POSITION;
        moved[0] = 0.5;
        io.write(&JointTargets::new(moved)).unwrap();
        assert_eq!(io.read().unwrap().positions, moved);
        assert_eq!(io.writes, 1);
    }

    /// A limp or hand-held robot does not follow commands. Slice 2's safety work needs to
    /// be testable against that, so the divergence has to be expressible.
    #[test]
    fn frozen_fake_io_ignores_writes() {
        let mut io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut moved = DEFAULT_POSITION;
        moved[0] = 0.5;
        io.write(&JointTargets::new(moved)).unwrap();
        assert_eq!(io.read().unwrap().positions, DEFAULT_POSITION);
    }

    #[test]
    fn frozen_fake_receipt_reports_the_command_while_feedback_stays_put() {
        let mut io = FakeIo::at(DEFAULT_POSITION).frozen();
        let targets = JointTargets::new([0.25; NUM_JOINTS]);
        let receipt = io.write_with_receipt(&targets).unwrap().unwrap();
        assert_eq!(receipt.positions, io.last_written.unwrap().positions);
        assert_eq!(receipt.positions, targets.positions);
        assert_eq!(receipt.clamped, [false; NUM_JOINTS]);
        assert_eq!(receipt.clamps_total, 0);
        assert_eq!(io.writes, 1);
        assert_eq!(io.read().unwrap().positions, DEFAULT_POSITION);
    }

    /// A read failure must be a one-shot, or a test that injects one can never recover and
    /// the loop's retry path is untestable.
    #[test]
    fn simulated_read_failure_clears_itself() {
        let mut io = FakeIo::new();
        io.fail_next_read = true;
        assert!(io.read().is_err());
        assert!(io.read().is_ok());
    }
}

#[cfg(test)]
mod servo_center_validation_tests {
    use super::*;
    #[test]
    fn center_requires_confirmation_and_bounded_values() {
        let command =
            |confirmed, offset, expected_position| duck_ipc_proto::ServoSessionCommand::SetOffset {
                servo_id: 20,
                expected_offset: 0,
                offset,
                expected_position,
                confirmed,
            };
        assert!(validate_servo_maintenance(&command(true, -12, Some(2060))).is_ok());
        assert!(validate_servo_maintenance(&command(false, -12, Some(2060))).is_err());
        assert!(validate_servo_maintenance(&command(true, 2048, None)).is_err());
        // Register 56 carries a u16 wire value, validated against the model by the bus owner.
        assert!(validate_servo_maintenance(&command(true, 0, Some(0x9001))).is_ok());
    }
}
