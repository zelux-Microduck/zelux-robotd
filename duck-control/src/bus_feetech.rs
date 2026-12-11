//! The Feetech bus — STS/SMS-protocol servos (HD-1910) in place of the XL330s.
//!
//! The same shape as [`crate::bus`]: one complete joint snapshot per tick, one `sync_write` of goal
//! positions, and the same startup census, register check and motor-swap path. What differs is
//! the wire — Feetech's own framing (`FF FF id len instr … ~sum`), which `rustypot` carries as
//! its "protocol v1" together with the STS register table — and four facts about the servo
//! that change what the code around the wire has to do:
//!
//! - **One block holds everything.** Position, speed, load, voltage, temperature, status and
//!   current sit contiguously at 56–70. The tick's read already carries the supply voltage and
//!   the case temperature, so [`RobotIo::slow_sensors`] costs no transaction of its own here.
//! - **The gains live in EEPROM.** P/D/I are at 21–23, inside the EEPROM area. The servo's
//!   write lock (register 55) ships *closed*, and a write to an EEPROM address while it is
//!   closed is accepted but not persisted — which is exactly the RAM semantics the XL330's
//!   gains have, and what [`RobotIo::set_gain`] relies on. Nothing here opens the lock for a
//!   gain write, so a limp fall does not cost an EEPROM cycle.
//! - **The sign of a joint is not a given.** On the XL330 robot the horn orientation fixes the
//!   positive direction and it matches the model. With different servos in remodelled parts
//!   that has to be measured per joint, so it is a parameter: [`FeetechConfig::directions`].
//! - **An optional IMU-DXL shares this controller.** It is read by the sole bus owner
//!   after the motor transaction; the model adapter supplies normalised orientation.
//!   No IMU is addressed unless explicitly selected.
//!
//! Register addresses and semantics are from Feetech's *磁编码 STS 内存表* v1.1 (2026-08-27) and
//! *SCS 通信协议* v1.0 (2026-06-09); `rustypot`'s `sts3215` table agrees with them.

use std::f64::consts::PI;
use std::time::{Duration, Instant};

use rustypot::servo::feetech::sts3215::Sts3215Controller;

use crate::imu::ImuData;
use crate::imu_dxl::{self, ImuDxl};
use crate::io::ImuStale;
use crate::io::{IoError, JointTargets, Result, RobotIo, Sensors, SlowSensors};
use crate::model::{
    BAUD_RATE, FACTORY_ID, FEETECH_EXPECTED_MODE, JOINT_IDS, JOINT_NAMES, NUM_JOINTS,
};

mod target_limits;
use target_limits::Hd1910JointLimits;

/// What `rustypot` returns. Its own alias is private, so it is spelled out here.
type RpResult<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// HD-1910 register 31: field evidence confirms bit15 sign, magnitude <=2047.
/// Other STS models need a separately verified codec; do not generalize this profile.
fn decode_studio_offset(raw: u16) -> Result<i16> {
    if raw & !0x87ff != 0 {
        return Err(IoError::Bus(format!(
            "invalid HD-1910 offset encoding: {raw:#06x}; expected bit15 sign and magnitude <=2047"
        )));
    }
    Ok(if raw & 0x8000 != 0 {
        -((raw & 0x07ff) as i16)
    } else {
        raw as i16
    })
}

fn encode_studio_offset(offset: i16) -> Result<u16> {
    if offset.unsigned_abs() > 2047 {
        return Err(IoError::Bus("STS offset must be within -2047..2047".into()));
    }
    Ok(offset.unsigned_abs() | if offset < 0 { 0x8000 } else { 0 })
}

/// Offset is physical single-turn even when register 56 preserves the full signed count.
fn studio_center_offset(offset: i16, position: u16) -> Result<i16> {
    encode_studio_offset(offset)?;
    let result = (i32::from(offset) + sign_magnitude(position)).rem_euclid(4096) - 2048;
    if result == -2048 {
        return Err(IoError::Bus(
            "unrepresentable STS half-turn center offset".into(),
        ));
    }
    Ok(result as i16)
}

/// Every center needs single-turn control; only the extended path uses the HLS instruction.
fn validate_studio_center_profile(id: u8, registers: &[u8], extended: bool) -> Result<()> {
    if registers.len() != 34 {
        return Err(IoError::Bus(format!("ID {id}: short center profile read")));
    }
    validate_studio_center_identity(id, registers)?;
    if extended && registers[..2] != [3, 46] {
        return Err(IoError::Bus(format!(
            "ID {id}: extended center feedback requires verified HD-1910 firmware 3.46 (model 10/31, little endian)"
        )));
    }
    let min = u16::from_le_bytes([registers[9], registers[10]]);
    let max = u16::from_le_bytes([registers[11], registers[12]]);
    let phase = registers[18];
    let mode = registers[33];
    if !matches!(mode, 0 | 4) || min >= max || max > 4095 {
        return Err(IoError::Bus(format!(
            "ID {id}: center requires single-turn position mode and valid limits; mode={mode}, limits={min}..{max}"
        )));
    }
    if extended && phase & 0x10 == 0 {
        return Err(IoError::Bus(format!(
            "ID {id}: full-angle position feedback is disabled (phase={phase})"
        )));
    }
    Ok(())
}

fn validate_studio_center_identity(id: u8, registers: &[u8]) -> Result<()> {
    if registers.get(2..5) != Some(&[0, 10, 31][..]) {
        return Err(IoError::Bus(format!(
            "ID {id}: HD-1910 center requires little-endian model 10/31"
        )));
    }
    Ok(())
}

struct StudioCenterState {
    raw_offset: u16,
    offset: i16,
    position: u16,
}

impl StudioCenterState {
    fn check_expected(&self, id: u8, offset: i16, position: Option<u16>) -> Result<()> {
        if self.offset != offset
            || position
                .is_some_and(|p| sign_magnitude(self.position).abs_diff(sign_magnitude(p)) > 2)
        {
            return Err(IoError::Bus(format!(
                "ID {id}: center preview is stale; refresh before writing"
            )));
        }
        Ok(())
    }
}

/// Start of the feedback block: `present_position` (56, 2) · `present_speed` (58, 2) ·
/// `present_load` (60, 2) · `present_voltage` (62) · `present_temperature` (63) · async-write
/// flag (64) · `status` (65) · `moving` (66) · goal readback (67, 2) · `present_current` (69, 2).
const READ_ADDR: u8 = 56;
const READ_LEN: u8 = 15;

/// `goal_position`, two bytes, little-endian. Written raw rather than through rustypot's
/// `AnglePosition` so the per-joint direction and the 0–4095 clamp are applied in one place.
const GOAL_POSITION_ADDR: u8 = 42;

/// Version block: firmware major/minor, the endianness flag, servo major/minor.
const VERSION_ADDR: u8 = 0;
const VERSION_LEN: u8 = 5;

/// Encoder steps per revolution, and the register value that means 0 rad.
const STEPS_PER_REV: f64 = 4096.0;
const RAW_MAX: i32 = 4095;

/// `present_current` counts 6.5 mA each (STS table, register 69).
const MILLIAMPS_PER_COUNT: f64 = 6.5;

/// `present_voltage` counts 0.1 V each.
const VOLTS_PER_COUNT: f64 = 0.1;

/// Same bound as the Dynamixel bus, for the same reason: a missing device must cost a bounded
/// hiccup, not the serial driver's default.
const READ_TIMEOUT: Duration = Duration::from_millis(30);

/// The protocol document gives "about 800 ms" for the REBOOT instruction (0x08). The XL330
/// path waits 500 ms; that would ping a Feetech servo while it is still down and fail an
/// adoption that worked.
const REBOOT_SETTLE: Duration = Duration::from_millis(1100);

/// Pause after each EEPROM write, as on the other bus.
const EEPROM_SETTLE: Duration = Duration::from_millis(20);

/// `phase` (register 18) bit 2: speed registers count 0.0146 rpm — one encoder step per second —
/// when set, and 0.732 rpm — fifty steps per second — when clear.
const PHASE_SPEED_UNIT_FINE: u8 = 1 << 2;

/// What this backend needs to know that the bus cannot tell it.
#[derive(Debug, Clone, PartialEq)]
pub struct FeetechConfig {
    pub joint_ids: [u8; NUM_JOINTS],
    /// Only the selected native HD1910 profile uses alpha's model-space bounds.
    native_limits: Option<Box<Hd1910JointLimits>>,
    /// Feetech `P` per unit of the XL330 `position_p_gain` the rest of the daemon thinks in.
    ///
    /// The control loop's gains (200 running, 160 standing, 50 limp) are XL330 register
    /// values on a 0–16383 scale; the STS `P` is one byte. The factory HD-1910 value is 32, and
    /// 32 / 200 = 0.16 is the starting point — it makes "running gain" mean "factory stiffness".
    /// Calibrate against a step response on the bench; see `software/飞特适配架构.md` §3.3.
    pub p_scale: f64,
    /// +1 or −1 per joint, indexed as [`JOINT_NAMES`]: whether the servo's increasing count is
    /// the model's positive rotation. Measured on the robot, not derived.
    pub directions: [f64; NUM_JOINTS],
}

impl Default for FeetechConfig {
    fn default() -> Self {
        Self {
            native_limits: None,
            joint_ids: JOINT_IDS,
            p_scale: 0.16,
            directions: [1.0; NUM_JOINTS],
        }
    }
}

impl FeetechConfig {
    /// Build from the parameter file's plain values, refusing anything that is not ±1 — a
    /// direction of 0 would pin a joint at its zero, and 2 would double every angle.
    pub fn new(p_scale: f64, directions: &[i8]) -> std::result::Result<Self, String> {
        if directions.len() != NUM_JOINTS {
            return Err(format!(
                "bus.feetech.directions has {} entries, expected {NUM_JOINTS}",
                directions.len()
            ));
        }
        if !(p_scale.is_finite() && p_scale > 0.0) {
            return Err(format!(
                "bus.feetech.p_scale must be positive, got {p_scale}"
            ));
        }
        let mut out = [1.0; NUM_JOINTS];
        for (i, &d) in directions.iter().enumerate() {
            out[i] = match d {
                1 => 1.0,
                -1 => -1.0,
                other => {
                    return Err(format!(
                        "bus.feetech.directions[{i}] ({}) must be 1 or -1, got {other}",
                        JOINT_NAMES[i]
                    ));
                }
            };
        }
        Ok(Self {
            native_limits: None,
            joint_ids: JOINT_IDS,
            p_scale,
            directions: out,
        })
    }

    pub fn with_hd1910_limits(
        mut self,
        measured_deg: &std::collections::BTreeMap<String, [f64; 2]>,
    ) -> std::result::Result<Self, String> {
        self.native_limits = Some(Box::new(Hd1910JointLimits::new(measured_deg)?));
        Ok(self)
    }

    fn hd1910_native(&self) -> bool {
        self.native_limits.is_some()
    }

    /// Saved directions remain attached to physical IDs, not to a side label.
    /// Limits describe the logical mechanism and stay at their model index.
    pub fn with_leg_mapping(mut self, mirrored: bool) -> Self {
        let next_ids = crate::model::joint_ids(mirrored);
        if self.joint_ids != next_ids {
            for index in 0..5 {
                self.directions.swap(index, index + 10);
            }
        }
        self.joint_ids = next_ids;
        self
    }
}

pub struct FeetechIo {
    controller: Sts3215Controller,
    config: FeetechConfig,
    /// From the existing startup version reads, indexed in the active joint order.
    /// Center writes always verify the individual servo's identity again.
    studio_hd1910: [bool; NUM_JOINTS],
    /// Encoder steps per second for one count of a speed register — 1 or 50, from `phase`.
    /// Read at [`Self::check_registers`]; 1 until then, which is what the servos ship with.
    speed_steps_per_count: f64,
    /// Voltage and temperatures from the last tick's block, so `slow_sensors` is free.
    last_slow: Option<SlowSensors>,
    imu_dxl: Option<ImuDxl>,
    native: crate::hd1910::NativeState,
    clamps_total: u64,
    last_slow_at: Option<Instant>,
}

impl FeetechIo {
    /// Reuses this controller; never opens a second handle to the shared bus.
    pub fn enable_imu_dxl(
        &mut self,
        mount: [f64; 4],
        max_age: Duration,
        gyro_degrees_per_count: f64,
    ) -> Result<()> {
        self.imu_dxl = Some(ImuDxl::new(mount, max_age, gyro_degrees_per_count)?);
        Ok(())
    }

    pub(crate) fn install_imu_dxl(&mut self, adapter: ImuDxl) {
        self.imu_dxl = Some(adapter);
    }

    fn poll_imu_dxl(&mut self) -> Option<ImuData> {
        let imu = self.imu_dxl.as_mut()?;
        let started = std::time::Instant::now();
        if !imu.prepare_feetech(started, |id, address, length| {
            self.controller
                .read_raw_data(id, address, length)
                .map_err(|e| IoError::Bus(format!("IMU-DXL identity read: {e}")))
        }) {
            return Some(imu.sample(started).data);
        }
        let frame = imu_dxl::transaction::feetech(|ids, address, length| {
            self.controller
                .sync_read_raw_data(ids, address, length)
                .map_err(|e| IoError::Bus(format!("IMU-DXL Feetech read: {e}")))
        });
        let now = std::time::Instant::now();
        // Conservatively age the sample from request start, not transaction end.
        imu.observe(frame, started);
        Some(imu.sample(now).data)
    }

    /// Executes Studio's typed maintenance operations on this already-open controller.
    pub fn servo_maintenance(
        &mut self,
        command: &duck_ipc_proto::ServoSessionCommand,
    ) -> Result<Vec<u8>> {
        use duck_ipc_proto::ServoSessionCommand as Command;
        crate::io::validate_servo_maintenance(command)?;
        match command {
            Command::CenterProfile {} => crate::io::StudioServoProfile::Feetech {
                hd1910: &self.studio_hd1910,
            }
            .describe(&self.config.joint_ids),
            Command::CenterPreview {
                servo_id,
                expected_position,
                expected_offset,
            } => self.studio_center_preview(*servo_id, *expected_position, *expected_offset),
            Command::SetOffset {
                servo_id,
                expected_offset,
                offset,
                expected_position,
                ..
            } => self.studio_set_offset(*servo_id, *expected_offset, *offset, *expected_position),
            Command::Snapshot => {
                let blocks = self
                    .controller
                    .sync_read_raw_data(&self.config.joint_ids, READ_ADDR, READ_LEN)
                    .map_err(|e| IoError::Bus(format!("Studio servo snapshot: {e}")))?;
                if blocks.len() != JOINT_IDS.len() {
                    return Err(IoError::ShortRead {
                        what: "Studio servo snapshot",
                        expected: JOINT_IDS.len(),
                        got: blocks.len(),
                    });
                }
                let torques = self
                    .controller
                    .sync_read_raw_data(&self.config.joint_ids, 40, 1)
                    .map_err(|e| IoError::Bus(format!("Studio servo torque snapshot: {e}")))?;
                if torques.len() != JOINT_IDS.len() || torques.iter().any(|block| block.len() != 1)
                {
                    return Err(IoError::Bus("short Studio servo torque snapshot".into()));
                }
                serde_json::to_vec(&serde_json::json!({
                    "online": blocks.len(), "ids": self.config.joint_ids,
                    "leg_ids_mirrored": self.config.joint_ids != JOINT_IDS,
                    "items": self.config.joint_ids.iter().zip(blocks).zip(torques).enumerate().map(|(index, ((&id, raw), torque))| serde_json::json!({"id": id, "model_direction": self.config.directions[index], "raw": raw, "torque": torque[0] != 0})).collect::<Vec<_>>()
                })).map_err(|e| IoError::Bus(format!("encode servo snapshot: {e}")))
            }
            Command::ReadRegister {
                servo_id,
                address,
                length,
            } => {
                validate_studio_id(*servo_id)?;
                if !(1..=32).contains(length) || usize::from(*address) + usize::from(*length) > 128
                {
                    return Err(IoError::Bus("invalid Studio register read range".into()));
                }
                self.controller
                    .read_raw_data(*servo_id, *address, *length)
                    .map_err(|e| {
                        IoError::Bus(format!("read servo {servo_id} register {address}: {e}"))
                    })
            }
            Command::WriteRegister {
                servo_id,
                address,
                data,
                eeprom,
                confirmed: _,
            } => {
                validate_studio_id(*servo_id)?;
                validate_studio_write_range(*address, data, *eeprom)?;
                if *eeprom {
                    let torque = self
                        .controller
                        .read_raw_data(*servo_id, 40, 1)
                        .map_err(|e| {
                            IoError::Bus(format!("read torque before EEPROM write: {e}"))
                        })?;
                    if torque.as_slice() != [0] {
                        return Err(IoError::Bus(
                            "EEPROM writes require explicit torque off".into(),
                        ));
                    }
                    self.with_eeprom_unlocked(*servo_id, |controller| {
                        controller.write_raw_data(*servo_id, *address, data.clone())
                    })?;
                } else {
                    self.controller
                        .write_raw_data(*servo_id, *address, data.clone())
                        .map_err(|e| {
                            IoError::Bus(format!("write servo {servo_id} register {address}: {e}"))
                        })?;
                }
                Ok(b"ok".to_vec())
            }
            Command::SetTorque { on, servo_ids } => {
                let ids = studio_ids(servo_ids)?;
                if *on {
                    let positions = self
                        .controller
                        .sync_read_raw_data(&ids, 56, 2)
                        .map_err(|e| IoError::Bus(format!("read torque-on hold positions: {e}")))?;
                    if positions.len() != ids.len() || positions.iter().any(|p| p.len() != 2) {
                        return Err(IoError::Bus(
                            "cannot enable torque without fresh hold positions".into(),
                        ));
                    }
                    self.controller
                        .sync_write_raw_data(&ids, 42, &positions)
                        .map_err(|e| IoError::Bus(format!("set torque-on hold positions: {e}")))?;
                    let holds = self
                        .controller
                        .sync_read_raw_data(&ids, 42, 2)
                        .map_err(|e| IoError::Bus(format!("read torque-on hold positions: {e}")))?;
                    if holds != positions {
                        return Err(IoError::Bus(
                            "torque-on hold position readback mismatch".into(),
                        ));
                    }
                }
                crate::hd1910::torque_ids(&mut self.controller, &ids, *on)?;
                Ok(b"ok".to_vec())
            }
            Command::SyncGoals { goals } => {
                if goals.is_empty() || goals.len() > JOINT_IDS.len() {
                    return Err(IoError::Bus(
                        "invalid Studio synchronized goal count".into(),
                    ));
                }
                let mut ids = Vec::with_capacity(goals.len());
                let mut data = Vec::with_capacity(goals.len());
                for goal in goals {
                    validate_studio_id(goal.servo_id)?;
                    if ids.contains(&goal.servo_id) || goal.position > 4095 || goal.speed > 3400 {
                        return Err(IoError::Bus(
                            "invalid or duplicate Studio servo goal".into(),
                        ));
                    }
                    ids.push(goal.servo_id);
                    data.push(studio_goal_bytes(goal.position, goal.speed));
                }
                self.controller
                    .sync_write_raw_data(&ids, 42, &data)
                    .map_err(|e| IoError::Bus(format!("write Studio servo goals: {e}")))?;
                Ok(b"ok".to_vec())
            }
        }
    }

    fn read_center_register(&mut self, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
        self.controller
            .read_raw_data(id, address, length)
            .map_err(|e| IoError::Bus(format!("ID {id}: read center register {address}: {e}")))
    }

    fn studio_center_state(&mut self, id: u8) -> Result<StudioCenterState> {
        if !self.config.joint_ids.contains(&id) {
            return Err(IoError::Bus(format!(
                "servo ID {id} is not a configured joint"
            )));
        }
        let torque = self.read_center_register(id, 40, 1)?;
        let old = self.read_center_register(id, 31, 2)?;
        let present = self.read_center_register(id, 56, 4)?;
        if torque.as_slice() != [0] || old.len() != 2 || present.len() != 4 {
            return Err(IoError::Bus(format!(
                "ID {id}: center calibration requires torque off and valid feedback"
            )));
        }
        let speed = u16::from_le_bytes([present[2], present[3]]) & 0x7fff;
        if speed > 5 {
            return Err(IoError::Bus(format!(
                "ID {id}: servo is moving; refresh before writing"
            )));
        }
        let raw_offset = u16::from_le_bytes([old[0], old[1]]);
        Ok(StudioCenterState {
            raw_offset,
            offset: decode_studio_offset(raw_offset)
                .map_err(|e| IoError::Bus(format!("ID {id}: {e}")))?,
            position: u16::from_le_bytes([present[0], present[1]]),
        })
    }

    fn studio_center_plan(
        &mut self,
        id: u8,
        state: &StudioCenterState,
        preview: u16,
    ) -> Result<(i16, bool)> {
        let extended = preview > 4095 || state.position > 4095;
        validate_studio_center_profile(
            id,
            &self.read_center_register(id, VERSION_ADDR, 34)?,
            extended,
        )?;
        let offset = studio_center_offset(state.offset, preview)
            .map_err(|e| IoError::Bus(format!("ID {id}: {e}")))?;
        Ok((offset, extended))
    }

    fn studio_center_preview(
        &mut self,
        id: u8,
        position: Option<u16>,
        offset: Option<i16>,
    ) -> Result<Vec<u8>> {
        if position.is_some() != offset.is_some() {
            return Err(IoError::Bus(format!(
                "ID {id}: expected_position and expected_offset must be provided together"
            )));
        }
        let state = self.studio_center_state(id)?;
        if let Some(expected) = offset {
            state.check_expected(id, expected, position)?;
        }
        let raw = position.unwrap_or(state.position);
        let (planned, _) = self.studio_center_plan(id, &state, raw)?;
        let pos = sign_magnitude(raw).rem_euclid(4096);
        let diff_deg = f64::from(2048 - pos) * 360.0 / 4096.0;
        serde_json::to_vec(&serde_json::json!({
            "id": id, "raw_pos": raw, "pos": pos, "target": 2048,
            "offset": state.offset, "planned_offset": planned, "torque": false,
            "diff_deg": (diff_deg * 10.0).round() / 10.0
        }))
        .map_err(|e| IoError::Bus(format!("encode center preview: {e}")))
    }

    fn studio_set_offset(
        &mut self,
        id: u8,
        expected: i16,
        offset: i16,
        position: Option<u16>,
    ) -> Result<Vec<u8>> {
        let state = self.studio_center_state(id)?;
        let current_position = state.position;
        state.check_expected(id, expected, position)?;
        let extended = if let Some(preview) = position {
            let (calculated, extended) = self.studio_center_plan(id, &state, preview)?;
            if offset != calculated {
                return Err(IoError::Bus(format!(
                    "ID {id}: center offset calculation mismatch: expected {calculated}, got {offset}; refresh the preview"
                )));
            }
            extended
        } else {
            // Restore uses the journal's saved offset, independent of the current physical pose.
            validate_studio_center_identity(
                id,
                &self.read_center_register(id, VERSION_ADDR, VERSION_LEN)?,
            )?;
            false
        };
        let old = state.raw_offset.to_le_bytes().to_vec();
        let new = encode_studio_offset(offset)?.to_le_bytes().to_vec();
        self.with_eeprom_unlocked(id, |controller| {
            let operation: RpResult<()> = (|| {
                if extended {
                    // A register-31 write alone can leave the feedback a whole turn away.
                    let calibration = controller.calibrate_hd1910_center(id);
                    std::thread::sleep(Duration::from_millis(100));
                    calibration?;
                } else {
                    controller.write_raw_data(id, 31, new.clone())?;
                    std::thread::sleep(EEPROM_SETTLE);
                }
                let actual = controller.read_raw_data(id, 31, 2)?;
                if actual != new {
                    return Err(std::io::Error::other("offset readback mismatch").into());
                }
                if position.is_some() {
                    let after = controller.read_raw_data(id, 56, 2)?;
                    if after.len() != 2
                        || u16::from_le_bytes([after[0], after[1]]).abs_diff(2048) > 2
                    {
                        return Err(
                            std::io::Error::other(format!(
                                "center position readback mismatch: before={current_position}, offset_before={expected}, offset_requested={offset}, position_after={after:?}, expected=2048"
                            )).into()
                        );
                    }
                }
                Ok(())
            })();
            if let Err(error) = operation {
                let rollback = controller
                    .write_raw_data(id, 31, old.clone())
                    .and_then(|_| {
                        std::thread::sleep(EEPROM_SETTLE);
                        controller.read_raw_data(id, 31, 2)
                    });
                let rollback_status = match rollback {
                    Ok(value) if value == old && extended => match controller.read_raw_data(id, 56, 2) {
                        Ok(value) if value.len() == 2 && sign_magnitude(u16::from_le_bytes([value[0], value[1]]))
                            .abs_diff(sign_magnitude(current_position)) <= 2 => "verified".to_string(),
                        _ => "offset restored, full-angle position unverified; inspect hardware".to_string(),
                    },
                    Ok(value) if value == old => "verified".to_string(),
                    Ok(_) => "READBACK MISMATCH; inspect hardware".to_string(),
                    Err(e) => format!("FAILED: {e}"),
                };
                return Err(std::io::Error::other(format!(
                    "{error}; rollback: {rollback_status}"
                ))
                .into());
            }
            Ok(())
        })?;
        serde_json::to_vec(&serde_json::json!({"offset_before": expected, "offset_after": offset}))
            .map_err(|e| IoError::Bus(format!("encode center result: {e}")))
    }

    pub fn open(port: &str, config: FeetechConfig) -> Result<Self> {
        Ok(Self {
            controller: open_controller(port, BAUD_RATE)?,
            config,
            studio_hd1910: [false; NUM_JOINTS],
            speed_steps_per_count: 1.0,
            last_slow: None,
            imu_dxl: None,
            native: Default::default(),
            clamps_total: 0,
            last_slow_at: None,
        })
    }

    /// Assert the registers the control loop depends on, and correct the one that is safe to.
    ///
    /// Returns how many were corrected. Only the baud rate is ever written: a servo at another
    /// speed would not have answered the census, so in practice this finds nothing, and it is
    /// here for the replacement path. The rest is reported and left alone on purpose —
    ///
    /// - `mode`: the HD-1910 ships in mode 4, "pure position PD", which is what the policy is
    ///   to be trained against. A servo in another mode still answers and still moves, just
    ///   differently; rewriting fifteen EEPROMs on a guess is worse than saying so.
    /// - `response_status_level`: must be 1. At 0 the servo acknowledges nothing but reads, and
    ///   every `rustypot` write then costs a 30 ms timeout and reports failure. That cannot be
    ///   worked around from here, so it is an error rather than a warning.
    ///
    /// Also reads `phase` once, which decides the unit of every speed register.
    pub fn check_registers(&mut self) -> Result<usize> {
        let mut fixed = 0;
        for &id in &JOINT_IDS {
            fixed += self.check_registers_of(id)?;
        }
        self.read_speed_unit()?;
        Ok(fixed)
    }

    fn check_registers_of(&mut self, id: u8) -> Result<usize> {
        let version = self
            .controller
            .read_raw_data(id, VERSION_ADDR, VERSION_LEN)
            .map_err(|e| IoError::Bus(format!("read version block on {id}: {e}")))?;
        if version.len() != VERSION_LEN as usize {
            return Err(IoError::ShortRead {
                what: "version block",
                expected: VERSION_LEN as usize,
                got: version.len(),
            });
        }
        if let Some(index) = self.config.joint_ids.iter().position(|&joint| joint == id) {
            self.studio_hd1910[index] = validate_studio_center_identity(id, &version).is_ok();
        }
        // Register 2 is the endianness flag; 0 is little-endian, which every decode below
        // assumes. The potentiometer SCS family is big-endian and shares the instruction set.
        if version[2] != 0 {
            return Err(IoError::Bus(format!(
                "servo {id} reports big-endian registers (END = {}); this backend is for the \
                 magnetic-encoder STS/SMS family",
                version[2]
            )));
        }

        let level = first(
            self.controller.read_response_status_level(id),
            "response_status_level",
            id,
        )?;
        if level != 1 {
            return Err(IoError::Bus(format!(
                "servo {id} has response_status_level = {level}; it must be 1 or no write is \
                 ever acknowledged — set it with the Feetech debug tool"
            )));
        }

        let mode = first(self.controller.read_mode(id), "mode", id)?;
        if mode != FEETECH_EXPECTED_MODE {
            tracing::warn!(
                id,
                mode,
                want = FEETECH_EXPECTED_MODE,
                firmware = %format!("{}.{}", version[0], version[1]),
                "servo is not in the expected operating mode; left as it is"
            );
        }

        let mut fixed = 0;
        let baud = first(self.controller.read_baudrate(id), "baudrate", id)?;
        if baud != 0 {
            tracing::warn!(
                id,
                got = baud,
                want = 0,
                "correcting motor baud rate register"
            );
            self.with_eeprom_unlocked(id, |c| c.write_baudrate(id, 0))?;
            fixed += 1;
        }
        Ok(fixed)
    }

    /// `phase` bit 2 decides whether a speed count is one step per second or fifty.
    fn read_speed_unit(&mut self) -> Result<()> {
        let id = JOINT_IDS[0];
        let phase = first(self.controller.read_phase(id), "phase", id)?;
        self.speed_steps_per_count = if self.config.hd1910_native() {
            crate::hd1910::SPEED_STEPS_PER_COUNT
        } else if phase & PHASE_SPEED_UNIT_FINE != 0 {
            1.0
        } else {
            50.0
        };
        tracing::info!(
            phase,
            steps_per_count = self.speed_steps_per_count,
            "servo speed unit"
        );
        Ok(())
    }

    /// Run `write` with the EEPROM lock open, and close it again whatever happened.
    fn with_eeprom_unlocked(
        &mut self,
        id: u8,
        write: impl FnOnce(&mut Sts3215Controller) -> RpResult<()>,
    ) -> Result<()> {
        self.controller
            .write_lock(id, false)
            .map_err(|e| IoError::Bus(format!("unlock eeprom on {id}: {e}")))?;
        let result = write(&mut self.controller);
        std::thread::sleep(EEPROM_SETTLE);
        let relock = self.controller.write_lock(id, true);
        result.map_err(|e| IoError::Bus(format!("eeprom write on {id}: {e}")))?;
        relock.map_err(|e| IoError::Bus(format!("relock eeprom on {id}: {e}")))
    }

    /// The expected servo IDs that do not answer a ping, in [`JOINT_IDS`] order.
    pub fn missing_servos(&mut self) -> Result<Vec<u8>> {
        let mut missing = Vec::new();
        for &id in &JOINT_IDS {
            let answered = self
                .controller
                .ping(id)
                .map_err(|e| IoError::Bus(format!("ping {id}: {e}")))?;
            if !answered {
                missing.push(id);
            }
        }
        Ok(missing)
    }

    /// Flash a factory-fresh servo so it takes the place of the one that is missing.
    ///
    /// A new Feetech servo answers as ID 1 and already at 1 Mbps, so unlike the XL330 path there
    /// is no second baud rate to look at: unlock, write the ID, lock, check, reboot.
    ///
    /// The reboot is kept, for a different reason than on the XL330. There it clears an alert;
    /// here it is the proof that the new ID reached EEPROM — an ID written with the lock still
    /// closed answers until the next power cycle and then is 1 again, and this is the moment to
    /// find that out rather than the next morning.
    pub fn adopt_replacement(&mut self, id: u8) -> Result<bool> {
        let name = self
            .config
            .joint_ids
            .iter()
            .position(|&j| j == id)
            .map(|i| JOINT_NAMES[i])
            .ok_or_else(|| IoError::Bus(format!("{id} is not a joint id")))?;

        let fresh = self
            .controller
            .ping(FACTORY_ID)
            .map_err(|e| IoError::Bus(format!("ping factory id {FACTORY_ID}: {e}")))?;
        if !fresh {
            return Ok(false);
        }
        tracing::warn!(
            id,
            joint = name,
            "factory-fresh servo on the bus; flashing it as the missing joint"
        );

        // The lock is per servo and the servo changes address half way through: open it under
        // the old ID, close it under the new one.
        self.controller
            .write_lock(FACTORY_ID, false)
            .map_err(|e| IoError::Bus(format!("unlock eeprom on {FACTORY_ID}: {e}")))?;
        self.controller
            .write_id(FACTORY_ID, id)
            .map_err(|e| IoError::Bus(format!("write id {id} on {FACTORY_ID}: {e}")))?;
        std::thread::sleep(EEPROM_SETTLE);
        self.controller
            .write_lock(id, true)
            .map_err(|e| IoError::Bus(format!("relock eeprom on {id}: {e}")))?;

        let fixed = self.check_registers_of(id)?;

        RobotIo::reboot(self, id)?;
        std::thread::sleep(REBOOT_SETTLE);
        let back = self
            .controller
            .ping(id)
            .map_err(|e| IoError::Bus(format!("ping {id} after reboot: {e}")))?;
        if !back {
            return Err(IoError::Bus(format!(
                "servo {id} ({name}) was flashed but did not come back from its reboot — \
                 the id did not reach eeprom, or the firmware has no REBOOT instruction"
            )));
        }
        let status = first(self.controller.read_status(id), "status", id)?;
        if status != 0 {
            tracing::error!(
                id,
                joint = name,
                status,
                "replacement servo still reports a fault after its reboot"
            );
        }
        tracing::warn!(
            id,
            joint = name,
            registers_fixed = fixed,
            "replacement servo adopted"
        );
        Ok(true)
    }

    /// Present positions only, in model radians.
    pub fn present_positions(&mut self) -> Result<[f64; NUM_JOINTS]> {
        let blocks = self
            .controller
            .sync_read_raw_data(&self.config.joint_ids, READ_ADDR, 2)
            .map_err(|e| IoError::Bus(format!("read present positions: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "present positions",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }
        let mut out = [0.0; NUM_JOINTS];
        for (joint, block) in blocks.iter().enumerate() {
            if block.len() != 2 {
                return Err(IoError::ShortRead {
                    what: "present position",
                    expected: 2,
                    got: block.len(),
                });
            }
            let raw = u16::from_le_bytes([block[0], block[1]]);
            out[joint] = raw_to_rad(raw, self.config.directions[joint]);
        }
        Ok(out)
    }

    /// Torque on every servo. Every servo is written whatever the others said — see
    /// [`crate::bus::DynamixelIo::set_torque`] for the fall this guards against.
    pub fn set_torque(&mut self, on: bool) -> Result<()> {
        if self.config.hd1910_native() {
            if !on {
                return self.native.abort(&mut self.controller);
            }
            let result = (|| {
                self.native.prepare(&mut self.controller)?;
                let positions = self.present_positions()?;
                self.write(&JointTargets::new(positions))?;
                crate::hd1910::torque_all(&mut self.controller, true)
            })();
            return match result {
                Ok(()) => Ok(()),
                Err(error) => {
                    let cleanup = self.native.abort(&mut self.controller);
                    Err(IoError::Bus(format!(
                        "native enable failed: {error}; cleanup: {}",
                        match cleanup {
                            Ok(()) => "torque OFF and RAM restoration verified".into(),
                            Err(e) => format!(
                                "FAILED, torque state unconfirmed or restoration pending: {e}"
                            ),
                        }
                    )))
                }
            };
        }
        let mut failed = Vec::new();
        for &id in &JOINT_IDS {
            if let Err(e) = self.controller.write_torque_enable(id, on) {
                failed.push(format!("torque {on} on {id}: {e}"));
            }
        }
        if failed.is_empty() {
            Ok(())
        } else {
            Err(IoError::Bus(failed.join("; ")))
        }
    }

    /// Ramp every joint from where it is now to `target`, linearly. `robotd init` only.
    pub fn interpolate_to(
        &mut self,
        target: &[f64; NUM_JOINTS],
        duration: Duration,
        step: Duration,
    ) -> Result<()> {
        let start = self.present_positions()?;
        let steps = (duration.as_secs_f64() / step.as_secs_f64())
            .ceil()
            .max(1.0) as u32;
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let mut next = [0.0; NUM_JOINTS];
            for j in 0..NUM_JOINTS {
                next[j] = start[j] + (target[j] - start[j]) * t;
            }
            self.write(&JointTargets::new(next))?;
            std::thread::sleep(step);
        }
        Ok(())
    }
}

/// The serial port at `baud`, wrapped in a Feetech-protocol controller.
fn validate_studio_id(id: u8) -> Result<()> {
    if JOINT_IDS.contains(&id) {
        Ok(())
    } else {
        Err(IoError::Bus(format!(
            "servo ID {id} is not a configured joint"
        )))
    }
}

fn studio_ids(ids: &[u8]) -> Result<Vec<u8>> {
    let ids = if ids.is_empty() {
        JOINT_IDS.to_vec()
    } else {
        ids.to_vec()
    };
    if ids.len() > JOINT_IDS.len() {
        return Err(IoError::Bus(
            "too many servo IDs in Studio torque request".into(),
        ));
    }
    for (index, id) in ids.iter().enumerate() {
        validate_studio_id(*id)?;
        if ids[..index].contains(id) {
            return Err(IoError::Bus(format!("duplicate servo ID {id}")));
        }
    }
    Ok(ids)
}

fn open_controller(port: &str, baud: u32) -> Result<Sts3215Controller> {
    let serial = serialport::new(port, baud)
        .timeout(READ_TIMEOUT)
        .open()
        .map_err(|e| IoError::Port {
            path: port.to_owned(),
            source: std::io::Error::other(e),
        })?;
    let fifo = sunxi_rx_fifo_bytes(port);
    if let Some(bytes) = fifo {
        tracing::info!(
            port,
            rx_fifo_bytes = bytes.get(),
            "limiting Feetech sync-read reply bursts"
        );
    }
    Ok(Sts3215Controller::new()
        .with_protocol_v1_rx_fifo(fifo)
        .with_serial_port(serial))
}

// Use the running UART's DT property, including when the configured port is a
// udev symlink. USB adapters and UARTs without this property keep one request.
fn sunxi_rx_fifo_bytes(port: &str) -> Option<std::num::NonZeroUsize> {
    let tty = std::fs::canonicalize(port).ok()?;
    let property = std::path::Path::new("/sys/class/tty")
        .join(tty.file_name()?)
        .join("device/of_node/sunxi,uart-fifosize");
    let bytes = std::fs::read(property).ok()?;
    std::num::NonZeroUsize::new(u32::from_be_bytes(bytes.try_into().ok()?) as usize)
}

/// rustypot returns a `Vec` even for a single-id read; an empty one means the servo did not
/// answer, which must not be read as "register is fine".
fn first<T: Copy>(read: RpResult<Vec<T>>, name: &'static str, id: u8) -> Result<T> {
    read.map_err(|e| IoError::Bus(format!("read {name} on {id}: {e}")))?
        .first()
        .copied()
        .ok_or(IoError::ShortRead {
            what: "register read",
            expected: 1,
            got: 0,
        })
}

/// Sign-magnitude, bit 15 the sign: how the STS reports position, speed and current.
fn sign_magnitude(raw: u16) -> i32 {
    let magnitude = i32::from(raw & 0x7FFF);
    if raw & 0x8000 != 0 {
        -magnitude
    } else {
        magnitude
    }
}

/// Register count to model radians: 2048 is 0 rad, and `direction` says which way is positive.
///
/// The same mapping as the XL330's — 4096 steps a turn, centre at 2048 — so
/// [`crate::model::DEFAULT_POSITION`] means the same pose on both robots once each joint's
/// zero has been calibrated to the straight-leg pose.
fn raw_to_rad(raw: u16, direction: f64) -> f64 {
    let centred = f64::from(sign_magnitude(raw)) - STEPS_PER_REV / 2.0;
    direction * centred * (2.0 * PI / STEPS_PER_REV)
}

/// Model radians to a register count, clamped to one turn. A target outside it would be
/// read by the servo as a multi-turn move.
fn rad_to_raw(rad: f64, direction: f64) -> u16 {
    let raw = (direction * rad * (STEPS_PER_REV / (2.0 * PI)) + STEPS_PER_REV / 2.0).round();
    raw.clamp(0.0, f64::from(RAW_MAX)) as u16
}

/// XL330-scale gain to the STS `P` byte. Never 0: a zero P is a servo that does not hold, which
/// is not what any caller of `set_gain` means — limp is a low gain, torque off is `set_torque`.
fn scale_gain(kp: u16, p_scale: f64) -> u8 {
    (f64::from(kp) * p_scale).round().clamp(1.0, 254.0) as u8
}

fn studio_goal_bytes(position: u16, speed: u16) -> Vec<u8> {
    [
        position.to_le_bytes(),
        0u16.to_le_bytes(),
        speed.to_le_bytes(),
    ]
    .concat()
}

fn validate_studio_write_range(address: u8, data: &[u8], eeprom: bool) -> Result<()> {
    // Width is part of the register contract: a write may not cross into a neighbor.
    let width = match address {
        9 | 11 | 16 | 24 | 31 | 42 | 44 | 46 | 48 => 2,
        5 | 6 | 8 | 18 | 19 | 21 | 22 | 23 | 26 | 27 | 33 | 40 | 41 | 50 | 51 => 1,
        _ => {
            return Err(IoError::Bus(format!(
                "servo register {address} is not writable from Studio"
            )));
        }
    };
    if data.len() != width || eeprom != (address < 40) {
        return Err(IoError::Bus(format!(
            "Feetech register {address} width or EEPROM marker is invalid"
        )));
    }
    if address == 31 {
        decode_studio_offset(u16::from_le_bytes([data[0], data[1]]))?;
    }
    Ok(())
}

impl crate::hd1910::Registers for Sts3215Controller {
    fn write_torques(&mut self, ids: &[u8], on: bool) -> Result<()> {
        // Studio's working SYNC_WRITE path is also the runtime torque transport. Never
        // treat a successful broadcast as confirmation: torque_ids reads every ID back.
        let data = vec![vec![u8::from(on)]; ids.len()];
        self.sync_write_raw_data(ids, 40, &data)
            .map_err(|e| IoError::Bus(format!("sync_write servo torque {on}: {e}")))
    }
    fn read(&mut self, id: u8, address: u8, len: u8) -> Result<Vec<u8>> {
        self.read_raw_data(id, address, len)
            .map_err(|e| IoError::Bus(format!("HD1910 read {id}/{address}: {e}")))
    }
    fn write(&mut self, id: u8, address: u8, data: &[u8]) -> Result<()> {
        self.write_raw_data(id, address, data.to_vec())
            .map(|_| ())
            .map_err(|e| IoError::Bus(format!("HD1910 write {id}/{address}: {e}")))
    }
}
fn valid_native_feedback(fb: &Feedback) -> bool {
    fb.position.is_finite()
        && fb.velocity.is_finite()
        && fb.volts.is_finite()
        && fb.volts > 0.0
        && fb.volts <= 12.6
        && (0.0..=120.0).contains(&fb.temp_c)
}
/// One servo's feedback block, decoded.
struct Feedback {
    position: f64,
    velocity: f64,
    current_ma: f64,
    volts: f64,
    temp_c: f64,
}

fn decode_block(block: &[u8], direction: f64, speed_steps_per_count: f64) -> Feedback {
    let position = u16::from_le_bytes([block[0], block[1]]);
    let speed = u16::from_le_bytes([block[2], block[3]]);
    let current = u16::from_le_bytes([block[13], block[14]]);
    Feedback {
        position: raw_to_rad(position, direction),
        velocity: direction
            * f64::from(sign_magnitude(speed))
            * speed_steps_per_count
            * (2.0 * PI / STEPS_PER_REV),
        current_ma: f64::from(sign_magnitude(current)).abs() * MILLIAMPS_PER_COUNT,
        volts: f64::from(block[6]) * VOLTS_PER_COUNT,
        temp_c: f64::from(block[7]),
    }
}

impl RobotIo for FeetechIo {
    fn read(&mut self) -> Result<Sensors> {
        if self.config.hd1910_native() {
            self.last_slow = None;
            self.last_slow_at = None;
        }
        let blocks = self
            .controller
            .sync_read_raw_data(&self.config.joint_ids, READ_ADDR, READ_LEN)
            .map_err(|e| IoError::Bus(format!("motor sync_read: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "sync_read blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }

        let mut sensors = Sensors {
            imu: ImuData::default(),
            ..Sensors::default()
        };
        let mut temps_c = [0.0; NUM_JOINTS];
        let mut volts = Vec::with_capacity(NUM_JOINTS);
        for (joint, block) in blocks.iter().enumerate() {
            if block.len() != READ_LEN as usize {
                return Err(IoError::ShortRead {
                    what: "motor block",
                    expected: READ_LEN as usize,
                    got: block.len(),
                });
            }
            let fb = decode_block(
                block,
                self.config.directions[joint],
                self.speed_steps_per_count,
            );
            if self.config.hd1910_native() && !valid_native_feedback(&fb) {
                return Err(IoError::Bus(format!(
                    "HD1910 {}: invalid feedback; battery sample rejected",
                    self.config.joint_ids[joint]
                )));
            }
            sensors.positions[joint] = fb.position;
            sensors.velocities[joint] = fb.velocity;
            sensors.currents_ma[joint] = fb.current_ma;
            temps_c[joint] = fb.temp_c;
            // A servo answering 0 V is answering nonsense; it must not drag the mean down as if
            // the pack were half flat.
            if fb.volts > 0.0 {
                volts.push(fb.volts);
            }
        }
        // Match the HD1910 reference: position and velocity belong to this same
        // completed feedback block. Do not add a synthetic one-tick velocity delay.
        if !volts.is_empty() {
            self.last_slow_at = Some(Instant::now());
            self.last_slow = Some(SlowSensors {
                volts: volts.iter().sum::<f64>() / volts.len() as f64,
                temps_c,
            });
        }
        if let Some(imu) = self.poll_imu_dxl() {
            sensors.imu = imu;
        }
        Ok(sensors)
    }

    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.write_with_receipt(targets).map(|_| ())
    }

    fn write_with_receipt(
        &mut self,
        targets: &JointTargets,
    ) -> Result<Option<crate::io::JointWriteReceipt>> {
        let (raw, receipt) = match &self.config.native_limits {
            Some(limits) => {
                let (raw, receipt) =
                    limits.encode(targets, &self.config.directions, self.clamps_total)?;
                (raw, Some(receipt))
            }
            None => (
                std::array::from_fn(|i| {
                    rad_to_raw(targets.positions[i], self.config.directions[i])
                }),
                None,
            ),
        };
        // Clear stale Studio duration/speed in RAM 42..47 while streaming. Leave register 41
        // and EEPROM alone. Only a successful broadcast may advance the cumulative clamp count.
        let data: Vec<_> = raw
            .into_iter()
            .map(|goal| studio_goal_bytes(goal, 0))
            .collect();
        self.controller
            .sync_write_raw_data(&self.config.joint_ids, GOAL_POSITION_ADDR, &data)
            .map_err(|e| IoError::Bus(format!("sync_write goal positions: {e}")))?;
        if let Some(written) = &receipt {
            self.clamps_total = written.clamps_total;
        }
        Ok(receipt)
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        FeetechIo::set_torque(self, on)
    }

    fn reboot(&mut self, id: u8) -> Result<()> {
        // The protocol document asks for torque off before a REBOOT. Best effort: the servo
        // being rebooted is, by definition, one that may not be answering properly.
        if let Err(e) = self.controller.write_torque_enable(id, false) {
            tracing::warn!(id, error = %e, "could not switch torque off before the reboot");
        }
        // The servo sends no status packet for 0x08; rustypot reports that as `Ok(false)`, so
        // only a failure to send is an error. No waiting here — `Safety::reboot_motors` calls
        // this once per servo from inside the control tick.
        self.controller
            .reboot(id)
            .map(|_| ())
            .map_err(|e| IoError::Bus(format!("reboot {id}: {e}")))
    }

    fn execution_status(&self) -> Option<duck_ipc_proto::DriverExecutionStatus> {
        self.config
            .hd1910_native()
            .then(|| duck_ipc_proto::DriverExecutionStatus {
                contract: "hd1910-native-ram-v1".into(),
                speed_steps_per_count: self.speed_steps_per_count,
                armed: self.native.armed(),
                restore_pending: self.native.restore_pending(),
                required_p_register: 50,
                required_p: 5,
                required_d: 0,
                required_torque_limit: 1000,
            })
    }
    fn set_gain(&mut self, kp: u16) -> Result<()> {
        // Native arm owns verified RAM gains; never write generic STS EEPROM P.
        if self.config.hd1910_native() {
            return Ok(());
        }
        // P only, and with the EEPROM lock left closed: the value takes effect and is not
        // persisted, so a reboot or a power cycle restores whatever the servo was tuned to.
        // D and I are deliberately not zeroed as they are on the XL330 — there the factory D
        // is an accident the prototype removed; here it is part of how the vendor tuned a
        // 320:1 gearbox not to ring.
        let p = scale_gain(kp, self.config.p_scale);
        for &id in &JOINT_IDS {
            self.controller
                .write_p_coefficient(id, p)
                .map_err(|e| IoError::Bus(format!("p_coefficient {p} (kp {kp}) on {id}: {e}")))?;
        }
        Ok(())
    }

    /// Supply voltage and case temperatures — from the last tick's block, no transaction.
    ///
    /// Before the first successful read there is nothing cached, so one read is made; that is
    /// the `robotd init` case, which asks before any tick has run.
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        if !self.config.hd1910_native() && self.last_slow.is_none() {
            self.read()?;
        }
        if self.config.hd1910_native()
            && self
                .last_slow_at
                .is_none_or(|at| at.elapsed() > Duration::from_millis(200))
        {
            return Err(IoError::Bus(
                "motor voltage sample unavailable or stale".into(),
            ));
        }
        self.last_slow.ok_or(IoError::ShortRead {
            what: "input voltage",
            expected: NUM_JOINTS,
            got: 0,
        })
    }

    fn servo_maintenance(
        &mut self,
        command: &duck_ipc_proto::ServoSessionCommand,
    ) -> Result<Vec<u8>> {
        FeetechIo::servo_maintenance(self, command)
    }

    fn imu_ready(&self) -> bool {
        self.imu_dxl
            .as_ref()
            .is_some_and(|imu| imu.sample(std::time::Instant::now()).ready)
    }

    fn imu_stale(&self) -> ImuStale {
        self.imu_dxl
            .as_ref()
            .map(|imu| imu.sample(std::time::Instant::now()).stale)
            .unwrap_or_default()
    }
}

#[cfg(all(test, unix))]
#[path = "bus_feetech/center_tests.rs"]
mod center_tests;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hd1910_policy_stream_clears_studio_speed_without_touching_acceleration() {
        assert_eq!(studio_goal_bytes(2048, 0), vec![0, 8, 0, 0, 0, 0]);
        assert_eq!(scale_gain(200, 0.025), 5);
        assert_eq!(scale_gain(50, 0.025), 1);
    }

    #[test]
    fn studio_offset_codec_and_center_use_register_semantics() {
        assert_eq!(encode_studio_offset(-100).unwrap(), 0x8064);
        assert_eq!(decode_studio_offset(0x8064).unwrap(), -100);
        assert!(decode_studio_offset(0x0864).is_err());
        assert_eq!(decode_studio_offset(0x8063).unwrap(), -99);
        let offset_24 = studio_center_offset(46, 1956).unwrap();
        assert_eq!(offset_24, -46);
        assert_eq!(encode_studio_offset(offset_24).unwrap(), 0x802e);
        assert_eq!(
            (1956_i32 + 46 - i32::from(offset_24)).rem_euclid(4096),
            2048
        );
        // The rejected bit11 packet explains the reported readback exactly.
        assert_eq!((1956_i32 + 46 - 0x082e).rem_euclid(4096), 4004);
        assert!(encode_studio_offset(-2048).is_err());
        assert_eq!(studio_center_offset(0, 2173).unwrap(), 125);
        assert_eq!(studio_center_offset(0, 1923).unwrap(), -125);
        for old in [-2047, -100, 0, 100, 2047] {
            for position in [0, 1, 1923, 2048, 2173, 4095] {
                if let Ok(new) = studio_center_offset(old, position) {
                    assert_eq!(
                        (i32::from(position) + i32::from(old) - i32::from(new)).rem_euclid(4096),
                        2048
                    );
                }
            }
        }
        assert!(studio_center_offset(0, 0).is_err());
    }

    #[test]
    fn studio_write_allowlist_enforces_eeprom_marker_and_bounds() {
        assert!(validate_studio_write_range(41, &[10], false).is_ok());
        assert!(validate_studio_write_range(42, &[0, 8], false).is_ok());
        assert!(validate_studio_write_range(46, &[200, 0], false).is_ok());
        assert!(validate_studio_write_range(48, &[0, 0], false).is_ok());
        assert!(validate_studio_write_range(50, &[5], false).is_ok());
        assert!(validate_studio_write_range(31, &[0], true).is_err());
        assert!(validate_studio_write_range(40, &[0, 1], false).is_err());
        assert!(validate_studio_write_range(55, &[0], false).is_err());
        assert!(validate_studio_write_range(25, &[0], true).is_err());
        assert_eq!(studio_goal_bytes(2048, 200), vec![0, 8, 0, 0, 200, 0]);
        assert!(validate_studio_write_range(31, &[0, 0], true).is_ok());
        assert!(validate_studio_write_range(31, &[0, 0], false).is_err());
        assert!(validate_studio_write_range(40, &[0], false).is_ok());
        assert!(validate_studio_write_range(40, &[0], true).is_err());
        assert!(validate_studio_write_range(31, &[0; 5], true).is_err());
        assert!(validate_studio_write_range(127, &[0, 0], false).is_err());
    }

    /// 2048 is 0 rad and a quarter turn is 1024 counts — the XL330's mapping, which is what
    /// lets `DEFAULT_POSITION` be shared between the two robots.
    #[test]
    fn position_mapping_matches_the_dynamixel_bus() {
        assert_eq!(raw_to_rad(2048, 1.0), 0.0);
        assert!((raw_to_rad(3072, 1.0) - PI / 2.0).abs() < 1e-12);
        assert!((raw_to_rad(1024, 1.0) + PI / 2.0).abs() < 1e-12);
        for raw in [0u16, 1, 1024, 2047, 2048, 2049, 3072, 4095] {
            assert_eq!(rad_to_raw(raw_to_rad(raw, 1.0), 1.0), raw);
            assert_eq!(rad_to_raw(raw_to_rad(raw, -1.0), -1.0), raw);
        }
    }

    /// A reversed joint mirrors about 2048 — it must not mirror about 0, which would send a
    /// knee asked for +10° to the far end of its travel.
    #[test]
    fn a_reversed_joint_mirrors_about_the_centre() {
        let ten_degrees = 10.0_f64.to_radians();
        let forward = rad_to_raw(ten_degrees, 1.0);
        let reversed = rad_to_raw(ten_degrees, -1.0);
        assert_eq!(i32::from(forward) - 2048, 2048 - i32::from(reversed));
        assert!((raw_to_rad(reversed, -1.0) - ten_degrees).abs() < 2.0 * PI / STEPS_PER_REV);
    }

    /// Targets past one turn are clamped rather than wrapped: the servo would take a wrapped
    /// value as a request to go the long way round.
    #[test]
    fn targets_outside_one_turn_are_clamped() {
        assert_eq!(rad_to_raw(10.0, 1.0), 4095);
        assert_eq!(rad_to_raw(-10.0, 1.0), 0);
    }

    /// Bit 15 is a sign, not a value bit. Read as plain `u16`, a slow reverse speed of 5
    /// counts would arrive as 32773 — a joint doing thirty radians a second.
    #[test]
    fn bit_fifteen_is_the_sign() {
        assert_eq!(sign_magnitude(5), 5);
        assert_eq!(sign_magnitude(0x8005), -5);
        assert_eq!(sign_magnitude(0x8000), 0);
    }

    fn block(position: u16, speed: u16, volts: u8, temp: u8, current: u16) -> Vec<u8> {
        let mut b = vec![0u8; READ_LEN as usize];
        b[0..2].copy_from_slice(&position.to_le_bytes());
        b[2..4].copy_from_slice(&speed.to_le_bytes());
        b[6] = volts;
        b[7] = temp;
        b[13..15].copy_from_slice(&current.to_le_bytes());
        b
    }

    /// Every field of the block lands where the register table says, in SI units.
    #[test]
    fn a_feedback_block_decodes_into_si_units() {
        let fb = decode_block(&block(3072, 0x8000 | 100, 74, 36, 20), 1.0, 1.0);
        assert!((fb.position - PI / 2.0).abs() < 1e-12);
        assert!((fb.velocity + 100.0 * 2.0 * PI / 4096.0).abs() < 1e-12);
        assert!((fb.current_ma - 130.0).abs() < 1e-9);
        assert!((fb.volts - 7.4).abs() < 1e-9);
        assert_eq!(fb.temp_c, 36.0);
    }

    /// Direction flips velocity along with position; one without the other is a joint whose
    /// observed velocity opposes its observed motion, which a policy reads as a disturbance.
    #[test]
    fn direction_flips_velocity_with_position() {
        let forward = decode_block(&block(2148, 100, 74, 30, 0), 1.0, 1.0);
        let reversed = decode_block(&block(2148, 100, 74, 30, 0), -1.0, 1.0);
        assert_eq!(forward.position, -reversed.position);
        assert_eq!(forward.velocity, -reversed.velocity);
    }

    /// With `phase` bit 2 clear a speed count is fifty steps a second, not one.
    #[test]
    fn the_coarse_speed_unit_is_fifty_times_the_fine_one() {
        let fine = decode_block(&block(2048, 3, 74, 30, 0), 1.0, 1.0);
        let coarse = decode_block(&block(2048, 3, 74, 30, 0), 1.0, 50.0);
        assert!((coarse.velocity - 50.0 * fine.velocity).abs() < 1e-12);
    }

    #[test]
    fn hd1910_current_feedback_can_reverse_or_stop_without_a_history_frame() {
        for (raw, direction, expected) in [
            (4, 1.0, 4.0),
            (0x8004, 1.0, -4.0),
            (0, 1.0, 0.0),
            (4, -1.0, -4.0),
        ] {
            let feedback = decode_block(&block(2048, raw, 80, 30, 0), direction, 50.0);
            assert!(
                (feedback.velocity - expected * 50.0 * std::f64::consts::TAU / 4096.0).abs()
                    < 1e-12
            );
        }
    }

    #[test]
    fn mirrored_leg_mapping_keeps_model_slots_and_physical_directions_consistent() {
        let mut directions = [1; NUM_JOINTS];
        directions[0] = -1;
        directions[12] = -1;
        let normal = FeetechConfig::new(0.16, &directions).unwrap();
        let mirrored = normal.clone().with_leg_mapping(true);
        assert_eq!(&mirrored.joint_ids[..5], &[10, 11, 12, 13, 14]);
        assert_eq!(&mirrored.joint_ids[5..10], &[30, 31, 32, 33, 34]);
        assert_eq!(&mirrored.joint_ids[10..], &[20, 21, 22, 23, 24]);
        let mut unique = mirrored.joint_ids;
        unique.sort();
        let mut original = JOINT_IDS;
        original.sort();
        assert_eq!(unique, original);
        for logical in 0..NUM_JOINTS {
            let id = mirrored.joint_ids[logical];
            let physical = JOINT_IDS
                .iter()
                .position(|&candidate| candidate == id)
                .unwrap();
            assert_eq!(mirrored.directions[logical], normal.directions[physical]);
            // The write and read sides must be inverses on the same physical servo.
            let target = crate::model::DEFAULT_POSITION[logical];
            let raw = rad_to_raw(target, mirrored.directions[logical]);
            let feedback = decode_block(
                &block(raw, 0, 80, 30, 0),
                mirrored.directions[logical],
                50.0,
            );
            assert!((feedback.position - target).abs() <= std::f64::consts::TAU / 4096.0);
        }
        assert_eq!(normal.clone().with_leg_mapping(false), normal);
        assert_eq!(mirrored.clone().with_leg_mapping(true), mirrored);
        assert_eq!(mirrored.with_leg_mapping(false), normal);
    }

    /// The daemon's three gains at the default scale: running 200 is the factory 32, and the
    /// limp gain is soft but not zero.
    #[test]
    fn gains_scale_onto_one_byte_and_never_reach_zero() {
        assert_eq!(scale_gain(200, 0.16), 32);
        assert_eq!(scale_gain(160, 0.16), 26);
        assert_eq!(scale_gain(50, 0.16), 8);
        assert_eq!(scale_gain(0, 0.16), 1);
        assert_eq!(scale_gain(u16::MAX, 0.16), 254);
    }

    #[test]
    fn config_refuses_directions_that_are_not_plus_or_minus_one() {
        let mut d = [1i8; NUM_JOINTS];
        assert!(FeetechConfig::new(0.16, &d).is_ok());
        d[3] = -1;
        assert_eq!(FeetechConfig::new(0.16, &d).unwrap().directions[3], -1.0);
        d[3] = 0;
        assert!(FeetechConfig::new(0.16, &d).is_err());
        assert!(FeetechConfig::new(0.16, &d[..14]).is_err());
        assert!(FeetechConfig::new(0.0, &[1i8; NUM_JOINTS]).is_err());
    }
}
