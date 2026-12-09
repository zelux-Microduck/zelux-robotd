//! IMU source boundary for the real-time control loop.
//!
//! Motor transport and orientation are deliberately separate here.  A Dynamixel robot can
//! still obtain both in one transaction, while a Feetech robot can supply orientation from
//! I2C, SPI, shared memory, or another process without teaching the policy loop about any of
//! those transports.

use crate::imu::ImuData;
#[cfg(unix)]
use crate::io::IoError;
use crate::io::{ImuStale, JointTargets, Result, RobotIo, Sensors, SlowSensors};
#[cfg(unix)]
use serde::Deserialize;
#[cfg(unix)]
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
#[cfg(unix)]
use std::os::unix::net::UnixDatagram;
#[cfg(unix)]
use std::path::Path;
#[cfg(unix)]
use std::path::PathBuf;
#[cfg(unix)]
use std::time::{Duration, Instant};
#[cfg(unix)]
use std::{fs::File, fs::OpenOptions};

/// One IMU measurement plus the liveness information used by safety and health reporting.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuSample {
    pub data: ImuData,
    pub ready: bool,
    pub stale: ImuStale,
}

/// A replaceable producer of orientation samples.
///
/// `embedded` is the sample returned by the motor backend.  Sources backed by a combined
/// servo/IMU transaction use it without another hardware read; independent sources ignore it.
pub trait ImuSource {
    fn id(&self) -> &'static str;
    fn sample(&mut self, embedded: Option<ImuSample>) -> Result<ImuSample>;
}

/// Compatibility source for the original `imu_to_dxl` layout.
///
/// This keeps the existing single bus transaction and therefore changes no real-time behaviour.
#[derive(Debug, Default)]
pub struct EmbeddedImuSource;

impl ImuSource for EmbeddedImuSource {
    fn id(&self) -> &'static str {
        "embedded"
    }

    fn sample(&mut self, embedded: Option<ImuSample>) -> Result<ImuSample> {
        Ok(embedded.unwrap_or_default())
    }
}

/// Explicitly unavailable source used during hardware bring-up.
///
/// It is intentionally not "fake upright": safety sees `ready=false` and refuses to drive.
#[derive(Debug, Default)]
pub struct UnavailableImuSource;

impl ImuSource for UnavailableImuSource {
    fn id(&self) -> &'static str {
        "unavailable"
    }

    fn sample(&mut self, _embedded: Option<ImuSample>) -> Result<ImuSample> {
        Ok(ImuSample::default())
    }
}

/// Runtime-selected built-in source. External adapters can add variants without changing the
/// control loop or motor backends.
pub enum SelectedImuSource {
    Embedded(EmbeddedImuSource),
    /// The model adapter lives in the single-owner bus; this forwards its sample.
    ImuDxl(EmbeddedImuSource),
    Unavailable(UnavailableImuSource),
    #[cfg(unix)]
    // One startup allocation, no per-tick allocation; keep the selection enum small.
    Ipc(Box<IpcImuSource>),
}

impl SelectedImuSource {
    pub fn embedded() -> Self {
        Self::Embedded(EmbeddedImuSource)
    }

    pub fn imu_dxl() -> Self {
        Self::ImuDxl(EmbeddedImuSource)
    }

    pub fn unavailable() -> Self {
        Self::Unavailable(UnavailableImuSource)
    }

    #[cfg(unix)]
    pub fn ipc(source: IpcImuSource) -> Self {
        Self::Ipc(Box::new(source))
    }
}

impl ImuSource for SelectedImuSource {
    fn id(&self) -> &'static str {
        match self {
            Self::Embedded(source) => source.id(),
            Self::ImuDxl(_) => crate::imu_dxl::DRIVER_ID,
            Self::Unavailable(source) => source.id(),
            #[cfg(unix)]
            Self::Ipc(source) => source.id(),
        }
    }

    fn sample(&mut self, embedded: Option<ImuSample>) -> Result<ImuSample> {
        match self {
            Self::Embedded(source) | Self::ImuDxl(source) => source.sample(embedded),
            Self::Unavailable(source) => source.sample(embedded),
            #[cfg(unix)]
            Self::Ipc(source) => source.sample(embedded),
        }
    }
}

/// Wire representation accepted from an external IMU driver process.
///
/// It is intentionally the measurement subset of `zelux.robotd-imu/v1`: driver identity and
/// publication metadata belong to the service boundary, while the 50 Hz loop only needs these
/// values. Unknown fields are accepted so additive protocol upgrades do not stop motion.
#[cfg(unix)]
#[derive(Deserialize)]
struct IpcPacket {
    schema: String,
    publisher_id: Option<String>,
    sequence: u64,
    gyro_rad_s: [f64; 3],
    gravity: [f64; 3],
    quaternion_wxyz: [f64; 4],
    ready: bool,
}

/// Non-blocking Unix datagram input for an IMU owned by another process.
///
/// Every control tick drains the socket and keeps only the newest sequence. Missing packets hold
/// the last numeric value for observability, but `ready` becomes false after `max_age`; safety can
/// therefore never mistake a dead producer for a stationary upright robot.
#[cfg(unix)]
pub struct IpcImuSource {
    socket: UnixDatagram,
    _lock: File,
    path: PathBuf,
    max_age: Duration,
    last: ImuSample,
    last_sequence: Option<u64>,
    publisher_id: Option<String>,
    last_received: Option<Instant>,
}

#[cfg(unix)]
impl IpcImuSource {
    pub fn bind(path: impl AsRef<Path>, max_age: Duration) -> Result<Self> {
        let path = path.as_ref();
        let lock_path = path.with_extension("lock");
        let lock = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(&lock_path)
            .map_err(|source| IoError::Port {
                path: lock_path.display().to_string(),
                source,
            })?;
        // `File::try_lock` 自 Rust 1.89 起返回 `Result<(), TryLockError>`，不再是 io::Result；
        // TryLockError 实现了 Into<io::Error>，这里显式转换以满足 IoError::Port::source 的类型。
        lock.try_lock().map_err(|source| IoError::Port {
            path: lock_path.display().to_string(),
            source: source.into(),
        })?;
        match std::fs::symlink_metadata(path) {
            Ok(metadata) if metadata.file_type().is_socket() => {
                std::fs::remove_file(path).map_err(|source| IoError::Port {
                    path: path.display().to_string(),
                    source,
                })?;
            }
            Ok(_) => {
                return Err(IoError::Bus(format!(
                    "IMU socket path exists and is not a socket: {}",
                    path.display()
                )));
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(source) => {
                return Err(IoError::Port {
                    path: path.display().to_string(),
                    source,
                });
            }
        }
        let socket = UnixDatagram::bind(path).map_err(|source| IoError::Port {
            path: path.display().to_string(),
            source,
        })?;
        socket
            .set_nonblocking(true)
            .map_err(|source| IoError::Port {
                path: path.display().to_string(),
                source,
            })?;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o660)).map_err(
            |source| IoError::Port {
                path: path.display().to_string(),
                source,
            },
        )?;
        Ok(Self {
            socket,
            _lock: lock,
            path: path.to_path_buf(),
            max_age,
            last: ImuSample::default(),
            last_sequence: None,
            publisher_id: None,
            last_received: None,
        })
    }

    fn accept(&mut self, packet: IpcPacket) {
        let finite = packet
            .gyro_rad_s
            .iter()
            .chain(packet.gravity.iter())
            .chain(packet.quaternion_wxyz.iter())
            .all(|value| value.is_finite());
        let quat_norm = packet
            .quaternion_wxyz
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        let gravity_norm = packet
            .gravity
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        let publisher_changed = packet
            .publisher_id
            .as_deref()
            .is_some_and(|new_id| self.publisher_id.as_deref() != Some(new_id));
        if packet.schema != "zelux.robotd-imu/v1"
            || packet.publisher_id.as_deref().is_some_and(str::is_empty)
            || packet.gyro_rad_s.iter().any(|value| value.abs() > 35.0)
            || !finite
            || !(0.8..=1.2).contains(&quat_norm)
            || !(0.8..=1.2).contains(&gravity_norm)
            || (!publisher_changed
                && self
                    .last_sequence
                    .is_some_and(|sequence| packet.sequence <= sequence))
        {
            return;
        }
        self.last = ImuSample {
            data: ImuData {
                gyro: packet.gyro_rad_s,
                gravity: packet.gravity,
                quat: packet.quaternion_wxyz,
            },
            ready: packet.ready,
            stale: ImuStale {
                total: self.last.stale.total,
                run: 0,
            },
        };
        self.publisher_id = packet.publisher_id;
        self.last_sequence = Some(packet.sequence);
        self.last_received = Some(Instant::now());
    }
}

#[cfg(unix)]
impl Drop for IpcImuSource {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

#[cfg(unix)]
impl ImuSource for IpcImuSource {
    fn id(&self) -> &'static str {
        "ipc"
    }

    fn sample(&mut self, _embedded: Option<ImuSample>) -> Result<ImuSample> {
        let mut fresh = false;
        loop {
            let mut bytes = [0_u8; 2048];
            match self.socket.recv(&mut bytes) {
                Ok(len) => match serde_json::from_slice::<IpcPacket>(&bytes[..len]) {
                    Ok(packet) => {
                        let before = (self.publisher_id.clone(), self.last_sequence);
                        self.accept(packet);
                        fresh |= (self.publisher_id.clone(), self.last_sequence) != before;
                    }
                    Err(error) => tracing::warn!(%error, "discarding malformed IMU datagram"),
                },
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(error) => return Err(IoError::Bus(format!("IMU IPC receive: {error}"))),
            }
        }

        if !fresh {
            self.last.stale.total = self.last.stale.total.saturating_add(1);
            self.last.stale.run = self.last.stale.run.saturating_add(1);
        }
        if self
            .last_received
            .is_none_or(|received| received.elapsed() > self.max_age)
        {
            self.last.ready = false;
        }
        Ok(self.last)
    }
}

/// Combines a motor backend with an independently selectable IMU source.
///
/// All motor operations remain owned by `B`.  Only the IMU fields in the atomic sensor sample
/// are supplied by `S`, which is the seam used by future I2C and IPC adapters.
pub struct SplitImuIo<B, S> {
    bus: B,
    source: S,
    last_imu: ImuSample,
}

impl<B, S> SplitImuIo<B, S> {
    pub fn new(bus: B, source: S) -> Self {
        Self {
            bus,
            source,
            last_imu: ImuSample::default(),
        }
    }

    pub fn bus(&self) -> &B {
        &self.bus
    }

    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    pub fn source(&self) -> &S {
        &self.source
    }

    pub fn source_mut(&mut self) -> &mut S {
        &mut self.source
    }

    fn invalidate_imu(&mut self) {
        self.last_imu.ready = false;
        self.last_imu.stale.total = self.last_imu.stale.total.saturating_add(1);
        self.last_imu.stale.run = self.last_imu.stale.run.saturating_add(1);
    }
}

impl<B: RobotIo, S: ImuSource> RobotIo for SplitImuIo<B, S> {
    fn read(&mut self) -> Result<Sensors> {
        let mut sensors = match self.bus.read() {
            Ok(sensors) => sensors,
            Err(error) => {
                self.invalidate_imu();
                return Err(error);
            }
        };
        let embedded = ImuSample {
            data: sensors.imu,
            ready: self.bus.imu_ready(),
            stale: self.bus.imu_stale(),
        };
        self.last_imu = match self.source.sample(Some(embedded)) {
            Ok(sample) => sample,
            Err(error) => {
                self.invalidate_imu();
                return Err(error);
            }
        };
        sensors.imu = self.last_imu.data;
        Ok(sensors)
    }

    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.bus.write(targets)
    }

    fn write_with_receipt(
        &mut self,
        targets: &JointTargets,
    ) -> Result<Option<crate::io::JointWriteReceipt>> {
        self.bus.write_with_receipt(targets)
    }

    fn set_gain(&mut self, kp: u16) -> Result<()> {
        self.bus.set_gain(kp)
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.bus.set_torque(on)
    }

    fn reboot(&mut self, id: u8) -> Result<()> {
        self.bus.reboot(id)
    }

    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.bus.slow_sensors()
    }

    fn servo_maintenance(
        &mut self,
        command: &duck_ipc_proto::ServoSessionCommand,
    ) -> Result<Vec<u8>> {
        self.bus.servo_maintenance(command)
    }

    fn imu_stale(&self) -> ImuStale {
        self.last_imu.stale
    }

    fn execution_status(&self) -> Option<duck_ipc_proto::DriverExecutionStatus> {
        self.bus.execution_status()
    }

    fn imu_ready(&self) -> bool {
        self.last_imu.ready
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io::FakeIo;
    use crate::io::IoError;

    #[test]
    fn imu_dxl_passthrough_keeps_model_identity_and_not_ready_state() {
        let mut source = SelectedImuSource::imu_dxl();
        assert_eq!(source.id(), crate::imu_dxl::DRIVER_ID);
        assert!(!source.sample(None).unwrap().ready);
        let input = ImuSample {
            ready: true,
            ..ImuSample::default()
        };
        assert_eq!(source.sample(Some(input)).unwrap(), input);
    }

    #[test]
    fn failed_motor_read_cannot_leave_previous_imu_ready() {
        let expected = ImuSample {
            ready: true,
            ..ImuSample::default()
        };
        let mut io = SplitImuIo::new(FakeIo::default(), FixedSource(expected));
        io.read().unwrap();
        assert!(io.imu_ready());
        *io.bus_mut() = FakeIo::default().failing_reads(1);
        assert!(io.read().is_err());
        assert!(!io.imu_ready());
        assert_eq!(io.imu_stale(), ImuStale { total: 1, run: 1 });
        io.read().unwrap();
        assert!(io.imu_ready());
    }

    struct FailingSource {
        fail: bool,
    }

    impl ImuSource for FailingSource {
        fn id(&self) -> &'static str {
            "test.failing"
        }
        fn sample(&mut self, _embedded: Option<ImuSample>) -> Result<ImuSample> {
            if self.fail {
                Err(IoError::Simulated)
            } else {
                Ok(ImuSample {
                    ready: true,
                    ..ImuSample::default()
                })
            }
        }
    }

    #[test]
    fn failed_source_cannot_leave_previous_imu_ready() {
        let mut io = SplitImuIo::new(FakeIo::default(), FailingSource { fail: false });
        io.read().unwrap();
        assert!(io.imu_ready());
        io.source_mut().fail = true;
        assert!(io.read().is_err());
        assert!(!io.imu_ready());
        assert_eq!(io.imu_stale(), ImuStale { total: 1, run: 1 });
        io.source_mut().fail = false;
        io.read().unwrap();
        assert!(io.imu_ready());
    }

    struct FixedSource(ImuSample);

    impl ImuSource for FixedSource {
        fn id(&self) -> &'static str {
            "test.fixed"
        }

        fn sample(&mut self, _embedded: Option<ImuSample>) -> Result<ImuSample> {
            Ok(self.0)
        }
    }

    #[test]
    fn external_source_replaces_only_the_imu_part_of_the_sample() {
        let expected = ImuSample {
            data: ImuData {
                gyro: [1.0, 2.0, 3.0],
                gravity: [0.0, -1.0, 0.0],
                quat: [0.5, 0.5, 0.5, 0.5],
            },
            ready: true,
            stale: ImuStale { total: 7, run: 2 },
        };
        let mut io = SplitImuIo::new(FakeIo::default(), FixedSource(expected));

        let sensors = io.read().unwrap();

        assert_eq!(sensors.imu, expected.data);
        assert!(io.imu_ready());
        assert_eq!(io.imu_stale(), expected.stale);
    }

    #[test]
    fn embedded_source_preserves_the_combined_bus_behaviour() {
        let mut bus = FakeIo::default();
        let expected = ImuData {
            gyro: [0.1, 0.2, 0.3],
            ..ImuData::default()
        };
        bus.set_imu(expected);
        bus.imu_ready = true;
        let mut io = SplitImuIo::new(bus, EmbeddedImuSource);

        assert_eq!(io.read().unwrap().imu, expected);
        assert!(io.imu_ready());
    }

    #[test]
    fn unavailable_source_cannot_claim_the_robot_is_upright() {
        let mut bus = FakeIo::default();
        bus.imu_ready = true;
        let mut io = SplitImuIo::new(bus, SelectedImuSource::unavailable());

        let _ = io.read().unwrap();

        assert!(!io.imu_ready());
    }

    #[cfg(unix)]
    #[test]
    fn ipc_source_accepts_new_samples_and_expires_them() {
        use std::os::unix::net::UnixDatagram;
        use std::time::{Duration, SystemTime, UNIX_EPOCH};

        let suffix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path =
            std::env::temp_dir().join(format!("robotd-imu-{}-{suffix}.sock", std::process::id()));
        let mut source = IpcImuSource::bind(&path, Duration::from_millis(20)).unwrap();
        assert_eq!(
            std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o660
        );
        let sender = UnixDatagram::unbound().unwrap();
        let make_packet = |publisher: &str, sequence: u64, gyro: &str| {
            format!(
                r#"{{"schema":"zelux.robotd-imu/v1","publisher_id":"{publisher}","sequence":{sequence},"gyro_rad_s":{gyro},"gravity":[0.0,0.0,-1.0],"quaternion_wxyz":[1.0,0.0,0.0,0.0],"ready":true}}"#
            )
        };
        sender
            .send_to(
                make_packet("publisher-a", 4, "[1.0,2.0,3.0]").as_bytes(),
                &path,
            )
            .unwrap();

        let sample = source.sample(None).unwrap();
        assert_eq!(sample.data.gyro, [1.0, 2.0, 3.0]);
        assert!(sample.ready);

        sender
            .send_to(
                make_packet("publisher-b", 0, "[0.5,0.0,0.0]").as_bytes(),
                &path,
            )
            .unwrap();
        let restarted = source.sample(None).unwrap();
        assert!(restarted.ready);
        assert_eq!(restarted.data.gyro, [0.5, 0.0, 0.0]);

        // Older senders omit publisher_id and retain monotonic sequence semantics. A later
        // identified process must still be allowed to restart at zero after that transition.
        sender
            .send_to(
                br#"{"schema":"zelux.robotd-imu/v1","sequence":1,"gyro_rad_s":[0.2,0.0,0.0],"gravity":[0.0,0.0,-1.0],"quaternion_wxyz":[1.0,0.0,0.0,0.0],"ready":true}"#,
                &path,
            )
            .unwrap();
        assert_eq!(source.sample(None).unwrap().data.gyro, [0.2, 0.0, 0.0]);
        sender
            .send_to(
                make_packet("publisher-c", 0, "[0.3,0.0,0.0]").as_bytes(),
                &path,
            )
            .unwrap();
        assert_eq!(source.sample(None).unwrap().data.gyro, [0.3, 0.0, 0.0]);

        std::thread::sleep(Duration::from_millis(25));
        assert!(!source.sample(None).unwrap().ready);
        drop(source);
        let _ = std::fs::remove_file(path.with_extension("lock"));
    }

    #[cfg(unix)]
    #[test]
    fn ipc_source_reclaims_stale_socket_but_never_removes_regular_files() {
        use std::os::unix::net::UnixDatagram;
        use std::time::{Duration, SystemTime, UNIX_EPOCH};

        let suffix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "robotd-imu-rebind-{}-{suffix}.sock",
            std::process::id()
        ));
        let stale = UnixDatagram::bind(&path).unwrap();
        drop(stale);
        let rebound = IpcImuSource::bind(&path, Duration::from_millis(20)).unwrap();
        drop(rebound);
        assert!(!path.exists());

        std::fs::write(&path, b"keep").unwrap();
        assert!(IpcImuSource::bind(&path, Duration::from_millis(20)).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"keep");
        let lock_path = path.with_extension("lock");
        std::fs::remove_file(&path).unwrap();
        let _ = std::fs::remove_file(lock_path);
    }
}
