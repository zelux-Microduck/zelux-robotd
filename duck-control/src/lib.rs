//! The robot control core: everything between reading the bus and writing it.
//!
//! Deliberately not a daemon. There is no tokio here, no socket, no systemd — `robotd`
//! owns all of that. The boundary is enforced by the compiler rather than by discipline,
//! which is what stops process concerns leaking into the code that drives motors.
//!
//! The control path it holds — model, bus, [`io::RobotIo`], observations, policy, safety — is
//! designed in `docs/design/robotd-design.md` §2.

pub mod bus;
pub mod bus_feetech;
pub mod bus_select;
pub mod deployment;
pub mod fall;
pub mod hd1910;
pub mod imu;
pub mod imu_dxl;
pub mod imu_source;
pub mod io;
pub mod model;
pub mod obs;
pub mod policy;
pub mod safety;
/// A robot in MuJoCo, over TCP — the backend `robotd-design.md` §9 deferred.
pub mod sim;

pub use imu::ImuData;
#[cfg(unix)]
pub use imu_source::IpcImuSource;
pub use imu_source::{
    EmbeddedImuSource, ImuSample, ImuSource, SelectedImuSource, SplitImuIo, UnavailableImuSource,
};
pub use io::{FakeIo, IoError, JointTargets, RobotIo, Sensors, SlowSensors};
pub use model::{
    BATTERY_EMPTY_V, BATTERY_FULL_V, DEFAULT_POSITION, JOINT_IDS, JOINT_NAMES, NUM_JOINTS,
    battery_percent,
};
pub use obs::{ACTION_LEN, Command, OBS_LEN, Observation};
